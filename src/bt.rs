//! Bluetooth Classic: A2DP sink (audio in), AVRCP controller (metadata, buttons) and
//! AVRCP target (absolute volume: the phone's volume buttons set our digital gain).
//!
//! Bluedroid calls our closures from its own task on core 0. They only copy PCM into
//! the audio ring or forward an owned message to the app thread; all decisions are
//! taken there.

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering::Relaxed};
use std::sync::mpsc::Sender;
use std::sync::Mutex;

use esp_idf_svc::bt::a2dp::{A2dpEvent, AudioStatus, ConnectionStatus, EspA2dp, Sink};
use esp_idf_svc::bt::avrc::controller::{AvrccEvent, EspAvrcc};
use esp_idf_svc::bt::avrc::{KeyCode, MetadataId, Notification, NotificationType, PlaybackStatus};
use esp_idf_svc::bt::gap::{DiscoveryMode, EspGap, GapEvent};
use esp_idf_svc::bt::{BdAddr, BtClassic, BtDriver};
use esp_idf_svc::hal::modem::BluetoothModem;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::sys;
use log::{info, warn};

use crate::audio;

pub type Driver = BtDriver<'static, BtClassic>;
type Gap = EspGap<'static, BtClassic, &'static Driver>;
type A2dp = EspA2dp<'static, BtClassic, &'static Driver, Sink>;
type Avrcc = EspAvrcc<'static, BtClassic, &'static Driver>;

/// Messages from Bluedroid callbacks to the app thread.
#[derive(Debug)]
pub enum BtMsg {
    A2dpConnected(BdAddr),
    A2dpDisconnected { addr: BdAddr, abnormal: bool },
    AudioStarted,
    AudioSuspended,
    Codec { rate: u32, stereo: bool },
    AvrcConnected,
    AvrcDisconnected,
    Metadata { id: MetadataId, text: String },
    TrackChanged,
    Playback(bool),
    Paired { name: String },
    /// The phone set its volume (AVRCP absolute volume, 0..=127).
    Volume(u8),
    /// The phone asked to watch our volume: it uses absolute volume.
    AbsVolume,
}

/// Volume the phone sees, 0..=127. Kept here because the AVRCP target answers
/// volume questions from inside the Bluedroid task.
pub static VOLUME: AtomicU8 = AtomicU8::new(127);
/// The phone registered for a volume-changed notification and is waiting for it.
static VOLUME_WATCHED: AtomicBool = AtomicBool::new(false);
/// The connected phone uses absolute volume (it set it or asked to watch it).
static ABS_VOLUME_PEER: AtomicBool = AtomicBool::new(false);

/// Whether the connected phone drives our volume. A phone that does not keeps
/// scaling the audio itself, and our gain must then stay at full scale.
pub fn abs_volume_peer() -> bool {
    ABS_VOLUME_PEER.load(Relaxed)
}
/// Where the AVRCP target callback (a plain C function) sends its messages.
static TG_TX: Mutex<Option<Sender<BtMsg>>> = Mutex::new(None);

/// AVRCP target callback. Absolute volume (AVRCP 1.4): when the phone sees that we
/// accept SetAbsoluteVolume, it stops scaling the audio itself, sends full-scale PCM
/// and tells us its volume instead; the audio thread applies it.
unsafe extern "C" fn avrc_tg_cb(event: sys::esp_avrc_tg_cb_event_t, param: *mut sys::esp_avrc_tg_cb_param_t) {
    // SAFETY: Bluedroid passes a valid parameter block for the duration of the call,
    // and the union member read below is the one that matches `event`.
    let p = unsafe { &*param };
    match event {
        sys::esp_avrc_tg_cb_event_t_ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT => {
            let v = unsafe { p.set_abs_vol.volume } & 0x7F;
            VOLUME.store(v, Relaxed);
            ABS_VOLUME_PEER.store(true, Relaxed);
            if let Some(tx) = TG_TX.lock().ok().and_then(|g| g.clone()) {
                let _ = tx.send(BtMsg::Volume(v));
            }
        }
        sys::esp_avrc_tg_cb_event_t_ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT => {
            if unsafe { p.reg_ntf.event_id } as u32 == sys::esp_avrc_rn_event_ids_t_ESP_AVRC_RN_VOLUME_CHANGE {
                VOLUME_WATCHED.store(true, Relaxed);
                send_volume(sys::esp_avrc_rn_rsp_t_ESP_AVRC_RN_RSP_INTERIM);
                if !ABS_VOLUME_PEER.swap(true, Relaxed) {
                    if let Some(tx) = TG_TX.lock().ok().and_then(|g| g.clone()) {
                        let _ = tx.send(BtMsg::AbsVolume);
                    }
                }
            }
        }
        sys::esp_avrc_tg_cb_event_t_ESP_AVRC_TG_CONNECTION_STATE_EVT => {
            let connected = unsafe { p.conn_stat.connected };
            info!("AVRCP target {}", if connected { "connected" } else { "disconnected" });
            if !connected {
                VOLUME_WATCHED.store(false, Relaxed);
                ABS_VOLUME_PEER.store(false, Relaxed);
            }
        }
        sys::esp_avrc_tg_cb_event_t_ESP_AVRC_TG_REMOTE_FEATURES_EVT => {
            info!("phone AVRCP features {:#x}", unsafe { p.rmt_feats.feat_mask });
        }
        _ => {}
    }
}

fn send_volume(rsp: sys::esp_avrc_rn_rsp_t) {
    let mut param = sys::esp_avrc_rn_param_t::default();
    param.volume = VOLUME.load(Relaxed);
    let r = sys::esp!(unsafe {
        sys::esp_avrc_tg_send_rn_rsp(sys::esp_avrc_rn_event_ids_t_ESP_AVRC_RN_VOLUME_CHANGE, rsp, &mut param)
    });
    if let Err(e) = r {
        warn!("AVRCP volume notification: {e}");
    }
}

/// Start the AVRCP target with the volume-changed notification. Must run after the
/// controller and before A2DP (IDF a2dp_sink example order).
fn start_avrc_target(tx: Sender<BtMsg>) -> anyhow::Result<()> {
    *TG_TX.lock().map_err(|_| anyhow::anyhow!("TG_TX poisoned"))? = Some(tx);
    sys::esp!(unsafe { sys::esp_avrc_tg_init() })?;
    sys::esp!(unsafe { sys::esp_avrc_tg_register_callback(Some(avrc_tg_cb)) })?;
    let mut caps = sys::esp_avrc_rn_evt_cap_mask_t::default();
    unsafe {
        sys::esp_avrc_rn_evt_bit_mask_operation(
            sys::esp_avrc_bit_mask_op_t_ESP_AVRC_BIT_MASK_OP_SET,
            &mut caps,
            sys::esp_avrc_rn_event_ids_t_ESP_AVRC_RN_VOLUME_CHANGE,
        );
    }
    sys::esp!(unsafe { sys::esp_avrc_tg_set_rn_evt_cap(&caps) })?;
    Ok(())
}

pub struct Bt {
    gap: Gap,
    a2dp: A2dp,
    avrcc: Avrcc,
    label: AtomicU8,
}

impl Bt {
    pub fn start(
        modem: BluetoothModem<'static>,
        nvs: EspDefaultNvsPartition,
        name: &str,
        volume: u8,
        tx: Sender<BtMsg>,
    ) -> anyhow::Result<&'static Bt> {
        VOLUME.store(volume.min(127), Relaxed);
        let driver: &'static Driver = Box::leak(Box::new(BtDriver::new(modem, Some(nvs))?));

        let gap = EspGap::new(driver)?;
        gap.set_device_name(name)?;
        // No display, no keyboard: "Just Works" pairing, the phone only asks to confirm.
        let iocap: sys::esp_bt_io_cap_t = sys::ESP_BT_IO_CAP_NONE as _;
        sys::esp!(unsafe {
            sys::esp_bt_gap_set_security_param(
                sys::esp_bt_sp_param_t_ESP_BT_SP_IOCAP_MODE,
                &iocap as *const _ as *mut core::ffi::c_void,
                1,
            )
        })?;
        // Legacy pairing (very old phones): fixed PIN.
        gap.set_pin("0000")?;
        {
            let tx = tx.clone();
            gap.subscribe(move |e| match e {
                GapEvent::PairingUserConfirmationRequest { bd_addr, number } => {
                    info!("pairing request from {bd_addr} ({number}): accepted");
                    unsafe {
                        sys::esp_bt_gap_ssp_confirm_reply(bd_addr.raw().as_ptr() as *mut u8, true);
                    }
                }
                GapEvent::AuthenticationCompleted { bd_addr, status, device_name } => {
                    info!("paired with {bd_addr} '{device_name}': {status:?}");
                    let _ = tx.send(BtMsg::Paired { name: device_name.to_string() });
                }
                _ => {}
            })?;
        }

        // AVRCP before A2DP, as in the IDF a2dp_sink example.
        let avrcc = EspAvrcc::new(driver)?;
        {
            let tx = tx.clone();
            avrcc.subscribe(move |e| {
                let m = match e {
                    AvrccEvent::Connected(_) => Some(BtMsg::AvrcConnected),
                    AvrccEvent::Disconnected(_) => Some(BtMsg::AvrcDisconnected),
                    AvrccEvent::Metadata { id, text } => Some(BtMsg::Metadata {
                        id,
                        // The text comes from from_utf8_unchecked and may be cut mid-character.
                        text: String::from_utf8_lossy(text.as_bytes()).into_owned(),
                    }),
                    AvrccEvent::Notification(Notification::TrackChanged) => Some(BtMsg::TrackChanged),
                    AvrccEvent::Notification(Notification::Playback(s)) => {
                        Some(BtMsg::Playback(s == PlaybackStatus::Playing))
                    }
                    _ => None,
                };
                if let Some(m) = m {
                    let _ = tx.send(m);
                }
            })?;
        }

        start_avrc_target(tx.clone())?;

        let a2dp = EspA2dp::new_sink(driver)?;
        {
            let tx = tx.clone();
            a2dp.subscribe(move |e| {
                match e {
                    A2dpEvent::SinkData(pcm) => audio::on_pcm(pcm),
                    A2dpEvent::ConnectionState { bd_addr, status, disconnect_abnormal } => {
                        let m = match status {
                            ConnectionStatus::Connected => Some(BtMsg::A2dpConnected(bd_addr)),
                            ConnectionStatus::Disconnected => Some(BtMsg::A2dpDisconnected {
                                addr: bd_addr,
                                abnormal: disconnect_abnormal,
                            }),
                            _ => None,
                        };
                        if let Some(m) = m {
                            let _ = tx.send(m);
                        }
                    }
                    A2dpEvent::AudioState { status, .. } => {
                        let started = status == AudioStatus::Started;
                        audio::SHARED.streaming.store(started, Relaxed);
                        let _ = tx.send(if started { BtMsg::AudioStarted } else { BtMsg::AudioSuspended });
                    }
                    A2dpEvent::AudioCodecConfigured { codec, .. } => {
                        let rate = codec.bitrate().unwrap_or(44_100);
                        let stereo = codec.stereo().unwrap_or(true);
                        audio::SHARED.sample_rate.store(rate, Relaxed);
                        audio::SHARED.stereo.store(stereo, Relaxed);
                        let _ = tx.send(BtMsg::Codec { rate, stereo });
                    }
                    _ => {}
                }
                0
            })?;
        }

        gap.set_scan_mode(true, DiscoveryMode::Discoverable)?;

        Ok(Box::leak(Box::new(Bt { gap, a2dp, avrcc, label: AtomicU8::new(0) })))
    }

    fn label(&self) -> u8 {
        self.label.fetch_add(1, Relaxed) & 0x0F
    }

    pub fn set_discoverable(&self, on: bool) {
        let mode = if on { DiscoveryMode::Discoverable } else { DiscoveryMode::NonDiscoverable };
        if let Err(e) = self.gap.set_scan_mode(true, mode) {
            warn!("scan mode: {e}");
        }
    }

    /// Not connectable and not discoverable: no phone gets in (WiFi maintenance
    /// mode). `set_discoverable` makes it connectable again.
    pub fn set_connectable(&self, on: bool) {
        let r = if on {
            self.gap.set_scan_mode(true, DiscoveryMode::NonDiscoverable)
        } else {
            self.gap.set_scan_mode(false, DiscoveryMode::NonDiscoverable)
        };
        if let Err(e) = r {
            warn!("scan mode: {e}");
        }
    }

    pub fn disconnect(&self, addr: &BdAddr) {
        info!("disconnecting {addr}");
        if let Err(e) = self.a2dp.disconnect_sink(addr) {
            warn!("disconnect {addr}: {e}");
        }
    }

    /// Connect A2DP to a phone we already paired with.
    pub fn connect(&self, addr: &BdAddr) {
        info!("connecting to {addr}");
        if let Err(e) = self.a2dp.connect_sink(addr) {
            warn!("connect {addr}: {e}");
        }
    }

    pub fn key(&self, key: KeyCode) {
        let r = self
            .avrcc
            .send_passthrough(self.label(), key, true)
            .and_then(|_| self.avrcc.send_passthrough(self.label(), key, false));
        if let Err(e) = r {
            warn!("AVRCP {key:?}: {e}");
        }
    }

    pub fn request_metadata(&self) {
        let what = MetadataId::Title | MetadataId::Artist | MetadataId::Album | MetadataId::TrackNumber;
        if let Err(e) = self.avrcc.request_metadata(self.label(), what) {
            warn!("metadata request: {e}");
        }
    }

    pub fn watch(&self, n: NotificationType) {
        if let Err(e) = self.avrcc.register_notification(self.label(), n, 0) {
            warn!("register {n:?}: {e}");
        }
    }

    /// Our own volume change (web page, console): tell the phone so its slider follows.
    pub fn set_volume(&self, v: u8) {
        VOLUME.store(v.min(127), Relaxed);
        // The notification is one-shot: the phone registers again after CHANGED.
        if VOLUME_WATCHED.swap(false, Relaxed) {
            send_volume(sys::esp_avrc_rn_rsp_t_ESP_AVRC_RN_RSP_CHANGED);
        }
    }

    /// Forget every paired phone.
    pub fn unpair_all(&self) {
        let mut buf = [BdAddr::from_bytes([0; 6]); 8];
        if let Ok((list, _)) = self.gap.get_bond_services(&mut buf) {
            for a in list {
                info!("removing bond {a}");
                let _ = self.gap.remove_bond_service(a);
            }
        }
    }
}
