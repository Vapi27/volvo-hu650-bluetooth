//! The app thread (core 0): ties the head unit, the phone and the display together.
//!
//! Inputs: Bluetooth messages, Melbus engine events, console and web commands, a
//! 20 ms tick.
//! Outputs: AVRCP keys to the phone, text and track numbers to the engine, the
//! output level, the WiFi access point.

use core::sync::atomic::Ordering::Relaxed;
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::{Duration, Instant};

use esp_idf_svc::bt::avrc::{KeyCode, MetadataId, NotificationType};
use esp_idf_svc::bt::BdAddr;
use esp_idf_svc::hal::adc::oneshot::{AdcChannelDriver, AdcDriver};
use esp_idf_svc::hal::adc::{ADCCH6, ADCU1};
use esp_idf_svc::hal::gpio::{Input, Output, PinDriver};
use log::{info, warn};
use melbus_proto::{text, Config, Event, Source, TEXT_LEN};

use crate::bt::{self, Bt, BtMsg};
use crate::console::Command;
use crate::melbus::{self, AppSide, MsgLog, ToEngine, STATS};
use crate::net::{self, BootInfo, Net, OtaState, AP_IP};
use crate::settings::Settings;
use crate::{audio, journal, VERSION};

/// GPIO34 is ADC1 channel 6.
pub type RunAdc = AdcChannelDriver<'static, ADCCH6<ADCU1>, &'static AdcDriver<'static, ADCU1>>;

/// RUN (DIN pin 3) through the 56 k / 10 k divider: volts = mV × 66 / 10 / 1000.
const RUN_DIVIDER_X10: u32 = 66;
const RUN_ON_MV: u32 = 8_000;
/// No message meant for us for this long while the HU is on: ask for a new init.
const SILENCE_REINIT: Duration = Duration::from_secs(30);
const BOOT_INIT_DELAY: Duration = Duration::from_millis(2_500);
const TEXT_REFRESH: Duration = Duration::from_secs(30);
const META_SETTLE: Duration = Duration::from_millis(250);
const RECONNECT_EVERY: Duration = Duration::from_secs(15);
const RECONNECT_TRIES: u32 = 6;
/// How long the volume bar stays on the display after the last change.
const VOLUME_SHOW: Duration = Duration::from_secs(3);
/// Save the volume this long after the last change (one flash write per adjustment).
const VOLUME_SAVE_DELAY: Duration = Duration::from_secs(5);
/// Preset 1 pressed this many times within the window toggles WiFi. SAT mode only:
/// that is where the display can show the password, and disc changes in CD-changer
/// mode may come from the HU itself.
const KNOCKS: u8 = 3;
const KNOCK_WINDOW: Duration = Duration::from_secs(4);
/// How long "WiFi 2/3" stays on the display.
const KNOCK_SHOW: Duration = Duration::from_secs(2);
/// Display test length (`screen test`, page button).
const SCREEN_TEST: Duration = Duration::from_secs(5 * 60);
const WIFI_SHOW: Duration = Duration::from_secs(30);
const MSG_SHOW: Duration = Duration::from_secs(4);
/// A new firmware confirms itself once it has run this long and served the web page
/// (rollback otherwise, see src/net.rs).
const CONFIRM_AFTER: Duration = Duration::from_secs(30);
/// After an update reboot, WiFi comes back on this long after boot.
const WIFI_AT_BOOT_DELAY: Duration = Duration::from_secs(4);
/// WiFi and Bluetooth audio do not fit in RAM together on this ESP32 (no PSRAM).
/// Measured on 2026-11-10: WiFi on, a phone streaming, Bluedroid ran out of heap
/// ("malloc failed ... free=328") and asserted 7 s after the music started. So WiFi
/// is a maintenance mode: the phone is disconnected and kept out while it runs.
/// WiFi starts this long after the disconnect request at the earliest (Bluedroid
/// frees the link's buffers after the disconnect event)...
const BT_RELEASE_MIN: Duration = Duration::from_secs(1);
/// ...and at the latest this long after it, even if the disconnect never came.
const BT_RELEASE_MAX: Duration = Duration::from_secs(4);
/// Free heap needed to start WiFi (it takes about 50 KB, then a page load more).
const WIFI_MIN_HEAP: u32 = 45_000;
/// BOOT button (D0) held this long toggles WiFi: the way in when the radio offers
/// no SAT source (no preset 1 to press) and no laptop is at hand.
const BOOT_HOLD: Duration = Duration::from_secs(3);

pub struct App {
    bt: &'static Bt,
    engine: AppSide,
    settings: Settings,
    bt_rx: Receiver<BtMsg>,
    console_rx: Receiver<Command>,
    run_adc: RunAdc,

    boot: Instant,
    run_mv: u32,
    hu_on: bool,
    init_seen: bool,
    last_init_req: Option<Instant>,
    source: Source,
    log_bus: bool,

    phone: Option<BdAddr>,
    phone_name: String,
    a2dp_connected: bool,
    avrc_connected: bool,
    playing: bool,
    reconnect_tries: u32,
    last_reconnect: Option<Instant>,

    title: String,
    artist: String,
    album: String,
    meta_changed: Option<Instant>,
    custom_text: Option<String>,
    last_text_push: Instant,
    /// A temporary row 2 (volume bar, WiFi password, update progress) and its end.
    overlay: Option<([u8; TEXT_LEN], Instant)>,
    /// Row 1 in full (title, message); the display gets 8 characters of it at a time.
    row1: [u8; text::SCROLL_LEN],
    /// When `row1` last changed: the scroll starts from there.
    row1_since: Instant,
    /// First character of `row1` on the display now.
    row1_offset: usize,
    /// Display test running until then: rulers on the 4 rows, markers in the
    /// name and C2 answers, no scrolling and no temporary messages.
    screen_test_until: Option<Instant>,

    volume: u8,
    volume_save_at: Option<Instant>,
    /// The volume was set here (web page, console) for the connected phone.
    volume_local: bool,

    net: Net,
    boot_info: BootInfo,
    started: Instant,
    knock: Option<(Instant, u8)>,
    /// Settings asked for WiFi at this boot (after an update); cleared once handled.
    wifi_boot_wanted: bool,
    confirm_retry_at: Option<Instant>,
    last_status_json: Instant,
    ota_seen: OtaState,
    ota_pct_shown: u32,
    wifi_off_at: Option<Instant>,
    reboot_at: Option<Instant>,
    /// Bluetooth kept out while WiFi runs (see BT_RELEASE_MIN).
    bt_paused: bool,
    /// WiFi asked for while a phone was connected: starts once it is gone.
    wifi_start_at: Option<Instant>,
    /// The new firmware must get WiFi up after an update, or go back.
    wifi_boot_must_start: bool,

    /// BOOT button on the DevKit (D0, low when pressed).
    boot_btn: PinDriver<'static, Input>,
    boot_down_since: Option<Instant>,
    boot_fired: bool,
    /// Blue LED (D2): on while WiFi is on, blinking while it waits for the phone to go.
    led: PinDriver<'static, Output>,
    led_on: bool,

    /// Address on the station network, once WiFi has joined it.
    station_ip: Option<std::net::Ipv4Addr>,
    last_station_check: Instant,
    last_rejoin: Instant,
    /// `wifi auto`: WiFi started once at this boot.
    wifi_auto_done: bool,
    /// Station network changed while WiFi is on: restart WiFi then.
    wifi_restart_at: Option<Instant>,
}

impl App {
    pub fn new(
        bt: &'static Bt,
        engine: AppSide,
        settings: Settings,
        bt_rx: Receiver<BtMsg>,
        console_rx: Receiver<Command>,
        run_adc: RunAdc,
        net: Net,
        boot_info: BootInfo,
        boot_btn: PinDriver<'static, Input>,
        led: PinDriver<'static, Output>,
    ) -> Self {
        let now = Instant::now();
        Self {
            overlay: None,
            row1: [0; text::SCROLL_LEN],
            row1_since: now,
            row1_offset: 0,
            screen_test_until: None,
            volume: settings.volume,
            volume_save_at: None,
            volume_local: false,
            wifi_boot_wanted: settings.wifi_at_boot,
            confirm_retry_at: None,
            net,
            boot_info,
            started: now,
            knock: None,
            last_status_json: now,
            ota_seen: OtaState::Idle,
            ota_pct_shown: u32::MAX,
            wifi_off_at: None,
            reboot_at: None,
            bt_paused: false,
            wifi_start_at: None,
            wifi_boot_must_start: false,
            boot_btn,
            boot_down_since: None,
            boot_fired: false,
            led,
            led_on: false,
            station_ip: None,
            last_station_check: now,
            last_rejoin: now,
            wifi_auto_done: false,
            wifi_restart_at: None,
            bt,
            engine,
            bt_rx,
            console_rx,
            run_adc,
            boot: now,
            run_mv: 0,
            hu_on: false,
            init_seen: false,
            last_init_req: None,
            source: Source::None,
            log_bus: settings.sniff,
            phone: None,
            phone_name: String::new(),
            a2dp_connected: false,
            avrc_connected: false,
            playing: false,
            reconnect_tries: 0,
            last_reconnect: None,
            title: String::new(),
            artist: String::new(),
            album: String::new(),
            meta_changed: None,
            custom_text: None,
            last_text_push: now,
            settings,
        }
    }

    pub fn run(mut self) -> ! {
        self.push_text();
        let mut last_adc = Instant::now();
        loop {
            match self.bt_rx.recv_timeout(Duration::from_millis(20)) {
                Ok(m) => self.on_bt(m),
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => {
                    warn!("Bluetooth channel closed");
                    std::thread::sleep(Duration::from_millis(20));
                }
            }
            while let Ok(m) = self.bt_rx.try_recv() {
                self.on_bt(m);
            }
            while let Some(e) = self.engine.events.dequeue() {
                self.on_hu(e);
            }
            while let Some(log) = self.engine.logs.dequeue() {
                self.on_bus_log(&log);
            }
            while let Ok(c) = self.console_rx.try_recv() {
                self.on_command(c);
            }
            if last_adc.elapsed() >= Duration::from_millis(250) {
                last_adc = Instant::now();
                self.read_run();
            }
            self.housekeeping();
        }
    }

    fn to_engine(&mut self, c: ToEngine) {
        if self.engine.tx.enqueue(c).is_err() {
            warn!("engine queue full, dropped {c:?}");
        }
    }

    // ---------------------------------------------------------------- head unit

    fn read_run(&mut self) {
        match self.run_adc.read() {
            Ok(mv) => self.run_mv = mv as u32 * RUN_DIVIDER_X10 / 10,
            Err(e) => warn!("RUN ADC: {e}"),
        }
        let bus_alive = melbus::now_ms().wrapping_sub(STATS.last_msg_ms.load(Relaxed)) < 3_000
            && STATS.messages.load(Relaxed) > 0;
        let on = self.run_mv >= RUN_ON_MV || bus_alive;
        if on != self.hu_on {
            self.hu_on = on;
            info!("head unit {} (RUN {:.1} V)", if on { "on" } else { "off" }, self.run_mv as f32 / 1000.0);
            journal::note(
                melbus::now_ms(),
                &format!("head unit {} (RUN {:.1} V)", if on { "on" } else { "off" }, self.run_mv as f32 / 1000.0),
            );
            if on {
                self.init_seen = false;
                self.boot = Instant::now(); // restart the boot-init delay
            }
        }
    }

    fn on_hu(&mut self, e: Event) {
        info!("HU: {e:?}");
        journal::note(melbus::now_ms(), &format!("HU event: {e:?}"));
        match e {
            Event::MainInit | Event::SecondaryInit => self.init_seen = true,
            Event::SourceOn(s) => {
                self.source = s;
                if s == Source::Sat {
                    self.push_text();
                }
                self.key(KeyCode::Play);
            }
            Event::SourceOff(s) => {
                if self.source == s {
                    self.source = Source::None;
                }
                self.key(KeyCode::Pause);
            }
            Event::IgnitionOff => {
                self.source = Source::None;
                self.key(KeyCode::Pause);
            }
            Event::Next => self.key(KeyCode::Forward),
            Event::Prev => self.key(KeyCode::Backward),
            // HU-650 in SAT mode: steering wheel >> = preset 2, << = preset 6 (L746-759).
            Event::Preset(2) => self.key(KeyCode::Forward),
            Event::Preset(6) => self.key(KeyCode::Backward),
            Event::Preset(3) | Event::Scan | Event::Random => self.play_pause(),
            Event::Preset(4) => self.to_engine(ToEngine::ResendText),
            Event::Preset(5) => self.reconnect_now(),
            Event::Preset(1) => self.knock(),
            Event::Preset(_) | Event::Disc(_) | Event::FastForward | Event::Rewind => {}
            Event::TextPolled(_) => {}
        }
    }

    fn on_bus_log(&mut self, log: &MsgLog) {
        // Always into the journal (web page); on the console only when asked.
        journal::bus(melbus::now_ms(), log);
        if self.log_bus || STATS.sniff.load(Relaxed) {
            info!("BUS {}", journal::format_bus(log));
        }
    }

    fn housekeeping(&mut self) {
        let now = Instant::now();

        // Bus init: once after the HU comes on, then whenever it stops talking to us.
        if self.hu_on && !self.settings.sniff {
            let since_req = self.last_init_req.map_or(Duration::MAX, |t| now - t);
            let silent_ms = melbus::now_ms().wrapping_sub(STATS.last_ours_ms.load(Relaxed));
            let never_ours = STATS.ours.load(Relaxed) == 0;
            let need = if !self.init_seen && self.boot.elapsed() > BOOT_INIT_DELAY {
                since_req > SILENCE_REINIT || self.last_init_req.is_none()
            } else {
                (never_ours || silent_ms as u64 > SILENCE_REINIT.as_millis() as u64)
                    && since_req > SILENCE_REINIT
                    && self.boot.elapsed() > SILENCE_REINIT
            };
            if need {
                info!("asking the HU to run its init (BUSY low 1.2 s)");
                journal::note(melbus::now_ms(), "kit: init request (BUSY low 1.2 s)");
                self.last_init_req = Some(now);
                self.to_engine(ToEngine::InitRequest);
            }
        }

        // Flash writes stall core 1: only when the bus is between messages.
        if self.settings.is_dirty() && bus_quiet() {
            self.settings.flush();
        }

        // Metadata arrives attribute by attribute: wait until it settles.
        if let Some(t) = self.meta_changed {
            if now - t >= META_SETTLE {
                self.meta_changed = None;
                self.push_text();
            }
        }

        if self.source == Source::Sat && now - self.last_text_push >= TEXT_REFRESH {
            self.last_text_push = now;
            self.to_engine(ToEngine::ResendText);
        }

        // Temporary row 2 over: back to the normal text.
        if self.overlay.is_some_and(|(_, until)| now >= until) {
            self.overlay = None;
            self.push_text();
        }
        self.scroll_tick(now);

        if self.volume_save_at.is_some_and(|t| now >= t) {
            self.volume_save_at = None;
            self.settings.save_volume(self.volume);
        }

        self.net_housekeeping(now);
        self.boot_button_and_led(now);

        // Reconnect to the last phone after boot or after it walked away.
        // Not while WiFi runs, nor before an after-update WiFi start.
        if !self.a2dp_connected
            && !self.bt_paused
            && !self.wifi_boot_wanted
            && self.reconnect_tries < RECONNECT_TRIES
        {
            if let Some(addr) = self.settings.last_phone {
                let due = self.last_reconnect.map_or(self.boot.elapsed() > Duration::from_secs(3), |t| {
                    now - t >= RECONNECT_EVERY
                });
                if due {
                    self.last_reconnect = Some(now);
                    self.reconnect_tries += 1;
                    self.bt.connect(&addr);
                }
            }
        }
    }

    // ---------------------------------------------------------------- phone

    fn on_bt(&mut self, m: BtMsg) {
        match m {
            BtMsg::A2dpConnected(addr) => {
                info!("phone connected: {addr}");
                self.phone = Some(addr);
                self.a2dp_connected = true;
                self.reconnect_tries = 0;
                self.settings.save_phone(addr);
                self.bt.set_discoverable(false);
                self.apply_level();
                self.push_text();
            }
            BtMsg::A2dpDisconnected { addr, abnormal } => {
                info!("phone disconnected: {addr} (abnormal: {abnormal})");
                self.a2dp_connected = false;
                self.avrc_connected = false;
                self.playing = false;
                self.volume_local = false;
                self.apply_level();
                self.title.clear();
                self.artist.clear();
                self.album.clear();
                // Link lost (out of range, phone crashed): try to get it back. A
                // disconnect the user asked for on the phone is respected.
                self.reconnect_tries = if abnormal { 0 } else { RECONNECT_TRIES };
                self.last_reconnect = Some(Instant::now());
                if !self.bt_paused {
                    self.bt.set_discoverable(true);
                }
                self.push_text();
            }
            BtMsg::AudioStarted => {
                self.playing = true;
                audio::SHARED.flush.store(true, Relaxed);
            }
            BtMsg::AudioSuspended => self.playing = false,
            BtMsg::Codec { rate, stereo } => info!("codec: {rate} Hz, {}", if stereo { "stereo" } else { "mono" }),
            BtMsg::AvrcConnected => {
                self.avrc_connected = true;
                self.watch(NotificationType::TrackChanged);
                self.watch(NotificationType::Playback);
                self.bt.request_metadata();
            }
            BtMsg::AvrcDisconnected => self.avrc_connected = false,
            BtMsg::Metadata { id, text } => {
                let slot = match id {
                    MetadataId::Title => &mut self.title,
                    MetadataId::Artist => &mut self.artist,
                    MetadataId::Album => &mut self.album,
                    MetadataId::TrackNumber => {
                        if let Ok(n) = text.trim().parse::<u32>() {
                            if (1..=99).contains(&n) {
                                self.to_engine(ToEngine::Track(n as u8));
                            }
                        }
                        return;
                    }
                    _ => return,
                };
                if *slot != text {
                    *slot = text;
                    self.meta_changed = Some(Instant::now());
                }
            }
            BtMsg::TrackChanged => {
                self.watch(NotificationType::TrackChanged);
                self.bt.request_metadata();
            }
            BtMsg::Playback(playing) => {
                self.playing = playing;
                self.watch(NotificationType::Playback);
            }
            BtMsg::Paired { name } => self.phone_name = name,
            BtMsg::Volume(v) => self.set_volume(v, true),
            BtMsg::AbsVolume => {
                info!("the phone uses absolute volume: {} % applies", audio::volume_percent(self.volume));
                self.apply_level();
            }
        }
    }

    /// Notifications are one-shot: re-register after each CHANGED. Bluedroid never
    /// passes INTERIM answers up (btc_avrc.c, IDF 5.5.5: "ignore this response"),
    /// so this cannot loop.
    fn watch(&mut self, n: NotificationType) {
        self.bt.watch(n);
    }

    fn key(&mut self, k: KeyCode) {
        if self.avrc_connected {
            info!("phone: {k:?}");
            self.bt.key(k);
        }
    }

    fn play_pause(&mut self) {
        let k = if self.playing { KeyCode::Pause } else { KeyCode::Play };
        self.key(k);
    }

    fn reconnect_now(&mut self) {
        if let Some(addr) = self.settings.last_phone {
            if !self.a2dp_connected {
                self.bt.connect(&addr);
            }
        }
    }

    // ---------------------------------------------------------------- display

    /// The HU-650 this was developed on shows the first 8 characters of row 1 in its default SAT view
    /// (photo 2026-11-11: "Bluetoot."), not row 2 as the reference sketch says. So
    /// row 1 carries the main text ("title - artist", the WiFi password and address),
    /// scrolled 8 characters at a time (`scroll_tick`), and every temporary message,
    /// each written to fit 8 characters. Rows: 1 main, 2 the same long form (cut to 36),
    /// 3 artist, 4 title.
    fn push_text(&mut self) {
        if self.screen_test_until.is_some() {
            for row in 1..=4u8 {
                self.to_engine(ToEngine::Row(row, text::test_row(row)));
            }
            self.last_text_push = Instant::now();
            info!("display: test rulers");
            return;
        }
        let (row1, row2) = if self.net.is_on() || self.wifi_start_at.is_some() {
            // Row 1 scrolls: the password and the page address on the visible row.
            let pass = self.settings.wifi_pass();
            let long = format!("WiFi {pass} {AP_IP}");
            (long.clone(), long)
        } else if let Some(t) = &self.custom_text {
            (t.clone(), t.clone())
        } else if !self.a2dp_connected {
            ("No phone".to_string(), format!("{} - pair '{}'", short_version(), self.settings.name))
        } else if self.title.is_empty() {
            ("BT ready".to_string(), "Bluetooth connected".to_string())
        } else if self.artist.is_empty() {
            (self.title.clone(), self.title.clone())
        } else {
            let long = format!("{} - {}", self.title, self.artist);
            (long.clone(), long)
        };
        let rows = [row1, row2, self.artist.clone(), self.title.clone()];
        let full: [u8; text::SCROLL_LEN] = text::encode_n(&rows[0]);
        if full != self.row1 {
            self.row1 = full;
            self.row1_since = Instant::now();
        }
        self.row1_offset = self.scroll_offset(Instant::now());
        for (i, r) in rows.iter().enumerate() {
            let encoded = match self.overlay {
                Some((o, _)) if i == 0 => o,
                _ if i == 0 => text::window(&self.row1, self.row1_offset),
                _ => text::encode(r),
            };
            self.to_engine(ToEngine::Row(i as u8 + 1, encoded));
        }
        self.last_text_push = Instant::now();
        info!("display: '{}' / '{}'", rows[0], rows[1]);
    }

    /// Show `row` in place of row 1 (the visible one) for `time`, then the normal
    /// text again. Keep it to 8 characters.
    fn show(&mut self, row: [u8; TEXT_LEN], time: Duration) {
        if self.screen_test_until.is_some() {
            return; // keep the test rulers in place
        }
        self.overlay = Some((row, Instant::now() + time));
        self.to_engine(ToEngine::Row(1, row));
        log::debug!("display (temporary): '{}'", String::from_utf8_lossy(&row[..text::len(&row)]));
    }

    /// First character of row 1 to show at `now` (0 when it fits or scrolling is off).
    fn scroll_offset(&self, now: Instant) -> usize {
        let elapsed = (now - self.row1_since).as_millis().min(u32::MAX as u128) as u32;
        text::Scroll::new(self.settings.scroll_ms as u32).offset(text::len(&self.row1), elapsed)
    }

    /// Move row 1 along when its text is longer than the display (not while a
    /// temporary message covers it). Only a changed window goes to the bus.
    fn scroll_tick(&mut self, now: Instant) {
        if self.screen_test_until.is_some_and(|t| now >= t) {
            self.screen_test(false);
        }
        if self.screen_test_until.is_some() || self.overlay.is_some() || text::len(&self.row1) <= text::VISIBLE {
            return;
        }
        let off = self.scroll_offset(now);
        if off != self.row1_offset {
            self.row1_offset = off;
            self.to_engine(ToEngine::Row(1, text::window(&self.row1, off)));
        }
    }

    /// Display test on or off (see `screen_test_until`).
    fn screen_test(&mut self, on: bool) {
        self.screen_test_until = on.then(|| Instant::now() + SCREEN_TEST);
        self.overlay = None;
        self.to_engine(ToEngine::Marks(on));
        self.push_text();
        journal::note(melbus::now_ms(), if on { "kit: display test on" } else { "kit: display test off" });
        if on {
            println!("display test for {} min: rulers on rows 1-4, markers in the name (N2345678) and C2 answers (P020abcdefghij); \
                      switch the radio to another source and back to SAT to have them asked again", SCREEN_TEST.as_secs() / 60);
        } else {
            println!("display test off");
        }
    }

    // ---------------------------------------------------------------- volume

    /// `from_phone`: AVRCP SetAbsoluteVolume. Otherwise the change is ours (web
    /// page, console) and the phone is told, so its slider follows.
    fn set_volume(&mut self, v: u8, from_phone: bool) {
        let v = v.min(127);
        self.volume = v;
        if !from_phone {
            self.volume_local = true;
            self.bt.set_volume(v);
        }
        self.apply_level();
        self.volume_save_at = Some(Instant::now() + VOLUME_SAVE_DELAY);
        let pct = audio::volume_percent(v);
        info!("volume {v}/127 ({pct} %){}", if from_phone { " from the phone" } else { "" });
        self.show(text::volume_bar(pct), VOLUME_SHOW);
    }

    /// Output level. The volume counts only while the phone drives it (absolute
    /// volume) or after it was set here. A phone without absolute volume scales the
    /// audio itself: it then gets full scale from the first note, whatever volume
    /// another phone left saved.
    fn apply_level(&self) {
        let drives = self.a2dp_connected && (bt::abs_volume_peer() || self.volume_local);
        audio::set_levels(self.settings.gain_db, if drives { self.volume } else { 127 });
    }

    // ---------------------------------------------------------------- WiFi, web page, update

    /// Preset 1 pressed three times in a row toggles WiFi.
    fn knock(&mut self) {
        let now = Instant::now();
        let n = match self.knock {
            Some((first, n)) if now - first <= KNOCK_WINDOW => n + 1,
            _ => {
                self.knock = Some((now, 1));
                return;
            }
        };
        if n < KNOCKS {
            // From the 2nd press only: the HU sends one preset 1 by itself when SAT starts.
            self.show(text::encode(&format!("WiFi {n}/{KNOCKS}")), KNOCK_SHOW);
        }
        if n >= KNOCKS {
            self.knock = None;
            info!("preset 1 x{KNOCKS}");
            self.toggle_wifi();
        } else if let Some(k) = self.knock.as_mut() {
            k.1 = n;
        }
    }

    /// After a station change: restart WiFi in 2 s (the page's request gets its answer
    /// first; the phone on the kit's own network rejoins by itself).
    fn schedule_wifi_restart(&mut self) {
        if self.net.is_on() {
            self.wifi_restart_at = Some(Instant::now() + Duration::from_secs(2));
        }
    }

    fn toggle_wifi(&mut self) {
        let on = !(self.net.is_on() || self.wifi_start_at.is_some());
        info!("WiFi {}", on_off(on));
        journal::note(melbus::now_ms(), if on { "kit: WiFi on" } else { "kit: WiFi off" });
        self.wifi(on);
    }

    fn boot_button_and_led(&mut self, now: Instant) {
        if self.boot_btn.is_low() {
            let since = *self.boot_down_since.get_or_insert(now);
            if !self.boot_fired && now - since >= BOOT_HOLD {
                self.boot_fired = true;
                info!("BOOT held {} s", BOOT_HOLD.as_secs());
                self.toggle_wifi();
            }
        } else {
            self.boot_down_since = None;
            self.boot_fired = false;
        }
        let on = if self.wifi_start_at.is_some() {
            (melbus::now_ms() / 250) % 2 == 0
        } else {
            self.net.is_on()
        };
        if on != self.led_on {
            self.led_on = on;
            let _ = if on { self.led.set_high() } else { self.led.set_low() };
        }
    }

    /// WiFi on or off. On = maintenance mode: Bluetooth audio pauses (see
    /// BT_RELEASE_MIN for why), and comes back when WiFi goes off.
    fn wifi(&mut self, on: bool) {
        if !on {
            if net::SHARED.ota_state() == OtaState::Running {
                println!("an update is being received: WiFi stays on");
                self.show(text::encode("Updating"), MSG_SHOW);
                return;
            }
            self.wifi_start_at = None;
            if self.net.is_on() {
                self.net.stop();
                println!("WiFi off");
            }
            self.resume_bluetooth();
            self.show(text::encode("WiFi off"), MSG_SHOW);
            return;
        }
        if self.net.is_on() || self.wifi_start_at.is_some() {
            return;
        }
        self.pause_bluetooth();
        if self.a2dp_connected {
            self.wifi_start_at = Some(Instant::now());
            println!("WiFi: disconnecting the phone first (WiFi and Bluetooth audio do not fit in RAM together)");
            self.show(text::encode("WiFi..."), MSG_SHOW);
        } else {
            self.start_wifi_now();
        }
    }

    /// Returns whether WiFi is on. On failure Bluetooth comes back.
    fn start_wifi_now(&mut self) -> bool {
        self.wifi_start_at = None;
        let free = net::free_heap();
        if free < WIFI_MIN_HEAP {
            warn!("WiFi not started: {free} B free, it needs {WIFI_MIN_HEAP}");
            println!("WiFi not started: {free} B free, it needs {WIFI_MIN_HEAP}");
            self.show(text::encode("WiFi mem"), MSG_SHOW);
            self.resume_bluetooth();
            return false;
        }
        let pass = self.settings.wifi_pass();
        let station = self.settings.station();
        let station_ref = station.as_ref().map(|(n, k)| (n.as_str(), k.as_str()));
        self.station_ip = None;
        match self.net.start(&self.settings.name, &pass, station_ref) {
            Ok(()) => {
                println!("WiFi on: network '{}', password {pass}, page http://{AP_IP}", self.settings.name);
                if let Some((n, _)) = &station {
                    println!("WiFi: also joining '{n}'; its address comes in the status once joined");
                }
                println!("Bluetooth music is paused until WiFi goes off");
                self.show(text::encode("WiFi on"), MSG_SHOW);
                // Publish the status at once.
                self.last_status_json = Instant::now().checked_sub(Duration::from_secs(2)).unwrap_or(self.started);
                true
            }
            Err(e) => {
                warn!("WiFi start failed: {e:#}");
                println!("WiFi start failed: {e:#}");
                self.show(text::encode("WiFi err"), MSG_SHOW);
                self.resume_bluetooth();
                false
            }
        }
    }

    /// Disconnect the phone and keep every phone out (not connectable).
    fn pause_bluetooth(&mut self) {
        if self.bt_paused {
            return;
        }
        self.bt_paused = true;
        self.bt.set_connectable(false);
        if self.a2dp_connected {
            if let Some(addr) = self.phone {
                self.bt.disconnect(&addr);
            }
        }
        info!("Bluetooth paused while WiFi runs");
    }

    fn resume_bluetooth(&mut self) {
        if !self.bt_paused {
            return;
        }
        self.bt_paused = false;
        self.bt.set_discoverable(true); // connectable again
        self.reconnect_tries = 0;
        self.last_reconnect = None; // reconnect to the last phone at once
        info!("Bluetooth back");
        self.push_text();
    }

    fn net_housekeeping(&mut self, now: Instant) {
        // WiFi asked for while a phone was connected: start once it is gone.
        if let Some(t) = self.wifi_start_at {
            let waited = now - t;
            if waited >= BT_RELEASE_MIN && (!self.a2dp_connected || waited >= BT_RELEASE_MAX) {
                self.start_wifi_now();
            }
        }

        // The new firmware had to get WiFi up: if it could not, it could never be
        // updated again without USB, so go back to the previous one now.
        if self.wifi_boot_must_start && self.wifi_start_at.is_none() {
            self.wifi_boot_must_start = false;
            if !self.net.is_on() {
                self.settings.flush();
                net::reject_running_firmware();
            }
        }

        // Rebooted for an update: WiFi back on so the page sees how it went.
        if self.wifi_boot_wanted && now - self.started >= WIFI_AT_BOOT_DELAY {
            if self.boot_info.pending_verify {
                // The new firmware. The flag stays set until it is confirmed: if it
                // dies first, the previous firmware starts WiFi in its place.
                self.wifi_boot_wanted = false;
                self.wifi_boot_must_start = true;
                self.wifi(true);
            } else if self.settings.wifi_at_boot {
                // Clear the flag on flash BEFORE starting WiFi: if starting it
                // crashed, the flag would start it again at every boot.
                self.settings.save_wifi_at_boot(false);
            } else if !self.settings.is_dirty() {
                self.wifi_boot_wanted = false;
                self.wifi(true);
            }
        }

        // The new firmware has run 30 s and served the page: no rollback any more.
        if self.boot_info.pending_verify
            && now - self.started >= CONFIRM_AFTER
            && net::SHARED.served.load(Relaxed) > 0
            && self.confirm_retry_at.is_none_or(|t| now >= t)
            && bus_quiet()
        {
            if net::confirm_running_firmware() {
                self.boot_info.pending_verify = false;
                self.settings.save_wifi_at_boot(false);
                self.show(text::encode("Updated!"), MSG_SHOW);
            } else {
                self.confirm_retry_at = Some(now + Duration::from_secs(5));
            }
        }

        if self.wifi_off_at.is_some_and(|t| now >= t) {
            self.wifi_off_at = None;
            self.wifi(false);
        }

        // `wifi auto`: WiFi at every boot, for debugging (Bluetooth then stays paused).
        if self.settings.wifi_auto && !self.wifi_auto_done && now - self.started >= WIFI_AT_BOOT_DELAY {
            self.wifi_auto_done = true;
            if !self.net.is_on() && self.wifi_start_at.is_none() {
                info!("wifi auto: WiFi on at boot");
                journal::note(melbus::now_ms(), "kit: WiFi on (wifi auto)");
                self.wifi(true);
            }
        }

        // The station network was changed from the page or the console: rejoin with it.
        // Bluetooth stays paused across the restart.
        if self.wifi_restart_at.is_some_and(|t| now >= t) {
            self.wifi_restart_at = None;
            if self.net.is_on() && net::SHARED.ota_state() != OtaState::Running {
                self.net.stop();
                self.start_wifi_now();
            }
        }

        // Station: report the address once joined, try again every 15 s while not.
        if self.net.is_on() && !self.net.station.is_empty() && now - self.last_station_check >= Duration::from_secs(1) {
            self.last_station_check = now;
            let ip = self.net.station_ip();
            if ip != self.station_ip {
                self.station_ip = ip;
                match ip {
                    Some(ip) => {
                        info!("WiFi: joined '{}' as {ip}", self.net.station);
                        println!("WiFi: joined '{}', page http://{ip}", self.net.station);
                        journal::note(melbus::now_ms(), &format!("kit: joined '{}' as {ip}", self.net.station));
                        self.show(text::encode(&format!("IP .{}", ip.octets()[3])), WIFI_SHOW);
                    }
                    None => {
                        info!("WiFi: left '{}'", self.net.station);
                        journal::note(melbus::now_ms(), "kit: station network lost");
                    }
                }
            }
            if ip.is_none() && now - self.last_rejoin >= Duration::from_secs(15) {
                self.last_rejoin = now;
                self.net.rejoin();
            }
        }

        let ota = net::SHARED.ota_state();
        if self.net.is_on()
            && ota != OtaState::Running
            && !self.settings.wifi_auto
            && self.net.idle_ms() > net::IDLE_OFF_MS
        {
            info!("no page request for {} min: WiFi off", net::IDLE_OFF_MS / 60_000);
            self.wifi(false);
        }

        if self.net.is_on() && now - self.last_status_json >= Duration::from_secs(1) {
            self.last_status_json = now;
            let json = self.status_json();
            if let Ok(mut s) = net::SHARED.status.lock() {
                *s = json;
            }
        }

        // Update progress on the display, in steps of 10 %.
        if ota == OtaState::Running {
            let total = net::SHARED.ota_total.load(Relaxed).max(1) as u64;
            let pct = (net::SHARED.ota_done.load(Relaxed) as u64 * 100 / total) as u32;
            if self.ota_seen != OtaState::Running || pct / 10 != self.ota_pct_shown / 10 {
                self.ota_pct_shown = pct;
                self.show(text::encode(&format!("Upd {pct}%")), Duration::from_secs(20));
            }
        }
        if ota != self.ota_seen {
            match ota {
                OtaState::Done => self.show(text::encode("Upd OK"), Duration::from_secs(10)),
                OtaState::Failed => self.show(text::encode("Upd fail"), Duration::from_secs(8)),
                _ => {}
            }
            self.ota_seen = ota;
        }

        if net::SHARED.reboot.swap(false, Relaxed) {
            // Whichever firmware boots next (the new one, or the old one after a
            // rollback) starts WiFi so the page can tell.
            self.settings.save_wifi_at_boot(true);
            self.reboot_at = Some(now + Duration::from_millis(1_500));
        }
        if self.reboot_at.is_some_and(|t| now >= t) {
            self.settings.flush();
            println!("rebooting");
            std::thread::sleep(Duration::from_millis(100));
            unsafe { esp_idf_svc::sys::esp_restart() };
        }
    }

    /// Everything the web page shows, as JSON.
    fn status_json(&self) -> String {
        let s = &STATS;
        let a = &audio::SHARED;
        let o = &net::SHARED;
        let ota = match o.ota_state() {
            OtaState::Idle => "idle",
            OtaState::Running => "running",
            OtaState::Done => "done",
            OtaState::Failed => "failed",
        };
        let off_in = net::IDLE_OFF_MS.saturating_sub(self.net.idle_ms()) / 1000;
        let lock_str = |m: &std::sync::Mutex<String>| m.lock().map(|g| g.clone()).unwrap_or_default();
        format!(
            concat!(
                r#"{{"v":{},"slot":{},"verified":{},"rejected":{},"up":{},"#,
                r#""bt":{{"name":{},"conn":{},"paused":{},"phone":{},"play":{},"title":{},"artist":{},"vol":{}}},"#,
                r#""hu":{{"on":{},"run":{:.1},"src":{},"init":{},"sat":{},"cdc":{},"sniff":{}}},"#,
                r#""bus":{{"msg":{},"ours":{},"rep":{},"text":{},"tmo":{}}},"#,
                r#""audio":{{"rate":{},"stereo":{},"gain":{},"under":{},"over":{},"tone":{},"out":{},"err":{}}},"#,
                r#""wifi":{{"ssid":{},"clients":{},"off_in":{},"net":{},"ip":{},"auto":{}}},"#,
                r#""heap":{{"free":{},"min":{}}},"#,
                r#""ota":{{"state":{},"done":{},"total":{},"error":{},"version":{}}},"#,
                r#""text":{},"scroll":{},"test":{}}}"#
            ),
            js(VERSION),
            js(&self.boot_info.slot),
            !self.boot_info.pending_verify,
            self.boot_info.rejected.as_deref().map_or("null".to_string(), js),
            self.started.elapsed().as_secs(),
            js(&self.settings.name),
            self.a2dp_connected,
            self.bt_paused,
            js(&self.phone_name),
            self.playing,
            js(&self.title),
            js(&self.artist),
            audio::volume_percent(self.volume),
            self.hu_on,
            self.run_mv as f32 / 1000.0,
            js(&format!("{:?}", self.source)),
            self.init_seen,
            self.settings.sat,
            self.settings.cdc,
            self.settings.sniff,
            s.messages.load(Relaxed),
            s.ours.load(Relaxed),
            s.replies.load(Relaxed),
            s.masters.load(Relaxed),
            s.timeouts.load(Relaxed),
            a.sample_rate.load(Relaxed),
            a.stereo.load(Relaxed),
            self.settings.gain_db,
            a.underruns.load(Relaxed),
            a.overruns.load(Relaxed),
            a.tone.load(Relaxed),
            a.frames_out.load(Relaxed),
            a.i2s_errors.load(Relaxed),
            js(&self.net.ssid),
            self.net.clients(),
            off_in,
            js(&self.settings.sta_ssid),
            js(&self.station_ip.map(|i| i.to_string()).unwrap_or_default()),
            self.settings.wifi_auto,
            net::free_heap(),
            unsafe { esp_idf_svc::sys::esp_get_minimum_free_heap_size() },
            js(ota),
            o.ota_done.load(Relaxed),
            o.ota_total.load(Relaxed),
            js(&lock_str(&o.ota_error)),
            js(&lock_str(&o.ota_version)),
            js(self.custom_text.as_deref().unwrap_or("")),
            self.settings.scroll_ms,
            self.screen_test_until.map_or(0, |t| t.saturating_duration_since(Instant::now()).as_secs()),
        )
    }

    // ---------------------------------------------------------------- console

    fn on_command(&mut self, c: Command) {
        match c {
            Command::Help => crate::console::print_help(),
            Command::Status => self.print_status(),
            Command::Gain(db) => {
                let db = db.clamp(-40, 0);
                self.settings.save_gain(db);
                self.apply_level();
                println!("gain {db} dB (saved)");
            }
            Command::ScreenTest(on) => self.screen_test(on),
            Command::Scroll(ms) => {
                self.settings.save_scroll(ms);
                self.row1_since = Instant::now();
                self.push_text();
                match self.settings.scroll_ms {
                    0 => println!("scroll off (saved): the display keeps the first {} characters", text::VISIBLE),
                    v => println!("scroll {v} ms per character (saved)"),
                }
            }
            Command::Tone(on) => {
                audio::SHARED.tone.store(on, Relaxed);
                println!("test tone {}", if on { "on: 1 kHz, -12 dBFS" } else { "off" });
            }
            Command::Log(on) => {
                self.log_bus = on;
                println!("bus log {}", if on { "on" } else { "off" });
            }
            Command::Sniff(on) => {
                self.settings.sniff = on;
                self.settings.save_flags();
                self.to_engine(ToEngine::Sniff(on));
                println!("sniff {} (saved): the kit {} the bus", if on { "on" } else { "off" }, if on { "only listens to" } else { "answers on" });
            }
            Command::Emulate { sat, cdc } => {
                self.settings.sat = sat;
                self.settings.cdc = cdc;
                self.settings.save_flags();
                self.to_engine(ToEngine::Config(Config { sat, cdc }));
                self.to_engine(ToEngine::InitRequest);
                println!("SAT {} / CD changer {} (saved); asking the HU to re-init", on_off(sat), on_off(cdc));
            }
            Command::Reinit => {
                self.last_init_req = Some(Instant::now());
                self.to_engine(ToEngine::InitRequest);
                println!("init request sent");
            }
            Command::Text(t) => {
                self.custom_text = if t.is_empty() { None } else { Some(t) };
                self.push_text();
            }
            Command::Name(n) => {
                self.settings.save_name(&n);
                println!("Bluetooth name '{n}' saved; type 'reboot' to apply");
            }
            Command::Unpair => {
                self.bt.unpair_all();
                self.settings.forget_phone();
                println!("all phones forgotten");
            }
            Command::Reboot => {
                // Half a second, so a web request that asked for it gets its answer.
                self.reboot_at = Some(Instant::now() + Duration::from_millis(500));
            }
            Command::Volume(p) => {
                self.set_volume(audio::volume_from_percent(p), false);
                println!("volume {p} %");
            }
            Command::Wifi(true) => self.wifi(true),
            Command::Wifi(false) => {
                // Same: let the page's request finish before the server goes.
                self.wifi_off_at = Some(Instant::now() + Duration::from_millis(500));
            }
            Command::WifiPass(p) => {
                self.settings.save_wifi_pass(&p);
                println!("WiFi password saved; used from the next 'wifi on'");
            }
            Command::WifiNet(n) => {
                self.settings.save_station_ssid(&n);
                if n.is_empty() {
                    println!("station network forgotten");
                } else {
                    println!("station network '{n}' saved; set its password with 'wifi key'");
                }
                self.schedule_wifi_restart();
            }
            Command::WifiKey(k) => {
                self.settings.save_station_pass(&k);
                println!("station password saved");
                self.schedule_wifi_restart();
            }
            Command::JournalClear => {
                journal::clear();
                journal::note(melbus::now_ms(), "journal cleared");
                println!("bus journal cleared");
            }
            Command::WifiAuto(on) => {
                self.settings.save_wifi_auto(on);
                println!("wifi auto {} (saved): WiFi {} at boot", on_off(on), if on { "starts" } else { "does not start" });
            }
        }
    }

    fn print_status(&self) {
        let s = &STATS;
        let a = &audio::SHARED;
        println!("HU650-BT {VERSION}");
        println!("  firmware: slot {}, {}{}", self.boot_info.slot,
            if self.boot_info.pending_verify {
                "new, not confirmed yet (needs 30 s and the web page; any reset before goes back to the previous one)"
            } else {
                "confirmed"
            },
            self.boot_info.rejected.as_ref().map(|v| format!(", update {v} was refused (rolled back)")).unwrap_or_default());
        println!("  bluetooth: '{}' {}{}", self.settings.name,
            if self.a2dp_connected { "connected" } else { "waiting for a phone" },
            self.phone.map(|p| format!(" to {p}")).unwrap_or_default());
        println!("  playing: {}  title: '{}'  artist: '{}'", self.playing, self.title, self.artist);
        println!("  head unit: {} (RUN {:.1} V)  source: {:?}  init seen: {}", on_off(self.hu_on),
            self.run_mv as f32 / 1000.0, self.source, self.init_seen);
        println!("  emulation: SAT {} / CD changer {}  sniff: {}", on_off(self.settings.sat),
            on_off(self.settings.cdc), on_off(self.settings.sniff));
        println!("  bus: {} messages, {} for us, {} replies, {} text frames, {} master requests, {} init requests, {} timeouts, {} log drops",
            s.messages.load(Relaxed), s.ours.load(Relaxed), s.replies.load(Relaxed), s.masters.load(Relaxed),
            s.master_requests.load(Relaxed), s.init_requests.load(Relaxed), s.timeouts.load(Relaxed), s.dropped.load(Relaxed));
        println!("  audio: {} Hz {}, gain {} dB, ring {} B, {} underruns, {} overruns, tone {}",
            a.sample_rate.load(Relaxed), if a.stereo.load(Relaxed) { "stereo" } else { "mono" },
            self.settings.gain_db, audio::RING.len(), a.underruns.load(Relaxed), a.overruns.load(Relaxed),
            on_off(a.tone.load(Relaxed)));
        println!("  DAC: {} frames sent, {} I2S write errors", a.frames_out.load(Relaxed), a.i2s_errors.load(Relaxed));
        println!("  volume: {} % ({}/127){}", audio::volume_percent(self.volume), self.volume,
            if bt::abs_volume_peer() { ", set by the phone" } else { "" });
        if self.net.is_on() {
            println!("  WiFi: on, network '{}', {} client(s), page http://{AP_IP}, off after {} s idle",
                self.net.ssid, self.net.clients(), net::IDLE_OFF_MS.saturating_sub(self.net.idle_ms()) / 1000);
            if !self.net.station.is_empty() {
                match self.station_ip {
                    Some(ip) => println!("  WiFi station: joined '{}' as {ip} (page http://{ip})", self.net.station),
                    None => println!("  WiFi station: joining '{}'...", self.net.station),
                }
            }
        } else {
            println!("  WiFi: off ('wifi on', or preset 1 three times)");
        }
        println!("  free heap: {} B (lowest {} B)", unsafe { esp_idf_svc::sys::esp_get_free_heap_size() },
            unsafe { esp_idf_svc::sys::esp_get_minimum_free_heap_size() });
    }
}

/// Between two Melbus messages: a flash write now does not make the engine miss bytes.
fn bus_quiet() -> bool {
    !STATS.in_message.load(Relaxed) && melbus::now_ms().wrapping_sub(STATS.last_msg_ms.load(Relaxed)) > 40
}

/// A JSON string literal.
fn js(s: &str) -> String {
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

fn on_off(b: bool) -> &'static str {
    if b { "on" } else { "off" }
}

fn short_version() -> String {
    format!("HU650-BT {}", env!("CARGO_PKG_VERSION"))
}
