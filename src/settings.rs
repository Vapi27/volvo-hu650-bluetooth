//! Settings kept in NVS (namespace "hu650").
//!
//! A flash write stalls core 1 (the Melbus engine) for its whole duration, and
//! stalls core 0 while core 1 has its interrupts masked. So the `save_*` methods
//! only change memory and mark what is dirty; the app calls `flush()` when the
//! bus is between messages.

use esp_idf_svc::bt::BdAddr;
use esp_idf_svc::nvs::{EspDefaultNvs, EspDefaultNvsPartition};
use log::warn;
use melbus_proto::text::Scroll;

pub const DEFAULT_NAME: &str = "Volvo BT";
pub const DEFAULT_GAIN_DB: i8 = -6;

pub struct Settings {
    nvs: EspDefaultNvs,
    pub name: String,
    pub gain_db: i8,
    pub sat: bool,
    pub cdc: bool,
    pub sniff: bool,
    pub last_phone: Option<BdAddr>,
    /// Last absolute volume from the phone (0..=127), restored at boot.
    pub volume: u8,
    /// WPA2 password of the update access point: 10 random characters made the
    /// first time WiFi starts on each board (never in the source), changeable with
    /// `wifi pass`. Empty until then; read it through `wifi_pass()`.
    wifi_pass: String,
    /// Start WiFi at the next boot (set just before rebooting into an update, so
    /// the web page can see how the update went, whichever firmware then runs).
    pub wifi_at_boot: bool,
    /// Network to join as a station while WiFi is on (empty: none), and its password
    /// (empty: open network). Set by the owner on the page or the console.
    pub sta_ssid: String,
    sta_pass: String,
    /// Start WiFi at every boot and never turn it off when idle (debugging in the car).
    pub wifi_auto: bool,
    /// Row-1 scrolling: ms per one-character move, 0 = off.
    pub scroll_ms: u16,
    dirty: u16,
}

const D_NAME: u16 = 1;
const D_GAIN: u16 = 2;
const D_FLAGS: u16 = 4;
const D_PHONE: u16 = 8;
const D_VOLUME: u16 = 16;
const D_WIFI: u16 = 32;
const D_WIFI_BOOT: u16 = 64;
const D_STA: u16 = 128;
const D_WIFI_AUTO: u16 = 256;
const D_SCROLL: u16 = 512;

impl Settings {
    pub fn load(part: EspDefaultNvsPartition) -> anyhow::Result<Self> {
        let nvs = EspDefaultNvs::new(part, "hu650", true)?;
        let mut name_buf = [0u8; 64];
        let name = match nvs.get_str("name", &mut name_buf) {
            Ok(Some(s)) if !s.is_empty() => s.to_string(),
            _ => DEFAULT_NAME.to_string(),
        };
        let mut addr = [0u8; 6];
        let last_phone = match nvs.get_blob("phone", &mut addr) {
            Ok(Some(b)) if b.len() == 6 => Some(BdAddr::from_bytes(addr)),
            _ => None,
        };
        let mut pass_buf = [0u8; 72];
        let wifi_pass = match nvs.get_str("wifipass", &mut pass_buf) {
            Ok(Some(s)) if (8..=63).contains(&s.len()) => s.to_string(),
            _ => String::new(), // made by wifi_pass() once the radio is on
        };
        Ok(Self {
            name,
            gain_db: nvs.get_i8("gain").ok().flatten().unwrap_or(DEFAULT_GAIN_DB).clamp(-40, 0),
            sat: nvs.get_u8("sat").ok().flatten().map_or(true, |v| v != 0),
            cdc: nvs.get_u8("cdc").ok().flatten().map_or(true, |v| v != 0),
            sniff: nvs.get_u8("sniff").ok().flatten().is_some_and(|v| v != 0),
            last_phone,
            volume: nvs.get_u8("volume").ok().flatten().unwrap_or(127).min(127),
            wifi_pass,
            wifi_at_boot: nvs.get_u8("wifiboot").ok().flatten().is_some_and(|v| v != 0),
            sta_ssid: {
                let mut b = [0u8; 40];
                nvs.get_str("stassid", &mut b).ok().flatten().unwrap_or("").to_string()
            },
            sta_pass: {
                let mut b = [0u8; 72];
                nvs.get_str("stapass", &mut b).ok().flatten().unwrap_or("").to_string()
            },
            wifi_auto: nvs.get_u8("wifiauto").ok().flatten().is_some_and(|v| v != 0),
            scroll_ms: match nvs.get_u16("scroll").ok().flatten() {
                Some(0) => 0,
                Some(v) => (v as u32).clamp(Scroll::STEP_MS_MIN, Scroll::STEP_MS_MAX) as u16,
                None => Scroll::DEFAULT_STEP_MS as u16,
            },
            nvs,
            dirty: 0,
        })
    }

    pub fn is_dirty(&self) -> bool {
        self.dirty != 0
    }

    pub fn save_name(&mut self, name: &str) {
        self.name = name.to_string();
        self.dirty |= D_NAME;
    }

    pub fn save_gain(&mut self, db: i8) {
        self.gain_db = db;
        self.dirty |= D_GAIN;
    }

    pub fn save_flags(&mut self) {
        self.dirty |= D_FLAGS;
    }

    /// Remember the phone to reconnect to (only marked dirty when it changed).
    pub fn save_phone(&mut self, addr: BdAddr) {
        if self.last_phone != Some(addr) {
            self.last_phone = Some(addr);
            self.dirty |= D_PHONE;
        }
    }

    /// The app calls this a few seconds after the last change, not on every step.
    pub fn save_volume(&mut self, v: u8) {
        if self.volume != v {
            self.volume = v;
            self.dirty |= D_VOLUME;
        }
    }

    /// The access point password; made on first use. Called only after Bluetooth
    /// is up: esp_random() is a true RNG only while the radio runs.
    pub fn wifi_pass(&mut self) -> String {
        if self.wifi_pass.is_empty() {
            self.wifi_pass = random_password(10);
            self.dirty |= D_WIFI;
        }
        self.wifi_pass.clone()
    }

    pub fn save_wifi_pass(&mut self, pass: &str) {
        self.wifi_pass = pass.to_string();
        self.dirty |= D_WIFI;
    }

    pub fn save_wifi_at_boot(&mut self, on: bool) {
        if self.wifi_at_boot != on {
            self.wifi_at_boot = on;
            self.dirty |= D_WIFI_BOOT;
        }
    }

    /// The station network and its password, if one is set.
    pub fn station(&self) -> Option<(String, String)> {
        (!self.sta_ssid.is_empty()).then(|| (self.sta_ssid.clone(), self.sta_pass.clone()))
    }

    pub fn save_station_ssid(&mut self, ssid: &str) {
        self.sta_ssid = ssid.to_string();
        if ssid.is_empty() {
            self.sta_pass.clear();
        }
        self.dirty |= D_STA;
    }

    pub fn save_station_pass(&mut self, pass: &str) {
        self.sta_pass = pass.to_string();
        self.dirty |= D_STA;
    }

    pub fn save_wifi_auto(&mut self, on: bool) {
        self.wifi_auto = on;
        self.dirty |= D_WIFI_AUTO;
    }

    /// 0 = off, else clamped to the accepted range.
    pub fn save_scroll(&mut self, ms: u16) {
        let ms = if ms == 0 { 0 } else { (ms as u32).clamp(Scroll::STEP_MS_MIN, Scroll::STEP_MS_MAX) as u16 };
        if ms != self.scroll_ms {
            self.scroll_ms = ms;
            self.dirty |= D_SCROLL;
        }
    }

    pub fn forget_phone(&mut self) {
        self.last_phone = None;
        self.dirty |= D_PHONE;
    }

    /// Write what changed.
    pub fn flush(&mut self) {
        let d = core::mem::take(&mut self.dirty);
        if d & D_NAME != 0 {
            log_err(self.nvs.set_str("name", &self.name));
        }
        if d & D_GAIN != 0 {
            log_err(self.nvs.set_i8("gain", self.gain_db));
        }
        if d & D_FLAGS != 0 {
            log_err(self.nvs.set_u8("sat", self.sat as u8));
            log_err(self.nvs.set_u8("cdc", self.cdc as u8));
            log_err(self.nvs.set_u8("sniff", self.sniff as u8));
        }
        if d & D_VOLUME != 0 {
            log_err(self.nvs.set_u8("volume", self.volume));
        }
        if d & D_WIFI != 0 {
            log_err(self.nvs.set_str("wifipass", &self.wifi_pass));
        }
        if d & D_WIFI_BOOT != 0 {
            log_err(self.nvs.set_u8("wifiboot", self.wifi_at_boot as u8));
        }
        if d & D_STA != 0 {
            log_err(self.nvs.set_str("stassid", &self.sta_ssid));
            log_err(self.nvs.set_str("stapass", &self.sta_pass));
        }
        if d & D_WIFI_AUTO != 0 {
            log_err(self.nvs.set_u8("wifiauto", self.wifi_auto as u8));
        }
        if d & D_SCROLL != 0 {
            log_err(self.nvs.set_u16("scroll", self.scroll_ms));
        }
        if d & D_PHONE != 0 {
            match self.last_phone {
                Some(a) => log_err(self.nvs.set_blob("phone", &a.addr())),
                None => log_err(self.nvs.remove("phone").map(|_| ())),
            }
        }
    }
}

/// From the hardware RNG (true random while the radio is on). 31 symbols without
/// look-alikes (no 0/O, 1/I/L), easy to read off the HU display and type on a
/// phone: 10 of them are about 50 bits, out of reach of offline WPA2 cracking.
fn random_password(n: usize) -> String {
    const ALPHABET: &[u8; 31] = b"23456789ABCDEFGHJKMNPQRSTUVWXYZ";
    (0..n)
        .map(|_| {
            // Rejection sampling: 248 = 8 × 31, so every symbol is equally likely.
            loop {
                let b = (unsafe { esp_idf_svc::sys::esp_random() } & 0xFF) as u8;
                if b < 248 {
                    break char::from(ALPHABET[(b % 31) as usize]);
                }
            }
        })
        .collect()
}

fn log_err(r: Result<(), esp_idf_svc::sys::EspError>) {
    if let Err(e) = r {
        warn!("NVS write failed: {e}");
    }
}
