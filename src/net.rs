//! WiFi access point, web page and firmware update over the air, all on demand.
//!
//! The ESP32 has one 2.4 GHz radio for WiFi and Bluetooth. With both on, the
//! coexistence scheduler shares its time and A2DP can stutter, so WiFi runs only
//! when asked for (`wifi on`, or preset 1 pressed three times on the radio) and
//! stops by itself after 10 minutes without a page request.
//!
//! Access point: SSID = the Bluetooth name, WPA2, address 192.168.4.1. The web page
//! shows the status and sends the same command lines as the USB console.
//!
//! Station (optional, `wifi net` / `wifi key`, or the page): the kit also joins a
//! known network, e.g. the home WiFi or the phone's hotspot in the car. A computer on
//! that network then reaches the same page and API at the kit's DHCP address: status,
//! bus journal, commands and updates, with no USB cable (USB links proved unreliable
//! in the car).
//!
//! Update: the browser POSTs the app image (`*_ota.bin`, not the USB image) to
//! /update. It goes into the other OTA slot in 4 KB writes, so the flash only ever
//! sees sector erases (see tools/flash_safe.py for why), is checked by esp_ota_end,
//! and becomes the boot slot. The new firmware boots "pending verify" and turns
//! WiFi back on. It confirms itself (`confirm_running_firmware`) only once it has
//! run 30 s AND served the web page: a firmware that cannot serve the page could
//! never be updated again without USB. Until then any reset, including the next
//! ignition, makes the bootloader go back to the previous firmware. If WiFi does
//! not even start, it goes back at once (`reject_running_firmware`).
//!
//! The HTTP server is created with the first `wifi on` and then kept: dropping an
//! EspHttpServer frees its handlers before httpd_stop waits for the one running,
//! so stopping it during a request could free a handler in use. Only the WiFi
//! driver is started and stopped.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering::Relaxed};
use std::ffi::CStr;
use std::sync::mpsc::Sender;
use std::sync::Mutex;
use std::time::Duration;

use anyhow::{anyhow, bail};
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::modem::WifiModem;
use esp_idf_svc::http::server::{Configuration as HttpConfig, EspHttpConnection, EspHttpServer, Request};
use esp_idf_svc::http::Method;
use esp_idf_svc::io::Write;
use esp_idf_svc::ipv4::{self, Ipv4Addr, Mask, RouterConfiguration, Subnet};
use esp_idf_svc::netif::{EspNetif, NetifConfiguration, NetifStack};
use esp_idf_svc::ota::EspOta;
use esp_idf_svc::sys;
use esp_idf_svc::wifi::{
    AccessPointConfiguration, AuthMethod, ClientConfiguration, Configuration, EspWifi, WifiDriver,
};
use log::{info, warn};

use crate::console::{self, Command};
use crate::journal;
use crate::melbus::{self, STATS};

pub const AP_IP: &str = "192.168.4.1";
/// Set explicitly: esp-idf-svc 0.53 defaults the access point to 192.168.71.1
/// (measured 2026-11-10).
const AP_ADDR: Ipv4Addr = Ipv4Addr::new(192, 168, 4, 1);
/// WiFi goes off after this long without a page request (never during an update).
pub const IDLE_OFF_MS: u32 = 10 * 60 * 1000;
/// Flash writes are this size, so OTA only erases 4 KB sectors.
const CHUNK: usize = 4096;

/// Present in every image of this firmware: an upload without it is refused, so a
/// firmware for another project (esp-idf-svc builds are all named "libespidf") cannot
/// be flashed by mistake.
#[used]
static IMAGE_TAG: [u8; 24] = *b"HU650-BT firmware image\0";

/// src/web/index.html, gzip-compressed by build.rs.
const INDEX_HTML_GZ: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/index.html.gz"));

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum OtaState {
    Idle = 0,
    Running = 1,
    Done = 2,
    Failed = 3,
}

/// State shared between the HTTP server task and the app thread.
pub struct Shared {
    /// JSON for /api/status, rebuilt by the app every second while WiFi is on.
    pub status: Mutex<String>,
    /// melbus::now_ms() of the last page request.
    pub last_request_ms: AtomicU32,
    ota: AtomicU8,
    pub ota_done: AtomicU32,
    pub ota_total: AtomicU32,
    /// Last update error, for the display and the page.
    pub ota_error: Mutex<String>,
    /// Version string of the image being uploaded.
    pub ota_version: Mutex<String>,
    /// Set when an update is written and active: the app reboots.
    pub reboot: AtomicBool,
    /// Page and status requests served since boot (the new-firmware check).
    pub served: AtomicU32,
}

pub static SHARED: Shared = Shared {
    status: Mutex::new(String::new()),
    last_request_ms: AtomicU32::new(0),
    ota: AtomicU8::new(OtaState::Idle as u8),
    ota_done: AtomicU32::new(0),
    ota_total: AtomicU32::new(0),
    ota_error: Mutex::new(String::new()),
    ota_version: Mutex::new(String::new()),
    reboot: AtomicBool::new(false),
    served: AtomicU32::new(0),
};

impl Shared {
    pub fn ota_state(&self) -> OtaState {
        match self.ota.load(Relaxed) {
            1 => OtaState::Running,
            2 => OtaState::Done,
            3 => OtaState::Failed,
            _ => OtaState::Idle,
        }
    }

    fn set_ota(&self, s: OtaState) {
        self.ota.store(s as u8, Relaxed);
    }
}

fn touch() {
    SHARED.last_request_ms.store(melbus::now_ms(), Relaxed);
}

/// Owned by the app thread, which starts and stops it.
pub struct Net {
    /// Proof that we own the WiFi half of the modem; each start steals a fresh
    /// handle from it, and only one `EspWifi` exists at a time.
    _modem: WifiModem<'static>,
    sysloop: EspSystemEventLoop,
    cmd_tx: Sender<Command>,
    wifi: Option<EspWifi<'static>>,
    /// Created once, never dropped (see the module comment). It listens on any
    /// address, so it serves each new access point.
    server: Option<EspHttpServer<'static>>,
    pub ssid: String,
    /// Network joined as a station while WiFi is on (empty: none).
    pub station: String,
}

impl Net {
    pub fn new(modem: WifiModem<'static>, sysloop: EspSystemEventLoop, cmd_tx: Sender<Command>) -> Self {
        Self {
            _modem: modem,
            sysloop,
            cmd_tx,
            wifi: None,
            server: None,
            ssid: String::new(),
            station: String::new(),
        }
    }

    pub fn is_on(&self) -> bool {
        self.wifi.is_some()
    }

    /// `station`: (network, password) to join as well, password empty for an open one.
    pub fn start(&mut self, ssid: &str, pass: &str, station: Option<(&str, &str)>) -> anyhow::Result<()> {
        if self.wifi.is_some() {
            return Ok(());
        }
        let heap_before = free_heap();
        // SAFETY: `self._modem` is the only WiFi modem handle; the previous
        // `EspWifi` (if any) was dropped in `stop`.
        let modem = unsafe { WifiModem::steal() };
        // No NVS: the WiFi driver would otherwise write its config to flash, which
        // stalls the Melbus core.
        let driver = WifiDriver::new(modem, self.sysloop.clone(), None)?;
        let mut ap = NetifConfiguration::wifi_default_router();
        ap.ip_configuration = Some(ipv4::Configuration::Router(RouterConfiguration {
            subnet: Subnet { gateway: AP_ADDR, mask: Mask(24) },
            dhcp_enabled: true,
            // No internet behind it: hand out no DNS server rather than 8.8.8.8.
            dns: None,
            secondary_dns: None,
        }));
        let mut wifi =
            EspWifi::wrap_all(driver, EspNetif::new(NetifStack::Sta)?, EspNetif::new_with_conf(&ap)?)?;
        let ap_conf = AccessPointConfiguration {
            ssid: ssid.try_into().map_err(|_| anyhow!("SSID '{ssid}' longer than 32 bytes"))?,
            password: pass.try_into().map_err(|_| anyhow!("WiFi password longer than 64 bytes"))?,
            auth_method: AuthMethod::WPA2Personal,
            channel: 6,
            max_connections: 2,
            ..Default::default()
        };
        match station {
            Some((net, key)) => {
                // In mixed mode the access point follows the station's channel.
                let client = ClientConfiguration {
                    ssid: net.try_into().map_err(|_| anyhow!("network name '{net}' longer than 32 bytes"))?,
                    password: key.try_into().map_err(|_| anyhow!("network password longer than 64 bytes"))?,
                    // Minimum accepted: WPA2 also accepts WPA2/WPA3 hotspots.
                    auth_method: if key.is_empty() { AuthMethod::None } else { AuthMethod::WPA2Personal },
                    ..Default::default()
                };
                wifi.set_configuration(&Configuration::Mixed(client, ap_conf))?;
                wifi.start()?;
                // Asynchronous: the address comes later (station_ip), retried by the app.
                if let Err(e) = wifi.connect() {
                    warn!("joining '{net}': {e}");
                }
                self.station = net.to_string();
            }
            None => {
                wifi.set_configuration(&Configuration::AccessPoint(ap_conf))?;
                wifi.start()?;
                self.station.clear();
            }
        }
        if self.server.is_none() {
            // Needs the network stack, which EspWifi::new has just brought up.
            self.server = Some(start_server(self.cmd_tx.clone())?);
        }
        touch();
        self.ssid = ssid.to_string();
        self.wifi = Some(wifi);
        info!("WiFi on: '{ssid}', http://{AP_IP} (heap {heap_before} -> {} B)", free_heap());
        Ok(())
    }

    /// Stops the access point only; a request in progress fails on its socket.
    pub fn stop(&mut self) {
        if self.wifi.take().is_some() {
            info!("WiFi off (heap {} B)", free_heap());
        }
        self.station.clear();
    }

    /// The kit's address on the station network, once it has one.
    pub fn station_ip(&self) -> Option<Ipv4Addr> {
        if self.station.is_empty() {
            return None;
        }
        let ip = self.wifi.as_ref()?.sta_netif().get_ip_info().ok()?.ip;
        (!ip.is_unspecified()).then_some(ip)
    }

    /// Try the station network again (it may have been out of range, or off).
    pub fn rejoin(&mut self) {
        if self.station.is_empty() {
            return;
        }
        if let Some(w) = self.wifi.as_mut() {
            if !w.is_connected().unwrap_or(false) {
                let _ = w.connect();
            }
        }
    }

    /// Phones or computers joined to the access point.
    pub fn clients(&self) -> u8 {
        if self.wifi.is_none() {
            return 0;
        }
        let mut list = sys::wifi_sta_list_t::default();
        match sys::esp!(unsafe { sys::esp_wifi_ap_get_sta_list(&mut list) }) {
            Ok(()) => list.num as u8,
            Err(_) => 0,
        }
    }

    /// Milliseconds since the last page request.
    pub fn idle_ms(&self) -> u32 {
        melbus::now_ms().wrapping_sub(SHARED.last_request_ms.load(Relaxed))
    }
}

pub fn free_heap() -> u32 {
    unsafe { sys::esp_get_free_heap_size() }
}

// ------------------------------------------------------------------ HTTP server

fn respond(req: Request<&mut EspHttpConnection<'_>>, status: u16, ctype: &str, body: &[u8]) -> anyhow::Result<()> {
    let mut resp = req.into_response(status, None, &[("Content-Type", ctype), ("Cache-Control", "no-store")])?;
    resp.write_all(body)?;
    Ok(())
}

fn start_server(cmd_tx: Sender<Command>) -> anyhow::Result<EspHttpServer<'static>> {
    let mut server = EspHttpServer::new(&HttpConfig {
        // The OTA handler runs on this stack (its 4 KB buffer is on the heap). With
        // WiFi on, free heap is the tight resource (16 KB left in 0.2.0).
        stack_size: 7 * 1024,
        // Core 1 belongs to the Melbus engine and never yields.
        core: Some(Core::Core0),
        // Each socket can hold a TCP window of WiFi buffers: few of them.
        max_open_sockets: 3,
        lru_purge_enable: true,
        ..Default::default()
    })?;

    server.fn_handler::<anyhow::Error, _>("/", Method::Get, |req| {
        touch();
        SHARED.served.fetch_add(1, Relaxed);
        let mut resp = req.into_response(
            200,
            None,
            &[
                ("Content-Type", "text/html; charset=utf-8"),
                ("Content-Encoding", "gzip"),
                ("Cache-Control", "no-store"),
            ],
        )?;
        resp.write_all(INDEX_HTML_GZ)?;
        Ok(())
    })?;

    // Browsers ask for it on every page: answer empty rather than through the 404 path.
    server.fn_handler::<anyhow::Error, _>("/favicon.ico", Method::Get, |req| {
        req.into_response(204, None, &[])?;
        Ok(())
    })?;

    server.fn_handler::<anyhow::Error, _>("/api/status", Method::Get, |req| {
        touch();
        SHARED.served.fetch_add(1, Relaxed);
        let body = SHARED.status.lock().map(|s| s.clone()).unwrap_or_default();
        respond(req, 200, "application/json", body.as_bytes())
    })?;

    // Sender is Send but not Sync; the handler is shared by reference.
    let tx = Mutex::new(cmd_tx);
    server.fn_handler::<anyhow::Error, _>("/api/cmd", Method::Post, move |mut req| {
        touch();
        let mut buf = [0u8; 160];
        let n = read_full(&mut req, &mut buf)?;
        let line = core::str::from_utf8(&buf[..n]).unwrap_or("");
        let l = line.trim_start();
        if l.starts_with("wifi pass") || l.starts_with("wifi key") {
            info!("web: {} ****", &l[..9]);
        } else {
            info!("web: {line}");
        }
        match console::parse(line) {
            Ok(c) => {
                let sent = tx.lock().map_err(|_| anyhow!("command channel poisoned"))?.send(c).is_ok();
                if sent {
                    respond(req, 200, "text/plain", b"ok")
                } else {
                    respond(req, 503, "text/plain", b"the app is not listening")
                }
            }
            Err(e) => respond(req, 400, "text/plain", e.as_bytes()),
        }
    })?;

    // The bus journal as plain text, sent line by line (no big buffer).
    server.fn_handler::<anyhow::Error, _>("/api/log", Method::Get, |req| {
        touch();
        let mut resp = req.into_response(
            200,
            None,
            &[("Content-Type", "text/plain; charset=utf-8"), ("Cache-Control", "no-store")],
        )?;
        let s = &STATS;
        resp.write_all(
            format!(
                "HU650-BT {} | now {} ms | bus: {} messages, {} for us, {} replies, {} text frames, \
                 {} bus requests, {} init requests, {} timeouts\n\
                 time(ms) bytes from the HU | our reply  [matched command]\n",
                crate::VERSION,
                melbus::now_ms(),
                s.messages.load(Relaxed),
                s.ours.load(Relaxed),
                s.replies.load(Relaxed),
                s.masters.load(Relaxed),
                s.master_requests.load(Relaxed),
                s.init_requests.load(Relaxed),
                s.timeouts.load(Relaxed),
            )
            .as_bytes(),
        )?;
        // A few entries at a time (journal::chunk); the ring may move on in between,
        // which at worst repeats or skips an entry.
        const STEP: usize = 4;
        let (n_first, skipped, n_last) = journal::lens();
        for (part_first, n) in [(true, n_first), (false, n_last)] {
            if !part_first && skipped > 0 {
                resp.write_all(format!("   ... {skipped} entries not kept ...\n").as_bytes())?;
            }
            let mut i = 0;
            while i < n {
                for (t, e) in journal::chunk(part_first, i, STEP) {
                    let mut line = journal::format_entry(t, &e);
                    line.push('\n');
                    resp.write_all(line.as_bytes())?;
                }
                i += STEP;
            }
        }
        Ok(())
    })?;

    server.fn_handler::<anyhow::Error, _>("/update", Method::Post, ota_upload)?;
    Ok(server)
}

/// httpd_req_recv's answer when nothing came in for recv_wait_timeout (5 s, fixed
/// by esp-idf-svc). With Bluetooth sharing the radio that can happen mid-upload:
/// wait again, as the IDF OTA example does, up to 30 s in all.
const HTTPD_SOCK_ERR_TIMEOUT: i32 = -3;
const READ_TIMEOUT_RETRIES: u32 = 6;

/// Read until `buf` is full or the body ends.
fn read_full(req: &mut Request<&mut EspHttpConnection<'_>>, buf: &mut [u8]) -> anyhow::Result<usize> {
    let mut n = 0;
    let mut timeouts = 0;
    while n < buf.len() {
        match req.connection().read(&mut buf[n..]) {
            Ok(0) => break,
            Ok(r) => {
                n += r;
                timeouts = 0;
            }
            Err(e) if e.code() == HTTPD_SOCK_ERR_TIMEOUT && timeouts < READ_TIMEOUT_RETRIES => timeouts += 1,
            Err(e) => bail!("receive failed: {e}"),
        }
    }
    Ok(n)
}

// ------------------------------------------------------------------ firmware update

fn ota_upload(mut req: Request<&mut EspHttpConnection<'_>>) -> anyhow::Result<()> {
    touch();
    if SHARED.ota_state() == OtaState::Running {
        return respond(req, 409, "text/plain", b"an update is already running");
    }
    let total: u32 = req.connection().header("Content-Length").and_then(|v| v.trim().parse().ok()).unwrap_or(0);
    let slot = unsafe { sys::esp_ota_get_next_update_partition(core::ptr::null()) };
    if slot.is_null() {
        return respond(req, 500, "text/plain", b"no OTA slot: this board still has the USB-only partition table");
    }
    let slot_size = unsafe { (*slot).size };
    if total < 64 * 1024 || total > slot_size {
        let msg = format!("image size {total} B: expected 64 KB to {slot_size} B (the *_ota.bin file)");
        return respond(req, 400, "text/plain", msg.as_bytes());
    }

    SHARED.ota_done.store(0, Relaxed);
    SHARED.ota_total.store(total, Relaxed);
    if let Ok(mut e) = SHARED.ota_error.lock() {
        e.clear();
    }
    SHARED.set_ota(OtaState::Running);
    info!("update: receiving {total} B");

    match write_image(&mut req, total) {
        Ok(version) => {
            SHARED.set_ota(OtaState::Done);
            info!("update: {version} written and active, rebooting");
            let r = respond(req, 200, "text/plain", format!("ok {version}").as_bytes());
            SHARED.reboot.store(true, Relaxed);
            r
        }
        Err(e) => {
            warn!("update failed: {e:#}");
            SHARED.set_ota(OtaState::Failed);
            let msg = format!("{e:#}");
            if let Ok(mut s) = SHARED.ota_error.lock() {
                *s = msg.clone();
            }
            // httpd reads and discards the rest of the body after we return; the
            // browser gets this answer once it has sent everything.
            respond(req, 400, "text/plain", msg.as_bytes())
        }
    }
}

fn write_image(req: &mut Request<&mut EspHttpConnection<'_>>, total: u32) -> anyhow::Result<String> {
    let mut ota = EspOta::new()?;
    // Sequential writes: esp_ota_write erases only the sectors it is about to write,
    // instead of erasing the whole slot up front with 64 KB block erases.
    let mut update = ota.initiate_update_with_known_size(sys::OTA_WITH_SEQUENTIAL_WRITES as usize)?;
    let mut buf = vec![0u8; CHUNK];
    let mut done: u32 = 0;
    let mut version = String::new();
    let mut tag = TagSearch::new(&IMAGE_TAG);

    while done < total {
        let want = ((total - done) as usize).min(CHUNK);
        let n = read_full(req, &mut buf[..want])?;
        if n == 0 {
            bail!("upload stopped after {done} of {total} B");
        }
        if done == 0 {
            version = check_header(&buf[..n])?;
            if let Ok(mut v) = SHARED.ota_version.lock() {
                *v = version.clone();
            }
        }
        tag.feed(&buf[..n]);
        wait_bus_quiet();
        update.write(&buf[..n])?;
        done += n as u32;
        SHARED.ota_done.store(done, Relaxed);
        touch();
    }
    if !tag.found() {
        bail!("not a HU650-BT firmware (tag missing): nothing was changed");
    }
    // esp_ota_end checks the image (segments, checksum, SHA-256), then the slot
    // becomes the boot slot.
    update.complete().map_err(|e| anyhow!("image check failed ({e}): nothing was changed"))?;
    Ok(version)
}

/// First bytes of an app image: magic, then esp_app_desc_t at 0x20.
fn check_header(b: &[u8]) -> anyhow::Result<String> {
    if b.len() < 0x70 {
        bail!("upload too short");
    }
    if b[0] == 0xFF && b[1] == 0xFF {
        bail!("this is the USB image (it starts at address 0): upload the *_ota.bin file");
    }
    if b[0] != 0xE9 {
        bail!("not an ESP32 app image (first byte {:#04x})", b[0]);
    }
    if b[0x20..0x24] != [0x32, 0x54, 0xCD, 0xAB] {
        bail!("no app description in the image");
    }
    let cstr = |s: &[u8]| String::from_utf8_lossy(s.split(|&c| c == 0).next().unwrap_or(&[])).into_owned();
    let version = cstr(&b[0x30..0x50]);
    let project = cstr(&b[0x50..0x70]);
    let ours = unsafe { CStr::from_ptr((*sys::esp_app_get_description()).project_name.as_ptr()) };
    if project.as_bytes() != ours.to_bytes() {
        bail!("image is project '{project}', this firmware is '{}'", ours.to_string_lossy());
    }
    Ok(version)
}

/// Finds a byte string across chunk boundaries.
struct TagSearch<'a> {
    tag: &'a [u8],
    tail: Vec<u8>,
    found: bool,
}

impl<'a> TagSearch<'a> {
    fn new(tag: &'a [u8]) -> Self {
        Self { tag, tail: Vec::new(), found: false }
    }

    fn feed(&mut self, chunk: &[u8]) {
        if self.found {
            return;
        }
        let k = self.tag.len();
        let mut window = core::mem::take(&mut self.tail);
        window.extend_from_slice(chunk);
        self.found = window.windows(k).any(|w| w == self.tag);
        let keep = window.len().min(k - 1);
        self.tail = window[window.len() - keep..].to_vec();
    }

    fn found(&self) -> bool {
        self.found
    }
}

/// Wait (up to 50 ms) for a gap between Melbus messages: a flash write stalls core
/// 1, and one landing in the middle of a message makes the engine miss bytes.
fn wait_bus_quiet() {
    for _ in 0..50 {
        let since_msg = melbus::now_ms().wrapping_sub(STATS.last_msg_ms.load(Relaxed));
        if !STATS.in_message.load(Relaxed) && since_msg > 5 {
            return;
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}

// ------------------------------------------------------------------ boot state

/// What the bootloader did, read once at boot.
pub struct BootInfo {
    /// Partition label of the running firmware ("ota_0", "ota_1").
    pub slot: String,
    /// The running firmware is new and must confirm itself.
    pub pending_verify: bool,
    /// Version of an update that was refused (crashed before confirming).
    pub rejected: Option<String>,
}

pub fn boot_info() -> BootInfo {
    unsafe {
        let running = sys::esp_ota_get_running_partition();
        let slot = if running.is_null() {
            "?".to_string()
        } else {
            CStr::from_ptr((*running).label.as_ptr()).to_string_lossy().into_owned()
        };
        let mut state: sys::esp_ota_img_states_t = 0;
        let pending_verify = !running.is_null()
            && sys::esp_ota_get_state_partition(running, &mut state) == sys::ESP_OK as i32
            && state == sys::esp_ota_img_states_t_ESP_OTA_IMG_PENDING_VERIFY;
        let invalid = sys::esp_ota_get_last_invalid_partition();
        let rejected = if invalid.is_null() {
            None
        } else {
            let mut desc = sys::esp_app_desc_t::default();
            if sys::esp_ota_get_partition_description(invalid, &mut desc) == sys::ESP_OK as i32 {
                Some(CStr::from_ptr(desc.version.as_ptr()).to_string_lossy().into_owned())
            } else {
                None
            }
        };
        BootInfo { slot, pending_verify, rejected }
    }
}

/// Tell the bootloader the running firmware works: no rollback from now on.
/// False if otadata could not be written (the caller tries again later).
pub fn confirm_running_firmware() -> bool {
    match sys::esp!(unsafe { sys::esp_ota_mark_app_valid_cancel_rollback() }) {
        Ok(()) => {
            info!("firmware {} confirmed: it stays", crate::VERSION);
            true
        }
        Err(e) => {
            warn!("could not confirm the firmware: {e}");
            false
        }
    }
}

/// The new firmware cannot serve updates: go back to the previous one now.
pub fn reject_running_firmware() -> ! {
    warn!("new firmware rejected: going back to the previous one");
    let e = sys::esp!(unsafe { sys::esp_ota_mark_app_invalid_rollback_and_reboot() });
    warn!("rollback impossible ({e:?}): rebooting into this firmware");
    unsafe { sys::esp_restart() }
}
