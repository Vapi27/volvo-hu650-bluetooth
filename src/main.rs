//! HU650-BT: Bluetooth audio for the Volvo HU-650 through the Melbus (CD-changer) port.
//!
//! Core 1: the Melbus engine, alone, never yielding (src/melbus).
//! Core 0: Bluetooth stack, audio thread, app thread, console, and on demand the
//! WiFi access point with its web page (src/net).
#![feature(asm_experimental_arch)]

mod app;
mod audio;
mod bt;
mod console;
mod journal;
mod melbus;
mod net;
mod settings;

use std::ffi::CStr;
use std::sync::mpsc;
use std::time::Duration;

use esp_idf_svc::hal::adc::attenuation::DB_12;
use esp_idf_svc::hal::adc::oneshot::config::{AdcChannelConfig, Calibration};
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::adc::oneshot::{AdcChannelDriver, AdcDriver};
use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::gpio::{PinDriver, Pull};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use log::{error, info};
use melbus_proto::Config;

/// Version and source hash, shown at boot, by `status` and on the display.
pub const VERSION: &str = concat!(env!("CARGO_PKG_VERSION"), " (", env!("HU650_GIT"), ")");

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    if let Err(e) = start() {
        error!("start-up failed: {e:?}; rebooting in 5 s");
        std::thread::sleep(Duration::from_secs(5));
        unsafe { esp_idf_svc::sys::esp_restart() };
    }
}

fn spawn<F>(name: &'static CStr, core: Core, priority: u8, stack: usize, f: F) -> anyhow::Result<()>
where
    F: FnOnce() + Send + 'static,
{
    ThreadSpawnConfiguration {
        name: Some(name),
        stack_size: stack,
        priority,
        pin_to_core: Some(core),
        ..Default::default()
    }
    .set()?;
    std::thread::Builder::new().stack_size(stack).spawn(f)?;
    ThreadSpawnConfiguration::default().set()?;
    Ok(())
}

fn start() -> anyhow::Result<()> {
    info!("HU650-BT {VERSION}");
    let boot = net::boot_info();
    info!(
        "firmware slot {}{}{}",
        boot.slot,
        if boot.pending_verify { ", new: confirms itself after 30 s once the web page is served" } else { "" },
        boot.rejected.as_ref().map(|v| format!(", update {v} was refused (rolled back)")).unwrap_or_default()
    );
    let p = Peripherals::take()?;
    let nvs = EspDefaultNvsPartition::take()?;
    let sysloop = EspSystemEventLoop::take()?;
    let settings = settings::Settings::load(nvs.clone())?;
    info!(
        "settings: name '{}', gain {} dB, volume {}/127, SAT {}, CD changer {}, sniff {}",
        settings.name, settings.gain_db, settings.volume, settings.sat, settings.cdc, settings.sniff
    );
    // Full scale until a phone that drives the volume connects (app.rs apply_level).
    audio::set_levels(settings.gain_db, 127);

    // The bus first: the HU may run its init within a second of power-up.
    melbus::bus::init()?;
    let (app_side, engine_side) = melbus::channels();
    let engine = melbus::Engine::new(Config { sat: settings.sat, cdc: settings.cdc }, settings.sniff, engine_side);
    spawn(c"melbus", Core::Core1, 20, 8 * 1024, move || engine.run())?;

    let i2s = audio::new_driver(p.i2s0, p.pins.gpio26, p.pins.gpio22, p.pins.gpio25)?;
    spawn(c"audio", Core::Core0, 15, 8 * 1024, move || audio::run(i2s))?;

    // One radio, two halves: Bluetooth now, WiFi only when asked for.
    let (wifi_modem, mut bt_modem) = p.modem.split();
    // Bluetooth Classic only: give the BLE controller and host memory back to the
    // heap before the controller starts. WiFi needs it (0.2.0 had 16 KB left).
    esp_idf_svc::bt::reduce_bt_memory(unsafe { bt_modem.reborrow() })?;
    let (bt_tx, bt_rx) = mpsc::channel();
    let bt = bt::Bt::start(bt_modem, nvs, &settings.name, settings.volume, bt_tx)?;
    info!("Bluetooth up as '{}'", settings.name);

    let (con_tx, con_rx) = mpsc::channel();
    let net = net::Net::new(wifi_modem, sysloop, con_tx.clone());
    spawn(c"console", Core::Core0, 3, 4 * 1024, move || console::run(con_tx))?;

    let adc: &'static AdcDriver<'static, _> = Box::leak(Box::new(AdcDriver::new(p.adc1)?));
    let run_adc = AdcChannelDriver::new(
        adc,
        p.pins.gpio34,
        &AdcChannelConfig { attenuation: DB_12, calibration: Calibration::Line, ..Default::default() },
    )?;

    // DevKit V1: BOOT button on D0 (pulled up on the board, low when pressed; only a
    // strap at reset), blue LED on D2.
    let boot_btn = PinDriver::input(p.pins.gpio0, Pull::Up)?;
    let mut led = PinDriver::output(p.pins.gpio2)?;
    led.set_low()?;

    println!("HU650-BT {VERSION} ready. Type 'help' for commands.");
    app::App::new(bt, app_side, settings, bt_rx, con_rx, run_adc, net, boot, boot_btn, led).run()
}
