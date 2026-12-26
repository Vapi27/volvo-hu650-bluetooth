//! Serial console on the USB port (115200 baud): bring-up and settings.
//! The web page sends the same command lines (see `parse`).
//!
//! Reads stdin without the UART driver: the IDF VFS returns only what is in the FIFO,
//! so the thread polls every 50 ms.

use std::io::Read;
use std::sync::mpsc::Sender;
use std::time::Duration;

use melbus_proto::text::Scroll;

#[derive(Debug)]
pub enum Command {
    Help,
    Status,
    Gain(i8),
    /// Row-1 scrolling: ms per character, 0 = off.
    Scroll(u16),
    /// Display test (rulers and markers) for 5 minutes, or off.
    ScreenTest(bool),
    Tone(bool),
    Log(bool),
    Sniff(bool),
    Emulate { sat: bool, cdc: bool },
    Reinit,
    Text(String),
    Name(String),
    Unpair,
    Reboot,
    /// Percent, 0..=100.
    Volume(u8),
    Wifi(bool),
    WifiPass(String),
    /// Network to join as a station (empty: forget it).
    WifiNet(String),
    /// Its password (empty: open network).
    WifiKey(String),
    WifiAuto(bool),
    JournalClear,
}

pub fn print_help() {
    println!(
        "commands:
  status              versions, Bluetooth, head unit, bus and audio counters
  gain <dB>           digital gain, -40..0 (saved)
  tone on|off         1 kHz test tone on the DAC output (no phone needed)
  scroll on|off|<ms>  scroll a long title on the display (default 400 ms per character)
  screen test|off     display test for 5 min: every text field filled with markers
  log on|off          print every Melbus message
  sniff on|off        listen only, never drive the bus (saved, survives reboot)
  emulate sat|cdc|both  which sources the HU sees (saved)
  reinit              ask the HU to run its init again
  text <words>        show your own text on the display ('text' alone: back to normal)
  name <name>         Bluetooth name (saved, applied after reboot)
  unpair              forget every paired phone
  vol <0-100>         volume in percent (the phone's slider follows)
  wifi on|off         update access point + web page at http://192.168.4.1
                      (also: preset 1 pressed 3 times with the radio on SAT,
                      or the board's BOOT button held 3 s; blue LED = WiFi on)
  wifi pass <8-63>    access point password (saved)
  wifi net <name>     also join this network while WiFi is on (home WiFi, phone
                      hotspot): a computer on it reaches the kit without USB
  wifi key <password> that network's password ('wifi key' alone: open network)
  wifi forget         forget that network
  wifi auto on|off    WiFi at every boot, never off when idle (debugging)
  journal clear       empty the bus journal (web page), to catch what comes next
  reboot"
    );
}

pub fn parse(line: &str) -> Result<Command, String> {
    let line = line.trim();
    let (cmd, arg) = line.split_once(' ').map_or((line, ""), |(c, a)| (c, a.trim()));
    let on_off = |a: &str| match a {
        "on" | "1" => Ok(true),
        "off" | "0" => Ok(false),
        _ => Err(format!("'{cmd}' takes on or off")),
    };
    Ok(match cmd {
        "help" | "?" => Command::Help,
        "status" | "s" => Command::Status,
        "gain" => Command::Gain(arg.parse().map_err(|_| "gain takes a number of dB, e.g. gain -6".to_string())?),
        "tone" => Command::Tone(on_off(arg)?),
        "screen" => match arg {
            "test" | "on" => Command::ScreenTest(true),
            "off" => Command::ScreenTest(false),
            _ => return Err("screen takes test or off".into()),
        },
        "scroll" => match arg {
            "off" | "0" => Command::Scroll(0),
            "on" => Command::Scroll(Scroll::DEFAULT_STEP_MS as u16),
            _ => match arg.parse::<u16>() {
                Ok(ms) if (Scroll::STEP_MS_MIN..=Scroll::STEP_MS_MAX).contains(&(ms as u32)) => Command::Scroll(ms),
                _ => return Err("scroll takes on, off or 150 to 2000 (ms per character)".into()),
            },
        },
        "log" => Command::Log(on_off(arg)?),
        "sniff" => Command::Sniff(on_off(arg)?),
        "emulate" => match arg {
            "sat" => Command::Emulate { sat: true, cdc: false },
            "cdc" => Command::Emulate { sat: false, cdc: true },
            "both" => Command::Emulate { sat: true, cdc: true },
            _ => return Err("emulate takes sat, cdc or both".into()),
        },
        "reinit" => Command::Reinit,
        "text" => Command::Text(arg.to_string()),
        "name" if !arg.is_empty() && arg.len() <= 31 => Command::Name(arg.to_string()),
        "name" => return Err("name takes 1 to 31 characters".into()),
        "unpair" => Command::Unpair,
        "journal" if arg == "clear" => Command::JournalClear,
        "journal" => return Err("journal takes: clear".into()),
        "vol" | "volume" => match arg.parse::<u8>() {
            Ok(p) if p <= 100 => Command::Volume(p),
            _ => return Err("vol takes 0 to 100 (percent)".into()),
        },
        "wifi" => match arg.split_once(' ').map_or((arg, ""), |(a, b)| (a, b.trim())) {
            ("pass", p) if (8..=63).contains(&p.len()) && p.is_ascii() => Command::WifiPass(p.to_string()),
            ("pass", _) => return Err("wifi pass takes 8 to 63 ASCII characters".into()),
            ("net", n) if !n.is_empty() && n.len() <= 32 => Command::WifiNet(n.to_string()),
            ("net", _) => return Err("wifi net takes a network name of 1 to 32 bytes".into()),
            ("key", k) if k.is_empty() || ((8..=63).contains(&k.len()) && k.is_ascii()) => {
                Command::WifiKey(k.to_string())
            }
            ("key", _) => return Err("wifi key takes 8 to 63 ASCII characters, or nothing for an open network".into()),
            ("forget", _) => Command::WifiNet(String::new()),
            ("auto", a) => Command::WifiAuto(on_off(a)?),
            (a, _) => Command::Wifi(on_off(a)?),
        },
        "reboot" => Command::Reboot,
        _ => return Err(format!("unknown command '{cmd}', type help")),
    })
}

/// Console thread body.
pub fn run(tx: Sender<Command>) -> ! {
    let mut line = String::new();
    let mut buf = [0u8; 64];
    let mut stdin = std::io::stdin();
    loop {
        match stdin.read(&mut buf) {
            Ok(n) if n > 0 => {
                for &b in &buf[..n] {
                    match b {
                        b'\r' | b'\n' => {
                            if !line.trim().is_empty() {
                                match parse(&line) {
                                    Ok(c) => {
                                        let _ = tx.send(c);
                                    }
                                    Err(e) => println!("{e}"),
                                }
                            }
                            line.clear();
                        }
                        0x08 | 0x7F => {
                            line.pop();
                        }
                        b if b.is_ascii() && !b.is_ascii_control() && line.len() < 120 => line.push(b as char),
                        _ => {}
                    }
                }
            }
            _ => std::thread::sleep(Duration::from_millis(50)),
        }
    }
}
