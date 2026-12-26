# HU650-BT

Bluetooth for the Volvo HU-650 radio, through its CD-changer (Melbus) socket. One ESP32, firmware in Rust.

The kit pretends to be a satellite radio and a CD changer. The radio's own wiring stays as it is: you plug into the socket on its back and add a 12 V feed.

![Signal flow: phone, ESP32, level shifter, DAC, head unit](docs/img/signal-flow.svg)

![The prototype on perfboard: ESP32, level shifter, DAC and power converter](docs/img/prototype.jpg)

*The prototype, hot glue included.*

## What it does

- Plays music from the phone (A2DP) through the radio's CD-changer input.
- Shows title and artist on the radio's display, scrolling. This works on the SAT source.
- Passes the radio's next, previous and preset buttons to the phone, and shows the phone's volume as a bar.
- Has a web page over WiFi for settings, a bus journal and firmware updates. An update that cannot start is rolled back.

## Status

| | |
|---|---|
| In use in a car | One European HU-650, in a P2-generation Volvo V70, with version 0.3.7 |
| This version, 0.4.0 | The same firmware with a display test, an English page and a neutral Bluetooth name. It builds and its protocol tests pass. **It has not run in a car yet.** |
| Other Melbus radios (HU-603, 613, 803, 850…) | Not tried. The protocol is shared, the details differ. |

Known limits:

- On the CD-changer source the radio shows only disc and track numbers. Text needs the SAT source.
- The tested HU-650 shows 8 characters at a time, so long titles scroll.
- Music pauses while WiFi is on: the ESP32 does not have the memory for both.
- The radio's own volume knob never reaches the bus, so the volume bar follows the phone only.

## Build one

You need an **original ESP32** board (DevKit V1, 4 MB; the S3, C3 and C6 have no Bluetooth Classic), a PCM5102A DAC module, a BSS138 level shifter, a 12 V to 5 V converter, an **8-pin DIN plug, 270°** (not mini-DIN), and a few resistors.

> [!WARNING]
> Set the converter to 5.05 V on a meter **before** connecting anything to it. 12 V on the 5 V rail killed an ESP32 and a level-shifter channel on the first build. A wiring mistake can also damage the radio. You do this at your own risk.

Download [`docs/wiring.html`](docs/wiring.html) and open it in a browser: it has the wire list with tick boxes, the parts list, the DIN pinout and the order to test things in.

| Signal | ESP32 | Goes to |
|---|---|---|
| Melbus CLOCK | GPIO18 | shifter, 100 Ω, DIN 1 |
| Melbus DATA | GPIO19 | shifter, 100 Ω, DIN 4 |
| Melbus BUSY | GPIO21 | shifter, 100 Ω, DIN 5 |
| RUN sense | GPIO34 | DIN 3 through 56 kΩ / 10 kΩ |
| I2S BCK, LCK, DIN | GPIO26, 25, 22 | PCM5102A |
| Audio left, right, return | | DAC jack to DIN 6, 7, 2 |

![Signal wiring](docs/img/signals.svg)

![DIN plug pinout](docs/img/din-plug.svg)

More drawings: [power](docs/img/power.svg), [DAC jumpers](docs/img/dac-jumpers.svg).

## Firmware

Install the Xtensa Rust toolchain once, then build. The first build downloads ESP-IDF v5.5.5.

```bash
cargo install espup ldproxy
espup install
tools/build.sh
tools/flash.sh
```

`HU650_LANG=fr tools/build.sh` builds the page in French.

The first flash goes over USB, with the 12 V disconnected. After that, updates go over WiFi: open the page and send the `*_ota.bin` file.

The protocol tests run on a computer, no board needed:

```bash
cd melbus-proto
cargo +stable test --target x86_64-unknown-linux-gnu   # or your own computer's target
```

## Use it

1. Pair the phone with **Volvo BT**.
2. Choose SAT on the radio, or CD-CHGR for sound without text.
3. For the web page, press preset 1 three times within 4 s on SAT, or hold the board's BOOT button for 3 s. The display scrolls the WiFi password. The page is at `http://192.168.4.1`.

Each board draws its own WiFi password. No password is stored in the source.

The USB console (115200 baud) takes these commands, and the web page sends the same ones:

| Command | Effect |
|---|---|
| `status` | versions, Bluetooth, radio, bus and audio counters |
| `gain <dB>` | output level, -40 to 0 |
| `vol <0-100>` | volume; the phone's slider follows |
| `tone on\|off` | 1 kHz test tone, no phone needed |
| `scroll on\|off\|<ms>` | title scrolling and its speed |
| `text <words>` | your own text on the display |
| `emulate sat\|cdc\|both` | which sources the radio sees |
| `reinit` | ask the radio to run its init again |
| `sniff on\|off` | listen only, never drive the bus |
| `log on\|off` | print every Melbus message |
| `screen test\|off` | fill every text field with markers |
| `name <name>`, `unpair`, `reboot` | |
| `wifi on\|off`, `wifi pass`, `wifi net`, `wifi key`, `wifi forget`, `wifi auto` | access point, and the network to join |

## How it is made

| Path | Content |
|---|---|
| `melbus-proto/` | the protocol: no hardware access, tested on a computer |
| `src/melbus/` | the bus engine, alone on core 1 |
| `src/app.rs`, `bt.rs`, `audio.rs`, `net.rs` | display and buttons, Bluetooth, sound, WiFi: core 0 |
| `docs/MELBUS.md` | what we saw on a real HU-650, and how to find a fault |

If you try another radio, please open an issue with its model and the bus journal from the web page.

## Credits

The Melbus command tables and replies come from **Thomas Landahl's** [visualapproach/Volvo-melbus](https://github.com/visualapproach/Volvo-melbus) (Arduino), with sniffing by Vincent Gijsen. This project would not exist without them. Other sources:

- [VincentGijsen/melbus-sniffed-traffic](https://github.com/VincentGijsen/melbus-sniffed-traffic): bus captures
- [volvo.wot.lv Melbus wiki](https://web.archive.org/web/2019/http://volvo.wot.lv/wiki/doku.php?id=melbus) (archived) and [Karl Hagström's notes](https://gizmosnack.blogspot.com/2015/11/aux-in-volvo-hu-xxxx-radio.html)
- [Phathack wiki](https://wiki.phathack.com/VW_Phatbox_to_Volvo_Transplant_(How_To)): the DIN plug
- [esp-idf-svc](https://github.com/esp-rs/esp-idf-svc) and [ivmarkov/fiat-a2dp](https://github.com/ivmarkov/fiat-a2dp): Bluetooth audio in Rust

## Licence

[PolyForm Noncommercial 1.0.0](LICENSE.md): use it, change it and share it for any noncommercial purpose. It covers our own work only. The Melbus tables taken from visualapproach/Volvo-melbus stay their author's; that project states no licence.

Not affiliated with Volvo.
