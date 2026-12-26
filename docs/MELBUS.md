# Melbus notes from a real HU-650

Captured in November 2026 on one European HU-650 in a P2-generation V70, with the kit's own bus journal. Another unit may behave differently.

For the protocol itself, read [visualapproach/Volvo-melbus](https://github.com/visualapproach/Volvo-melbus) and the comments in [`melbus-proto/src/lib.rs`](../melbus-proto/src/lib.rs). These notes list only what differed or was missing there.

## What this radio does

**It never sends the SAT power-up.** The reference code starts sending text after `C0 1C 70 02`. This radio never sent it, so no text ever appeared. It does poll the active SAT with `C1 1B 7F 01 08` about once a second. The kit treats two of these polls as "SAT is selected".

**SAT power-off and standby end with other bytes.** The reference expects `C0 1C 70 00 80 01`. This radio sends `C0 1C 70 00 00 00` and `C0 1C 70 01 00 00`. The kit matches the first four bytes and answers after any two.

**Its master broadcast has another length.** It sends `00 1A EC` while only its internal CD (`87`) is registered. The second byte is `0x18 + 2 × (number of registered masters)`, so `00 1A`, `00 1C`, `00 1E`, `00 20` and `00 22` can all appear.

**The display shows row 1, 8 characters of it.** The reference code describes row 2. "Bluetooth" came out as "Bluetoot.".

**It sends preset 1 by itself** when SAT starts. A feature on preset 1 must expect that press.

**`80` / `86` / `87` in the traffic are the radio's internal CD player**, not another box.

## Not known

- What the free space on the right of the SAT display can show. `screen test` fills every text field with markers to find out. The result is still pending.
- Whether this radio accepts MiniDisc emulation. Thomas Landahl reported that his HU-650 does not.
- The audio level the input expects, and the pull-up values inside the radio.

## Finding a fault

| Symptom | What it was, or what to check |
|---|---|
| "CD error" on the display | Nobody answered the radio. In the journal, BUSY moved and every byte read `FF`: DATA never went low. The cause was a dead level-shifter channel. |
| Text and buttons work, no sound | Measure the ESP32's own pins first: GPIO26 and GPIO25 should read about 1.6 V DC, since the firmware sends I2S from boot. If they do and the DAC's BCK and LCK pins do not, the wires are wrong. That was the cause here, after a needless DAC swap. |
| Still no sound | DAC jumper 3 (soft mute) must be bridged to H, SCK tied to GND, and VIN fed with 5 V. |
| Beeps instead of the test tone | A floating soft-mute jumper on the DAC is the first suspect. |
| WiFi update from a phone breaks off | Fixed in 0.3.3: the page no longer polls while it uploads. |
| The kit restarts when WiFi and music run together | The ESP32 ran out of memory. Since 0.2.2, WiFi pauses Bluetooth. |
| USB flash fails its MD5 check | Some boards carry a flash chip that ignores 64 KB block erase. `tools/flash.sh` avoids it. |

## Timing

- The radio clocks the bus at about 61 kHz: 16.4 µs per bit, with a low phase of 7 µs.
- The engine polls the lines on core 1 with interrupts masked, for 200 ms at most.
- A flash write stops both cores, so settings are written only while the bus is quiet.
