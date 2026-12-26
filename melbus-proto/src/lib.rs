//! Volvo Melbus device emulation for the HU-xxx head units (SAT radio + CD changer).
//!
//! Pure protocol logic, no hardware access. The firmware clocks in the bytes the
//! head unit sends during one BUSY-low period, hands each one to [`Message::on_byte`],
//! and sends back whatever the returned [`Step`] asks for.
//!
//! Every command pattern and reply block below is copied from Thomas Landahl's
//! `code/SAT_CDC_MD_for_PCBv2.ino` (github.com/visualapproach/Volvo-melbus, commit
//! ed2aef1). That code runs on an HU-650 and shows custom text in SAT mode. Line
//! numbers in the comments point into that file.
#![cfg_attr(not(test), no_std)]

pub mod text;

/// Characters per text row in a SAT text frame (`customText[4][36]`, L89).
pub const TEXT_LEN: usize = 36;
/// Text rows the SAT emulation can address (rows 1 to 4).
pub const ROWS: usize = 4;
/// Length of one master-mode text frame: header (4) + row (1) + text (36).
pub const FRAME_LEN: usize = 4 + 1 + TEXT_LEN;

/// Device IDs (L73-80).
pub mod id {
    pub const SAT_BASE: u8 = 0xC0;
    pub const SAT_RESPONSE: u8 = 0xC5;
    pub const SAT_MASTER: u8 = 0xC7;
    pub const CDC_BASE: u8 = 0xE8;
    pub const CDC_RESPONSE: u8 = 0xEE;
}

/// Header of a SAT text frame sent in master mode (L87).
pub const TEXT_HEADER: [u8; 4] = [0xFC, 0xC6, 0x73, 0x01];

// Reply blocks for the SAT init handshake (L104-162).
const C1_INIT_1: [u8; 9] = [0x10, 0x00, 0xC3, 0x01, 0x00, 0x81, 0x01, 0xFF, 0x00];
const C1_INIT_2: [u8; 11] = [0x10, 0x01, 0x81, b'V', b'o', b'l', b'v', b'o', b'!', b' ', b' '];
/// C1_INIT_2 with the 8-character name replaced by a marker (display test).
const C1_MARKS: [u8; 11] = [0x10, 0x01, 0x81, b'N', b'2', b'3', b'4', b'5', b'6', b'7', b'8'];

/// Display test text for a C2 answer: `P` + sub + the asked byte in hex, then
/// letters, 14 characters (e.g. `P020abcdefghij`).
pub fn c2_marks(sub: u8, b: u8) -> [u8; 14] {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut t = *b"P000abcdefghij";
    t[1] = HEX[(sub & 0x0F) as usize];
    t[2] = HEX[(b >> 4) as usize];
    t[3] = HEX[(b & 0x0F) as usize];
    t
}

const C3_INIT_0: [u8; 30] = [
    0x10, 0x00, 0xFE, 0xFF, 0xFF, 0xDF, 0x3F, 0x29, 0x2C, 0xF0, 0xDE, 0x2F, 0x61, 0xF4, 0xF4,
    0xDF, 0xDD, 0xBF, 0xFF, 0xBE, 0xFF, 0xFF, 0x03, 0x00, 0xE0, 0x05, 0x40, 0x00, 0x00, 0x00,
];
const C3_INIT_1: [u8; 30] = c3_ff_block(0x01);
const C3_INIT_2: [u8; 30] = c3_ff_block(0x02);

const fn c3_ff_block(second: u8) -> [u8; 30] {
    let mut b = [0xFF; 30];
    b[0] = 0x10;
    b[1] = second;
    b
}

/// CD-changer cartridge info (L374).
const CDC_CARTRIDGE_INFO: [u8; 6] = [0x00, 0xFC, 0xFF, 0x4A, 0xFC, 0xFF];
/// Bytes 1 and 8 of the track info while the changer "plays" / is stopped (L371-372).
const CDC_PLAYING: u8 = 0x08;
const CDC_STOPPED: u8 = 0x02;

/// Commands the head unit sends, matched from the first byte of a message.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Cmd {
    /// Master request broadcasts (L168-170): the HU hands the bus to whoever asked.
    Mrb1,
    Mrb2,
    Mrb3,
    /// `00 xx EC` with another list length (the HU follows it with the master IDs it
    /// registered, two bytes each: 0x18 + 2 x count). The HU-650 this was
    /// developed on sends `00 1A EC` while only its internal CD (0x87) is registered (journal 2026-11-11;
    /// volvo.wot.lv wiki).
    MrbOther,
    /// Main init (L171): answer our base IDs with our response IDs.
    MainInit,
    /// Secondary init, sent at every ignition (L172).
    SecInit,
    /// Secondary init with a shorter or longer ID list (`00 1A ED`, `00 1C ED`,
    /// `00 20 ED`, wiki and HU-850 capture).
    SecInitOther,
    C1_1,
    C1_2,
    C2_0,
    C2_1,
    C3_0,
    C3_1,
    C3_2,
    /// HU asks for a text line: `C5 19 73 xx yy` (L185).
    TextPoll,
    SatCmd1,
    SatPowerUp,
    SatCmd3,
    SatPowerOff,
    SatStandby,
    IgnitionOff,
    SatPreset,
    SatNext,
    SatPrev,
    SatScan,
    CdcCartridgeInfo,
    CdcTrackInfo,
    CdcNext,
    CdcPrev,
    CdcChangeDisc,
    CdcPowerUp,
    CdcPowerDown,
    CdcFastForward,
    CdcRewind,
    CdcScan,
    CdcRandom,
}

/// Command patterns (L168-210). No pattern is a prefix of another, so the first
/// complete match is the only possible one.
const TABLE: &[(Cmd, &[u8])] = &[
    (Cmd::Mrb1, &[0x00, 0x1C, 0xEC]),
    (Cmd::MainInit, &[0x07, 0x1A, 0xEE]),
    (Cmd::SecInit, &[0x00, 0x1E, 0xED]),
    (Cmd::SatCmd1, &[0xC0, 0x1B, 0x76]),
    (Cmd::SatPowerUp, &[0xC0, 0x1C, 0x70, 0x02]),
    (Cmd::Mrb2, &[0x00, 0x1E, 0xEC]),
    (Cmd::Mrb3, &[0x01, 0x18, 0xEC]),
    (Cmd::MrbOther, &[0x00, 0x1A, 0xEC]),
    (Cmd::MrbOther, &[0x00, 0x20, 0xEC]),
    (Cmd::MrbOther, &[0x00, 0x22, 0xEC]),
    (Cmd::SecInitOther, &[0x00, 0x1A, 0xED]),
    (Cmd::SecInitOther, &[0x00, 0x1C, 0xED]),
    (Cmd::SecInitOther, &[0x00, 0x20, 0xED]),
    (Cmd::SecInitOther, &[0x00, 0x22, 0xED]),
    (Cmd::SatCmd3, &[0xC0, 0x1D, 0x76, 0x80, 0x00]),
    (Cmd::C1_1, &[0xC1, 0x1B, 0x7F, 0x01, 0x08]),
    (Cmd::C1_2, &[0xC1, 0x1D, 0x73, 0x01, 0x81]),
    (Cmd::C3_0, &[0xC3, 0x1F, 0x7C, 0x00]),
    (Cmd::C3_1, &[0xC3, 0x1F, 0x7C, 0x01]),
    (Cmd::C3_2, &[0xC3, 0x1F, 0x7C, 0x02]),
    (Cmd::C2_0, &[0xC2, 0x1D, 0x73, 0x00]),
    (Cmd::C2_1, &[0xC2, 0x1D, 0x73, 0x01]),
    (Cmd::TextPoll, &[0xC5, 0x19, 0x73]),
    (Cmd::SatPreset, &[0xC0, 0x1D, 0x77, 0x81]),
    (Cmd::SatNext, &[0xC0, 0x1B, 0x71, 0x80, 0x00]),
    (Cmd::SatPrev, &[0xC0, 0x1B, 0x71, 0x00, 0x00]),
    (Cmd::SatScan, &[0xC0, 0x1A, 0x74, 0x2A]),
    // The reference HU sends `80 01` after these two; the HU-650 tested here sends `00 00`
    // (bus journal, 2026-11-11) and waited in vain for the answer. Like power-up,
    // match the first four bytes and answer after the two that follow, whatever they are.
    (Cmd::SatPowerOff, &[0xC0, 0x1C, 0x70, 0x00]),
    (Cmd::SatStandby, &[0xC0, 0x1C, 0x70, 0x01]),
    (Cmd::IgnitionOff, &[0x00, 0x18, 0x12]),
    (Cmd::CdcCartridgeInfo, &[0xE8, 0x1E, 0xEF]),
    (Cmd::CdcTrackInfo, &[0xE9, 0x1B, 0xE0, 0x01, 0x08]),
    (Cmd::CdcNext, &[0xE8, 0x1B, 0x2D, 0x40, 0x01]),
    (Cmd::CdcPrev, &[0xE8, 0x1B, 0x2D, 0x00, 0x01]),
    (Cmd::CdcChangeDisc, &[0xE8, 0x1A, 0x50]),
    (Cmd::CdcPowerUp, &[0xE8, 0x19, 0x2F]),
    (Cmd::CdcPowerDown, &[0xE8, 0x19, 0x22]),
    (Cmd::CdcFastForward, &[0xE8, 0x19, 0x29]),
    (Cmd::CdcRewind, &[0xE8, 0x19, 0x26]),
    (Cmd::CdcScan, &[0xE8, 0x19, 0x2E]),
    (Cmd::CdcRandom, &[0xE8, 0x19, 0x52]),
];

const MAX_PATTERN: usize = 6;

/// Which emulated source the head unit has selected.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Source {
    None,
    Cdc,
    Sat,
}

/// Something the head unit did that the rest of the firmware may act on.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Event {
    MainInit,
    SecondaryInit,
    SourceOn(Source),
    SourceOff(Source),
    IgnitionOff,
    /// Track forward: SAT `>>` on the panel, or CD-changer next.
    Next,
    /// Track back.
    Prev,
    /// SAT preset button 1-20 (1-6 = SAT1). On an HU-650 the steering wheel
    /// sends preset 2 for `>>` and 6 for `<<` (L746-759).
    Preset(u8),
    /// CD-changer disc button; the new disc number (1-6).
    Disc(u8),
    Scan,
    Random,
    FastForward,
    Rewind,
    /// We answered a text poll for this row.
    TextPolled(u8),
}

/// What the firmware must do after handing a byte to [`Message::on_byte`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Step {
    /// Keep receiving.
    Listen,
    /// Send these bytes in the next clock bursts the HU generates.
    Reply(Reply),
    /// Answer `id` in the next burst, then take the bus and send `frame`
    /// with our own clock (master mode, L1179-1222).
    Master { id: u8, row: u8, frame: [u8; FRAME_LEN] },
}

/// A reply of up to 40 bytes (the longest is a text-poll answer: 3 + 36).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Reply {
    buf: [u8; 40],
    len: u8,
}

impl Reply {
    fn new() -> Self {
        Self { buf: [0; 40], len: 0 }
    }

    fn from_slice(s: &[u8]) -> Self {
        let mut r = Self::new();
        r.extend(s);
        r
    }

    fn extend(&mut self, s: &[u8]) {
        let start = self.len as usize;
        let n = s.len().min(self.buf.len() - start);
        self.buf[start..start + n].copy_from_slice(&s[..n]);
        self.len += n as u8;
    }

    pub fn as_slice(&self) -> &[u8] {
        &self.buf[..self.len as usize]
    }
}

/// Which emulations answer the init roll call.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Config {
    pub sat: bool,
    pub cdc: bool,
}

/// State of the emulated device. Survives across messages.
pub struct Device {
    pub cfg: Config,
    source: Source,
    /// Disc number shown in CD-changer mode, 1-6. The reference wraps at 10 and sends
    /// 10 as raw 0x0A (L834-847); the HU-650 has six disc buttons, so we stay in 1-6.
    disc: u8,
    /// Track number shown in CD-changer mode, 1-99 (sent as BCD).
    track: u8,
    playing_byte: u8,
    rows: [[u8; TEXT_LEN]; ROWS],
    /// Bit n set: row n+1 still has to be pushed to the display in master mode.
    pending: u8,
    /// SAT status polls (`C1 1B 7F 01 08`) since the last init or power change.
    sat_polls: u8,
    /// Display test: the name (C1_2) and the 14-character C2 answers carry
    /// markers instead of spaces, to find which of them the HU shows, and where.
    marks: bool,
}

impl Device {
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            source: Source::None,
            disc: 1,
            track: 1,
            playing_byte: CDC_STOPPED,
            rows: [[0; TEXT_LEN]; ROWS],
            pending: 0,
            sat_polls: 0,
            marks: false,
        }
    }

    /// Display test markers on (see `marks`).
    pub fn set_marks(&mut self, on: bool) {
        self.marks = on;
    }

    pub fn source(&self) -> Source {
        self.source
    }

    pub fn disc(&self) -> u8 {
        self.disc
    }

    pub fn track(&self) -> u8 {
        self.track
    }

    /// Track number shown in CD-changer mode (clamped to 1-99).
    pub fn set_track(&mut self, track: u8) {
        self.track = track.clamp(1, 99);
    }

    /// Replace text row `row` (1-4). Marks it for sending only if it changed.
    pub fn set_row(&mut self, row: u8, text: &[u8; TEXT_LEN]) {
        let Some(i) = row_index(row) else { return };
        if self.rows[i] != *text {
            self.rows[i] = *text;
            self.pending |= 1 << i;
        }
    }

    /// Queue every row again, e.g. after the HU switched to SAT.
    pub fn resend_all(&mut self) {
        self.pending = (1 << ROWS) - 1;
    }

    pub fn row(&self, row: u8) -> Option<&[u8; TEXT_LEN]> {
        row_index(row).map(|i| &self.rows[i])
    }

    pub fn pending_rows(&self) -> u8 {
        self.pending
    }

    /// True when we should ask the HU for the bus to push text.
    pub fn wants_master(&self) -> bool {
        self.cfg.sat && self.source == Source::Sat && self.pending != 0
    }

    /// Put a row back in the queue after its master transfer failed.
    pub fn requeue(&mut self, row: u8) {
        if let Some(i) = row_index(row) {
            self.pending |= 1 << i;
        }
    }

    /// Frame for the lowest pending row, or for row 2 when nothing is pending: in
    /// SAT state the reference answers every master broadcast with its text row
    /// (L495-499), whether or not it asked for the bus itself.
    fn take_frame(&mut self) -> (u8, [u8; FRAME_LEN]) {
        let i = if self.pending == 0 { 1 } else { self.pending.trailing_zeros() as usize };
        self.pending &= !(1 << i);
        let mut f = [0u8; FRAME_LEN];
        f[..4].copy_from_slice(&TEXT_HEADER);
        f[4] = (i + 1) as u8;
        f[5..].copy_from_slice(&self.rows[i]);
        ((i + 1) as u8, f)
    }

    fn track_info(&self) -> [u8; 9] {
        // L373: 00 02 00 <disc> 80 <track> C7 0A 02, bytes 1 and 8 = play state.
        let p = self.playing_byte;
        [0x00, p, 0x00, to_bcd(self.disc), 0x80, to_bcd(self.track), 0xC7, 0x0A, p]
    }

    fn change_disc(&mut self, code: u8) {
        // changeCD(), L1401-1442.
        match code {
            0x81..=0x86 => self.disc = code - 0x80,
            0x41 => self.disc = if self.disc >= 6 { 1 } else { self.disc + 1 },
            0x01 => self.disc = if self.disc <= 1 { 6 } else { self.disc - 1 },
            _ => {}
        }
        self.track = 1;
    }
}

fn row_index(row: u8) -> Option<usize> {
    (1..=ROWS as u8).contains(&row).then(|| (row - 1) as usize)
}

/// Decimal 0-99 to packed BCD; the HU shows each nibble as a digit.
pub const fn to_bcd(n: u8) -> u8 {
    let n = if n > 99 { 99 } else { n };
    ((n / 10) << 4) | (n % 10)
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    Matching,
    /// Unknown message, or a command already handled: ignore the rest.
    Done,
    /// After an init: answer every base ID we emulate (L522-548).
    InitIds,
    /// After a master request broadcast: wait for our master ID (L488-521).
    AwaitMasterId,
    /// Let `left` more bytes pass, then answer `reply` (L550-585).
    SkipThenReply { left: u8, reply: u8 },
    /// `C2 1D 73 0s`: next byte nn, answer `10 0s nn 00 00` + 14 spaces (L645-692).
    C2 { sub: u8 },
    /// Text poll: two more bytes, then answer the line (L693-719).
    TextPoll { first: Option<u8> },
    /// Preset button: next byte is the button number (L720-764).
    Preset,
    /// Disc change: each following byte is a disc code, answer 00 each (L824-848).
    ChangeDisc,
}

/// Parser for one BUSY-low period. Create a new one for every message.
pub struct Message {
    head: [u8; MAX_PATTERN],
    n: u8,
    mode: Mode,
    matched: Option<Cmd>,
}

impl Default for Message {
    fn default() -> Self {
        Self::new()
    }
}

impl Message {
    pub const fn new() -> Self {
        Self { head: [0; MAX_PATTERN], n: 0, mode: Mode::Matching, matched: None }
    }

    /// The command this message turned out to be, if any.
    pub fn matched(&self) -> Option<Cmd> {
        self.matched
    }

    /// Feed one byte received from the HU.
    pub fn on_byte(&mut self, dev: &mut Device, b: u8, ev: &mut impl FnMut(Event)) -> Step {
        match self.mode {
            Mode::Matching => self.on_match_byte(dev, b, ev),
            Mode::Done => Step::Listen,
            Mode::InitIds => {
                if b == id::SAT_BASE && dev.cfg.sat {
                    Step::Reply(Reply::from_slice(&[id::SAT_RESPONSE]))
                } else if b == id::CDC_BASE && dev.cfg.cdc {
                    Step::Reply(Reply::from_slice(&[id::CDC_RESPONSE]))
                } else {
                    Step::Listen
                }
            }
            Mode::AwaitMasterId => {
                if b == id::SAT_MASTER && dev.cfg.sat && dev.source == Source::Sat {
                    self.mode = Mode::Done;
                    let (row, frame) = dev.take_frame();
                    Step::Master { id: id::SAT_MASTER, row, frame }
                } else {
                    Step::Listen
                }
            }
            Mode::SkipThenReply { left, reply } => {
                if left > 1 {
                    self.mode = Mode::SkipThenReply { left: left - 1, reply };
                    Step::Listen
                } else {
                    self.mode = Mode::Done;
                    Step::Reply(Reply::from_slice(&[reply]))
                }
            }
            Mode::C2 { sub } => {
                self.mode = Mode::Done;
                let mut r = Reply::from_slice(&[0x10, sub, b, 0x00, 0x00]);
                if dev.marks {
                    r.extend(&c2_marks(sub, b));
                } else {
                    r.extend(&[0x20; 14]);
                }
                Step::Reply(r)
            }
            Mode::TextPoll { first: None } => {
                self.mode = Mode::TextPoll { first: Some(b) };
                Step::Listen
            }
            Mode::TextPoll { first: Some(b1) } => {
                self.mode = Mode::Done;
                let mut r = Reply::from_slice(&[0x10, b1, b]);
                match dev.row(b) {
                    Some(text) => {
                        r.extend(text);
                        ev(Event::TextPolled(b));
                    }
                    None => r.extend(&[0u8; TEXT_LEN]),
                }
                Step::Reply(r)
            }
            Mode::Preset => {
                self.mode = Mode::Done;
                ev(Event::Preset(b));
                // L729-736: the reference answers FF FF FF.
                Step::Reply(Reply::from_slice(&[0xFF, 0xFF, 0xFF]))
            }
            Mode::ChangeDisc => {
                dev.change_disc(b);
                ev(Event::Disc(dev.disc));
                Step::Reply(Reply::from_slice(&[0x00]))
            }
        }
    }

    fn on_match_byte(&mut self, dev: &mut Device, b: u8, ev: &mut impl FnMut(Event)) -> Step {
        let n = self.n as usize;
        if n >= MAX_PATTERN {
            self.mode = Mode::Done;
            return Step::Listen;
        }
        self.head[n] = b;
        self.n += 1;
        let head = &self.head[..n + 1];

        let Some(&(cmd, _)) = TABLE.iter().find(|(_, p)| *p == head) else {
            if !TABLE.iter().any(|(_, p)| p.len() > head.len() && p.starts_with(head)) {
                self.mode = Mode::Done;
            }
            return Step::Listen;
        };

        self.matched = Some(cmd);
        self.mode = Mode::Done;
        self.handle(dev, cmd, ev)
    }

    fn handle(&mut self, dev: &mut Device, cmd: Cmd, ev: &mut impl FnMut(Event)) -> Step {
        let ack = || Step::Reply(Reply::from_slice(&[0x00]));
        let sat = dev.cfg.sat;
        let cdc = dev.cfg.cdc;
        match cmd {
            Cmd::Mrb1 | Cmd::Mrb2 | Cmd::Mrb3 | Cmd::MrbOther => {
                self.mode = Mode::AwaitMasterId;
                Step::Listen
            }
            Cmd::MainInit | Cmd::SecInit | Cmd::SecInitOther => {
                self.mode = Mode::InitIds;
                dev.sat_polls = 0;
                ev(if cmd == Cmd::MainInit { Event::MainInit } else { Event::SecondaryInit });
                Step::Listen
            }
            Cmd::IgnitionOff => {
                dev.sat_polls = 0;
                dev.source = Source::None;
                ev(Event::IgnitionOff);
                Step::Listen
            }

            // ---- SAT radio ----
            _ if is_sat(cmd) && !sat => Step::Listen,
            Cmd::SatCmd1 => {
                self.mode = Mode::SkipThenReply { left: 2, reply: 0x10 };
                Step::Listen
            }
            Cmd::SatPowerUp => {
                // L569-585: wait two bytes, answer 0x90; the source is SAT from now on.
                dev.sat_polls = 0;
                dev.source = Source::Sat;
                dev.resend_all();
                ev(Event::SourceOn(Source::Sat));
                self.mode = Mode::SkipThenReply { left: 2, reply: 0x90 };
                Step::Listen
            }
            Cmd::SatCmd3 => Step::Reply(Reply::from_slice(&[0x10, 0x80, 0x92])),
            Cmd::C1_1 => {
                // The HU polls the status of the active SAT about once a second (HU-850
                // capture; bus journal of the HU-650 tested here, 2026-11-11). That HU-650 never sent
                // the power-up the reference waits for, so the kit never knew SAT was
                // selected and never sent text: two polls since the last init or power
                // change mean SAT is the source. (The init itself sends one.)
                if dev.source != Source::Sat {
                    dev.sat_polls = dev.sat_polls.saturating_add(1);
                    if dev.sat_polls >= 2 {
                        dev.source = Source::Sat;
                        dev.resend_all();
                        ev(Event::SourceOn(Source::Sat));
                    }
                }
                Step::Reply(Reply::from_slice(&C1_INIT_1))
            }
            Cmd::C1_2 if dev.marks => Step::Reply(Reply::from_slice(&C1_MARKS)),
            Cmd::C1_2 => Step::Reply(Reply::from_slice(&C1_INIT_2)),
            Cmd::C3_0 => Step::Reply(Reply::from_slice(&C3_INIT_0)),
            Cmd::C3_1 => Step::Reply(Reply::from_slice(&C3_INIT_1)),
            Cmd::C3_2 => Step::Reply(Reply::from_slice(&C3_INIT_2)),
            Cmd::C2_0 => {
                self.mode = Mode::C2 { sub: 0x00 };
                Step::Listen
            }
            Cmd::C2_1 => {
                self.mode = Mode::C2 { sub: 0x01 };
                Step::Listen
            }
            Cmd::TextPoll => {
                self.mode = Mode::TextPoll { first: None };
                Step::Listen
            }
            Cmd::SatPreset => {
                self.mode = Mode::Preset;
                Step::Listen
            }
            Cmd::SatNext => {
                ev(Event::Next);
                ack()
            }
            Cmd::SatPrev => {
                ev(Event::Prev);
                ack()
            }
            Cmd::SatScan => {
                ev(Event::Scan);
                ack()
            }
            Cmd::SatPowerOff | Cmd::SatStandby => {
                dev.sat_polls = 0;
                if dev.source == Source::Sat {
                    dev.source = Source::None;
                }
                ev(Event::SourceOff(Source::Sat));
                self.mode = Mode::SkipThenReply { left: 2, reply: 0x00 };
                Step::Listen
            }

            // ---- CD changer ----
            _ if !cdc => Step::Listen,
            Cmd::CdcCartridgeInfo => Step::Reply(Reply::from_slice(&CDC_CARTRIDGE_INFO)),
            Cmd::CdcTrackInfo => Step::Reply(Reply::from_slice(&dev.track_info())),
            Cmd::CdcNext => {
                dev.track = if dev.track >= 99 { 1 } else { dev.track + 1 };
                ev(Event::Next);
                ack()
            }
            Cmd::CdcPrev => {
                dev.track = if dev.track <= 1 { 99 } else { dev.track - 1 };
                ev(Event::Prev);
                ack()
            }
            Cmd::CdcChangeDisc => {
                self.mode = Mode::ChangeDisc;
                Step::Listen
            }
            Cmd::CdcPowerUp => {
                dev.sat_polls = 0;
                dev.playing_byte = CDC_PLAYING;
                dev.disc = 1;
                dev.track = 1;
                dev.source = Source::Cdc;
                ev(Event::SourceOn(Source::Cdc));
                ack()
            }
            Cmd::CdcPowerDown => {
                dev.playing_byte = CDC_STOPPED;
                if dev.source == Source::Cdc {
                    dev.source = Source::None;
                }
                ev(Event::SourceOff(Source::Cdc));
                ack()
            }
            Cmd::CdcFastForward => {
                ev(Event::FastForward);
                ack()
            }
            Cmd::CdcRewind => {
                ev(Event::Rewind);
                ack()
            }
            Cmd::CdcScan => {
                ev(Event::Scan);
                ack()
            }
            Cmd::CdcRandom => {
                ev(Event::Random);
                ack()
            }
        }
    }
}

fn is_sat(cmd: Cmd) -> bool {
    matches!(
        cmd,
        Cmd::SatCmd1
            | Cmd::SatPowerUp
            | Cmd::SatCmd3
            | Cmd::C1_1
            | Cmd::C1_2
            | Cmd::C2_0
            | Cmd::C2_1
            | Cmd::C3_0
            | Cmd::C3_1
            | Cmd::C3_2
            | Cmd::TextPoll
            | Cmd::SatPreset
            | Cmd::SatNext
            | Cmd::SatPrev
            | Cmd::SatScan
            | Cmd::SatPowerOff
            | Cmd::SatStandby
    )
}

#[cfg(test)]
mod tests;
