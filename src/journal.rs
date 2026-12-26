//! Bus journal for the web page: what the head unit sent and what the kit answered,
//! readable on a phone in the car. A laptop on USB is not reliable there: two
//! test boards lost their USB link in the car or on the bench.
//!
//! The engine already hands every Melbus message to the app thread (`MsgLog`); the
//! app stamps it and keeps a copy here, with short notes for what the kit itself did
//! (init request, source changes). The first FIRST entries after boot, which hold the
//! head unit's init and the kit's answers, are kept as they are; after that a ring
//! keeps the LAST most recent. About 5 KB in all; formatted only when the page asks.

use std::collections::VecDeque;
use std::sync::Mutex;

use crate::melbus::MsgLog;

const FIRST: usize = 32;
const LAST: usize = 32;

#[derive(Clone)]
pub enum Entry {
    Bus(MsgLog),
    Note(heapless::String<60>),
}

pub struct Journal {
    first: Vec<(u32, Entry)>,
    last: VecDeque<(u32, Entry)>,
    /// Entries that went through the ring and are gone.
    skipped: u32,
}

static JOURNAL: Mutex<Journal> =
    Mutex::new(Journal { first: Vec::new(), last: VecDeque::new(), skipped: 0 });

fn push(at_ms: u32, e: Entry) {
    let Ok(mut j) = JOURNAL.lock() else { return };
    if j.first.len() < FIRST {
        if j.first.capacity() == 0 {
            j.first.reserve_exact(FIRST);
        }
        j.first.push((at_ms, e));
        return;
    }
    if j.last.capacity() == 0 {
        j.last.reserve_exact(LAST);
    }
    if j.last.len() == LAST {
        j.last.pop_front();
        j.skipped += 1;
    }
    j.last.push_back((at_ms, e));
}

pub fn bus(at_ms: u32, log: &MsgLog) {
    push(at_ms, Entry::Bus(*log));
}

/// A short line about what the kit did (cut at 60 bytes).
pub fn note(at_ms: u32, text: &str) {
    let mut s = heapless::String::new();
    for c in text.chars() {
        if s.push(c).is_err() {
            break;
        }
    }
    push(at_ms, Entry::Note(s));
}

/// Start again: the next entries fill the first part (to catch a moment, e.g. the
/// radio switching to SAT).
pub fn clear() {
    if let Ok(mut j) = JOURNAL.lock() {
        j.first.clear();
        j.last.clear();
        j.skipped = 0;
    }
}

/// Sizes now: (first part, entries dropped from the ring, last part).
pub fn lens() -> (usize, u32, usize) {
    match JOURNAL.lock() {
        Ok(j) => (j.first.len(), j.skipped, j.last.len()),
        Err(_) => (0, 0, 0),
    }
}

/// Copy of up to `n` entries from `start`, in the first part or the ring. Taken a
/// few at a time: with WiFi on, copying the whole journal at once took the heap
/// down to 2.4 KB (2026-11-11), and the answer was cut.
pub fn chunk(first: bool, start: usize, n: usize) -> Vec<(u32, Entry)> {
    match JOURNAL.lock() {
        Ok(j) if first => j.first.iter().skip(start).take(n).cloned().collect(),
        Ok(j) => j.last.iter().skip(start).take(n).cloned().collect(),
        Err(_) => Vec::new(),
    }
}

/// One bus message as one line: bytes the HU sent, `|` where our reply started,
/// the command it matched, what we sent back, how it ended.
pub fn format_bus(log: &MsgLog) -> String {
    let mut s = String::with_capacity(160);
    for (i, b) in log.bytes().iter().enumerate() {
        if i as u8 == log.reply_at {
            s.push_str("| ");
        }
        s.push_str(&format!("{b:02X} "));
    }
    s.push_str(&log.matched.map(|c| format!("[{c:?}]")).unwrap_or_else(|| "[?]".into()));
    if log.replied > 0 {
        s.push_str(&format!(" replied {}", log.replied));
    }
    if log.master_row > 0 {
        s.push_str(&format!(" text row {}", log.master_row));
    }
    s.push_str(&format!(" {:?} {} us", log.end, log.duration_us));
    s
}

pub fn format_entry(at_ms: u32, e: &Entry) -> String {
    match e {
        Entry::Bus(log) => format!("{at_ms:>8} {}", format_bus(log)),
        Entry::Note(n) => format!("{at_ms:>8} -- {n}"),
    }
}
