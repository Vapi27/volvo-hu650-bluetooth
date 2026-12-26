//! Text for the HU display: plain ASCII, 36 bytes, zero padded.
//!
//! The head unit shows ASCII only. Accented Latin letters are folded to their base
//! letter (é → e, ß → ss), typographic quotes and dashes to their ASCII form, and
//! anything else becomes `?`. Runs of whitespace collapse to one space.

use crate::TEXT_LEN;

/// Encode `s` into one display row.
pub fn encode(s: &str) -> [u8; TEXT_LEN] {
    encode_n(s)
}

/// Longest text the kit scrolls on row 1 (e.g. "title - artist"); a frame row
/// carries 36 characters, but only 8 of them show at a time anyway.
pub const SCROLL_LEN: usize = 72;

/// Encode `s` into `N` bytes, zero padded (same rules as [`encode`]).
pub fn encode_n<const N: usize>(s: &str) -> [u8; N] {
    let mut out = [0u8; N];
    let mut n = 0;
    let mut last_space = true; // also trims leading spaces
    for c in s.chars() {
        let folded = fold(c);
        for &b in folded.as_bytes() {
            if n == N {
                return out;
            }
            if b == b' ' {
                if last_space {
                    continue;
                }
                last_space = true;
            } else {
                last_space = false;
            }
            out[n] = b;
            n += 1;
        }
    }
    // Trailing space.
    if n > 0 && out[n - 1] == b' ' {
        out[n - 1] = 0;
    }
    out
}

/// Characters of a row the HU-650 shows in its default SAT view (photo 2026-11-11:
/// "Bluetooth" came out as "Bluetoot.").
pub const VISIBLE: usize = 8;
/// Row-1 scrolling for a text longer than the [`VISIBLE`] characters: it holds at
/// the start, moves one character per step, holds on its last eight characters,
/// then starts again from the beginning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scroll {
    /// Time per one-character move; 0 = no scrolling (the first 8 characters stay).
    pub step_ms: u32,
    pub hold_start_ms: u32,
    pub hold_end_ms: u32,
}

impl Scroll {
    /// Default speed: 2.5 characters a second, readable on the move.
    pub const DEFAULT_STEP_MS: u32 = 400;
    /// Slowest and fastest step the settings accept.
    pub const STEP_MS_MIN: u32 = 150;
    pub const STEP_MS_MAX: u32 = 2_000;

    pub const fn new(step_ms: u32) -> Self {
        Self { step_ms, hold_start_ms: 2_000, hold_end_ms: 1_500 }
    }

    /// First character to show, `elapsed_ms` after the text appeared, for a text of
    /// `len` characters. Always 0 for a text that fits.
    pub fn offset(&self, len: usize, elapsed_ms: u32) -> usize {
        if len <= VISIBLE || self.step_ms == 0 {
            return 0;
        }
        let moves = (len - VISIBLE) as u32;
        let hold_end = self.hold_end_ms.max(self.step_ms);
        let cycle = self.hold_start_ms + (moves - 1) * self.step_ms + hold_end;
        let t = elapsed_ms % cycle;
        if t < self.hold_start_ms {
            0
        } else {
            (1 + (t - self.hold_start_ms) / self.step_ms).min(moves) as usize
        }
    }
}

/// The [`VISIBLE`] characters of `row` from character `offset` on, as a row.
pub fn window(row: &[u8], offset: usize) -> [u8; TEXT_LEN] {
    let n = len(row);
    let start = offset.min(n);
    let end = (start + VISIBLE).min(n);
    let mut out = [0u8; TEXT_LEN];
    out[..end - start].copy_from_slice(&row[start..end]);
    out
}

/// Display test row: the row number, then a ruler (`2234567890abc...`): the last
/// character the HU shows tells how many it shows (0 = 10, a = 11, b = 12...).
pub fn test_row(row: u8) -> [u8; TEXT_LEN] {
    let mut out = *b"1234567890abcdefghijklmnopqrstuvwxyz";
    out[0] = b'0' + row % 10;
    out
}

/// Cells in the volume bar.
pub const VOLUME_BAR_CELLS: usize = 5;

/// Volume in the 8 visible characters, e.g. `###-- 57`: a five-cell bar, then the
/// percentage right-aligned on three characters (no leading space in the row).
pub fn volume_bar(percent: u8) -> [u8; TEXT_LEN] {
    let p = percent.min(100) as usize;
    let mut out = [0u8; TEXT_LEN];
    let full = (p * VOLUME_BAR_CELLS + 50) / 100;
    for (i, c) in out[..VOLUME_BAR_CELLS].iter_mut().enumerate() {
        *c = if i < full { b'#' } else { b'-' };
    }
    out[5] = if p >= 100 { b'1' } else { b' ' };
    out[6] = if p >= 10 { b'0' + (p / 10 % 10) as u8 } else { b' ' };
    out[7] = b'0' + (p % 10) as u8;
    out
}

/// Length of the text in a row (up to the first zero byte).
pub fn len(row: &[u8]) -> usize {
    row.iter().position(|&b| b == 0).unwrap_or(row.len())
}

fn fold(c: char) -> &'static str {
    const ASCII: [&str; 95] = [
        " ", "!", "\"", "#", "$", "%", "&", "'", "(", ")", "*", "+", ",", "-", ".", "/", "0",
        "1", "2", "3", "4", "5", "6", "7", "8", "9", ":", ";", "<", "=", ">", "?", "@", "A", "B",
        "C", "D", "E", "F", "G", "H", "I", "J", "K", "L", "M", "N", "O", "P", "Q", "R", "S", "T",
        "U", "V", "W", "X", "Y", "Z", "[", "\\", "]", "^", "_", "`", "a", "b", "c", "d", "e", "f",
        "g", "h", "i", "j", "k", "l", "m", "n", "o", "p", "q", "r", "s", "t", "u", "v", "w", "x",
        "y", "z", "{", "|", "}", "~",
    ];
    match c {
        ' '..='~' => ASCII[(c as u32 - 0x20) as usize],
        '\t' | '\n' | '\r' | '\u{a0}' | '\u{2000}'..='\u{200b}' | '\u{3000}' => " ",
        // Combining diacritical marks: drop them (the base letter is already out).
        '\u{300}'..='\u{36f}' => "",
        'À' | 'Á' | 'Â' | 'Ã' | 'Ä' | 'Å' | 'Ā' | 'Ă' | 'Ą' => "A",
        'à' | 'á' | 'â' | 'ã' | 'ä' | 'å' | 'ā' | 'ă' | 'ą' => "a",
        'Æ' => "AE",
        'æ' => "ae",
        'Ç' | 'Ć' | 'Č' => "C",
        'ç' | 'ć' | 'č' => "c",
        'Ď' | 'Đ' | 'Ð' => "D",
        'ď' | 'đ' | 'ð' => "d",
        'È' | 'É' | 'Ê' | 'Ë' | 'Ē' | 'Ė' | 'Ę' | 'Ě' => "E",
        'è' | 'é' | 'ê' | 'ë' | 'ē' | 'ė' | 'ę' | 'ě' => "e",
        'Ğ' => "G",
        'ğ' => "g",
        'Ì' | 'Í' | 'Î' | 'Ï' | 'Ī' | 'İ' => "I",
        'ì' | 'í' | 'î' | 'ï' | 'ī' | 'ı' => "i",
        'Ł' => "L",
        'ł' => "l",
        'Ñ' | 'Ń' | 'Ň' => "N",
        'ñ' | 'ń' | 'ň' => "n",
        'Ò' | 'Ó' | 'Ô' | 'Õ' | 'Ö' | 'Ø' | 'Ō' | 'Ő' => "O",
        'ò' | 'ó' | 'ô' | 'õ' | 'ö' | 'ø' | 'ō' | 'ő' => "o",
        'Œ' => "OE",
        'œ' => "oe",
        'Ř' => "R",
        'ř' => "r",
        'Ś' | 'Š' | 'Ş' => "S",
        'ś' | 'š' | 'ş' => "s",
        'ß' => "ss",
        'Ť' | 'Ţ' => "T",
        'ť' | 'ţ' => "t",
        'Ù' | 'Ú' | 'Û' | 'Ü' | 'Ū' | 'Ů' | 'Ű' => "U",
        'ù' | 'ú' | 'û' | 'ü' | 'ū' | 'ů' | 'ű' => "u",
        'Ý' | 'Ÿ' => "Y",
        'ý' | 'ÿ' => "y",
        'Ź' | 'Ż' | 'Ž' => "Z",
        'ź' | 'ż' | 'ž' => "z",
        'Þ' => "Th",
        'þ' => "th",
        '‘' | '’' | '‚' | '′' | '´' => "'",
        '“' | '”' | '„' | '″' | '«' | '»' => "\"",
        '‐' | '‑' | '‒' | '–' | '—' | '―' | '−' => "-",
        '…' => "...",
        '•' | '·' => ".",
        '×' => "x",
        _ => "?",
    }
}
