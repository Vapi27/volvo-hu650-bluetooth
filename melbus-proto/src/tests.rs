//! Each test plays one BUSY-low period the way the HU sends it and checks what the
//! device answers. Expected bytes come from the reference sketch (line numbers as in
//! lib.rs), not from this implementation.

use super::*;

const BOTH: Config = Config { sat: true, cdc: true };

/// Feed `bytes` as one message. Returns (replies in order, master steps, events).
fn play(dev: &mut Device, bytes: &[u8]) -> (Vec<Vec<u8>>, Vec<(u8, u8, Vec<u8>)>, Vec<Event>) {
    let mut msg = Message::new();
    let mut replies = Vec::new();
    let mut masters = Vec::new();
    let mut events = Vec::new();
    for &b in bytes {
        match msg.on_byte(dev, b, &mut |e| events.push(e)) {
            Step::Listen => {}
            Step::Reply(r) => replies.push(r.as_slice().to_vec()),
            Step::Master { id, row, frame } => masters.push((id, row, frame.to_vec())),
        }
    }
    (replies, masters, events)
}

#[test]
fn main_init_answers_sat_and_cdc_ids_only() {
    let mut dev = Device::new(BOTH);
    // 07 1A EE, then the roll call: each ID is followed by a slot we may fill.
    let (r, _, e) = play(&mut dev, &[0x07, 0x1A, 0xEE, 0xD8, 0xFF, 0xE8, 0xC0, 0x88]);
    assert_eq!(r, vec![vec![0xEE], vec![0xC5]]);
    assert_eq!(e, vec![Event::MainInit]);
}

#[test]
fn init_with_sat_disabled_answers_cdc_only() {
    let mut dev = Device::new(Config { sat: false, cdc: true });
    let (r, _, _) = play(&mut dev, &[0x00, 0x1E, 0xED, 0xC0, 0xE8]);
    assert_eq!(r, vec![vec![0xEE]]);
}

#[test]
fn pattern_must_start_at_first_byte() {
    let mut dev = Device::new(BOTH);
    let (r, _, e) = play(&mut dev, &[0x55, 0xC0, 0x1C, 0x70, 0x02, 0x00, 0x00]);
    assert!(r.is_empty());
    assert!(e.is_empty());
    assert_eq!(dev.source(), Source::None);
}

#[test]
fn sat_power_up_waits_two_bytes_then_answers_90() {
    let mut dev = Device::new(BOTH);
    let (r, _, e) = play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x80, 0x01]);
    assert_eq!(r, vec![vec![0x90]]);
    assert_eq!(e, vec![Event::SourceOn(Source::Sat)]);
    assert_eq!(dev.source(), Source::Sat);
}

#[test]
fn sat_power_off_is_not_mistaken_for_power_up() {
    let mut dev = Device::new(BOTH);
    play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x80, 0x01]);
    let (r, _, e) = play(&mut dev, &[0xC0, 0x1C, 0x70, 0x00, 0x80, 0x01]);
    assert_eq!(r, vec![vec![0x00]]);
    assert_eq!(e, vec![Event::SourceOff(Source::Sat)]);
    assert_eq!(dev.source(), Source::None);
}

#[test]
fn sat_power_off_and_standby_answer_after_two_bytes_whatever_they_are() {
    // HU-650 variant (`00 00`, bus journal 2026-11-11) and reference variant (`80 01`).
    for tail in [[0x00, 0x00], [0x80, 0x01]] {
        for (state, e_want) in [(0x00, Event::SourceOff(Source::Sat)), (0x01, Event::SourceOff(Source::Sat))] {
            let mut dev = Device::new(BOTH);
            play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x80, 0x01]);
            let (r, _, e) = play(&mut dev, &[0xC0, 0x1C, 0x70, state, tail[0], tail[1]]);
            assert_eq!(r, vec![vec![0x00]], "70 {state:02X} {tail:02X?}");
            assert_eq!(e, vec![e_want]);
            assert_eq!(dev.source(), Source::None);
        }
    }
}

#[test]
fn sat_power_up_on_the_hu650_tail_switches_to_sat() {
    let mut dev = Device::new(BOTH);
    let (r, _, e) = play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x00, 0x00]);
    assert_eq!(r, vec![vec![0x90]]);
    assert_eq!(e, vec![Event::SourceOn(Source::Sat)]);
}

#[test]
fn sat_becomes_the_source_after_two_status_polls() {
    // HU-650 without power-up: init (one C1_1 inside), then steady polls.
    let mut dev = Device::new(BOTH);
    play(&mut dev, &[0x07, 0x1A, 0xEE, 0xC0, 0x88]);
    dev.set_row(2, &text::encode("Title - Artist"));
    let (r, _, e) = play(&mut dev, &[0xC1, 0x1B, 0x7F, 0x01, 0x08]);
    assert_eq!(r, vec![C1_INIT_1.to_vec()]);
    assert!(e.is_empty());
    assert_eq!(dev.source(), Source::None);
    let (_, _, e) = play(&mut dev, &[0xC1, 0x1B, 0x7F, 0x01, 0x08]);
    assert_eq!(e, vec![Event::SourceOn(Source::Sat)]);
    assert_eq!(dev.source(), Source::Sat);
    assert!(dev.wants_master());
    // A third poll changes nothing; standby resets it.
    let (_, _, e) = play(&mut dev, &[0xC1, 0x1B, 0x7F, 0x01, 0x08]);
    assert!(e.is_empty());
    play(&mut dev, &[0xC0, 0x1C, 0x70, 0x01, 0x00, 0x00]);
    assert_eq!(dev.source(), Source::None);
    play(&mut dev, &[0xC1, 0x1B, 0x7F, 0x01, 0x08]);
    assert_eq!(dev.source(), Source::None);
}

#[test]
fn other_master_broadcast_lengths_hand_us_the_bus() {
    // `00 1E EC 87 FF C7 FF ...` is known; the HU-650 tested here also sends `00 1A EC`.
    for len in [0x1A, 0x20, 0x22] {
        let mut dev = Device::new(BOTH);
        dev.set_row(2, &text::encode("Hello"));
        play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x00, 0x00]);
        let (_, m, _) = play(&mut dev, &[0x00, len, 0xEC, 0x87, 0xFF, 0xC7]);
        assert_eq!(m.len(), 1, "00 {len:02X} EC");
        assert_eq!(m[0].0, 0xC7);
    }
}

#[test]
fn secondary_init_variants_get_our_ids() {
    for len in [0x1A, 0x1C, 0x20] {
        let mut dev = Device::new(BOTH);
        let (r, _, e) = play(&mut dev, &[0x00, len, 0xED, 0x80, 0x86, 0xC0, 0x88, 0xE8, 0x88]);
        assert_eq!(r, vec![vec![0xC5], vec![0xEE]], "00 {len:02X} ED");
        assert_eq!(e, vec![Event::SecondaryInit]);
    }
}

#[test]
fn cmd1_answers_10_after_two_bytes() {
    let mut dev = Device::new(BOTH);
    let (r, _, _) = play(&mut dev, &[0xC0, 0x1B, 0x76, 0x00, 0x92, 0xFF]);
    assert_eq!(r, vec![vec![0x10]]);
}

#[test]
fn sat_init_blocks_match_reference() {
    let mut dev = Device::new(BOTH);
    let (r, _, _) = play(&mut dev, &[0xC1, 0x1B, 0x7F, 0x01, 0x08]);
    assert_eq!(r, vec![vec![0x10, 0x00, 0xC3, 0x01, 0x00, 0x81, 0x01, 0xFF, 0x00]]);
    let (r, _, _) = play(&mut dev, &[0xC1, 0x1D, 0x73, 0x01, 0x81]);
    assert_eq!(r[0], b"\x10\x01\x81Volvo!  ".to_vec());
    let (r, _, _) = play(&mut dev, &[0xC3, 0x1F, 0x7C, 0x00]);
    assert_eq!(r[0].len(), 30);
    assert_eq!(&r[0][..6], &[0x10, 0x00, 0xFE, 0xFF, 0xFF, 0xDF]);
    let (r, _, _) = play(&mut dev, &[0xC3, 0x1F, 0x7C, 0x02]);
    assert_eq!(&r[0][..3], &[0x10, 0x02, 0xFF]);
    assert!(r[0][2..].iter().all(|&b| b == 0xFF));
    let (r, _, _) = play(&mut dev, &[0xC2, 0x1D, 0x73, 0x01, 0x07]);
    let mut want = vec![0x10, 0x01, 0x07, 0x00, 0x00];
    want.extend([0x20; 14]);
    assert_eq!(r, vec![want]);
    let (r, _, _) = play(&mut dev, &[0xC0, 0x1D, 0x76, 0x80, 0x00]);
    assert_eq!(r, vec![vec![0x10, 0x80, 0x92]]);
}

#[test]
fn text_poll_answers_the_requested_row() {
    let mut dev = Device::new(BOTH);
    dev.set_row(3, &text::encode("Hello"));
    let (r, _, e) = play(&mut dev, &[0xC5, 0x19, 0x73, 0x01, 0x03]);
    assert_eq!(r.len(), 1);
    assert_eq!(&r[0][..3], &[0x10, 0x01, 0x03]);
    assert_eq!(&r[0][3..8], b"Hello");
    assert_eq!(r[0].len(), 3 + TEXT_LEN);
    assert!(r[0][8..].iter().all(|&b| b == 0));
    assert_eq!(e, vec![Event::TextPolled(3)]);
    // Out-of-range row: zeros, no event.
    let (r, _, e) = play(&mut dev, &[0xC5, 0x19, 0x73, 0x01, 0x07]);
    assert_eq!(r[0].len(), 3 + TEXT_LEN);
    assert!(e.is_empty());
}

#[test]
fn preset_buttons_answer_ff_ff_ff() {
    let mut dev = Device::new(BOTH);
    let (r, _, e) = play(&mut dev, &[0xC0, 0x1D, 0x77, 0x81, 0x02]);
    assert_eq!(r, vec![vec![0xFF, 0xFF, 0xFF]]);
    assert_eq!(e, vec![Event::Preset(2)]);
}

#[test]
fn sat_next_prev_scan_ack_00() {
    let mut dev = Device::new(BOTH);
    for (msg, want) in [
        (&[0xC0, 0x1B, 0x71, 0x80, 0x00][..], Event::Next),
        (&[0xC0, 0x1B, 0x71, 0x00, 0x00][..], Event::Prev),
        (&[0xC0, 0x1A, 0x74, 0x2A][..], Event::Scan),
    ] {
        let (r, _, e) = play(&mut dev, msg);
        assert_eq!(r, vec![vec![0x00]]);
        assert_eq!(e, vec![want]);
    }
}

#[test]
fn master_mode_sends_pending_row_only_when_sat_is_active() {
    let mut dev = Device::new(BOTH);
    dev.set_row(2, &text::encode("Title - Artist"));
    // Not in SAT yet: the broadcast must not be answered.
    let (r, m, _) = play(&mut dev, &[0x00, 0x1E, 0xEC, 0xC7]);
    assert!(r.is_empty() && m.is_empty());
    // HU selects SAT: every row gets queued.
    play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x80, 0x01]);
    assert!(dev.wants_master());
    let (_, m, _) = play(&mut dev, &[0x00, 0x1E, 0xEC, 0xDF, 0xC7]);
    assert_eq!(m.len(), 1);
    let (id, row, frame) = &m[0];
    assert_eq!(*id, 0xC7);
    assert_eq!(*row, 1); // row 1 is the lowest pending row after power up
    assert_eq!(&frame[..5], &[0xFC, 0xC6, 0x73, 0x01, 0x01]);
    assert_eq!(frame.len(), FRAME_LEN);
    let (_, m, _) = play(&mut dev, &[0x01, 0x18, 0xEC, 0xC7]);
    assert_eq!(m[0].1, 2);
    assert_eq!(&m[0].2[5..19], b"Title - Artist");
}

#[test]
fn master_broadcast_in_sat_is_answered_with_row_2_when_nothing_is_pending() {
    // Review probe 2026-10-11: the reference answers C7 in SAT state every time.
    let mut dev = Device::new(BOTH);
    dev.set_row(2, &text::encode("Main"));
    play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x80, 0x01]);
    for _ in 0..4 {
        play(&mut dev, &[0x00, 0x1E, 0xEC, 0xC7]);
    }
    assert_eq!(dev.pending_rows(), 0);
    let (_, m, _) = play(&mut dev, &[0x00, 0x1C, 0xEC, 0xC7]);
    assert_eq!(m.len(), 1);
    assert_eq!(m[0].1, 2);
    assert_eq!(&m[0].2[5..9], b"Main");
    assert!(!dev.wants_master(), "answering must not create a pending row");
}

#[test]
fn failed_master_transfer_requeues_the_row() {
    let mut dev = Device::new(BOTH);
    dev.set_row(3, &text::encode("Artist"));
    play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x80, 0x01]);
    let mut sent = Vec::new();
    for _ in 0..4 {
        let (_, m, _) = play(&mut dev, &[0x00, 0x1E, 0xEC, 0xC7]);
        sent.push(m[0].1);
    }
    assert_eq!(sent, vec![1, 2, 3, 4]);
    dev.requeue(3);
    assert!(dev.wants_master());
    let (_, m, _) = play(&mut dev, &[0x00, 0x1E, 0xEC, 0xC7]);
    assert_eq!(m[0].1, 3);
}

#[test]
fn unchanged_row_is_not_resent() {
    let mut dev = Device::new(BOTH);
    let t = text::encode("Same");
    dev.set_row(2, &t);
    assert_eq!(dev.pending_rows(), 0b0010);
    play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x80, 0x01]);
    for _ in 0..4 {
        play(&mut dev, &[0x00, 0x1E, 0xEC, 0xC7]);
    }
    assert_eq!(dev.pending_rows(), 0);
    dev.set_row(2, &t);
    assert_eq!(dev.pending_rows(), 0);
    assert!(!dev.wants_master());
}

#[test]
fn cdc_track_info_follows_power_and_track_changes() {
    let mut dev = Device::new(BOTH);
    let (r, _, _) = play(&mut dev, &[0xE9, 0x1B, 0xE0, 0x01, 0x08]);
    assert_eq!(r, vec![vec![0x00, 0x02, 0x00, 0x01, 0x80, 0x01, 0xC7, 0x0A, 0x02]]);
    let (r, _, e) = play(&mut dev, &[0xE8, 0x19, 0x2F]);
    assert_eq!(r, vec![vec![0x00]]);
    assert_eq!(e, vec![Event::SourceOn(Source::Cdc)]);
    for _ in 0..11 {
        play(&mut dev, &[0xE8, 0x1B, 0x2D, 0x40, 0x01]);
    }
    let (r, _, _) = play(&mut dev, &[0xE9, 0x1B, 0xE0, 0x01, 0x08]);
    assert_eq!(r, vec![vec![0x00, 0x08, 0x00, 0x01, 0x80, 0x12, 0xC7, 0x0A, 0x08]]);
    let (r, _, e) = play(&mut dev, &[0xE8, 0x1B, 0x2D, 0x00, 0x01]);
    assert_eq!(r, vec![vec![0x00]]);
    assert_eq!(e, vec![Event::Prev]);
    assert_eq!(dev.track(), 11);
}

#[test]
fn cdc_cartridge_info_and_disc_change() {
    let mut dev = Device::new(BOTH);
    let (r, _, _) = play(&mut dev, &[0xE8, 0x1E, 0xEF]);
    assert_eq!(r, vec![vec![0x00, 0xFC, 0xFF, 0x4A, 0xFC, 0xFF]]);
    let (r, _, e) = play(&mut dev, &[0xE8, 0x1A, 0x50, 0x84]);
    assert_eq!(r, vec![vec![0x00]]);
    assert_eq!(e, vec![Event::Disc(4)]);
    assert_eq!(dev.disc(), 4);
    play(&mut dev, &[0xE8, 0x1A, 0x50, 0x41, 0x41, 0x41]);
    assert_eq!(dev.disc(), 1, "next disc wraps 6 -> 1");
}

#[test]
fn cdc_commands_ignored_when_cdc_disabled() {
    let mut dev = Device::new(Config { sat: true, cdc: false });
    let (r, _, e) = play(&mut dev, &[0xE8, 0x19, 0x2F]);
    assert!(r.is_empty() && e.is_empty());
}

#[test]
fn ignition_off_and_unknown_messages_get_no_reply() {
    let mut dev = Device::new(BOTH);
    let (r, _, e) = play(&mut dev, &[0x00, 0x18, 0x12]);
    assert!(r.is_empty());
    assert_eq!(e, vec![Event::IgnitionOff]);
    let (r, _, e) = play(&mut dev, &[0x88, 0x8E, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07]);
    assert!(r.is_empty() && e.is_empty());
}

#[test]
fn bcd() {
    assert_eq!(to_bcd(1), 0x01);
    assert_eq!(to_bcd(12), 0x12);
    assert_eq!(to_bcd(99), 0x99);
    assert_eq!(to_bcd(150), 0x99);
}

#[test]
fn text_encoding() {
    let t = text::encode("  Beyoncé — Crazy  in Love… ");
    assert_eq!(&t[..text::len(&t)], b"Beyonce - Crazy in Love...");
    let t = text::encode("Ålesund Straße 日本");
    assert_eq!(&t[..text::len(&t)], b"Alesund Strasse ??");
    let long = "x".repeat(50);
    assert_eq!(text::len(&text::encode(&long)), TEXT_LEN);
    assert_eq!(text::encode(""), [0u8; TEXT_LEN]);
    // Decomposed é (e + combining acute) folds to e.
    let t = text::encode("Cafe\u{301}");
    assert_eq!(&t[..text::len(&t)], b"Cafe");
}

#[test]
fn volume_bar() {
    let row = |p| {
        let t = text::volume_bar(p);
        String::from_utf8(t[..text::len(&t)].to_vec()).unwrap()
    };
    assert_eq!(row(57), "###-- 57");
    assert_eq!(row(0), "-----  0");
    assert_eq!(row(5), "-----  5");
    assert_eq!(row(100), "#####100");
    assert_eq!(row(250), "#####100");
    // Every step of the phone's 0..127 scale gives a row of the same length.
    for v in 0..=127u32 {
        let p = (v * 100 + 63) / 127;
        assert_eq!(row(p as u8).len(), text::VISIBLE);
    }
}

#[test]
fn volume_bar_row_is_sent_alone() {
    // A volume change only touches row 1 (the visible one): one master transfer.
    let mut dev = Device::new(BOTH);
    dev.set_row(1, &text::encode("Bluetooth"));
    dev.set_row(2, &text::encode("Title - Artist"));
    play(&mut dev, &[0xC0, 0x1C, 0x70, 0x02, 0x80, 0x01]); // SAT power up: all rows pending
    for _ in 0..4 {
        play(&mut dev, &[0x00, 0x1E, 0xEC, 0xC7]);
    }
    assert_eq!(dev.pending_rows(), 0);
    dev.set_row(1, &text::volume_bar(40));
    assert_eq!(dev.pending_rows(), 0b0001);
    let (_, m, _) = play(&mut dev, &[0x00, 0x1E, 0xEC, 0xC7]);
    assert_eq!(m.len(), 1);
    assert_eq!(m[0].1, 1);
    assert_eq!(&m[0].2[5..5 + 8], b"##--- 40");
}

#[test]
fn scroll_holds_moves_one_char_per_step_then_restarts() {
    let sc = text::Scroll::new(400);
    // 12 characters: 4 moves. 2 s hold, moves at 2.0, 2.4, 2.8, 3.2 s, end hold 1.5 s.
    assert_eq!(sc.offset(12, 0), 0);
    assert_eq!(sc.offset(12, 1_999), 0);
    assert_eq!(sc.offset(12, 2_000), 1);
    assert_eq!(sc.offset(12, 2_399), 1);
    assert_eq!(sc.offset(12, 2_400), 2);
    assert_eq!(sc.offset(12, 3_200), 4);
    assert_eq!(sc.offset(12, 4_699), 4);
    // Cycle = 2000 + 3 x 400 + 1500 = 4700 ms: back to the start.
    assert_eq!(sc.offset(12, 4_700), 0);
    assert_eq!(sc.offset(12, 4_700 + 2_000), 1);
}

#[test]
fn scroll_leaves_short_text_and_off_alone() {
    let sc = text::Scroll::new(400);
    assert_eq!(sc.offset(8, 5_000), 0);
    assert_eq!(sc.offset(0, 5_000), 0);
    assert_eq!(text::Scroll::new(0).offset(30, 5_000), 0);
    // One move only: 9 characters.
    assert_eq!(sc.offset(9, 2_000), 1);
    assert_eq!(sc.offset(9, 3_499), 1);
    assert_eq!(sc.offset(9, 3_500), 0);
}

#[test]
fn scroll_window_shows_eight_chars_and_ends_on_the_last_eight() {
    let row = text::encode("Crazy in Love");
    let w = |o| {
        let r = text::window(&row, o);
        r[..text::len(&r)].to_vec()
    };
    assert_eq!(w(0), b"Crazy in".to_vec());
    assert_eq!(w(1), b"razy in ".to_vec());
    let sc = text::Scroll::new(400);
    let last = sc.offset(text::len(&row), 3_600);
    assert_eq!(last, 13 - 8);
    assert_eq!(w(last), b" in Love".to_vec());
    assert_eq!(w(40), Vec::<u8>::new());
}

#[test]
fn long_row_keeps_title_and_artist_for_scrolling() {
    let s = "Bohemian Rhapsody - Remastered 2011 - Queen";
    let row: [u8; text::SCROLL_LEN] = text::encode_n(s);
    assert_eq!(&row[..text::len(&row)], s.as_bytes());
    // A frame row still stops at 36.
    assert_eq!(text::len(&text::encode(s)), TEXT_LEN);
    let sc = text::Scroll::new(400);
    let last = sc.offset(text::len(&row), 2_000 + 34 * 400);
    assert_eq!(last, s.len() - 8);
    let w = text::window(&row, last);
    assert_eq!(&w[..text::len(&w)], b" - Queen");
}

#[test]
fn display_test_rows_and_marks() {
    let r = text::test_row(2);
    assert_eq!(&r[..], b"2234567890abcdefghijklmnopqrstuvwxyz");
    assert_eq!(c2_marks(0x00, 0x20), *b"P020abcdefghij");
    assert_eq!(c2_marks(0x01, 0x2B), *b"P12Babcdefghij");
}

#[test]
fn display_test_marks_go_into_name_and_c2_answers() {
    let mut dev = Device::new(BOTH);
    dev.set_marks(true);
    let (r, _, _) = play(&mut dev, &[0xC1, 0x1D, 0x73, 0x01, 0x81]);
    assert_eq!(r[0], b"\x10\x01\x81N2345678".to_vec());
    let (r, _, _) = play(&mut dev, &[0xC2, 0x1D, 0x73, 0x00, 0x21]);
    let mut want = vec![0x10, 0x00, 0x21, 0x00, 0x00];
    want.extend(b"P021abcdefghij");
    assert_eq!(r, vec![want]);
    dev.set_marks(false);
    let (r, _, _) = play(&mut dev, &[0xC1, 0x1D, 0x73, 0x01, 0x81]);
    assert_eq!(r[0], b"\x10\x01\x81Volvo!  ".to_vec());
}
