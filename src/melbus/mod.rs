//! The Melbus engine: owns core 1 and the three bus lines.
//!
//! It polls BUSY without ever yielding. When the HU pulls BUSY low it masks this
//! core's interrupts (bounded to 200 ms), clocks bytes in, hands them to the pure
//! protocol parser (`melbus-proto`) and sends the replies. Between messages it
//! drains commands from the app and asks the HU for the bus when text is pending.
//!
//! It never logs, allocates or blocks: everything it has to say goes through
//! lock-free queues that the app thread drains on core 0.

pub mod bus;

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};
use std::time::Duration;

use heapless::spsc::{Consumer, Producer, Queue};
use melbus_proto::{Cmd, Config, Device, Event, Message, Step, TEXT_LEN};

use bus::End;

/// Commands from the app thread.
#[derive(Clone, Copy, Debug)]
pub enum ToEngine {
    Row(u8, [u8; TEXT_LEN]),
    Track(u8),
    ResendText,
    /// Pull BUSY low for 1.2 s so the HU runs its init again.
    InitRequest,
    Config(Config),
    /// Listen only: never drive a line.
    Sniff(bool),
    /// Display test markers in the name and C2 answers.
    Marks(bool),
}


/// One BUSY-low period, for the log.
#[derive(Clone, Copy, Debug)]
pub struct MsgLog {
    pub rx: [u8; 48],
    pub rx_len: u8,
    /// Index in `rx` after which our first reply went out (0xFF: none).
    pub reply_at: u8,
    pub replied: u8,
    pub master_row: u8,
    pub matched: Option<Cmd>,
    pub end: End,
    pub duration_us: u32,
}

impl MsgLog {
    fn new() -> Self {
        Self {
            rx: [0; 48],
            rx_len: 0,
            reply_at: 0xFF,
            replied: 0,
            master_row: 0,
            matched: None,
            end: End::BusyHigh,
            duration_us: 0,
        }
    }

    fn push(&mut self, b: u8) {
        if (self.rx_len as usize) < self.rx.len() {
            self.rx[self.rx_len as usize] = b;
            self.rx_len += 1;
        }
    }

    pub fn bytes(&self) -> &[u8] {
        &self.rx[..self.rx_len as usize]
    }
}

/// Counters the app reads for `status` and for its re-init policy.
pub struct Stats {
    pub messages: AtomicU32,
    pub ours: AtomicU32,
    pub replies: AtomicU32,
    pub masters: AtomicU32,
    pub master_requests: AtomicU32,
    pub init_requests: AtomicU32,
    pub timeouts: AtomicU32,
    pub dropped: AtomicU32,
    /// esp_timer milliseconds of the last message / the last one meant for us.
    pub last_msg_ms: AtomicU32,
    pub last_ours_ms: AtomicU32,
    pub sniff: AtomicBool,
    /// True while a BUSY-low period is being handled (core 1 may be masked):
    /// the app waits for false before writing flash.
    pub in_message: AtomicBool,
}

pub static STATS: Stats = Stats {
    messages: AtomicU32::new(0),
    ours: AtomicU32::new(0),
    replies: AtomicU32::new(0),
    masters: AtomicU32::new(0),
    master_requests: AtomicU32::new(0),
    init_requests: AtomicU32::new(0),
    timeouts: AtomicU32::new(0),
    dropped: AtomicU32::new(0),
    last_msg_ms: AtomicU32::new(0),
    last_ours_ms: AtomicU32::new(0),
    sniff: AtomicBool::new(false),
    in_message: AtomicBool::new(false),
};

// Button events and message logs travel in separate queues, so a flood of logs
// (console at 115200 baud) can never push a steering-wheel press out.
static mut TO_ENGINE: Queue<ToEngine, 32> = Queue::new();
static mut EVENTS: Queue<Event, 32> = Queue::new();
static mut LOGS: Queue<MsgLog, 32> = Queue::new();
static CHANNELS_TAKEN: AtomicBool = AtomicBool::new(false);

pub struct AppSide {
    pub tx: Producer<'static, ToEngine, 32>,
    pub events: Consumer<'static, Event, 32>,
    pub logs: Consumer<'static, MsgLog, 32>,
}

pub struct EngineSide {
    rx: Consumer<'static, ToEngine, 32>,
    events: Producer<'static, Event, 32>,
    logs: Producer<'static, MsgLog, 32>,
}

/// Split the queues. Panics if called twice: a second split would give two
/// producers to a single-producer queue.
pub fn channels() -> (AppSide, EngineSide) {
    assert!(!CHANNELS_TAKEN.swap(true, Relaxed), "melbus::channels() called twice");
    // SAFETY: guarded above to run once; each half then has a single owner.
    let (to_p, to_c) = unsafe { (*core::ptr::addr_of_mut!(TO_ENGINE)).split() };
    let (ev_p, ev_c) = unsafe { (*core::ptr::addr_of_mut!(EVENTS)).split() };
    let (log_p, log_c) = unsafe { (*core::ptr::addr_of_mut!(LOGS)).split() };
    (
        AppSide { tx: to_p, events: ev_c, logs: log_c },
        EngineSide { rx: to_c, events: ev_p, logs: log_p },
    )
}

pub fn now_ms() -> u32 {
    (unsafe { esp_idf_svc::sys::esp_timer_get_time() } / 1000) as u32
}

/// Longest stretch with interrupts masked inside one message.
const MASK_LIMIT_US: u32 = 200_000;
/// A message that keeps BUSY low longer than this is abandoned.
const MESSAGE_LIMIT_US: u32 = 1_000_000;
/// After a message, wait at least this long before asking for the bus.
const MASTER_GAP_US: u32 = 1_000;
const MASTER_RETRY_MS: u32 = 150;
const MASTER_GIVE_UP: u32 = 5;
const MASTER_BACKOFF_MS: u32 = 3_000;

pub struct Engine {
    dev: Device,
    ch: EngineSide,
    sniff: bool,
    init_pending: bool,
    master_fails: u32,
    last_master_req_ms: u32,
    backoff_until_ms: u32,
    last_msg_end: u32, // ccount
}

impl Engine {
    pub fn new(cfg: Config, sniff: bool, ch: EngineSide) -> Self {
        STATS.sniff.store(sniff, Relaxed);
        Self {
            dev: Device::new(cfg),
            ch,
            sniff,
            init_pending: false,
            master_fails: 0,
            last_master_req_ms: 0,
            backoff_until_ms: 0,
            last_msg_end: bus::ccount(),
        }
    }

    /// Runs for ever on core 1.
    pub fn run(mut self) -> ! {
        loop {
            if !bus::busy_high() {
                self.message();
                continue;
            }
            self.service_commands();
            if self.sniff {
                continue;
            }
            if self.init_pending {
                self.init_pending = false;
                self.init_request();
                continue;
            }
            if self.dev.wants_master()
                && bus::ccount().wrapping_sub(self.last_msg_end) > MASTER_GAP_US * bus::CYCLES_PER_US
            {
                self.maybe_request_master();
            }
        }
    }

    fn service_commands(&mut self) {
        while let Some(c) = self.ch.rx.dequeue() {
            match c {
                ToEngine::Row(row, text) => self.dev.set_row(row, &text),
                ToEngine::Track(t) => self.dev.set_track(t),
                ToEngine::ResendText => self.dev.resend_all(),
                ToEngine::InitRequest => self.init_pending = true,
                ToEngine::Config(cfg) => self.dev.cfg = cfg,
                ToEngine::Marks(on) => self.dev.set_marks(on),
                ToEngine::Sniff(on) => {
                    self.sniff = on;
                    STATS.sniff.store(on, Relaxed);
                }
            }
        }
    }


    /// One BUSY-low period. VA keeps a single parser for the whole period, however
    /// long the gaps between bytes; so do we.
    fn message(&mut self) {
        let mut log = MsgLog::new();
        let mut msg = Message::new();
        let mut events: heapless::Vec<Event, 8> = heapless::Vec::new();
        STATS.in_message.store(true, Relaxed);
        let t0 = bus::ccount();
        let mut ps = Some(bus::irq_off());

        let end = 'msg: loop {
            let elapsed_us = bus::ccount().wrapping_sub(t0) / bus::CYCLES_PER_US;
            if elapsed_us > MASK_LIMIT_US {
                if let Some(p) = ps.take() {
                    bus::irq_restore(p);
                }
            }
            if elapsed_us > MESSAGE_LIMIT_US {
                break End::Timeout;
            }

            let b = match bus::recv_byte(20_000) {
                Ok(b) => b,
                Err(End::BusyHigh) => break End::BusyHigh,
                Err(End::Timeout) => {
                    if bus::busy_high() {
                        break End::BusyHigh;
                    }
                    continue; // still BUSY low: keep listening, like VA
                }
            };
            log.push(b);
            if self.sniff {
                continue;
            }

            match msg.on_byte(&mut self.dev, b, &mut |e| {
                let _ = events.push(e);
            }) {
                Step::Listen => {}
                Step::Reply(r) => {
                    if log.reply_at == 0xFF {
                        log.reply_at = log.rx_len;
                    }
                    for &x in r.as_slice() {
                        if let Err(e) = bus::send_byte(x) {
                            break 'msg e;
                        }
                        log.replied = log.replied.saturating_add(1);
                    }
                }
                Step::Master { id, row, frame } => {
                    if log.reply_at == 0xFF {
                        log.reply_at = log.rx_len;
                    }
                    if let Err(e) = bus::send_byte(id) {
                        self.dev.requeue(row);
                        break 'msg e;
                    }
                    bus::master_send(&frame);
                    log.master_row = row;
                    self.master_fails = 0;
                }
            }
        };

        if let Some(p) = ps.take() {
            bus::irq_restore(p);
        }
        self.last_msg_end = bus::ccount();
        STATS.in_message.store(false, Relaxed);

        log.matched = msg.matched();
        log.end = end;
        log.duration_us = self.last_msg_end.wrapping_sub(t0) / bus::CYCLES_PER_US;

        let now = now_ms();
        STATS.messages.fetch_add(1, Relaxed);
        STATS.last_msg_ms.store(now, Relaxed);
        if log.matched.is_some() {
            STATS.ours.fetch_add(1, Relaxed);
            STATS.last_ours_ms.store(now, Relaxed);
        }
        if log.replied > 0 {
            STATS.replies.fetch_add(1, Relaxed);
        }
        if log.master_row != 0 {
            STATS.masters.fetch_add(1, Relaxed);
        }
        if end == End::Timeout {
            STATS.timeouts.fetch_add(1, Relaxed);
        }
        for e in events {
            if self.ch.events.enqueue(e).is_err() {
                STATS.dropped.fetch_add(1, Relaxed);
            }
        }
        if self.ch.logs.enqueue(log).is_err() {
            STATS.dropped.fetch_add(1, Relaxed);
        }
    }

    /// Ask the HU to run its init again: BUSY low for 1.2 s (melbusInitReq, L1049-1067).
    fn init_request(&mut self) {
        let start = now_ms();
        while !bus::busy_high() {
            if now_ms().wrapping_sub(start) > 1_000 {
                return; // bus busy for a whole second: try again on the next request
            }
        }
        bus::delay_us(20);
        bus::drive_low(bus::BUSY);
        std::thread::sleep(Duration::from_millis(1_200));
        bus::release(bus::BUSY);
        STATS.init_requests.fetch_add(1, Relaxed);
        self.last_msg_end = bus::ccount();
    }

    /// Request the bus to push text: DATA low for 2.3 ms while BUSY is high
    /// (reqMaster, L1263-1271). The HU then sends a master request broadcast,
    /// which the parser answers with our master ID and the text frame.
    fn maybe_request_master(&mut self) {
        let now = now_ms();
        if now.wrapping_sub(self.backoff_until_ms) > u32::MAX / 2 {
            return; // still backing off
        }
        if now.wrapping_sub(self.last_master_req_ms) < MASTER_RETRY_MS {
            return;
        }
        if self.master_fails >= MASTER_GIVE_UP {
            self.master_fails = 0;
            self.backoff_until_ms = now.wrapping_add(MASTER_BACKOFF_MS);
            return;
        }
        self.last_master_req_ms = now;
        self.master_fails += 1;

        // 200 µs of quiet first (L1009), watching BUSY the whole time: if the HU
        // starts a message now, go and read it from its first bit.
        let t = bus::ccount();
        while bus::ccount().wrapping_sub(t) < 200 * bus::CYCLES_PER_US {
            if !bus::busy_high() {
                return;
            }
        }
        bus::drive_low(bus::DATA);
        let t = bus::ccount();
        while bus::ccount().wrapping_sub(t) < 2_300 * bus::CYCLES_PER_US {
            if !bus::busy_high() {
                break; // the HU is already answering: free DATA at once
            }
        }
        bus::release(bus::DATA);
        STATS.master_requests.fetch_add(1, Relaxed);
    }
}
