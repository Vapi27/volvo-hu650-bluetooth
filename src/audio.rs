//! Audio path: A2DP PCM → ring buffer → gain → I2S → PCM5102A.
//!
//! The A2DP data callback (Bluedroid task, core 0) only copies into a lock-free
//! single-producer / single-consumer ring. The audio thread (core 0) drains it,
//! applies the digital gain and writes to I2S, which paces it.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicUsize, Ordering::*};
use std::time::Duration;

use esp_idf_svc::hal::delay::TickType;
use esp_idf_svc::hal::i2s::config::{
    Config as ChannelConfig, DataBitWidth, SlotMode, StdClkConfig, StdConfig, StdGpioConfig,
    StdSlotConfig,
};
use esp_idf_svc::hal::i2s::{I2sDriver, I2sTx};
use log::{info, warn};

const RING_SIZE: usize = 24 * 1024; // ~140 ms of 44.1 kHz stereo 16-bit

/// Byte ring with one writer (Bluedroid) and one reader (audio thread).
pub struct Ring {
    buf: UnsafeCell<[u8; RING_SIZE]>,
    head: AtomicUsize, // total bytes written
    tail: AtomicUsize, // total bytes read
}

unsafe impl Sync for Ring {}

impl Ring {
    const fn new() -> Self {
        Self { buf: UnsafeCell::new([0; RING_SIZE]), head: AtomicUsize::new(0), tail: AtomicUsize::new(0) }
    }

    pub fn len(&self) -> usize {
        self.head.load(Acquire).wrapping_sub(self.tail.load(Acquire))
    }

    /// Writer side. Returns how many bytes fit (the rest is dropped).
    pub fn push(&self, data: &[u8]) -> usize {
        let head = self.head.load(Relaxed);
        let tail = self.tail.load(Acquire);
        let free = RING_SIZE - head.wrapping_sub(tail);
        let n = data.len().min(free) & !3; // whole stereo frames only
        let buf = self.buf.get() as *mut u8;
        for (i, &b) in data[..n].iter().enumerate() {
            // SAFETY: the reader never touches [tail+len, tail+RING_SIZE).
            unsafe { *buf.add((head + i) % RING_SIZE) = b };
        }
        self.head.store(head.wrapping_add(n), Release);
        n
    }

    /// Reader side.
    pub fn pop(&self, out: &mut [u8]) -> usize {
        let tail = self.tail.load(Relaxed);
        let head = self.head.load(Acquire);
        let n = head.wrapping_sub(tail).min(out.len()) & !3;
        let buf = self.buf.get() as *const u8;
        for (i, o) in out[..n].iter_mut().enumerate() {
            *o = unsafe { *buf.add((tail + i) % RING_SIZE) };
        }
        self.tail.store(tail.wrapping_add(n), Release);
        n
    }

    /// Reader side only (the audio thread): drop everything buffered.
    fn clear(&self) {
        self.tail.store(self.head.load(Acquire), Release);
    }
}

pub static RING: Ring = Ring::new();

/// Shared audio settings and counters.
pub struct Shared {
    pub sample_rate: AtomicU32,
    pub stereo: AtomicBool,
    pub streaming: AtomicBool,
    /// Gain as a Q15 multiplier (32768 = 0 dB).
    pub gain_q15: AtomicI32,
    pub tone: AtomicBool,
    /// Set by the app when a new stream starts; the audio thread empties the ring.
    pub flush: AtomicBool,
    pub overruns: AtomicU32,
    pub underruns: AtomicU32,
    /// Stereo frames handed to the I2S driver (music and test tone): rises while the
    /// kit is feeding the DAC.
    pub frames_out: AtomicU32,
    pub i2s_errors: AtomicU32,
}

pub static SHARED: Shared = Shared {
    sample_rate: AtomicU32::new(44_100),
    stereo: AtomicBool::new(true),
    streaming: AtomicBool::new(false),
    gain_q15: AtomicI32::new(23_198), // -3 dB until settings are loaded
    tone: AtomicBool::new(false),
    flush: AtomicBool::new(false),
    overruns: AtomicU32::new(0),
    underruns: AtomicU32::new(0),
    frames_out: AtomicU32::new(0),
    i2s_errors: AtomicU32::new(0),
};

/// Set the output level from the gain trim (`gain` command, -40..0 dB) and the
/// phone's absolute volume (0..=127).
///
/// The phone's steps are linear in 0..127 (Android: step × 127 / steps), so the
/// curve is 40·log10(v/127): 64 → -12 dB, 32 → -24 dB, 8 → -48 dB, 0 → mute. A phone
/// without absolute volume never sends one and stays at 127, i.e. 0 dB, as before.
pub fn set_levels(trim_db: i8, volume: u8) {
    let v = volume.min(127);
    let q = if v == 0 {
        0
    } else {
        let vol_db = 40.0 * (v as f32 / 127.0).log10();
        (10f32.powf((trim_db as f32 + vol_db) / 20.0) * 32768.0) as i32
    };
    SHARED.gain_q15.store(q.clamp(0, 32768), Relaxed);
}

/// Volume 0..=127 as the percentage shown on the display and the web page.
pub fn volume_percent(volume: u8) -> u8 {
    ((volume.min(127) as u32 * 100 + 63) / 127) as u8
}

/// Percentage (web page, console) to the phone's 0..=127 scale.
pub fn volume_from_percent(p: u8) -> u8 {
    ((p.min(100) as u32 * 127 + 50) / 100) as u8
}

/// Called from the A2DP data callback.
pub fn on_pcm(data: &[u8]) {
    let n = RING.push(data);
    if n < data.len() {
        SHARED.overruns.fetch_add(1, Relaxed);
    }
}

fn std_config(rate: u32) -> StdConfig {
    StdConfig::new(
        ChannelConfig::default().auto_clear(true),
        StdClkConfig::from_sample_rate_hz(rate),
        StdSlotConfig::philips_slot_default(DataBitWidth::Bits16, SlotMode::Stereo),
        StdGpioConfig::default(),
    )
}

pub fn new_driver(
    i2s: impl esp_idf_svc::hal::i2s::I2s + 'static,
    bclk: impl esp_idf_svc::hal::gpio::InputPin + esp_idf_svc::hal::gpio::OutputPin + 'static,
    dout: impl esp_idf_svc::hal::gpio::OutputPin + 'static,
    ws: impl esp_idf_svc::hal::gpio::InputPin + esp_idf_svc::hal::gpio::OutputPin + 'static,
) -> anyhow::Result<I2sDriver<'static, I2sTx>> {
    let cfg = std_config(SHARED.sample_rate.load(Relaxed));
    let mut drv = I2sDriver::<I2sTx>::new_std_tx(
        i2s,
        &cfg,
        bclk,
        dout,
        esp_idf_svc::hal::gpio::AnyIOPin::none(),
        ws,
    )?;
    drv.tx_enable()?;
    Ok(drv)
}

const CHUNK: usize = 2048; // 512 stereo frames
const PREFILL: usize = RING_SIZE / 4;

/// The audio thread body. Never returns.
pub fn run(mut i2s: I2sDriver<'static, I2sTx>) -> ! {
    let timeout = TickType::new_millis(200).ticks();
    let mut rate = SHARED.sample_rate.load(Relaxed);
    let mut buf = [0u8; CHUNK];
    let mut wide = [0u8; CHUNK * 2];
    let mut waiting_prefill = true;
    let mut phase = 0f32;

    loop {
        let want = SHARED.sample_rate.load(Relaxed);
        if want != rate {
            match i2s.tx_reconfigure_std(&std_config(want)) {
                Ok(()) => info!("I2S now at {want} Hz"),
                Err(e) => warn!("I2S reconfigure to {want} Hz failed: {e}"),
            }
            rate = want;
        }

        if SHARED.flush.swap(false, Relaxed) {
            RING.clear();
            waiting_prefill = true;
        }

        if SHARED.tone.load(Relaxed) {
            // 1 kHz, -12 dBFS, both channels: bring-up step 6.
            let step = 2.0 * core::f32::consts::PI * 1000.0 / rate as f32;
            for f in buf.chunks_exact_mut(4) {
                let s = (phase.sin() * 8192.0) as i16;
                phase += step;
                if phase > 2.0 * core::f32::consts::PI {
                    phase -= 2.0 * core::f32::consts::PI;
                }
                let le = s.to_le_bytes();
                f.copy_from_slice(&[le[0], le[1], le[0], le[1]]);
            }
            write(&mut i2s, &buf, timeout);
            SHARED.frames_out.fetch_add((buf.len() / 4) as u32, Relaxed);
            continue;
        }

        if waiting_prefill {
            if RING.len() < PREFILL {
                // Silence keeps I2S paced while the ring fills (or while paused).
                buf.fill(0);
                write(&mut i2s, &buf[..512], timeout);
                continue;
            }
            waiting_prefill = false;
        }

        let stereo = SHARED.stereo.load(Relaxed);
        let take = if stereo { CHUNK } else { CHUNK / 2 };
        let n = RING.pop(&mut buf[..take]);
        if n == 0 {
            if SHARED.streaming.load(Relaxed) {
                SHARED.underruns.fetch_add(1, Relaxed);
            }
            waiting_prefill = true;
            continue;
        }

        apply_gain(&mut buf[..n], SHARED.gain_q15.load(Relaxed));
        if stereo {
            write(&mut i2s, &buf[..n], timeout);
            SHARED.frames_out.fetch_add((n / 4) as u32, Relaxed);
        } else {
            // Mono SBC: duplicate each sample to both channels.
            for (i, s) in buf[..n].chunks_exact(2).enumerate() {
                wide[i * 4..i * 4 + 2].copy_from_slice(s);
                wide[i * 4 + 2..i * 4 + 4].copy_from_slice(s);
            }
            write(&mut i2s, &wide[..n * 2], timeout);
            SHARED.frames_out.fetch_add((n / 2) as u32, Relaxed);
        }
    }
}

fn write(i2s: &mut I2sDriver<'static, I2sTx>, data: &[u8], timeout: u32) {
    if let Err(e) = i2s.write_all(data, timeout) {
        SHARED.i2s_errors.fetch_add(1, Relaxed);
        warn!("I2S write: {e}");
        std::thread::sleep(Duration::from_millis(10));
    }
}

fn apply_gain(buf: &mut [u8], q15: i32) {
    if q15 >= 32768 {
        return;
    }
    for s in buf.chunks_exact_mut(2) {
        let v = i16::from_le_bytes([s[0], s[1]]) as i32;
        let out = ((v * q15) >> 15) as i16;
        s.copy_from_slice(&out.to_le_bytes());
    }
}
