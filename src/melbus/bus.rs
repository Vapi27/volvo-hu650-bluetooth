//! The three Melbus lines, as seen through the BSS138 level shifter.
//!
//! All three are open drain on both sides: we pull a line low or let it go, never
//! drive it high (wiring v0.1, section 03). The shifter's own 10 kΩ pull-ups hold
//! the 3.3 V side high. Reads and writes go straight to the GPIO registers: the
//! HU's clock has a 7 µs low phase and a driver call costs more than that.

use core::arch::asm;
use core::ptr::{read_volatile, write_volatile};

use esp_idf_svc::sys::{self, esp, EspError};

/// GPIO numbers (wiring v0.1, section 09).
pub const CLK: u32 = 18;
pub const DATA: u32 = 19;
pub const BUSY: u32 = 21;

// ESP32 GPIO matrix registers (IDF v5.2.3 soc/esp32/include/soc/gpio_reg.h,
// DR_REG_GPIO_BASE = 0x3ff44000).
const GPIO_OUT_W1TS: *mut u32 = 0x3FF4_4008 as *mut u32;
const GPIO_OUT_W1TC: *mut u32 = 0x3FF4_400C as *mut u32;
const GPIO_IN: *const u32 = 0x3FF4_403C as *const u32;

pub const CYCLES_PER_US: u32 = sys::CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;

/// Configure the three lines as open-drain I/O, released.
///
/// The output latch is set high BEFORE the outputs are enabled: the reset value
/// of the latch is 0, and enabling first would pull every line low for a moment,
/// which the HU could take for a master request or a bit.
pub fn init() -> Result<(), EspError> {
    release(CLK);
    release(DATA);
    release(BUSY);
    let conf = sys::gpio_config_t {
        pin_bit_mask: (1u64 << CLK) | (1u64 << DATA) | (1u64 << BUSY),
        mode: sys::gpio_mode_t_GPIO_MODE_INPUT_OUTPUT_OD,
        pull_up_en: sys::gpio_pullup_t_GPIO_PULLUP_DISABLE,
        pull_down_en: sys::gpio_pulldown_t_GPIO_PULLDOWN_DISABLE,
        intr_type: sys::gpio_int_type_t_GPIO_INTR_DISABLE,
        ..Default::default()
    };
    esp!(unsafe { sys::gpio_config(&conf) })?;
    release(CLK);
    release(DATA);
    release(BUSY);
    Ok(())
}

#[inline(always)]
pub fn read() -> u32 {
    unsafe { read_volatile(GPIO_IN) }
}

#[inline(always)]
pub fn is_high(snapshot: u32, pin: u32) -> bool {
    snapshot & (1 << pin) != 0
}

#[inline(always)]
pub fn busy_high() -> bool {
    is_high(read(), BUSY)
}

#[inline(always)]
pub fn drive_low(pin: u32) {
    unsafe { write_volatile(GPIO_OUT_W1TC, 1 << pin) }
}

#[inline(always)]
pub fn release(pin: u32) {
    unsafe { write_volatile(GPIO_OUT_W1TS, 1 << pin) }
}

#[inline(always)]
pub fn set(pin: u32, high: bool) {
    if high {
        release(pin)
    } else {
        drive_low(pin)
    }
}

/// CPU cycle counter (wraps every ~17.9 s at 240 MHz; use wrapping_sub).
#[inline(always)]
pub fn ccount() -> u32 {
    let c: u32;
    unsafe { asm!("rsr.ccount {0}", out(reg) c, options(nomem, nostack)) };
    c
}

#[inline(always)]
pub fn delay_us(us: u32) {
    let start = ccount();
    let n = us * CYCLES_PER_US;
    while ccount().wrapping_sub(start) < n {}
}

/// Mask interrupts up to level 3 on this core; returns the previous PS.
/// The Bluetooth controller's level-4 interrupt lives on core 0, not here.
#[inline(always)]
pub fn irq_off() -> u32 {
    let ps: u32;
    unsafe { asm!("rsil {0}, 3", out(reg) ps, options(nostack)) };
    ps
}

#[inline(always)]
pub fn irq_restore(ps: u32) {
    unsafe { asm!("wsr.ps {0}", "rsync", in(reg) ps, options(nostack)) };
}

/// Why a bus transfer stopped.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum End {
    /// BUSY went high: the HU ended the message. The normal way out.
    BusyHigh,
    /// No clock edge within the timeout.
    Timeout,
}

/// Wait until CLK is at `level`, returning the register snapshot that showed it
/// (so the caller samples DATA from the very same read). Fails when BUSY goes high
/// or nothing happens for `timeout_us`.
#[inline(always)]
fn wait_clk(level: bool, timeout_us: u32) -> Result<u32, End> {
    let start = ccount();
    let limit = timeout_us * CYCLES_PER_US;
    loop {
        let v = read();
        if is_high(v, CLK) == level {
            return Ok(v);
        }
        if is_high(v, BUSY) {
            return Err(End::BusyHigh);
        }
        if ccount().wrapping_sub(start) > limit {
            return Err(End::Timeout);
        }
    }
}

/// Clock in one byte from the HU, MSB first, sampled on the rising edge (L1154-1176).
#[link_section = ".iram1.melbus_recv"]
#[inline(never)]
pub fn recv_byte(first_edge_timeout_us: u32) -> Result<u8, End> {
    let mut b = 0u8;
    for i in 0..8 {
        wait_clk(false, if i == 0 { first_edge_timeout_us } else { 500 })?;
        let v = wait_clk(true, 500)?;
        b = (b << 1) | is_high(v, DATA) as u8;
    }
    Ok(b)
}

/// Answer one byte in the clock burst the HU generates (SendByteToMelbus, L1072-1105):
/// set each bit while the clock is low, the HU reads it on the rising edge, keep the
/// last bit 20 µs, then release DATA. DATA is always released on the way out: two
/// transmissions with DATA low make the HU think we want the bus.
#[link_section = ".iram1.melbus_send"]
#[inline(never)]
pub fn send_byte(x: u8) -> Result<(), End> {
    let r = (|| {
        for i in (0..8).rev() {
            wait_clk(false, if i == 7 { 5_000 } else { 500 })?;
            set(DATA, (x >> i) & 1 != 0);
            wait_clk(true, 500)?;
        }
        delay_us(20);
        Ok(())
    })();
    release(DATA);
    r
}

/// Send a text frame with our own clock, after the HU handed us the bus
/// (SendText + SendByteToMelbus2, L1108-1132 and L1179-1222): 700 µs before each
/// byte, then per bit 7 µs high, clock low, data, 5 µs, clock high.
#[link_section = ".iram1.melbus_master"]
#[inline(never)]
pub fn master_send(frame: &[u8]) {
    release(DATA);
    release(CLK);
    for &x in frame {
        delay_us(700);
        for i in (0..8).rev() {
            delay_us(7);
            drive_low(CLK);
            set(DATA, (x >> i) & 1 != 0);
            delay_us(5);
            release(CLK);
        }
        delay_us(20);
    }
    release(DATA);
    release(CLK);
}
