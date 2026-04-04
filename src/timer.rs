//! Millisecond and microsecond timing for AVR.
//!
//! Uses Timer0 in CTC mode with a prescaler of 64 and overflow at 250 counts,
//! giving exactly 1ms per interrupt at 16MHz. Sub-millisecond resolution
//! (4µs per TCNT0 tick) is available via `micros()`.
//!
//! Based on: https://blog.rahix.de/005-avr-hal-millis/

use core::cell::{Cell, OnceCell};

use crate::debug;

// ---------------------------------------------------------------------------
// Timestamp types
// ---------------------------------------------------------------------------

/// A millisecond timestamp. Wraps every ~49.7 days.
#[repr(transparent)]
#[derive(Clone, Copy, Default)]
pub struct Millis(u32);

impl Millis {
    /// Wrapping elapsed time in milliseconds since `earlier`.
    ///
    /// Correct even if the internal counter has wrapped once, as long as
    /// the true elapsed time is less than ~49.7 days.
    #[inline]
    pub fn elapsed_since(self, earlier: Self) -> u32 {
        self.0.wrapping_sub(earlier.0)
    }
}

/// A microsecond timestamp. Wraps every ~71.6 minutes.
#[repr(transparent)]
#[derive(Clone, Copy, Default)]
pub struct Micros(u32);

impl Micros {
    /// Wrapping elapsed time in microseconds since `earlier`.
    ///
    /// Correct even if the internal counter has wrapped once, as long as
    /// the true elapsed time is less than ~71.6 minutes.
    #[inline]
    pub fn elapsed_since(self, earlier: Self) -> u32 {
        self.0.wrapping_sub(earlier.0)
    }
}

// ---------------------------------------------------------------------------
// Global state (shared with the ISR)
// ---------------------------------------------------------------------------

/// Millisecond counter, incremented by the Timer0 compare-match ISR.
static COUNTER: avr_device::interrupt::Mutex<Cell<u32>> =
    avr_device::interrupt::Mutex::new(Cell::new(0));

/// Handle to the Timer0 peripheral so `micros()` can read TCNT0.
static TIMER: avr_device::interrupt::Mutex<OnceCell<arduino_hal::pac::TC0>> =
    avr_device::interrupt::Mutex::new(OnceCell::new());

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Configure Timer0 for 1ms CTC interrupts and store the peripheral handle.
///
/// Must be called before `millis()` / `micros()` and before global interrupts
/// are enabled.
pub fn init(tc0: arduino_hal::pac::TC0) {
    // CTC mode: clear timer on compare match with OCR0A
    tc0.tccr0a.write(|w| w.wgm0().ctc());
    // Compare value: 250 counts × 4µs/count = 1000µs = 1ms
    tc0.ocr0a.write(|w| w.bits(250));
    // Prescaler /64  →  16 MHz / 64 = 250 kHz  →  4µs per tick
    tc0.tccr0b.write(|w| w.cs0().prescale_64());
    // Enable the compare-match A interrupt
    tc0.timsk0.write(|w| w.ocie0a().set_bit());

    avr_device::interrupt::free(|cs| {
        COUNTER.borrow(cs).set(0);
        TIMER.borrow(cs).get_or_init(|| tc0);
    });
}

/// Current time in whole milliseconds since `init()`.
#[inline]
pub fn millis() -> Millis {
    Millis(avr_device::interrupt::free(|cs| COUNTER.borrow(cs).get()))
}

/// Current time in microseconds since `init()` (4µs resolution).
///
/// Combines the millisecond counter with the current TCNT0 value to
/// provide sub-millisecond precision.
pub fn micros() -> Micros {
    Micros(avr_device::interrupt::free(|cs| {
        let ms = COUNTER.borrow(cs).get();
        let sub_ms_ticks: u8 = match TIMER.borrow(cs).get() {
            Some(tc) => tc.tcnt0.read().bits(),
            None => {
                debug::debug("timer not initialized", "");
                0
            }
        };
        // ms × 1000  →  microseconds from the whole-millisecond part
        // ticks × 4  →  microseconds within the current millisecond
        ms.wrapping_mul(1000).wrapping_add(sub_ms_ticks as u32 * 4)
    }))
}

// ---------------------------------------------------------------------------
// ISR helper (called from the TIMER0_COMPA interrupt vector in main.rs)
// ---------------------------------------------------------------------------

/// Increment the millisecond counter. Must be called from the Timer0
/// compare-match ISR and nowhere else.
#[inline(always)]
pub fn interrupt() {
    avr_device::interrupt::free(|cs| {
        let cell = COUNTER.borrow(cs);
        cell.set(cell.get().wrapping_add(1));
    });
}
