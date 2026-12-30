//! Sends the steps with timer 15, one interrupt per step.
//!
//! The pulse is the last part of each timer period, so a step has been sent exactly when the
//! timer starts over. Then the interrupt counts it, and stops the timer if it was the last one.

use core::sync::atomic::{AtomicBool, AtomicI32, Ordering::Relaxed};

use embassy_stm32::pac::{self, interrupt, timer::vals};
use sposcillate_logic::motion::Order;

/// The timer counts at 6 MHz.
const TICKS_PER_SECOND: u32 = 6_000_000;
/// 5 µs. The old driver needs at least 2.5 µs.
const PULSE: u32 = 30;

static POSITION: AtomicI32 = AtomicI32::new(0);
static STOP_AT: AtomicI32 = AtomicI32::new(0);
static STOP_ARMED: AtomicBool = AtomicBool::new(false);
static UP: AtomicBool = AtomicBool::new(true);

const TIMER: pac::timer::TimGp16 = unsafe { pac::timer::TimGp16::from_ptr(pac::TIM15.as_ptr()) };

/// The step pin must already be set to alternate function 0, and the timer have its clock.
pub fn start() {
    TIMER.psc().write_value(7);
    TIMER.arr().write(|w| w.set_arr(u16::MAX));
    TIMER.ccmr_output(0).modify(|w| {
        w.set_ocm(0, vals::Ocm::PWM_MODE2);
        w.set_ocpe(0, true);
    });
    TIMER.ccer().modify(|w| w.set_cce(0, true));
    pac::TIM15.bdtr().modify(|w| w.set_moe(true));
    TIMER.cr1().modify(|w| {
        w.set_arpe(true);
        w.set_urs(vals::Urs::COUNTER_ONLY);
    });
    TIMER.dier().modify(|w| w.set_uie(true));
    unsafe { cortex_m::peripheral::NVIC::unmask(pac::Interrupt::TIM15) };
}

pub fn position() -> i32 {
    POSITION.load(Relaxed)
}

/// Only at a standstill.
pub fn set_position(steps: i32) {
    POSITION.store(steps, Relaxed);
}

pub fn is_running() -> bool {
    TIMER.cr1().read().cen()
}

pub fn stop() {
    cortex_m::interrupt::free(|_| {
        // A pulse that has begun is a step: let it end, so that it is counted.
        while is_running() && pac::GPIOA.idr().read().idr(2) == pac::gpio::vals::Idr::HIGH {}
        TIMER.cr1().modify(|w| w.set_cen(false));
        TIMER.cnt().write(|w| w.set_cnt(0));
    });
}

/// The direction pin must be right already, and only change while the timer stands still.
pub fn run(order: Order) {
    let period = (TICKS_PER_SECOND / order.steps_per_second.max(1)).clamp(4 * PULSE, 0xFFFF);
    cortex_m::interrupt::free(|_| {
        UP.store(order.up, Relaxed);
        STOP_ARMED.store(order.stop_at.is_some(), Relaxed);
        if let Some(target) = order.stop_at {
            STOP_AT.store(target, Relaxed);
            // The last step may have been sent since the order was worked out.
            if POSITION.load(Relaxed) == target {
                TIMER.cr1().modify(|w| w.set_cen(false));
                TIMER.cnt().write(|w| w.set_cnt(0));
                return;
            }
        }
        // Each takes effect when the next period starts. If one starts in between, the pulse must
        // still be long enough, so the longer distance between the two comes first.
        // Holding both back with UDIS would lose the interrupt for a step.
        let write_pulse = || TIMER.ccr(0).write(|w| w.set_ccr((period - PULSE) as u16));
        if period < u32::from(TIMER.arr().read().arr()) + 1 {
            write_pulse();
            TIMER.arr().write(|w| w.set_arr(period as u16 - 1));
        } else {
            TIMER.arr().write(|w| w.set_arr(period as u16 - 1));
            write_pulse();
        }
        if !TIMER.cr1().read().cen() {
            TIMER.egr().write(|w| w.set_ug(true));
            TIMER.cr1().modify(|w| w.set_cen(true));
        }
    });
}

#[interrupt]
fn TIM15() {
    TIMER.sr().write(|w| {
        w.0 = !0;
        w.set_uif(false);
    });
    let position = POSITION.load(Relaxed) + if UP.load(Relaxed) { 1 } else { -1 };
    POSITION.store(position, Relaxed);
    if STOP_ARMED.load(Relaxed) && position == STOP_AT.load(Relaxed) {
        TIMER.cr1().modify(|w| w.set_cen(false));
    }
}
