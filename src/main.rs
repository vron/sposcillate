//! Spindle oscillation controller — main entry point.
//!
//! Sets up all hardware peripherals and runs a clean six-step main loop:
//!
//!   1. Check hard limits (debounced, irrecoverable)
//!   2. Process button input
//!   3. Update oscillation state
//!   4. Check soft limits
//!   5. Drive stepper motor
//!   6. Update display

#![no_std]
#![no_main]
#![feature(abi_avr_interrupt)]

mod buttons;
mod debug;
mod machine;
mod screen;
mod stepper;
mod timer;

use buttons::Buttons;
use machine::Machine;
use screen::Screen;
use stepper::Stepper;

use panic_halt as _;

// ---------------------------------------------------------------------------
// Stepper motor configuration (derived from machine constants)
// ---------------------------------------------------------------------------

const MAX_SPEED: i32 = machine::MAX_SPEED;
const MAX_ACCEL: i32 = MAX_SPEED * 2;
const PULSE_US: u32 = 6;
const POSITION_TOL: i32 = machine::STEPS_PER_MM / 200; // ~0.005 mm

// ---------------------------------------------------------------------------
// Display update interval (ms)
// ---------------------------------------------------------------------------

/// How often the 4-digit LED display is refreshed.  Updating too frequently
/// wastes CPU time on bit-banged I²C; too rarely makes the readout feel
/// sluggish.  200 ms is a good compromise.
const DISPLAY_INTERVAL_MS: u32 = 200;

// ---------------------------------------------------------------------------
// Hard-limit debounce
// ---------------------------------------------------------------------------

/// Number of consecutive active reads required before a hard limit is
/// considered truly triggered.  Prevents a single noisy sample from
/// permanently locking the machine.
const HARD_LIMIT_THRESHOLD: u8 = 3;

// ---------------------------------------------------------------------------
// Timer0 compare-match ISR  (increments the millisecond counter)
// ---------------------------------------------------------------------------

#[avr_device::interrupt(atmega328p)]
fn TIMER0_COMPA() {
    timer::interrupt();
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

#[arduino_hal::entry]
fn main() -> ! {
    let dp = arduino_hal::Peripherals::take().unwrap();
    let pins = arduino_hal::pins!(dp);

    // -- Debug serial -------------------------------------------------------
    debug::init(arduino_hal::default_serial!(dp, pins, 57600));

    // -- Timer (must be initialised before anything that reads time) ---------
    timer::init(dp.TC0);
    unsafe { avr_device::interrupt::enable() };

    // -- Soft-limit switches ------------------------------------------------
    //
    // Active-HIGH: the sensor drives the pin HIGH when the limit is reached.
    // Pull-ups ensure a disconnected sensor reads HIGH (= limit active),
    // which is fail-safe (restricts motion rather than allowing it).
    //
    // If your sensors are active-LOW, change the `is_high()` calls in step 4
    // below to `is_low()`.
    let soft_lower = pins.a3.into_pull_up_input();
    let soft_upper = pins.a2.into_pull_up_input();

    // -- Hard-limit switches ------------------------------------------------
    //
    // Active-LOW: the sensor pulls the pin to GND when the limit is reached.
    // Internal pull-ups keep the pin HIGH while the sensor is idle.
    let hard_low = pins.a1.into_pull_up_input();
    let hard_high = pins.a0.into_pull_up_input();

    // -- Buttons (active-HIGH in our hardware) ------------------------------
    //
    // Timing constants:  5 ms read interval / 10 ms debounce / 500 ms press
    let mut buttons: Buttons<_, _, _, _, 5, 10, 500> = Buttons::new(
        pins.d9.into_pull_up_input(),  // BTN_UP        (0)
        pins.d10.into_pull_up_input(), // BTN_DOWN      (1)
        pins.d11.into_pull_up_input(), // BTN_START_STOP(2)
        pins.d12.into_pull_up_input(), // BTN_OPTION    (3)
    );

    // -- Stepper motor (enable / direction / step) --------------------------
    let mut stepper: Stepper<_, _, MAX_SPEED, MAX_ACCEL, PULSE_US, POSITION_TOL> = Stepper::new(
        pins.d6.into_output(), // enable  (active-LOW)
        pins.d7.into_output(), // direction
        pins.d8.into_output(), // step
    );

    // -- 4-digit TM1637 LED display (bit-banged via CLK + DIO) --------------
    let mut screen = Screen::new(
        pins.a5.into_output(), // CLK
        pins.a4.into_output(), // DIO
    );

    // -- State machine ------------------------------------------------------
    let mut machine = Machine::new();

    // -- Per-loop bookkeeping -----------------------------------------------
    let mut hard_low_count: u8 = 0;
    let mut hard_high_count: u8 = 0;
    let mut last_display = timer::millis();

    debug::debug("sposcillate started", "");

    // =======================================================================
    //  Main loop
    // =======================================================================
    loop {
        let now_ms = timer::millis();
        let now_us = timer::micros();

        // ── 1. Hard limits (debounced, irrecoverable) ─────────────────────
        //
        // Require HARD_LIMIT_THRESHOLD consecutive active reads to trigger.
        // Once triggered, the stepper is force-stopped, the display shows
        // "LOC", and the machine halts until power-cycled.
        hard_low_count = if hard_low.is_low() {
            hard_low_count.saturating_add(1)
        } else {
            0
        };
        hard_high_count = if hard_high.is_low() {
            hard_high_count.saturating_add(1)
        } else {
            0
        };

        if hard_low_count >= HARD_LIMIT_THRESHOLD
            || hard_high_count >= HARD_LIMIT_THRESHOLD
        {
            stepper.force_stop();
            screen.show_str("LOC ");
            debug::debug("LOCKED: hard limit", "");
            loop {
                arduino_hal::delay_ms(100);
            }
        }

        // ── 2. Process button input ───────────────────────────────────────
        //
        // `begin_iteration` clears the per-iteration velocity override and
        // snapshots `target_pos = pos` if we were in velocity mode, so the
        // stepper stops in place when the button is released.
        machine.begin_iteration();

        for event in buttons.poll(now_ms) {
            machine.handle_event(event);
        }

        // ── 3. Update oscillation state ───────────────────────────────────
        //
        // Sets `target_vel` for the current oscillation direction, and
        // reverses direction when an endpoint is reached.
        machine.update_oscillation();

        // ── 4. Check soft limits ──────────────────────────────────────────
        //
        // Constrains motion away from an active soft limit and calibrates
        // the zero position at the lower limit.  Both limits active at
        // once is treated as a wiring fault → lock.
        let soft_lower_active = soft_lower.is_high();
        let soft_upper_active = soft_upper.is_high();

        if machine
            .check_soft_limits(soft_lower_active, soft_upper_active)
            .is_err()
        {
            stepper.force_stop();
            screen.show_str("LOC ");
            debug::debug("LOCKED: both soft limits", "");
            loop {
                arduino_hal::delay_ms(100);
            }
        }

        // ── 5. Drive stepper ──────────────────────────────────────────────
        //
        // Translate the machine's high-level command (GoTo / Velocity / Stop)
        // into acceleration-limited step pulses.
        //
        // Re-read timestamps here so that any time spent on the display
        // update (bit-banged I²C, step 6) in the *previous* iteration is
        // not included in the acceleration / step-timing dt.
        let now_ms = timer::millis();
        let now_us = timer::micros();
        stepper.set_command(machine.stepper_command());
        let pos = stepper.update(now_ms, now_us);
        machine.update_position(pos);

        // ── 6. Update display (throttled) ─────────────────────────────────
        //
        // Show the current position in whole millimetres, relative to the
        // user's home offset.  Throttled to avoid spending too much time
        // on bit-banged TM1637 communication.
        if now_ms.elapsed_since(last_display) >= DISPLAY_INTERVAL_MS {
            screen.show_position(machine.display_position(), machine::STEPS_PER_MM);
            last_display = now_ms;
        }
    }
}
