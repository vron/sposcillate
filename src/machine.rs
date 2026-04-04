//! Core state machine and business logic for the spindle oscillation controller.
//!
//! This module is intentionally independent of any hardware types — it
//! communicates with the rest of the system only through plain values
//! ([`ButtonEvent`], [`Command`], [`LockReason`], positions as `i32`, etc.).
//! This makes it straightforward to review, test, and reason about.

use crate::buttons::{ButtonEvent, ButtonId, Modifiers};
use crate::stepper::Command;

// ---------------------------------------------------------------------------
// Button assignments (must match the physical wiring order in main.rs)
// ---------------------------------------------------------------------------

pub const BTN_UP: ButtonId = 0;
pub const BTN_DOWN: ButtonId = 1;
pub const BTN_START_STOP: ButtonId = 2;
pub const BTN_OPTION: ButtonId = 3;

// ---------------------------------------------------------------------------
// Physical / tuning constants
// ---------------------------------------------------------------------------

/// Steps the stepper motor must make per millimetre of spindle travel.
pub const STEPS_PER_MM: i32 = 800;

/// A "large" manual step — 1 mm.
pub const LARGE_STEP: i32 = STEPS_PER_MM;

/// A "small" manual step (with OPTION held) — 0.1 mm.
pub const SMALL_STEP: i32 = STEPS_PER_MM / 10;

/// Maximum spindle velocity in steps/s (3 mm/s).
pub const MAX_SPEED: i32 = STEPS_PER_MM * 3;

/// Default oscillation velocity in steps/s (2 mm/s).
pub const BASE_OSC_SPEED: i32 = STEPS_PER_MM * 2;

/// Minimum distance between oscillation endpoints (5 mm).
pub const MIN_OSC_RANGE: i32 = STEPS_PER_MM * 5;

/// How far each click adjusts an oscillation endpoint (5 mm).
pub const OSC_ADJUST: i32 = STEPS_PER_MM * 5;

/// Practical upper bound on position to prevent overflow in arithmetic.
pub const MAX_POSITION: i32 = i32::MAX / 2;

// ---------------------------------------------------------------------------
// State types
// ---------------------------------------------------------------------------

/// The two operating modes of the machine.  Note that there is no `Locked`
/// variant — locking is a terminal event handled in the main loop, not a
/// state that the machine transitions through.
#[derive(PartialEq, Eq, Clone, Copy)]
pub enum State {
    /// Spindle moves only in response to button input.
    Manual,
    /// Spindle oscillates between two endpoints automatically.
    Oscillating(Direction),
}

#[derive(PartialEq, Eq, Clone, Copy)]
pub enum Direction {
    Up,
    Down,
}

/// Reason the machine should be locked (hard stop, display "LOC", require
/// power-cycle).
#[allow(dead_code)]
pub enum LockReason {
    HardLimitLow,
    HardLimitHigh,
    BothSoftLimits,
}

// ---------------------------------------------------------------------------
// Machine
// ---------------------------------------------------------------------------

pub struct Machine {
    state: State,

    /// Current position in steps, synced from the stepper each iteration.
    pos: i32,

    /// Target position for position-mode moves (ignored while `target_vel`
    /// is `Some`).
    target_pos: i32,

    /// If `Some`, the stepper should be driven at this velocity instead of
    /// seeking `target_pos`.  Set by press-and-hold or oscillation, cleared
    /// at the start of each iteration by [`begin_iteration`].
    target_vel: Option<i32>,

    /// User-saved "bookmark" position.
    saved_pos: i32,

    /// Offset applied before displaying the position so the user can define
    /// a project-specific zero.  Set with START/STOP + OPTION.
    home_offset: i32,

    /// Lower and upper oscillation endpoints in steps.
    osc_endpoints: (i32, i32),

    /// Current oscillation speed in steps/s.
    osc_speed: i32,

    /// `true` after a bare OPTION click — the *next* click is the second
    /// half of a two-key chord (e.g. OPTION → UP = "go to saved position").
    chord_pending: bool,

    /// Tracks whether we were at the lower soft limit on the *previous*
    /// iteration (used to calibrate only once per contact).
    last_was_lower: bool,
}

impl Machine {
    pub fn new() -> Self {
        Self {
            state: State::Manual,
            pos: 0,
            target_pos: 0,
            target_vel: None,
            saved_pos: 0,
            home_offset: 0,
            osc_endpoints: (0, 25 * STEPS_PER_MM),
            osc_speed: BASE_OSC_SPEED,
            chord_pending: false,
            last_was_lower: false,
        }
    }

    // =======================================================================
    // Per-iteration bookkeeping
    // =======================================================================

    /// Call at the very start of each main-loop iteration, *before*
    /// processing button events.
    ///
    /// If the previous iteration was in velocity mode (press-and-hold or
    /// oscillation), this snapshots `target_pos = pos` so that when velocity
    /// mode ends the stepper stops in place rather than seeking a stale
    /// position.
    pub fn begin_iteration(&mut self) {
        if self.target_vel.is_some() {
            self.target_pos = self.pos;
        }
        self.target_vel = None;
    }

    /// Feed back the stepper's reported position.  Call once per iteration
    /// after `stepper.update()`.
    pub fn update_position(&mut self, pos: i32) {
        self.pos = pos;
    }

    // =======================================================================
    // Queries
    // =======================================================================

    /// The command that should be sent to the stepper this iteration.
    pub fn stepper_command(&self) -> Command {
        match self.target_vel {
            Some(v) => Command::Velocity(v),
            None => Command::GoTo(self.target_pos),
        }
    }

    /// Position in steps relative to the user's home offset, for display.
    pub fn display_position(&self) -> i32 {
        self.pos - self.home_offset
    }

    /// The current operating state (for display or debug purposes).
    #[allow(dead_code)]
    pub fn state(&self) -> State {
        self.state
    }

    // =======================================================================
    // Button handling
    // =======================================================================

    /// Process a single button event.
    pub fn handle_event(&mut self, event: &ButtonEvent) {
        match event {
            ButtonEvent::Click { btn, mods } => self.handle_click(*btn, mods),
            ButtonEvent::Press { btn, mods, .. } => self.handle_press(*btn, mods),
        }
    }

    fn handle_click(&mut self, btn: ButtonId, mods: &Modifiers) {
        // Consume the chord flag so it only applies to this one event.
        let chord = self.chord_pending;
        self.chord_pending = false;

        match self.state {
            State::Manual => self.click_manual(btn, mods, chord),
            State::Oscillating(_) => self.click_oscillating(btn, mods),
        }
    }

    fn handle_press(&mut self, btn: ButtonId, mods: &Modifiers) {
        let _ = mods; // modifiers unused for press events currently
        if self.state == State::Manual {
            match btn {
                BTN_UP => self.target_vel = Some(MAX_SPEED),
                BTN_DOWN => self.target_vel = Some(-MAX_SPEED),
                _ => {}
            }
        }
    }

    // -- Manual-mode clicks -------------------------------------------------

    fn click_manual(&mut self, btn: ButtonId, mods: &Modifiers, chord: bool) {
        match btn {
            BTN_UP => self.click_manual_up(mods, chord),
            BTN_DOWN => self.click_manual_down(mods, chord),
            BTN_START_STOP => self.click_manual_start_stop(mods),
            BTN_OPTION => self.click_manual_option(mods),
            _ => {}
        }
    }

    fn click_manual_up(&mut self, mods: &Modifiers, chord: bool) {
        if chord {
            // OPTION → UP: go to saved position, or to top if already above it
            if self.pos >= self.saved_pos {
                self.target_pos = MAX_POSITION;
            } else {
                self.target_pos = self.saved_pos;
            }
        } else if mods.is_held(BTN_DOWN) {
            // UP + DOWN held: save current position
            self.saved_pos = self.pos;
        } else if mods.is_held(BTN_OPTION) {
            // OPTION held + UP: small step
            self.target_pos = self.target_pos.saturating_add(SMALL_STEP).min(MAX_POSITION);
        } else {
            // UP alone: large step
            self.target_pos = self.target_pos.saturating_add(LARGE_STEP).min(MAX_POSITION);
        }
    }

    fn click_manual_down(&mut self, mods: &Modifiers, chord: bool) {
        if chord {
            // OPTION → DOWN: go all the way to the bottom (soft limit will stop it)
            self.target_pos = -MAX_POSITION;
        } else if mods.is_held(BTN_UP) {
            // DOWN + UP held: save current position
            self.saved_pos = self.pos;
        } else if mods.is_held(BTN_OPTION) {
            // OPTION held + DOWN: small step
            self.target_pos = self.target_pos.saturating_sub(SMALL_STEP);
        } else {
            // DOWN alone: large step
            self.target_pos = self.target_pos.saturating_sub(LARGE_STEP);
        }
    }

    fn click_manual_start_stop(&mut self, mods: &Modifiers) {
        if mods.is_held(BTN_OPTION) {
            // START/STOP + OPTION: set current position as custom zero
            self.home_offset = self.pos;
        } else {
            // START/STOP alone: enter oscillation mode
            self.state = State::Oscillating(Direction::Down);
        }
    }

    fn click_manual_option(&mut self, mods: &Modifiers) {
        if mods.none_held() {
            // Bare OPTION click: begin a two-key chord
            self.chord_pending = true;
        } else if mods.is_held(BTN_START_STOP) {
            // OPTION + START/STOP held: set custom zero (same combo, either order)
            self.home_offset = self.pos;
        }
    }

    // -- Oscillating-mode clicks --------------------------------------------

    fn click_oscillating(&mut self, btn: ButtonId, mods: &Modifiers) {
        match btn {
            BTN_UP => self.click_osc_up(mods),
            BTN_DOWN => self.click_osc_down(mods),
            BTN_START_STOP => self.click_osc_start_stop(mods),
            BTN_OPTION => self.click_osc_option(mods),
            _ => {}
        }
    }

    fn click_osc_up(&mut self, mods: &Modifiers) {
        if mods.is_held(BTN_START_STOP) {
            // Increase oscillation speed by 1 mm/s
            self.osc_speed = (self.osc_speed + STEPS_PER_MM).min(MAX_SPEED);
        } else if mods.is_held(BTN_OPTION) {
            // Move the *lower* endpoint up (but keep minimum range)
            self.osc_endpoints.0 = self.osc_endpoints
                .0
                .saturating_add(OSC_ADJUST)
                .min(self.osc_endpoints.1 - MIN_OSC_RANGE);
        } else if mods.none_held() {
            // Move the *upper* endpoint up
            self.osc_endpoints.1 = self.osc_endpoints
                .1
                .saturating_add(OSC_ADJUST)
                .min(MAX_POSITION);
        }
    }

    fn click_osc_down(&mut self, mods: &Modifiers) {
        if mods.is_held(BTN_START_STOP) {
            // Decrease oscillation speed by 1 mm/s (minimum 1 mm/s)
            self.osc_speed = (self.osc_speed - STEPS_PER_MM).max(STEPS_PER_MM);
        } else if mods.is_held(BTN_OPTION) {
            // Move the *lower* endpoint down
            self.osc_endpoints.0 = (self.osc_endpoints.0 - OSC_ADJUST).max(0);
        } else if mods.none_held() {
            // Move the *upper* endpoint down (but keep minimum range)
            self.osc_endpoints.1 = (self.osc_endpoints.1 - OSC_ADJUST)
                .max(self.osc_endpoints.0 + MIN_OSC_RANGE);
        }
    }

    fn click_osc_start_stop(&mut self, mods: &Modifiers) {
        if mods.is_held(BTN_OPTION) {
            // START/STOP + OPTION: set custom zero (works in any mode)
            self.home_offset = self.pos;
        } else {
            // START/STOP alone: return to manual mode, stop in place
            self.state = State::Manual;
            self.target_pos = self.pos;
        }
    }

    fn click_osc_option(&mut self, mods: &Modifiers) {
        if mods.is_held(BTN_START_STOP) {
            // OPTION + START/STOP: set custom zero (either order)
            self.home_offset = self.pos;
        }
    }

    // =======================================================================
    // Oscillation
    // =======================================================================

    /// Update the oscillation direction and set the appropriate target
    /// velocity.  Call once per iteration after processing button events.
    pub fn update_oscillation(&mut self) {
        match self.state {
            State::Oscillating(Direction::Up) => {
                if self.pos >= self.osc_endpoints.1 {
                    // Reached the top — reverse
                    self.state = State::Oscillating(Direction::Down);
                    self.target_vel = Some(-self.osc_speed);
                } else {
                    self.target_vel = Some(self.osc_speed);
                }
            }
            State::Oscillating(Direction::Down) => {
                if self.pos <= self.osc_endpoints.0 {
                    // Reached the bottom — reverse
                    self.state = State::Oscillating(Direction::Up);
                    self.target_vel = Some(self.osc_speed);
                } else {
                    self.target_vel = Some(-self.osc_speed);
                }
            }
            State::Manual => {
                // Nothing to do — target_pos / target_vel are set by button
                // handlers or left at defaults.
            }
        }
    }

    // =======================================================================
    // Soft-limit handling
    // =======================================================================

    /// Check the soft-limit sensors and constrain motion accordingly.
    ///
    /// Returns `Err` if both limits are active simultaneously (a wiring
    /// fault), in which case the caller should lock the machine.
    pub fn check_soft_limits(
        &mut self,
        lower_active: bool,
        upper_active: bool,
    ) -> Result<(), LockReason> {
        // Both active at once is physically impossible — treat as a fault.
        if lower_active && upper_active {
            return Err(LockReason::BothSoftLimits);
        }

        if lower_active {
            self.handle_lower_soft_limit();
        } else {
            self.last_was_lower = false;
        }

        if upper_active {
            self.handle_upper_soft_limit();
        }

        Ok(())
    }

    /// Lower soft limit: calibrate position to zero on first contact, then
    /// prevent any further downward motion.
    fn handle_lower_soft_limit(&mut self) {
        // Calibrate only on the first iteration of contact so that the
        // approach speed doesn't affect the calibration point.
        if !self.last_was_lower {
            let offset = -self.pos;
            self.pos += offset;
            self.target_pos += offset;
            self.saved_pos += offset;
            self.home_offset += offset;
            self.osc_endpoints.0 += offset;
            self.osc_endpoints.1 += offset;
        }
        self.last_was_lower = true;

        // Prevent downward motion
        if let Some(v) = self.target_vel {
            if v < 0 {
                self.target_vel = Some(0);
            }
        }
        if self.target_pos < self.pos {
            self.target_pos = self.pos;
        }

        // Reverse oscillation if currently heading down
        if self.state == State::Oscillating(Direction::Down) {
            self.state = State::Oscillating(Direction::Up);
            if self.osc_endpoints.0 < self.pos {
                self.osc_endpoints.0 = self.pos;
            }
        }
    }

    /// Upper soft limit: prevent any further *upward* motion.
    ///
    /// NOTE: the original code had this inverted (it prevented *downward*
    /// motion and reversed oscillation in the wrong direction).
    fn handle_upper_soft_limit(&mut self) {
        // Prevent upward motion
        if let Some(v) = self.target_vel {
            if v > 0 {
                self.target_vel = Some(0);
            }
        }
        if self.target_pos > self.pos {
            self.target_pos = self.pos;
        }

        // Reverse oscillation if currently heading up
        if self.state == State::Oscillating(Direction::Up) {
            self.state = State::Oscillating(Direction::Down);
            if self.osc_endpoints.1 > self.pos {
                self.osc_endpoints.1 = self.pos;
            }
        }
    }
}
