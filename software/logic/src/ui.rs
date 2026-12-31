//! What the knob and the display do.
//!
//! **Provisional.** The real user interface has not been decided. This one is only meant for
//! the first tests, and everything about it is in this file.
//!
//! | Page | The display | Turning the knob |
//! |---|---|---|
//! | Height | `  12.50` | Moves the spindle |
//! | Lower turning point | `L  0.00` | Sets it |
//! | Upper turning point | `U 25.00` | Sets it |
//! | Speed | `S  2.00` mm/s | Sets it |
//! | Check | `CHEC` | Nothing |
//!
//! A short press shows the next page. Holding the knob for a second starts the oscillation, or,
//! on the height page, makes the present height zero. While it oscillates, turning changes the
//! speed. A press stops every movement.
//!
//! On the check page, holding the knob drives the spindle down to the lower height switch, measures
//! where it is and drives back. The first time it only remembers that. Later it corrects the
//! height, and shows by how much: `d -0.03`. `CHEC E` means that it didn't work, or that there is
//! nothing to compare with: then set the zero first.
//!
//! A `?` before the height means that it may be wrong: nothing was remembered, or the power went
//! during a movement. A check or a new zero takes it away.

use crate::config::*;
use crate::input::Press;
use crate::memory::Kept;
use crate::motion::{Closed, steps, units};
use crate::screen::{self, Digits};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Page {
    Height,
    Low,
    High,
    Speed,
    Check,
}

/// How far the check has come.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Check {
    /// Quickly down to the switch.
    Down,
    /// Up until it lets go.
    LetGo,
    /// And a little more.
    Above,
    /// Slowly down.
    Measure,
    /// It opened here. Waits for a standstill.
    Found {
        switch: i32,
    },
    Return,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Still,
    Oscillating {
        up: bool,
    },
    Checking {
        phase: Check,
        /// Where to go afterwards, in steps.
        back: i32,
    },
}

/// What the interface gets to know, once per millisecond.
#[derive(Clone, Copy, Default)]
pub struct Input {
    /// Since the last time. Clockwise is positive.
    pub clicks: i32,
    pub press: Option<Press>,
    /// In steps.
    pub position: i32,
    /// Where the motor would stand still if it braked hard now, in steps.
    pub nearest_stop: i32,
    pub is_moving: bool,
    pub closed: Closed,
}

/// What it wants.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output {
    /// In steps.
    pub target: i32,
    /// In 0.01 mm per second.
    pub speed: i32,
    /// Brake as fast as allowed.
    pub hard: bool,
    /// The present position gets this number, in steps. Only asked for at a standstill.
    pub set_position: Option<i32>,
    pub digits: Digits,
}

pub struct Ui {
    page: Page,
    mode: Mode,
    /// In steps.
    target: i32,
    /// In 0.01 mm.
    low: i32,
    high: i32,
    speed: i32,
    ms_since_click: u32,
    show_speed_ms: u32,
    /// The height can be trusted.
    is_sure: bool,
    /// Where the lower height switch opens, in steps.
    switch: Option<i32>,
    /// What a check found, and for how long it is shown.
    found: Digits,
    show_found_ms: u32,
    /// Brakes hard until it stands still.
    hard: bool,
    /// The press that stops the oscillation does nothing more when the knob is let go.
    ignore_press: bool,
}

impl Default for Ui {
    fn default() -> Self {
        Self {
            page: Page::Height,
            mode: Mode::Still,
            target: 0,
            low: START_LOW,
            high: START_HIGH,
            speed: START_SPEED,
            ms_since_click: u32::MAX,
            show_speed_ms: 0,
            is_sure: false,
            switch: None,
            found: Digits::default(),
            show_found_ms: 0,
            hard: false,
            ignore_press: false,
        }
    }
}

impl Ui {
    pub fn update(&mut self, i: Input) -> Output {
        let mut set_position = None;
        if !i.is_moving {
            self.hard = false;
        }
        self.ms_since_click = self.ms_since_click.saturating_add(1);
        self.show_speed_ms = self.show_speed_ms.saturating_sub(1);
        self.show_found_ms = self.show_found_ms.saturating_sub(1);
        if i.clicks != 0 || i.press.is_some() {
            self.show_found_ms = 0;
        }

        if i.clicks != 0 {
            self.turned(i.clicks, i.position);
            self.ms_since_click = 0;
        }
        if i.press == Some(Press::Down) {
            self.ignore_press = false;
        }
        match (self.mode, i.press) {
            (mode, Some(Press::Down)) if mode != Mode::Still || i.is_moving => {
                self.stop(i.nearest_stop);
                self.ignore_press = true;
            }
            _ if self.ignore_press => {}
            (Mode::Still, Some(Press::Short)) if !i.is_moving => {
                self.page = match self.page {
                    Page::Height => Page::Low,
                    Page::Low => Page::High,
                    Page::High => Page::Speed,
                    Page::Speed => Page::Check,
                    Page::Check => Page::Height,
                }
            }
            (Mode::Still, Some(Press::Hold)) if !i.is_moving => {
                match self.page {
                    Page::Height => {
                        set_position = Some(0);
                        self.target = 0;
                        // A doubtful height says nothing about how far away the switch is.
                        self.switch = self.switch.filter(|_| self.is_sure).map(|s| s - i.position);
                        self.is_sure = true;
                    }
                    // Neither the height nor the switch is known, so there is nothing to compare.
                    Page::Check if !self.is_sure && self.switch.is_none() => self.check_failed(),
                    Page::Check => {
                        self.mode = Mode::Checking {
                            phase: Check::Down,
                            back: i.position,
                        };
                        self.target = i.position - steps(CHECK_FURTHEST);
                    }
                    Page::Low | Page::High | Page::Speed => {
                        self.mode = Mode::Oscillating {
                            up: units(i.position) < self.high,
                        };
                    }
                }
                self.page = Page::Height;
            }
            _ => {}
        }

        if let Mode::Oscillating { up } = &mut self.mode {
            // A height switch counts as the turning point.
            let end = steps(if *up { self.high } else { self.low });
            let done = if *up {
                i.position >= end || i.closed.up
            } else {
                i.position <= end || i.closed.down
            };
            if done {
                *up = !*up;
            }
            self.target = steps(if *up { self.high } else { self.low });
        }

        if let Mode::Checking { phase, back } = self.mode {
            set_position = self.check(i, phase, back);
        }

        // The planner stops the motor at a height switch. Here it is only about what comes after.
        let is_closed = |target: i32| {
            i.closed.up && target > i.position || i.closed.down && target < i.position
        };
        if set_position.is_none() && is_closed(self.target) {
            if matches!(self.mode, Mode::Checking { .. }) {
                self.check_failed();
            }
            if self.mode != Mode::Still {
                // The way back is closed too, or there is nothing to do there.
                self.stop(i.nearest_stop);
            }
            self.target = i.nearest_stop;
        }

        let digits = match (self.mode, self.page) {
            _ if self.show_found_ms > 0 => self.found,
            _ if self.show_speed_ms > 0 => screen::number('S', self.speed),
            (Mode::Checking { .. }, _) => screen::number('C', units(i.position)),
            (Mode::Oscillating { .. }, _) => screen::number('o', units(i.position)),
            (_, Page::Height) => {
                let is_sure = self.is_sure || set_position.is_some();
                screen::number(if is_sure { ' ' } else { '?' }, units(i.position))
            }
            (_, Page::Low) => screen::number('L', self.low),
            (_, Page::High) => screen::number('U', self.high),
            (_, Page::Speed) => screen::number('S', self.speed),
            (_, Page::Check) => screen::text("CHEC"),
        };
        let speed = match self.mode {
            Mode::Still => MOVE_SPEED,
            Mode::Oscillating { .. } => self.speed,
            Mode::Checking { phase, .. } => match phase {
                Check::Down | Check::Return => CHECK_SPEED,
                _ => CHECK_SLOW_SPEED,
            },
        };
        Output {
            target: self.target,
            speed,
            hard: self.hard,
            set_position,
            digits,
        }
    }

    /// After the power came on.
    pub fn restore(&mut self, kept: Kept) {
        self.is_sure = kept.is_sure;
        self.switch = kept.switch;
        self.low = i32::from(kept.low);
        self.high = i32::from(kept.high);
        self.speed = i32::from(kept.speed).clamp(MIN_SPEED, MAX_SPEED);
        self.target = kept.position;
    }

    /// What to remember. Everything fits, since it is kept within bounds.
    pub fn kept(&self, position: i32) -> Kept {
        Kept {
            position,
            is_sure: self.is_sure,
            switch: self.switch,
            low: self.low as i16,
            high: self.high as i16,
            speed: self.speed as i16,
        }
    }

    pub fn is_sure(&self) -> bool {
        self.is_sure
    }

    /// The motor was switched off during a movement: it may have lost steps or gone on a little.
    pub fn height_is_doubtful(&mut self) {
        self.is_sure = false;
    }

    /// One millisecond of a check. Returns the corrected position, once.
    fn check(&mut self, i: Input, phase: Check, back: i32) -> Option<i32> {
        let mut corrected = None;
        let (mut next, mut return_to) = (phase, back);
        let is_there = i.position == self.target && !i.is_moving;
        match phase {
            Check::Down if i.closed.down => {
                next = Check::LetGo;
                self.target = i.position + steps(CHECK_LET_GO);
            }
            Check::LetGo if !i.closed.down => {
                next = Check::Above;
                self.target = i.position + steps(CHECK_ABOVE);
            }
            Check::Above if is_there => {
                next = Check::Measure;
                self.target = i.position - steps(2 * CHECK_ABOVE);
            }
            Check::Measure if i.closed.down => {
                next = Check::Found { switch: i.position };
                self.target = i.position;
            }
            Check::Found { switch } => {
                self.target = i.position;
                if !i.is_moving {
                    // Without an earlier check there is nothing to compare with.
                    self.is_sure = true;
                    let change = *self.switch.get_or_insert(switch) - switch;
                    self.found = screen::number('d', units(change));
                    corrected = Some(i.position + change);
                    next = Check::Return;
                    // Not onto the switch, if it began there.
                    return_to = back.max(switch + steps(CHECK_ABOVE)) + change;
                    self.target = return_to;
                }
            }
            Check::Return if is_there => {
                self.mode = Mode::Still;
                self.show_found_ms = 3000;
                return None;
            }
            // Came to the end of the way without what it waited for.
            Check::Down | Check::LetGo | Check::Measure if is_there => {
                self.check_failed();
                self.stop(i.position);
                return None;
            }
            _ => {}
        }
        self.mode = Mode::Checking {
            phase: next,
            back: return_to,
        };
        corrected
    }

    fn check_failed(&mut self) {
        self.found = screen::text("CHEC E");
        self.show_found_ms = 3000;
    }

    /// The motor has been off. The height is still known, but nothing moves by itself.
    pub fn motor_was_off(&mut self, position: i32) {
        self.stop(position);
        self.hard = false;
    }

    fn stop(&mut self, at: i32) {
        self.mode = Mode::Still;
        self.page = Page::Height;
        self.target = at;
        self.hard = true;
    }

    fn turned(&mut self, clicks: i32, position: i32) {
        let fast = self.ms_since_click < FAST_CLICK_MS;
        let distance = clicks
            * if fast {
                UNITS_PER_FAST_CLICK
            } else {
                UNITS_PER_CLICK
            };
        if matches!(self.mode, Mode::Checking { .. }) {
            return;
        }
        let oscillates = self.mode != Mode::Still;
        match self.page {
            _ if oscillates => {
                self.change_speed(clicks);
                self.show_speed_ms = 1000;
            }
            Page::Height => {
                let target = units(self.target);
                // Turning back takes effect at once, also when the spindle lags behind.
                let from = if (target - units(position)).signum() == -distance.signum() {
                    units(position)
                } else {
                    target
                };
                self.target = steps(from + distance);
            }
            Page::Low => {
                self.low = (self.low + distance).clamp(LOWEST, self.high - MIN_STROKE);
            }
            Page::High => {
                self.high = (self.high + distance).clamp(self.low + MIN_STROKE, HIGHEST);
            }
            Page::Speed => self.change_speed(clicks),
            Page::Check => {}
        }
    }

    fn change_speed(&mut self, clicks: i32) {
        self.speed = (self.speed + clicks * SPEED_PER_CLICK).clamp(MIN_SPEED, MAX_SPEED);
    }
}
