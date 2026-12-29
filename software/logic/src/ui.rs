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
//!
//! A short press shows the next page. Holding the knob for a second starts the oscillation, or,
//! on the height page, makes the present height zero. While it oscillates, turning changes the
//! speed and any press stops it.

use crate::config::*;
use crate::input::Press;
use crate::motion::{steps, units};
use crate::screen::{self, Digits};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Page {
    Height,
    Low,
    High,
    Speed,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Still,
    Oscillating { up: bool },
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
    pub at_low: bool,
    pub at_high: bool,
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
    /// The present position becomes zero. Only asked for at a standstill.
    pub set_zero: bool,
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
            hard: false,
            ignore_press: false,
        }
    }
}

impl Ui {
    pub fn update(&mut self, i: Input) -> Output {
        let mut set_zero = false;
        if !i.is_moving {
            self.hard = false;
        }
        self.ms_since_click = self.ms_since_click.saturating_add(1);
        self.show_speed_ms = self.show_speed_ms.saturating_sub(1);

        if i.clicks != 0 {
            self.turned(i.clicks, i.position);
            self.ms_since_click = 0;
        }
        if i.press == Some(Press::Down) {
            self.ignore_press = false;
        }
        match (self.mode, i.press) {
            (Mode::Oscillating { .. }, Some(Press::Down)) => {
                self.mode = Mode::Still;
                self.page = Page::Height;
                self.target = i.nearest_stop;
                self.hard = true;
                self.ignore_press = true;
            }
            _ if self.ignore_press => {}
            (Mode::Still, Some(Press::Short)) if !i.is_moving => {
                self.page = match self.page {
                    Page::Height => Page::Low,
                    Page::Low => Page::High,
                    Page::High => Page::Speed,
                    Page::Speed => Page::Height,
                }
            }
            (Mode::Still, Some(Press::Hold)) if !i.is_moving => {
                if self.page == Page::Height {
                    set_zero = true;
                    self.target = 0;
                } else {
                    self.page = Page::Height;
                    self.mode = Mode::Oscillating {
                        up: units(i.position) < self.high,
                    };
                }
            }
            _ => {}
        }

        if let Mode::Oscillating { up } = &mut self.mode {
            // A height switch counts as the turning point.
            let end = steps(if *up { self.high } else { self.low });
            let done = if *up {
                i.position >= end || i.at_high
            } else {
                i.position <= end || i.at_low
            };
            if done {
                *up = !*up;
            }
            self.target = steps(if *up { self.high } else { self.low });
        }

        // The height switches: never further that way, but always back.
        let blocked =
            |target: i32| i.at_high && target > i.position || i.at_low && target < i.position;
        if blocked(self.target) && !self.hard {
            self.target = if i.is_moving && blocked(i.nearest_stop) {
                i.nearest_stop
            } else {
                i.position
            };
            self.hard = true;
        }
        // Oscillating onto a switch: brake hard, but start back gently.
        let onto_switch =
            i.at_high && i.nearest_stop > i.position || i.at_low && i.nearest_stop < i.position;
        let hard = self.hard || onto_switch;

        let digits = match (self.mode, self.page) {
            _ if self.show_speed_ms > 0 => screen::number('S', self.speed),
            (Mode::Oscillating { .. }, _) => screen::number('o', units(i.position)),
            (_, Page::Height) => screen::number(' ', units(i.position)),
            (_, Page::Low) => screen::number('L', self.low),
            (_, Page::High) => screen::number('U', self.high),
            (_, Page::Speed) => screen::number('S', self.speed),
        };
        let speed = if self.mode == Mode::Still {
            MOVE_SPEED
        } else {
            self.speed
        };
        Output {
            target: self.target,
            speed,
            hard,
            set_zero,
            digits,
        }
    }

    fn turned(&mut self, clicks: i32, position: i32) {
        let fast = self.ms_since_click < FAST_CLICK_MS;
        let distance = clicks
            * if fast {
                UNITS_PER_FAST_CLICK
            } else {
                UNITS_PER_CLICK
            };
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
            Page::Low => self.low = (self.low + distance).min(self.high - MIN_STROKE),
            Page::High => self.high = (self.high + distance).max(self.low + MIN_STROKE),
            Page::Speed => self.change_speed(clicks),
        }
    }

    fn change_speed(&mut self, clicks: i32) {
        self.speed = (self.speed + clicks * SPEED_PER_CLICK).clamp(MIN_SPEED, MAX_SPEED);
    }
}
