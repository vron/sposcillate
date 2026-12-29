//! Cleans up switches and the knob's button.

use crate::config::HOLD_MS;

/// Accepts a new level only after it has been steady for a while.
pub struct Debouncer {
    level: bool,
    other_for_ms: u32,
    steady_ms: u32,
}

impl Debouncer {
    pub const fn new(level: bool, steady_ms: u32) -> Self {
        Self {
            level,
            other_for_ms: 0,
            steady_ms,
        }
    }

    /// Call once per millisecond.
    pub fn update(&mut self, raw: bool) -> bool {
        self.other_for_ms = if raw == self.level {
            0
        } else {
            self.other_for_ms + 1
        };
        if self.other_for_ms >= self.steady_ms {
            self.level = raw;
            self.other_for_ms = 0;
        }
        self.level
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Press {
    /// The button just went down.
    Down,
    /// Let go before it became a hold.
    Short,
    /// Held for `HOLD_MS`.
    Hold,
}

#[derive(Default)]
pub struct Button {
    down_for_ms: Option<u32>,
}

impl Button {
    /// Call once per millisecond with the debounced level.
    pub fn update(&mut self, is_down: bool) -> Option<Press> {
        match (is_down, self.down_for_ms) {
            (true, None) => {
                self.down_for_ms = Some(0);
                Some(Press::Down)
            }
            (true, Some(ms)) => {
                self.down_for_ms = Some(ms.saturating_add(1));
                (ms + 1 == HOLD_MS).then_some(Press::Hold)
            }
            (false, Some(ms)) => {
                self.down_for_ms = None;
                (ms < HOLD_MS).then_some(Press::Short)
            }
            (false, None) => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_glitch_is_ignored() {
        let mut d = Debouncer::new(false, 3);
        assert!(!d.update(true) && !d.update(true) && !d.update(false));
        assert!(!d.update(true) && !d.update(true) && d.update(true));
    }

    fn press(ms: u32) -> Vec<Press> {
        let mut b = Button::default();
        (0..ms + 5).filter_map(|t| b.update(t < ms)).collect()
    }

    #[test]
    fn short_and_long_presses() {
        assert_eq!(press(50), [Press::Down, Press::Short]);
        assert_eq!(press(HOLD_MS + 500), [Press::Down, Press::Hold]);
    }
}
