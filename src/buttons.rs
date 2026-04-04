//! Debounced button input handler for 4 buttons.
//!
//! Converts raw GPIO reads into high-level events:
//!   - **Click**: button was pressed and released (fires on release).
//!   - **Press**: button is being held down (fires repeatedly while held).
//!
//! The module is generic over pin types and timing constants so it can be
//! reused with different hardware or timing requirements.

use embedded_hal::digital::InputPin;

use crate::timer::Millis;

/// Identifies a button by index (0..3).
pub type ButtonId = u8;

/// High-level button event produced by [`Buttons::poll`].
pub enum ButtonEvent {
    /// Button was clicked (pressed and released without triggering a long-press).
    /// Generated on release, only if the press lasted longer than `T_DEBOUNCE`
    /// and shorter than `T_PRESS`.
    Click { btn: ButtonId, mods: Modifiers },

    /// Button is being held down longer than `T_PRESS` milliseconds.
    /// Generated repeatedly every poll cycle while the button remains held.
    Press {
        btn: ButtonId,
        #[allow(dead_code)]
        held_ms: u32,
        mods: Modifiers,
    },
}

/// Bitmask recording which buttons are currently held at event time.
///
/// Bit *n* is set when button *n* is physically down.
pub struct Modifiers(u16);

impl Modifiers {
    /// Returns `true` if `btn` is currently held as a modifier.
    #[inline]
    pub fn is_held(&self, btn: ButtonId) -> bool {
        self.0 & (1u16 << btn) != 0
    }

    /// Returns `true` if no buttons are currently held.
    #[inline]
    pub fn none_held(&self) -> bool {
        self.0 == 0
    }
}

// ---------------------------------------------------------------------------
// Per-button tracking state
// ---------------------------------------------------------------------------

/// Internal state for a single button across poll cycles.
#[derive(Clone, Copy)]
struct ButtonState {
    /// Whether the button was down on the previous poll.
    was_down: bool,
    /// Timestamp of the initial press (for debounce / long-press timing).
    press_start: Millis,
    /// Whether a `Press` (long-hold) event has already been emitted.
    is_long_press: bool,
}

impl Default for ButtonState {
    fn default() -> Self {
        Self {
            was_down: false,
            press_start: Millis::default(),
            is_long_press: false,
        }
    }
}

// ---------------------------------------------------------------------------
// Main driver
// ---------------------------------------------------------------------------

/// Debounced 4-button driver.
///
/// Generic constants:
/// - `T_READ`     – minimum milliseconds between GPIO reads (polling rate limit).
/// - `T_DEBOUNCE` – minimum press duration to accept a click (noise filter).
/// - `T_PRESS`    – milliseconds before a held button starts emitting `Press` events.
pub struct Buttons<B0, B1, B2, B3, const T_READ: u32, const T_DEBOUNCE: u32, const T_PRESS: u32> {
    /// Small fixed-size buffer to return events without allocation.
    buffer: [ButtonEvent; 4],

    pins: (B0, B1, B2, B3),
    state: [ButtonState; 4],

    /// Fast-path flag: skip processing when nothing was pressed last cycle.
    any_was_down: bool,
    /// Timestamp of the most recent GPIO read.
    last_read: Millis,
}

impl<B0, B1, B2, B3, const T_READ: u32, const T_DEBOUNCE: u32, const T_PRESS: u32>
    Buttons<B0, B1, B2, B3, T_READ, T_DEBOUNCE, T_PRESS>
where
    B0: InputPin,
    B1: InputPin,
    B2: InputPin,
    B3: InputPin,
{
    pub fn new(b0: B0, b1: B1, b2: B2, b3: B3) -> Self {
        Self {
            buffer: Default::default(),
            pins: (b0, b1, b2, b3),
            state: [ButtonState::default(); 4],
            any_was_down: false,
            last_read: Millis::default(),
        }
    }

    /// Call every main-loop iteration with the current timestamp.
    ///
    /// Returns a (possibly empty) slice of events that occurred since the
    /// last call.  The slice borrows from an internal buffer and is valid
    /// until the next call to `poll`.
    pub fn poll(&mut self, now: Millis) -> &[ButtonEvent] {
        // Rate-limit GPIO reads
        if now.elapsed_since(self.last_read) < T_READ {
            return &[];
        }
        self.last_read = now;

        // Read all four pins into a bitmask (bit N set = button N is down).
        // NOTE: our hardware reads HIGH when a button is pressed.
        let raw = self.read_pins();

        // Fast path: nothing happening
        if !self.any_was_down && raw == 0 {
            return &[];
        }
        self.any_was_down = raw != 0;

        let mut event_count: usize = 0;

        for i in 0..4u8 {
            let is_down = (raw & (1u16 << i)) != 0;
            let s = &mut self.state[i as usize];

            // Skip buttons that are idle and were idle — the common case.
            if s.was_down || is_down {
                match (s.was_down, is_down) {
                    // Still idle — nothing to do
                    (false, false) => {}

                    // Just pressed — record the start time
                    (false, true) => {
                        s.press_start = now;
                        s.was_down = true;
                        s.is_long_press = false;
                    }

                    // Just released — emit a Click if it wasn't a long-press
                    // and lasted longer than the debounce threshold.
                    (true, false) => {
                        if !s.is_long_press
                            && now.elapsed_since(s.press_start) >= T_DEBOUNCE
                        {
                            self.buffer[event_count] = ButtonEvent::Click {
                                btn: i,
                                mods: Modifiers(raw),
                            };
                            event_count += 1;
                        }
                        s.was_down = false;
                    }

                    // Still held — emit Press events once past the threshold
                    (true, true) => {
                        let held = now.elapsed_since(s.press_start);
                        if s.is_long_press || held >= T_PRESS {
                            s.is_long_press = true;
                            self.buffer[event_count] = ButtonEvent::Press {
                                btn: i,
                                held_ms: held,
                                mods: Modifiers(raw),
                            };
                            event_count += 1;
                        }
                    }
                }
            }
        }

        &self.buffer[..event_count]
    }

    // -----------------------------------------------------------------------
    // Private helpers
    // -----------------------------------------------------------------------

    /// Read all four GPIO pins and pack into a u16 bitmask.
    /// Bit 0 = pin 0 (b0), bit 1 = pin 1 (b1), etc.
    /// A set bit means the button is currently pressed (pin reads HIGH).
    fn read_pins(&mut self) -> u16 {
        u16::from(self.pins.0.is_high().unwrap_or(false))
            | u16::from(self.pins.1.is_high().unwrap_or(false)) << 1
            | u16::from(self.pins.2.is_high().unwrap_or(false)) << 2
            | u16::from(self.pins.3.is_high().unwrap_or(false)) << 3
    }
}

// ---------------------------------------------------------------------------
// Trait impls
// ---------------------------------------------------------------------------

impl Default for ButtonEvent {
    fn default() -> Self {
        Self::Click {
            btn: 0,
            mods: Modifiers(0),
        }
    }
}
