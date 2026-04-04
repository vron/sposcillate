use core::cell::RefCell;

use arduino_hal::{
    hal::port::{PD0, PD1},
    pac::USART0,
    port::{
        mode::{Input, Output},
        Pin,
    },
    Usart,
};
use avr_device::interrupt;
use ufmt::{uDisplay, uwriteln};

type Serial = Usart<USART0, Pin<Input, PD0>, Pin<Output, PD1>>;

static SERIAL: interrupt::Mutex<RefCell<Option<Serial>>> =
    interrupt::Mutex::new(RefCell::new(None));

/// Store the serial port for debug output. Only active in debug builds.
pub fn init(serial: Serial) {
    #[cfg(debug_assertions)]
    interrupt::free(|cs| {
        SERIAL.borrow(cs).replace(Some(serial));
    });
}

/// Write a debug message over serial. Only active in debug builds.
///
/// Accepts a static label and any `uDisplay` value, e.g.:
///   `debug::debug("position", 42);`
pub fn debug<T: uDisplay>(label: &str, value: T) {
    #[cfg(debug_assertions)]
    interrupt::free(|cs| {
        if let Ok(mut slot) = SERIAL.borrow(cs).try_borrow_mut() {
            if let Some(serial) = slot.as_mut() {
                let _ = uwriteln!(serial, "{}{}", label, value);
            }
        }
    });
}
