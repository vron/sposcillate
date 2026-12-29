//! Drives the TM1637 display.
//!
//! Its protocol looks like I2C but has no address and sends the lowest bit first, so the pins
//! are switched by hand. Resistors on the card pull both lines up to 5 V.

use core::cell::Cell;

use critical_section::Mutex;
use embassy_stm32::gpio::OutputOpenDrain;
use embassy_time::Timer;
use sposcillate_logic::config::BRIGHTNESS;
use sposcillate_logic::screen::{Digits, registers};

/// What the display should show. It is sent again and again, so a disturbance doesn't stay.
pub static DIGITS: Mutex<Cell<Digits>> = Mutex::new(Cell::new([0; 6]));

const HALF_BIT_US: u64 = 100;

pub struct Display {
    pub clock: OutputOpenDrain<'static>,
    pub data: OutputOpenDrain<'static>,
}

impl Display {
    async fn send(&mut self, bytes: &[u8]) {
        self.data.set_low();
        Timer::after_micros(HALF_BIT_US).await;
        for &byte in bytes {
            for bit in 0..8 {
                self.clock.set_low();
                self.data.set_level((byte & 1 << bit != 0).into());
                Timer::after_micros(HALF_BIT_US).await;
                self.clock.set_high();
                Timer::after_micros(HALF_BIT_US).await;
            }
            // The display confirms by pulling the data line low. Nothing to do if not.
            self.clock.set_low();
            self.data.set_high();
            Timer::after_micros(HALF_BIT_US).await;
            self.clock.set_high();
            Timer::after_micros(HALF_BIT_US).await;
            self.clock.set_low();
            self.data.set_low();
            Timer::after_micros(HALF_BIT_US).await;
        }
        self.clock.set_high();
        Timer::after_micros(HALF_BIT_US).await;
        self.data.set_high();
        Timer::after_micros(HALF_BIT_US).await;
    }
}

#[embassy_executor::task]
pub async fn display_task(mut display: Display) {
    loop {
        let digits = critical_section::with(|cs| DIGITS.borrow(cs).get());
        let mut data = [0; 7];
        data[0] = 0xC0; // from the first register
        data[1..].copy_from_slice(&registers(digits));
        display.send(&[0x40]).await; // write, counting up
        display.send(&data).await;
        display.send(&[0x88 | BRIGHTNESS]).await; // on
        Timer::after_millis(20).await;
    }
}
