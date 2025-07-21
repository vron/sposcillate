// In normal arduino code there is a millis() function that is used to time and debounce etc., however, such a
// one does not seem to exist in rust / avr-hal so we use what we found written
// at: https://blog.rahix.de/005-avr-hal-millis/

use arduino_hal::pac::tc0;
use core::{
    cell::{self, Cell, OnceCell},
    fmt::Display,
    ops::Sub,
};
use ufmt::{uDisplay, uwrite};

use crate::debug;

#[repr(transparent)]
#[derive(Clone, Copy, Default)]
pub struct MilliSeconds(u32);

impl Sub<Self> for MilliSeconds {
    type Output = u32;
    fn sub(self, rhs: Self) -> Self::Output {
        self.0 - rhs.0
    }
}

impl uDisplay for MilliSeconds {
    fn fmt<W>(&self, f: &mut ufmt::Formatter<'_, W>) -> Result<(), W::Error>
    where
        W: ufmt::uWrite + ?Sized,
    {
        uwrite!(f, "{}ms", self.0)
    }
}

#[repr(transparent)]
#[derive(Clone, Copy, Default)]
pub struct MicroSeconds(u32);

impl Sub<Self> for MicroSeconds {
    type Output = u32;
    fn sub(self, rhs: Self) -> Self::Output {
        self.0 - rhs.0
    }
}

impl uDisplay for MicroSeconds {
    fn fmt<W>(&self, f: &mut ufmt::Formatter<'_, W>) -> Result<(), W::Error>
    where
        W: ufmt::uWrite + ?Sized,
    {
        uwrite!(f, "{}us", self.0)
    }
}

static COUNTER: avr_device::interrupt::Mutex<Cell<u32>> =
    avr_device::interrupt::Mutex::new(Cell::new(0));
static TIMER: avr_device::interrupt::Mutex<OnceCell<arduino_hal::pac::TC0>> =
    avr_device::interrupt::Mutex::new(OnceCell::new());

pub fn init_timer(tc0: arduino_hal::pac::TC0) {
    // Configure timere 0 to use a prescaler of 64 and to overflow
    // every 250 counds, this gives us a "overflow count" of exact milliseconds
    // and a possibility to measure down do 4us resolution by using the
    // count register state. We could (at the cost of more cpu time spent
    // in the interrup routiner) increase the resolution to 0.5us by using
    // a prescaler of 8 instead.)
    tc0.tccr0a.write(|w| w.wgm0().ctc());
    tc0.ocr0a.write(|w| w.bits(250));
    tc0.tccr0b.write(|w| w.cs0().prescale_64());
    tc0.timsk0.write(|w| w.ocie0a().set_bit());
    avr_device::interrupt::free(|cs| {
        COUNTER.borrow(cs).set(0);
        TIMER.borrow(cs).get_or_init(|| tc0);
    });
}

pub fn millis() -> MilliSeconds {
    MilliSeconds(avr_device::interrupt::free(|cs| COUNTER.borrow(cs).get()))
}

pub fn micros() -> MicroSeconds {
    MicroSeconds(avr_device::interrupt::free(|cs| {
        let millis = COUNTER.borrow(cs).get();
        let micros = match TIMER.borrow(cs).get() {
            Some(p) => p.tcnt0.read().bits() as u8,
            None => {
                debug::debug("non initialized timing", "");
                0
            }
        };
        millis.widening_mul(10).0 + (micros as u32) * 4
    }))
}

#[inline(always)]
pub fn interrupt() {
    avr_device::interrupt::free(|cs| {
        let counter_cell = COUNTER.borrow(cs);
        let counter = counter_cell.get();
        counter_cell.set(counter + 1);
    })
}
