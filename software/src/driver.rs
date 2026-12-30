//! Talks to the TMC5160A stepper driver on the card.

use embassy_stm32::gpio::{Input, Output};
use embassy_stm32::mode::Blocking;
use embassy_stm32::spi::{Spi, mode::Master};
use embassy_time::Duration;
use embassy_time::block_for;
use sposcillate_logic::tmc::{self, DRV_STATUS, GSTAT, IOIN, Trouble, VERSION};

const WRITE: u8 = 0x80;

pub struct Driver {
    spi: Spi<'static, Blocking, Master>,
    select: Output<'static>,
    /// Low switches the motor on.
    enable_low: Output<'static>,
    /// Low when the driver has an error.
    error_low: Input<'static>,
    /// What it last said about itself, for the messages over USB.
    pub last_status: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    /// No sensible answer.
    Silent,
    Trouble(Trouble),
    /// It lost power for a moment and forgot its settings.
    Restarted,
    /// It switched the motor off by itself, for example because its gate supply was too low.
    SwitchedOff,
}

impl Driver {
    pub fn new(
        spi: Spi<'static, Blocking, Master>,
        select: Output<'static>,
        enable_low: Output<'static>,
        error_low: Input<'static>,
    ) -> Self {
        Self {
            spi,
            select,
            enable_low,
            error_low,
            last_status: 0,
        }
    }

    fn transfer(&mut self, address: u8, value: u32) -> u32 {
        let mut data = [0; 5];
        data[0] = address;
        data[1..].copy_from_slice(&value.to_be_bytes());
        self.select.set_low();
        // Cannot fail: the clock comes from this chip.
        let _ = self.spi.blocking_transfer_in_place(&mut data);
        self.select.set_high();
        block_for(Duration::from_micros(2));
        u32::from_be_bytes([data[1], data[2], data[3], data[4]])
    }

    fn read(&mut self, address: u8) -> u32 {
        // The answer comes with the next message.
        self.transfer(address, 0);
        self.transfer(address, 0)
    }

    /// Writes all settings and switches the motor on.
    pub fn start(&mut self) -> Result<(), Failure> {
        self.enable_low.set_high();
        if self.read(IOIN) >> 24 != VERSION {
            return Err(Failure::Silent);
        }
        for (address, value) in tmc::settings() {
            self.transfer(address | WRITE, value);
        }
        self.enable_low.set_low();
        Ok(())
    }

    pub fn switch_off(&mut self) {
        self.enable_low.set_high();
    }

    /// Quick enough for every millisecond.
    pub fn reports_error(&self) -> bool {
        self.error_low.is_low()
    }

    pub fn check(&mut self) -> Result<(), Failure> {
        if self.read(IOIN) >> 24 != VERSION {
            return Err(Failure::Silent);
        }
        self.last_status = self.read(DRV_STATUS);
        if let Some(trouble) = tmc::trouble(self.last_status) {
            return Err(Failure::Trouble(trouble));
        }
        match self.read(GSTAT) {
            errors if errors & 0b001 != 0 => Err(Failure::Restarted),
            errors if errors & 0b110 != 0 => Err(Failure::SwitchedOff),
            _ => Ok(()),
        }
    }
}
