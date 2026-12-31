//! Firmware for the Sposcillate card. What it does is in `logic/`; here are only the pins.
#![no_std]
#![no_main]

mod display;
#[cfg_attr(feature = "old-driver", allow(dead_code))]
mod driver;
mod restart;
mod step_timer;
mod storage;
mod usb;

use core::sync::atomic::Ordering::Relaxed;

use display::{DIGITS, Display, display_task};
use driver::{Driver, Failure};
use embassy_executor::Spawner;
use embassy_stm32::adc::{Adc, SampleTime};
use embassy_stm32::flash::Flash;
use embassy_stm32::gpio::{
    AfType, Flex, Input, Level, Output, OutputOpenDrain, OutputType, Pull, Speed,
};
use embassy_stm32::interrupt::{self, InterruptExt};
use embassy_stm32::rcc::{self, Hsi48Config, Sysclk};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::qei::{self, Qei};
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_stm32::{Config, adc, bind_interrupts, pac, peripherals};
use embassy_time::{Duration, Ticker, Timer};
use sposcillate_logic::config::*;
use sposcillate_logic::input::{Button, Debouncer};
use sposcillate_logic::memory::Memory;
use sposcillate_logic::motion::{Closed, Planner};
use sposcillate_logic::report::Report;
use sposcillate_logic::screen::{self, Digits};
use sposcillate_logic::tmc::Trouble;
use sposcillate_logic::ui::{self, Ui};

bind_interrupts!(struct Interrupts {
    ADC1_COMP => adc::InterruptHandler<peripherals::ADC1>;
    USB => embassy_stm32::usb::InterruptHandler<peripherals::USB>;
});

fn show(digits: Digits) {
    critical_section::with(|cs| DIGITS.borrow(cs).set(digits));
}

/// Why the motor is off.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stop {
    /// No 48 V, or too little.
    LowVoltage,
    HighVoltage,
    Driver(Failure),
    /// Stays until the power has been off.
    EmergencyLow,
    EmergencyHigh,
}

impl Stop {
    fn text(self) -> &'static str {
        match self {
            Stop::LowVoltage => "LO U",
            Stop::HighVoltage => "HI U",
            Stop::Driver(Failure::Silent) => "Err  1",
            Stop::Driver(Failure::Trouble(Trouble::Short)) => "Err  2",
            Stop::Driver(Failure::Trouble(Trouble::TooHot)) => "Err  3",
            Stop::Driver(Failure::Restarted) => "Err  4",
            Stop::Driver(Failure::SwitchedOff) => "Err  5",
            Stop::EmergencyLow => "LOC  L",
            Stop::EmergencyHigh => "LOC  H",
        }
    }

    /// For the messages over USB.
    fn reason(self) -> &'static str {
        match self {
            Stop::LowVoltage => "less than 40 V",
            Stop::HighVoltage => "more than 51 V",
            Stop::Driver(Failure::Silent) => "the driver does not answer",
            Stop::Driver(Failure::Trouble(Trouble::Short)) => "short circuit",
            Stop::Driver(Failure::Trouble(Trouble::TooHot)) => "the driver is too hot",
            Stop::Driver(Failure::Restarted) => "the driver lost its power for a moment",
            Stop::Driver(Failure::SwitchedOff) => "the driver switched itself off",
            Stop::EmergencyLow => "emergency switch low",
            Stop::EmergencyHigh => "emergency switch high",
        }
    }

    /// These wait for the power to come back in order. The others need a new start.
    fn may_restart(self) -> bool {
        matches!(self, Stop::LowVoltage | Stop::HighVoltage)
    }
}

struct Switch {
    pin: Input<'static>,
    pressed: Debouncer,
    closed_until_pressed: bool,
}

impl Switch {
    fn new(pin: Input<'static>, closed_until_pressed: bool) -> Self {
        let pressed = Debouncer::new(pin.is_high() == closed_until_pressed, SWITCH_STEADY_MS);
        Self {
            pin,
            pressed,
            closed_until_pressed,
        }
    }

    /// Closed pulls the pin low.
    fn update(&mut self) -> bool {
        self.pressed
            .update(self.pin.is_high() == self.closed_until_pressed)
    }
}

/// The motor is off. Starts the chip's own loader.
async fn load(watchdog: &mut IndependentWatchdog<'static, peripherals::IWDG>) -> ! {
    show(screen::text("LOAd"));
    for ms in 0..200 {
        watchdog.pet();
        // First the answer to the computer, then a pause so that it sees the card leave.
        if ms == 50 {
            usb::disconnect();
        }
        Timer::after_millis(1).await;
    }
    restart::into_loader()
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let cause = restart::first_of_all();
    let mut config = Config::default();
    // Set by the computer's own clock while it is connected.
    config.rcc.hsi48 = Some(Hsi48Config {
        sync_from_usb: true,
    });
    config.rcc.sys = Sysclk::HSI48;
    config.rcc.ahb_pre = rcc::AHBPrescaler::DIV1;
    config.rcc.apb1_pre = rcc::APBPrescaler::DIV1;
    let p = embassy_stm32::init(config);
    // Off first of all.
    let enable_low = Output::new(p.PB0, Level::High, Speed::Low);
    // High switches the old driver off. It is on while this pin is low or its plug is out.
    let old_driver_is_used = cfg!(feature = "old-driver");
    let mut old_driver_off = Output::new(p.PC14, old_driver_is_used.into(), Speed::Low);

    let mut watchdog = IndependentWatchdog::new(p.IWDG, 200_000);
    watchdog.unleash();

    // If a debugger stops the processor, the steps stop too, and the watchdog soon resets the card.
    pac::RCC.apb2enr().modify(|w| w.set_dbgmcuen(true));
    pac::DBGMCU.apb2_fz().modify(|w| w.set_tim15(true));

    // The step timer's interrupt goes first.
    interrupt::USB.set_priority(interrupt::Priority::P1);
    let usb = embassy_stm32::usb::Driver::new(p.USB, Interrupts, p.PA12, p.PA11);
    spawner.spawn(usb::usb_task(usb, cause).unwrap());

    spawner.spawn(
        display_task(Display {
            clock: OutputOpenDrain::new(p.PB10, Level::High, Speed::Low),
            data: OutputOpenDrain::new(p.PB11, Level::High, Speed::Low),
        })
        .unwrap(),
    );
    show(screen::text("------"));

    // STEP is PA2, driven by timer 15. DIR is PA1. SD_MODE high: the driver listens to them.
    let _sd_mode = Output::new(p.PA3, Level::High, Speed::Low);
    let mut direction = Output::new(p.PA1, Level::Low, Speed::Low);
    let mut step = Flex::new(p.PA2);
    step.set_as_af_unchecked(0, AfType::output(OutputType::PushPull, Speed::Medium));
    rcc::enable_and_reset::<peripherals::TIM15>();
    step_timer::start();

    let mut spi_config = spi::Config::default();
    spi_config.mode = spi::MODE_3;
    spi_config.frequency = Hertz(1_000_000);
    let spi = Spi::new_blocking(p.SPI1, p.PA5, p.PA7, p.PA6, spi_config);
    let chip_select = Output::new(p.PA4, Level::High, Speed::Low);
    let mut driver = Driver::new(spi, chip_select, enable_low, Input::new(p.PB1, Pull::None));

    let mut low = Switch::new(
        Input::new(p.PA8, Pull::None),
        LOW_AND_HIGH_CLOSED_UNTIL_PRESSED,
    );
    let mut high = Switch::new(
        Input::new(p.PB3, Pull::None),
        LOW_AND_HIGH_CLOSED_UNTIL_PRESSED,
    );
    let mut emergency_low = Switch::new(
        Input::new(p.PB6, Pull::None),
        EMERGENCY_CLOSED_UNTIL_PRESSED,
    );
    let mut emergency_high = Switch::new(
        Input::new(p.PB7, Pull::None),
        EMERGENCY_CLOSED_UNTIL_PRESSED,
    );

    let knob = Qei::new(p.TIM3, p.PB4, p.PB5, qei::Config::default());
    let mut knob_count = knob.count();
    let knob_pin = Input::new(p.PB8, Pull::None);
    let mut knob_level = Debouncer::new(knob_pin.is_low(), 10);
    let mut button = Button::default();

    let mut adc = Adc::new(p.ADC1, Interrupts);
    let mut supply_pin = p.PA0;
    // Starts high enough to be harmless, then follows the measurements.
    let mut supply_mv = 0;

    let mut led = Output::new(p.PC13, Level::High, Speed::Low);

    let mut memory = Memory::new(storage::ChipFlash(Flash::new_blocking(p.FLASH)));
    let mut is_saved = true;
    let mut still_ms = 0;
    let mut low_ms = 0;

    let mut ui = Ui::default();
    if let Some(kept) = memory.newest() {
        step_timer::set_position(kept.position);
        ui.restore(kept);
    }
    let mut planner = Planner::default();
    let mut stop = Some(Stop::LowVoltage);
    let mut supply_good_ms = 0;
    let mut t: u32 = 0;
    let mut target = step_timer::position();
    let mut ticker = Ticker::every(Duration::from_millis(1));

    // Knob held in at the start: show the switches instead, and leave the motor off.
    Timer::after_millis(20).await;
    if knob_pin.is_low() {
        loop {
            watchdog.pet();
            if usb::LOAD_WISH.load(Relaxed) {
                load(&mut watchdog).await;
            }
            let mut digits = screen::text("t");
            for (digit, switch) in [&mut low, &mut high, &mut emergency_low, &mut emergency_high]
                .into_iter()
                .enumerate()
            {
                // A digit while the wire is open, a dash while it is connected to 0 V.
                let text = if switch.pin.is_high() {
                    ["1", "2", "3", "4"][digit]
                } else {
                    "-"
                };
                digits[2 + digit] = screen::text(text)[0];
            }
            show(digits);
            ticker.next().await;
        }
    }

    loop {
        ticker.next().await;
        watchdog.pet();
        if usb::LOAD_WISH.load(Relaxed) {
            step_timer::stop();
            driver.switch_off();
            old_driver_off.set_level(old_driver_is_used.into());
            if planner.is_moving() {
                ui.height_is_doubtful();
            }
            memory.save(ui.kept(step_timer::position()));
            load(&mut watchdog).await;
        }
        t = t.wrapping_add(1);
        led.set_level((t % 1000 > 50).into());

        // The supply: 100k over 4.7k into 3.3 V and 12 bits, averaged over about 16 ms.
        let raw = u32::from(adc.read(&mut supply_pin, SampleTime::CYCLES239_5).await);
        let mv = raw * 3300 / 4095 * 1047 / 47;
        supply_mv = (supply_mv * 15 + mv) / 16;
        // The average is too slow to notice that the power goes.
        low_ms = if mv < SUPPLY_MIN_MV { low_ms + 1 } else { 0 };

        // The knob: four counts per click.
        let count = knob.count();
        let clicks = i32::from(count.wrapping_sub(knob_count) as i16) / 4;
        knob_count = knob_count.wrapping_add((clicks * 4) as u16);
        let press = button.update(knob_level.update(knob_pin.is_low()));

        let (at_low, at_high) = (low.update(), high.update());
        let hit_low = emergency_low.update();
        let hit_high = emergency_high.update();

        let report = Report {
            milliseconds: t,
            supply_mv,
            off_because: stop.map(Stop::reason),
            is_moving: planner.is_moving(),
            position: step_timer::position(),
            is_sure: ui.is_sure(),
            is_saved,
            target,
            pressed: [at_low, at_high, hit_low, hit_high],
            driver_status: driver.last_status,
        };
        critical_section::with(|cs| usb::REPORT.borrow(cs).set(report));

        // Is there a reason to switch the motor off?
        let is_card_driver = !old_driver_is_used;
        let reason = if stop.is_some_and(|s| !s.may_restart()) {
            stop
        } else if hit_low {
            Some(Stop::EmergencyLow)
        } else if hit_high {
            Some(Stop::EmergencyHigh)
        } else if supply_mv < SUPPLY_MIN_MV || low_ms >= SUPPLY_GONE_MS {
            Some(Stop::LowVoltage)
        } else if supply_mv
            > if planner.is_moving() {
                SUPPLY_MAX_MOVING_MV
            } else {
                SUPPLY_MAX_MV
            }
        {
            Some(Stop::HighVoltage)
        } else if stop.is_none() && is_card_driver && (driver.reports_error() || t % 100 == 0) {
            driver.check().err().map(Stop::Driver)
        } else {
            None
        };

        if let Some(reason) = reason {
            step_timer::stop();
            driver.switch_off();
            old_driver_off.set_level(old_driver_is_used.into());
            if stop.is_none() {
                // The capacitors keep the processor going for long enough, with the motor off.
                if planner.is_moving() {
                    ui.height_is_doubtful();
                }
                is_saved = memory.save(ui.kept(step_timer::position()));
            }
            planner.reset();
            supply_good_ms = 0;
            if stop.is_none_or(Stop::may_restart) {
                stop = Some(reason);
            }
            show(screen::text(reason.text()));
            continue;
        }
        if stop.is_some() {
            // Let the supply and the driver settle.
            supply_good_ms += 1;
            if supply_good_ms < 300 {
                continue;
            }
            stop = if is_card_driver {
                driver.start().err().map(Stop::Driver)
            } else {
                old_driver_off.set_low();
                None
            };
            // The lift hardly moves by itself in this time, so the height still counts.
            ui.motor_was_off(step_timer::position());
            continue;
        }

        let position = step_timer::position();
        let closed = Closed {
            up: at_high,
            down: at_low,
        };
        let wish = ui.update(ui::Input {
            clicks: if CLOCKWISE_IS_UP { clicks } else { -clicks },
            press,
            position,
            nearest_stop: planner.nearest_stop(position, true),
            is_moving: planner.is_moving(),
            closed,
        });
        show(wish.digits);
        target = wish.target;
        if let Some(position) = wish.set_position {
            step_timer::set_position(position);
            still_ms = 0;
            continue;
        }
        match planner.update(position, wish.target, wish.speed, wish.hard, closed) {
            None => {
                step_timer::stop();
                // Writing and erasing hold up everything, so only when nothing moves.
                still_ms += 1;
                if still_ms == SAVE_AFTER_MS {
                    still_ms = 0;
                    is_saved = memory.save(ui.kept(position));
                    memory.tidy();
                }
            }
            Some(order) => {
                still_ms = 0;
                if !step_timer::is_running() {
                    // If the power goes and there is no time to save, the next start must know that
                    // the spindle has moved. Takes 1 ms, and only once until the next standstill.
                    let mut kept = memory.newest().unwrap_or(ui.kept(position));
                    if kept.is_sure {
                        kept.is_sure = false;
                        is_saved = memory.save(kept);
                    }
                    direction.set_level((order.up == UP_IS_DIR_HIGH).into());
                    // The old driver wants the direction 5 µs before the step.
                    embassy_time::block_for(Duration::from_micros(10));
                }
                step_timer::run(order);
            }
        }
    }
}
