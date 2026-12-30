//! The USB socket: a serial port with messages, and the request to load new firmware.
//!
//! Nothing that comes in over USB can move the motor.

use core::cell::Cell;
use core::sync::atomic::{AtomicBool, Ordering::Relaxed};

use critical_section::Mutex;
use embassy_futures::join::join;
use embassy_stm32::usb::Driver;
use embassy_stm32::{pac, peripherals, uid};
use embassy_time::{Duration, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::class::dfu::app_mode::{DfuState, Handler, usb_dfu};
use embassy_usb::class::dfu::consts::DfuAttributes;
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config};
use sposcillate_logic::report::{Line, Report};

use crate::restart::Cause;

/// How things are now.
pub static REPORT: Mutex<Cell<Report>> = Mutex::new(Cell::new(Report::START));

/// The computer has asked to load new firmware.
#[unsafe(no_mangle)]
pub static LOAD_WISH: AtomicBool = AtomicBool::new(false);

const PACKET: u16 = 64;

struct Detach;

impl Handler for Detach {
    fn enter_dfu(&mut self) {
        // The main loop switches the motor off first.
        LOAD_WISH.store(true, Relaxed);
    }
}

/// Lets the computer see that the card is gone.
pub fn disconnect() {
    pac::USB.bcdr().modify(|w| w.set_dppu(false));
}

#[embassy_executor::task]
pub async fn usb_task(driver: Driver<'static, peripherals::USB>, cause: Cause) {
    // Numbers for private use, from https://pid.codes/1209/0001/. flash.sh looks for them.
    let mut config = Config::new(0x1209, 0x0001);
    config.manufacturer = Some("vron");
    config.product = Some("Sposcillate");
    config.serial_number = Some(uid::uid_hex());
    config.max_power = 100;

    let (mut configuration, mut bos, mut control) = ([0; 256], [0; 64], [0; 64]);
    let mut serial = State::new();
    let mut detach = DfuState::new(
        Detach,
        DfuAttributes::WILL_DETACH | DfuAttributes::CAN_DOWNLOAD,
        Duration::from_secs(1),
    );
    let mut builder = Builder::new(
        driver,
        config,
        &mut configuration,
        &mut bos,
        &mut [],
        &mut control,
    );
    let port = CdcAcmClass::new(&mut builder, &mut serial, PACKET);
    usb_dfu(&mut builder, &mut detach, |_| {});
    let mut usb = builder.build();
    join(usb.run(), messages(port, cause)).await;
}

type Port<'d> = CdcAcmClass<'d, Driver<'d, peripherals::USB>>;

async fn messages(mut port: Port<'_>, cause: Cause) {
    loop {
        port.wait_connection().await;
        // Fails when the cable is pulled out.
        let _ = send_messages(&mut port, cause).await;
    }
}

async fn send(port: &mut Port<'_>, line: Line) -> Result<(), EndpointError> {
    for part in line.bytes().chunks(usize::from(PACKET) - 1) {
        port.write_packet(part).await?;
    }
    port.write_packet(b"\r\n").await
}

async fn send_messages(port: &mut Port<'_>, cause: Cause) -> Result<(), EndpointError> {
    loop {
        // Until a program on the computer opens the port.
        while !port.dtr() {
            Timer::after_millis(100).await;
        }
        let version = env!("CARGO_PKG_VERSION");
        let hello = format_args!("Sposcillate {version}. Last start: {cause}.");
        let hello = Line::new(hello);
        send(port, hello).await?;
        let mut last = Report::START;
        while port.dtr() {
            let now = critical_section::with(|cs| REPORT.borrow(cs).get());
            let pause = if now.is_moving { 200 } else { 1000 };
            if now.is_news(&last) || now.milliseconds.wrapping_sub(last.milliseconds) >= pause {
                last = now;
                send(port, Line::new(format_args!("{now}"))).await?;
            }
            Timer::after_millis(20).await;
        }
    }
}
