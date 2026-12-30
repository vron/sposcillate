//! What happens around a reset: why there was one, and the way into the chip's own USB loader.

use core::mem::MaybeUninit;
use core::panic::PanicInfo;
use core::ptr::{read_volatile, write_volatile};

use cortex_m::peripheral::SCB;
use embassy_stm32::pac::{RCC, SYSCFG};

/// Where ST put the loader in this chip (AN2606).
const LOADER: *const u32 = 0x1FFF_C800 as _;
const LOAD: u32 = 0x10AD_F1A5;
const FAULT: u32 = 0xFA17_ED00;
/// All flags in RCC_CSR that tell what caused a reset.
const CAUSES: u32 = 0xFE80_0000;

/// A note to the program that starts after the reset. It is not cleared at the start.
#[unsafe(link_section = ".uninit.NOTE")]
static mut NOTE: MaybeUninit<[u32; 2]> = MaybeUninit::uninit();

fn leave_note(note: [u32; 2]) {
    unsafe { write_volatile((&raw mut NOTE).cast(), note) }
}

/// Call this before anything else.
///
/// The loader works only while everything is as after a reset, so it is started from here and not
/// from the running program.
pub fn first_of_all() -> Cause {
    let note: [u32; 2] = unsafe { read_volatile((&raw const NOTE).cast()) };
    leave_note([0; 2]);
    let causes = RCC.csr().read();
    RCC.csr().modify(|w| w.set_rmvf(true));
    RCC.apb2enr().modify(|w| w.set_syscfgen(true));
    SYSCFG.cfgr1().read(); // the clock needs a moment
    if note == [LOAD, !LOAD] {
        // The loader's own interrupt table goes to address 0.
        SYSCFG.cfgr1().modify(|w| w.0 = w.0 & !3 | 1);
        unsafe { cortex_m::asm::bootload(LOADER) }
    }
    if causes.0 & CAUSES == 0 || SYSCFG.cfgr1().read().0 & 3 != 0 {
        // Started by the loader, which leaves things switched on. A reset clears them.
        SCB::sys_reset()
    }
    if note[0] == FAULT {
        Cause::Fault(note[1])
    } else if causes.iwdgrstf() {
        Cause::Watchdog
    } else if causes.sftrstf() {
        Cause::Loaded
    } else if causes.porrstf() {
        Cause::PowerOn
    } else {
        Cause::Button
    }
}

/// Why the program started.
#[derive(Clone, Copy)]
pub enum Cause {
    PowerOn,
    Button,
    Loaded,
    Watchdog,
    /// In this line of a source file.
    Fault(u32),
}

impl core::fmt::Display for Cause {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        match self {
            Cause::PowerOn => f.write_str("power on"),
            Cause::Button => f.write_str("RESET"),
            Cause::Loaded => f.write_str("new firmware, or a probe"),
            Cause::Watchdog => f.write_str("the program hung, or a probe held it"),
            Cause::Fault(line) => write!(f, "a fault in the program, line {line}"),
        }
    }
}

/// The motor must be off.
pub fn into_loader() -> ! {
    leave_note([LOAD, !LOAD]);
    SCB::sys_reset()
}

/// Everything off. The driver's enable pin has a pull-up, so a reset switches the motor off.
#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    leave_note([FAULT, info.location().map_or(0, |l| l.line())]);
    SCB::sys_reset()
}
