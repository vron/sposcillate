//! The part of the chip's flash that keeps the height while the power is off.
//!
//! The whole processor stands still while the flash is written (about 0.06 ms for two bytes) or
//! erased (up to 40 ms per page), so do neither while the motor runs.

use embassy_stm32::flash::{Blocking, FLASH_BASE, Flash};
use sposcillate_logic::memory::{PAGE, PAGES, RECORD, Storage};

/// Behind the program. `memory.x` keeps the program out of here.
const START: u32 = 112 * 1024;

const _: () = assert!(START as usize + PAGES * PAGE == embassy_stm32::flash::FLASH_SIZE);

pub struct ChipFlash(pub Flash<'static, Blocking>);

impl Storage for ChipFlash {
    fn read(&self, at: usize) -> [u8; RECORD] {
        assert!(at + RECORD <= PAGES * PAGE);
        let from = (FLASH_BASE + START as usize + at) as *const [u8; RECORD];
        // The compiler must not remember what was there before a write.
        unsafe { from.read_volatile() }
    }

    fn write(&mut self, at: usize, data: &[u8; RECORD]) {
        // What came of it is read back by the caller.
        let _ = self.0.blocking_write(START + at as u32, data);
    }

    fn erase(&mut self, page: usize) {
        let from = START + (page * PAGE) as u32;
        let _ = self.0.blocking_erase(from, from + PAGE as u32);
    }
}
