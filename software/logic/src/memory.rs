//! Remembers the height and the settings while the power is off.
//!
//! The flash can only be erased a page at a time, and each page about 10,000 times. So every save
//! adds a new record after the last one, around and around through all pages. A record that was cut
//! off by a power failure has the wrong checksum, and then the one before it counts.
//!
//! Before the motor starts, a record says that the height is about to change
//! ([`Kept::is_sure`] is `false`). If the power then goes without a chance to save, the next start
//! knows that the height is not to be trusted.

use crate::config::STEPS_PER_UNIT;

pub const PAGES: usize = 8;
/// In bytes.
pub const PAGE: usize = 2048;
pub const RECORD: usize = 24;
const PER_PAGE: usize = PAGE / RECORD;
const SLOTS: usize = PAGES * PER_PAGE;
/// Change this when the meaning of a record changes. Old ones are then ignored.
const VERSION: u32 = 1;
const BLANK: [u8; RECORD] = [0xFF; RECORD];

/// What is remembered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Kept {
    /// In steps.
    pub position: i32,
    /// `false` if the motor was, or may have been, moving when the power went.
    pub is_sure: bool,
    /// Where the lower height switch opens, in steps, if it has been measured.
    pub switch: Option<i32>,
    /// Turning points in 0.01 mm, and speed in 0.01 mm per second.
    pub low: i16,
    pub high: i16,
    pub speed: i16,
}

/// The flash. Addresses count from the start of the part that is set aside for this.
pub trait Storage {
    fn read(&self, at: usize) -> [u8; RECORD];
    /// Only where it is blank.
    fn write(&mut self, at: usize, data: &[u8; RECORD]);
    fn erase(&mut self, page: usize);
}

pub struct Memory<S> {
    storage: S,
    newest: Option<Kept>,
    number: u32,
    /// The slot for the next record.
    next: usize,
    /// The page after that one is blank.
    is_ready: bool,
}

fn address(slot: usize) -> usize {
    slot / PER_PAGE * PAGE + slot % PER_PAGE * RECORD
}

/// CRC-32. The start value makes records from a firmware with other steps invalid.
fn checksum(data: &[u8]) -> u32 {
    let mut crc = !(VERSION << 16 ^ STEPS_PER_UNIT as u32);
    for byte in data {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            crc = crc >> 1 ^ if crc & 1 != 0 { 0xEDB8_8320 } else { 0 };
        }
    }
    !crc
}

fn encode(number: u32, k: &Kept) -> [u8; RECORD] {
    let mut r = [0; RECORD];
    r[0..4].copy_from_slice(&number.to_le_bytes());
    r[4..8].copy_from_slice(&k.position.to_le_bytes());
    r[8..12].copy_from_slice(&k.switch.unwrap_or(i32::MIN).to_le_bytes());
    r[12..14].copy_from_slice(&k.low.to_le_bytes());
    r[14..16].copy_from_slice(&k.high.to_le_bytes());
    r[16..18].copy_from_slice(&k.speed.to_le_bytes());
    r[18] = k.is_sure.into();
    let sum = checksum(&r[..20]);
    r[20..].copy_from_slice(&sum.to_le_bytes());
    r
}

fn decode(r: &[u8; RECORD]) -> Option<(u32, Kept)> {
    let word = |i: usize| [r[i], r[i + 1], r[i + 2], r[i + 3]];
    let half = |i: usize| i16::from_le_bytes([r[i], r[i + 1]]);
    if *r == BLANK || checksum(&r[..20]) != u32::from_le_bytes(word(20)) {
        return None;
    }
    let switch = i32::from_le_bytes(word(8));
    let kept = Kept {
        position: i32::from_le_bytes(word(4)),
        is_sure: r[18] == 1,
        switch: (switch != i32::MIN).then_some(switch),
        low: half(12),
        high: half(14),
        speed: half(16),
    };
    Some((u32::from_le_bytes(word(0)), kept))
}

impl<S: Storage> Memory<S> {
    /// Finds the newest record.
    pub fn new(storage: S) -> Self {
        let mut memory = Self {
            storage,
            newest: None,
            number: 0,
            next: 0,
            is_ready: false,
        };
        for slot in 0..SLOTS {
            if let Some((number, kept)) = decode(&memory.storage.read(address(slot)))
                && (memory.newest.is_none() || number > memory.number)
            {
                memory.newest = Some(kept);
                memory.number = number;
                memory.next = (slot + 1) % SLOTS;
            }
        }
        memory
    }

    pub fn newest(&self) -> Option<Kept> {
        self.newest
    }

    /// Takes about 1 ms, or nothing if this is what the newest record says already.
    /// Returns `false` if it could not be saved.
    pub fn save(&mut self, kept: Kept) -> bool {
        if self.newest == Some(kept) {
            return true;
        }
        let record = encode(self.number + 1, &kept);
        // A slot may hold half a record from a power failure, or be worn out. Then use the next.
        for _ in 0..PER_PAGE {
            let at = address(self.next);
            let is_blank = self.storage.read(at) == BLANK;
            if is_blank {
                self.storage.write(at, &record);
            } else if self.next.is_multiple_of(PER_PAGE) {
                // The start of a page that was never erased. `tidy` does that.
                return false;
            }
            self.next = (self.next + 1) % SLOTS;
            if self.next.is_multiple_of(PER_PAGE) {
                self.is_ready = false;
            }
            if is_blank && self.storage.read(at) == record {
                self.number += 1;
                self.newest = Some(kept);
                return true;
            }
        }
        false
    }

    /// Erases ahead, so that [`Self::save`] never has to wait for it. Call this when the motor
    /// stands still. Takes up to 40 ms, about once per 85 saves.
    pub fn tidy(&mut self) {
        if self.is_ready {
            return;
        }
        let page = self.next / PER_PAGE;
        if self.next.is_multiple_of(PER_PAGE) && !self.is_blank(page) {
            self.storage.erase(page);
            return; // the page after it next time, since the watchdog doesn't wait for two
        }
        let ahead = (page + 1) % PAGES;
        // On a full lap the newest record is never there, as it is in this page or the one before.
        if !self.is_blank(ahead) {
            self.storage.erase(ahead);
        }
        self.is_ready = true;
    }

    fn is_blank(&self, page: usize) -> bool {
        (0..PER_PAGE).all(|i| self.storage.read(page * PAGE + i * RECORD) == BLANK)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Behaves like the chip: two bytes at a time, only where it is blank.
    #[derive(Clone)]
    struct Fake {
        bytes: Vec<u8>,
        /// The power goes after this many writes of two bytes.
        left: usize,
        erased: [u32; PAGES],
        /// Writes here do nothing.
        broken: Option<usize>,
    }

    impl Fake {
        fn new(fill: u8) -> Self {
            Self {
                bytes: vec![fill; PAGES * PAGE],
                left: usize::MAX,
                erased: [0; PAGES],
                broken: None,
            }
        }
    }

    impl Storage for Fake {
        fn read(&self, at: usize) -> [u8; RECORD] {
            self.bytes[at..at + RECORD].try_into().unwrap()
        }

        fn write(&mut self, at: usize, data: &[u8; RECORD]) {
            assert_eq!(self.read(at), BLANK, "written twice");
            for i in (0..RECORD).step_by(2) {
                if self.left == 0 || self.broken == Some(at) {
                    return;
                }
                self.left -= 1;
                self.bytes[at + i..at + i + 2].copy_from_slice(&data[i..i + 2]);
            }
        }

        fn erase(&mut self, page: usize) {
            if self.left > 0 {
                self.bytes[page * PAGE..][..PAGE].fill(0xFF);
                self.erased[page] += 1;
            }
        }
    }

    fn at(position: i32) -> Kept {
        Kept {
            position,
            is_sure: position % 2 == 0,
            switch: (position % 3 == 0).then_some(-position),
            low: -5,
            high: 2500,
            speed: 200,
        }
    }

    /// The power goes and comes back.
    fn restart(m: Memory<Fake>) -> Memory<Fake> {
        let mut storage = m.storage;
        storage.left = usize::MAX;
        Memory::new(storage)
    }

    #[test]
    fn remembers() {
        // New chips are blank, but anything may be there.
        for fill in [0xFF, 0x00, 0x5A] {
            let mut m = Memory::new(Fake::new(fill));
            assert_eq!(m.newest(), None);
            m.tidy();
            for i in -5..5 {
                assert!(m.save(at(i)));
                m = restart(m);
                assert_eq!(m.newest(), Some(at(i)));
            }
        }
    }

    #[test]
    fn the_same_again_is_not_written() {
        let mut m = Memory::new(Fake::new(0xFF));
        m.save(at(1));
        let bytes = m.storage.bytes.clone();
        assert!(m.save(at(1)));
        assert_eq!(m.storage.bytes, bytes);
    }

    #[test]
    fn goes_around_and_wears_all_pages_alike() {
        let mut m = Memory::new(Fake::new(0xFF));
        for i in 0..100_000 {
            m.tidy();
            assert!(m.save(at(i)));
            if i % 97 == 0 {
                m = restart(m);
                assert_eq!(m.newest(), Some(at(i)));
            }
        }
        let laps = 100_000 / SLOTS as u32;
        for n in m.storage.erased {
            assert!((laps - 1..=laps + 1).contains(&n), "{n} of {laps}");
        }
    }

    #[test]
    fn a_page_is_ready_even_if_nothing_is_tidied_for_a_while() {
        for before in 0..SLOTS as i32 + 10 {
            let mut m = Memory::new(Fake::new(0xFF));
            for i in 0..before {
                m.tidy();
                m.save(at(i));
            }
            m.tidy();
            m.tidy();
            for i in 0..PER_PAGE as i32 {
                assert!(m.save(at(1000 + i)), "{i} after {before}");
            }
        }
    }

    #[test]
    fn power_goes_at_any_moment() {
        for before in 1..SLOTS as i32 + 100 {
            let mut m = Memory::new(Fake::new(0xFF));
            for i in 0..before {
                m.tidy();
                m.save(at(i));
            }
            m.tidy();
            for left in 0..RECORD / 2 {
                m.storage.left = left;
                assert!(!m.save(at(5000)));
                m = restart(m);
                assert_eq!(m.newest(), Some(at(before - 1)), "{left} after {before}");
                m.tidy();
            }
            assert!(m.save(at(5000)));
            assert_eq!(restart(m).newest(), Some(at(5000)));
        }
    }

    #[test]
    fn worn_out_places_are_passed() {
        let mut m = Memory::new(Fake::new(0xFF));
        m.storage.broken = Some(address(3));
        for i in 0..10 {
            m.tidy();
            assert!(m.save(at(i)));
        }
        assert_eq!(restart(m).newest(), Some(at(9)));
    }

    #[test]
    fn a_wrong_bit_is_noticed() {
        let mut m = Memory::new(Fake::new(0xFF));
        m.save(at(1));
        m.save(at(2));
        for bit in 0..RECORD * 8 {
            let mut damaged = m.storage.clone();
            damaged.bytes[RECORD + bit / 8] ^= 1 << (bit % 8);
            assert_eq!(Memory::new(damaged).newest(), Some(at(1)));
        }
    }
}
