//! Value types of the RCB-4.

use crate::error::{Error, Result};

/// Largest command the board receives (fw p.9).
pub const MAX_FRAME: usize = 128;
/// Largest reply: 128 data bytes plus size, command and checksum.
pub const MAX_REPLY: usize = 131;

const fn range(what: &'static str, value: i64) -> Error {
    Error::OutOfRange { what, value }
}

/// Which half of the SIO connectors a servo is on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SioBank {
    /// SIO1 to SIO4.
    Sio1To4,
    /// SIO5 to SIO8.
    Sio5To8,
}

/// ICS device number, 0..=35 (cmd p.17).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct IcsNumber(u8);

impl IcsNumber {
    /// Number of ICS devices.
    pub const COUNT: usize = 36;

    /// Checked constructor.
    pub const fn new(number: u8) -> Result<Self> {
        if number < 36 {
            Ok(Self(number))
        } else {
            Err(range("ICS number", number as i64))
        }
    }

    /// `id * 2` on SIO1-4, `id * 2 + 1` on SIO5-8 (cmd p.17).
    pub const fn from_servo(id: u8, bank: SioBank) -> Result<Self> {
        if id >= 18 {
            return Err(range("servo ID", id as i64));
        }
        Ok(Self(match bank {
            SioBank::Sio1To4 => id * 2,
            SioBank::Sio5To8 => id * 2 + 1,
        }))
    }

    /// The number itself.
    #[must_use]
    pub const fn value(self) -> u8 {
        self.0
    }

    /// Servo ID and bank this number stands for.
    #[must_use]
    pub const fn servo(self) -> (u8, SioBank) {
        let bank = if self.0.is_multiple_of(2) {
            SioBank::Sio1To4
        } else {
            SioBank::Sio5To8
        };
        (self.0 / 2, bank)
    }

    /// All numbers in ascending order.
    pub fn all() -> impl Iterator<Item = Self> {
        (0..36).map(Self)
    }
}

/// A servo position, 3500..=11500; 7500 is the centre (cmd p.16).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Position(u16);

impl Position {
    /// Lowest position.
    pub const MIN: Self = Self(3500);
    /// Centre.
    pub const CENTER: Self = Self(7500);
    /// Highest position.
    pub const MAX: Self = Self(11500);

    /// Checked constructor; out-of-range values are errors.
    pub const fn new(value: u16) -> Result<Self> {
        if value >= 3500 && value <= 11500 {
            Ok(Self(value))
        } else {
            Err(range("position", value as i64))
        }
    }

    /// The raw value.
    #[must_use]
    pub const fn value(self) -> u16 {
        self.0
    }
}

/// A position word that is neither a position, FREE nor `0x7FFF`.
///
/// Only the decoder creates it, to show what a frame holds.
/// [`Command::encode`](super::Command::encode) refuses it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Unlisted(u16);

impl Unlisted {
    /// The raw word.
    #[must_use]
    pub const fn raw(self) -> u16 {
        self.0
    }
}

/// What a movement command asks of one servo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServoTarget {
    /// Move to a position.
    Position(Position),
    /// Ask for torque off. Wire word `0x8000` (Rcb4BaseLib; fw p.17).
    Free,
    /// Ask to hold. Wire word `0x7FFF` (Rcb4BaseLib only; fw p.17 says an *output
    /// register* of 0x7FFF means FREE). Measure on the real board before relying on it.
    Hold,
    /// Some other word seen in a decoded frame.
    Unlisted(Unlisted),
}

impl ServoTarget {
    const FREE: u16 = 0x8000;
    const HOLD: u16 = 0x7FFF;

    /// Wire word, sent low byte first.
    #[must_use]
    pub const fn word(self) -> u16 {
        match self {
            Self::Position(p) => p.value(),
            Self::Free => Self::FREE,
            Self::Hold => Self::HOLD,
            Self::Unlisted(u) => u.raw(),
        }
    }

    /// Classify a wire word. Not public: a number must not turn into a target.
    ///
    /// ```compile_fail
    /// let target = kondo_rcb::rcb4::ServoTarget::from_word(0x8000);
    /// ```
    pub(crate) const fn from_word(word: u16) -> Self {
        match word {
            Self::FREE => Self::Free,
            Self::HOLD => Self::Hold,
            _ => match Position::new(word) {
                Ok(p) => Self::Position(p),
                Err(_) => Self::Unlisted(Unlisted(word)),
            },
        }
    }
}

/// Interpolation length of a movement in frames, 1..=255 (cmd p.16).
///
/// One frame is the cycle set in the system register (10, 15, 20 or 25 ms).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameCount(u8);

impl FrameCount {
    /// One frame.
    pub const ONE: Self = Self(1);

    /// Checked constructor.
    pub const fn new(frames: u8) -> Result<Self> {
        if frames == 0 {
            Err(range("frame count", 0))
        } else {
            Ok(Self(frames))
        }
    }

    /// Number of frames.
    #[must_use]
    pub const fn value(self) -> u8 {
        self.0
    }
}

/// A RAM address, 0x0000..=0x048F (cmd p.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct RamAddr(u16);

impl RamAddr {
    /// One past the last RAM byte.
    pub const END: u16 = 0x0490;

    /// Checked constructor.
    pub const fn new(address: u16) -> Result<Self> {
        if address < Self::END {
            Ok(Self(address))
        } else {
            Err(range("RAM address", address as i64))
        }
    }

    /// The address.
    #[must_use]
    pub const fn value(self) -> u16 {
        self.0
    }
}

/// A ROM (EEPROM) address, 0x000000..=0x03FFFF (cmd p.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct RomAddr(u32);

impl RomAddr {
    /// Checked constructor.
    pub const fn new(address: u32) -> Result<Self> {
        if address <= 0x3_FFFF {
            Ok(Self(address))
        } else {
            Err(range("ROM address", address as i64))
        }
    }

    /// The address.
    #[must_use]
    pub const fn value(self) -> u32 {
        self.0
    }

    pub(crate) const fn bytes(self) -> [u8; 3] {
        let b = self.0.to_le_bytes();
        [b[0], b[1], b[2]]
    }

    pub(crate) const fn from_bytes(b: [u8; 3]) -> Result<Self> {
        Self::new(u32::from_le_bytes([b[0], b[1], b[2], 0]))
    }
}

/// Up to 128 bytes of data, without allocation.
#[derive(Clone, Copy)]
pub struct Bytes {
    len: u8,
    data: [u8; 128],
}

impl Bytes {
    /// Copy `data`; 1..=128 bytes.
    pub fn new(data: &[u8]) -> Result<Self> {
        if data.is_empty() || data.len() > 128 {
            return Err(range("data length", data.len() as i64));
        }
        let mut out = Self {
            len: data.len() as u8,
            data: [0; 128],
        };
        out.data[..data.len()].copy_from_slice(data);
        Ok(out)
    }

    /// The bytes.
    #[must_use]
    pub fn as_slice(&self) -> &[u8] {
        &self.data[..usize::from(self.len)]
    }
}

impl PartialEq for Bytes {
    fn eq(&self, other: &Self) -> bool {
        self.as_slice() == other.as_slice()
    }
}

impl Eq for Bytes {}

impl core::fmt::Debug for Bytes {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:02X?}", self.as_slice())
    }
}

/// One optional value per ICS number, iterated in ascending ICS order, which is the
/// order movement commands carry their data in (cmd p.18).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct ServoMap<T: Copy> {
    slots: [Option<T>; IcsNumber::COUNT],
}

impl<T: Copy> Default for ServoMap<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Copy> ServoMap<T> {
    /// An empty map.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            slots: [None; IcsNumber::COUNT],
        }
    }

    /// Set the value of one servo, returning the previous one.
    pub fn insert(&mut self, ics: IcsNumber, value: T) -> Option<T> {
        self.slots[usize::from(ics.value())].replace(value)
    }

    /// Value of one servo.
    #[must_use]
    pub fn get(&self, ics: IcsNumber) -> Option<T> {
        self.slots[usize::from(ics.value())]
    }

    /// Present entries in ascending ICS order.
    pub fn iter(&self) -> impl Iterator<Item = (IcsNumber, T)> + '_ {
        IcsNumber::all().filter_map(|n| self.get(n).map(|v| (n, v)))
    }

    /// Number of present entries.
    #[must_use]
    pub fn len(&self) -> usize {
        self.slots.iter().filter(|s| s.is_some()).count()
    }

    /// Whether no servo is present.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The five selection bytes: bit n of the little-endian mask is ICS n (cmd p.17-18).
    #[must_use]
    pub fn mask(&self) -> [u8; 5] {
        let mut mask = [0u8; 5];
        for (ics, _) in self.iter() {
            mask[usize::from(ics.value() / 8)] |= 1 << (ics.value() % 8);
        }
        mask
    }
}

impl<T: Copy + core::fmt::Debug> core::fmt::Debug for ServoMap<T> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_map()
            .entries(self.iter().map(|(n, v)| (n.value(), v)))
            .finish()
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    #[test]
    fn positions_never_collide_with_free_or_hold() {
        assert!(Position::new(3499).is_err());
        assert!(Position::new(3500).is_ok());
        assert!(Position::new(11500).is_ok());
        assert!(Position::new(11501).is_err());
        for word in 0..=u16::MAX {
            let target = ServoTarget::from_word(word);
            assert_eq!(target.word(), word);
            match target {
                ServoTarget::Free => assert_eq!(word, 0x8000),
                ServoTarget::Hold => assert_eq!(word, 0x7FFF),
                ServoTarget::Position(p) => {
                    assert!((3500..=11500).contains(&word) && p.value() == word);
                }
                ServoTarget::Unlisted(u) => {
                    assert!(u.raw() == word && !(3500..=11500).contains(&word));
                    assert!(word != 0x7FFF && word != 0x8000);
                }
            }
        }
        for neighbour in [0x7FFE, 0x8001, 0, 0xFFFF] {
            assert!(matches!(
                ServoTarget::from_word(neighbour),
                ServoTarget::Unlisted(_)
            ));
        }
    }
}
