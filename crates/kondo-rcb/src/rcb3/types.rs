//! Value types of the RCB-3.

use crate::error::{Error, Result};

const fn range(what: &'static str, value: i64) -> Error {
    Error::OutOfRange { what, value }
}

/// A port, CH1..=CH24. On the wire it is 0..=23 (p.20).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Port(u8);

impl Port {
    /// From the channel number printed on the board, 1..=24.
    pub const fn channel(ch: u8) -> Result<Self> {
        if ch >= 1 && ch <= 24 {
            Ok(Self(ch - 1))
        } else {
            Err(range("channel", ch as i64))
        }
    }

    /// Wire index 0..=23.
    pub const fn from_index(index: u8) -> Result<Self> {
        if index < 24 {
            Ok(Self(index))
        } else {
            Err(range("port index", index as i64))
        }
    }

    /// Wire index 0..=23.
    #[must_use]
    pub const fn index(self) -> u8 {
        self.0
    }

    /// Channel number 1..=24.
    #[must_use]
    pub const fn number(self) -> u8 {
        self.0 + 1
    }

    /// CH1 to CH24.
    pub fn all() -> impl Iterator<Item = Self> {
        (0..24).map(Self)
    }
}

/// A set of ports. Wire form is three bytes: CH1-8, CH9-16, CH17-24, lowest channel
/// in bit 0 (p.18, p.19, p.26).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PortSet(u32);

impl PortSet {
    /// No port.
    pub const EMPTY: Self = Self(0);
    /// All 24 ports.
    pub const ALL: Self = Self(0x00FF_FFFF);

    /// This set with `port` added.
    #[must_use]
    pub const fn with(self, port: Port) -> Self {
        Self(self.0 | 1 << port.index())
    }

    /// Whether `port` is in the set.
    #[must_use]
    pub const fn contains(self, port: Port) -> bool {
        self.0 & (1 << port.index()) != 0
    }

    /// Members in ascending order.
    pub fn iter(self) -> impl Iterator<Item = Port> {
        Port::all().filter(move |p| self.contains(*p))
    }

    /// Wire bytes.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; 3] {
        let b = self.0.to_le_bytes();
        [b[0], b[1], b[2]]
    }

    /// From wire bytes.
    #[must_use]
    pub const fn from_bytes(b: [u8; 3]) -> Self {
        Self(u32::from_le_bytes([b[0], b[1], b[2], 0]))
    }
}

impl FromIterator<Port> for PortSet {
    fn from_iter<I: IntoIterator<Item = Port>>(iter: I) -> Self {
        iter.into_iter().fold(Self::EMPTY, Self::with)
    }
}

/// A relative servo angle parameter, 1..=32767; 16384 is the home position
/// (p.10, p.21).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Angle(u16);

impl Angle {
    /// The home position.
    pub const HOME: Self = Self(16384);

    /// Checked constructor from the raw parameter.
    pub const fn new(raw: u16) -> Result<Self> {
        if raw >= 1 && raw <= 32767 {
            Ok(Self(raw))
        } else {
            Err(range("angle", raw as i64))
        }
    }

    /// From an offset to home, -16383..=16383. p.10 prints +16384 as the upper end,
    /// which would be the parameter 32768 (TTL low).
    pub const fn from_offset(offset: i16) -> Result<Self> {
        if offset >= -16383 && offset <= 16383 {
            Ok(Self((16384 + offset as i32) as u16))
        } else {
            Err(range("angle offset", offset as i64))
        }
    }

    /// Raw parameter.
    #[must_use]
    pub const fn raw(self) -> u16 {
        self.0
    }

    /// Offset to home.
    #[must_use]
    pub const fn offset(self) -> i16 {
        (self.0 as i32 - 16384) as i16
    }
}

/// Motion or scenario number: 0..=79 are M1..M80, 80..=84 are S1..S5 (p.19).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotionNumber(u8);

impl MotionNumber {
    /// Checked constructor from the wire value.
    pub const fn new(raw: u8) -> Result<Self> {
        if raw <= 84 {
            Ok(Self(raw))
        } else {
            Err(range("motion number", raw as i64))
        }
    }

    /// Motion M1..=M80.
    pub const fn motion(number: u8) -> Result<Self> {
        if number >= 1 && number <= 80 {
            Ok(Self(number - 1))
        } else {
            Err(range("motion", number as i64))
        }
    }

    /// Scenario S1..=S5.
    pub const fn scenario(number: u8) -> Result<Self> {
        if number >= 1 && number <= 5 {
            Ok(Self(79 + number))
        } else {
            Err(range("scenario", number as i64))
        }
    }

    /// Wire value.
    #[must_use]
    pub const fn raw(self) -> u8 {
        self.0
    }

    /// Whether it names a motion, not a scenario.
    #[must_use]
    pub const fn is_motion(self) -> bool {
        self.0 < 80
    }
}

/// Movement speed, 1..=255; 0 is prohibited (p.20).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Speed(u8);

impl Speed {
    /// Checked constructor.
    pub const fn new(speed: u8) -> Result<Self> {
        if speed == 0 {
            Err(range("speed", 0))
        } else {
            Ok(Self(speed))
        }
    }

    /// The value.
    #[must_use]
    pub const fn value(self) -> u8 {
        self.0
    }
}

/// Analog input AD1..=AD3, wire 0..=2 (p.29).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Analog {
    /// AD1.
    Ad1,
    /// AD2.
    Ad2,
    /// AD3.
    Ad3,
}

impl Analog {
    /// Wire value.
    #[must_use]
    pub const fn index(self) -> u8 {
        match self {
            Self::Ad1 => 0,
            Self::Ad2 => 1,
            Self::Ad3 => 2,
        }
    }

    /// From the wire value.
    pub const fn from_index(i: u8) -> Result<Self> {
        match i {
            0 => Ok(Self::Ad1),
            1 => Ok(Self::Ad2),
            2 => Ok(Self::Ad3),
            _ => Err(range("analog input", i as i64)),
        }
    }
}
