//! The extended low speed serial frame a receiver sends to the board (p.33):
//! 2400 baud, 8 data bits, even parity, 1 stop bit, eight bytes.
//!
//! p.33 says "7 byte" but draws eight, calls the button fields 6 bit in 7 bit fields
//! and the checksum "the low 6 bits" in a 7 bit field. Seven bits are used here.

use crate::error::{Error, Result};

/// Line speed.
pub const BAUD: u32 = 2400;

/// One receiver frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReceiverFrame {
    /// RCV1 bits 0-6; bit 7 is always set.
    pub command: u8,
    /// RCV2 and RCV3, high then low buttons, 0..=127 each.
    pub buttons: [u8; 2],
    /// RCV4..RCV7, 0..=127.
    pub analog: [u8; 4],
}

impl ReceiverFrame {
    /// The eight bytes.
    pub fn encode(self) -> Result<[u8; 8]> {
        let [b0, b1] = self.buttons;
        let [a, b, c, d] = self.analog;
        let fields = [self.command, b0, b1, a, b, c, d];
        if let Some(v) = fields.iter().find(|v| **v > 127) {
            return Err(Error::OutOfRange {
                what: "receiver field",
                value: i64::from(*v),
            });
        }
        let mut out = [self.command | 0x80, b0, b1, a, b, c, d, 0];
        out[7] = crate::checksum(&out[..7]) & 0x7F;
        Ok(out)
    }

    /// Decode eight bytes.
    pub fn decode(frame: [u8; 8]) -> Result<Self> {
        if frame[0] & 0x80 == 0 || frame[1..].iter().any(|b| b & 0x80 != 0) {
            return Err(Error::Malformed("bit 7 marks only the first byte"));
        }
        let expected = crate::checksum(&frame[..7]) & 0x7F;
        if expected != frame[7] {
            return Err(Error::Checksum {
                expected,
                actual: frame[7],
            });
        }
        Ok(Self {
            command: frame[0] & 0x7F,
            buttons: [frame[1], frame[2]],
            analog: [frame[3], frame[4], frame[5], frame[6]],
        })
    }
}
