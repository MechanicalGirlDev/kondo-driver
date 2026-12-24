//! Frames the board sends by itself (p.15-17). Each is switched on by a software
//! switch. The checksum has bit 7 cleared; it is taken over all preceding bytes,
//! command byte included.

use super::types::{Port, PortSet};
use crate::error::{Error, Result};

/// A notification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(variant_size_differences)]
pub enum Notification {
    /// 0xFE, every 0.5 s (p.15).
    Analog {
        /// AD0 (supply, 0.01539 V per step), AD1..AD3 (0.00532 V per step).
        values: [u16; 4],
    },
    /// 0xFF, when motion playback ends (p.16).
    MotionEnd {
        /// Ports that finished.
        ended: PortSet,
        /// Motion number per port.
        motions: [u8; 24],
    },
    /// 0xFD, every 0.5 s (p.17).
    Receiver {
        /// RCV1 (bit 7 cleared) to RCV7.
        data: [u8; 7],
    },
}

/// Total length of the notification starting with `command`, or `None`.
#[must_use]
pub const fn frame_len(command: u8) -> Option<usize> {
    match command {
        0xFE => Some(10),
        0xFF => Some(32),
        0xFD => Some(9),
        _ => None,
    }
}

impl Notification {
    /// Decode exactly one notification.
    pub fn decode(frame: &[u8]) -> Result<Self> {
        let &command = frame.first().ok_or(Error::Truncated)?;
        let len = frame_len(command).ok_or(Error::Malformed("not a notification"))?;
        if frame.len() != len {
            return Err(Error::Truncated);
        }
        let expected = crate::checksum(&frame[..len - 1]) & 0x7F;
        if expected != frame[len - 1] {
            return Err(Error::Checksum {
                expected,
                actual: frame[len - 1],
            });
        }
        let d = &frame[1..len - 1];
        Ok(match command {
            0xFE => Self::Analog {
                values: core::array::from_fn(|i| u16::from_be_bytes([d[2 * i], d[2 * i + 1]])),
            },
            0xFD => Self::Receiver {
                data: core::array::from_fn(|i| d[i]),
            },
            _ => {
                let mut ended = PortSet::EMPTY;
                for port in Port::all() {
                    // Four ports per byte, in the low nibble.
                    if d[usize::from(port.index() / 4)] & (1 << (port.index() % 4)) != 0 {
                        ended = ended.with(port);
                    }
                }
                Self::MotionEnd {
                    ended,
                    motions: core::array::from_fn(|i| d[6 + i]),
                }
            }
        })
    }
}
