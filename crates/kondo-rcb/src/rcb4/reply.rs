//! RCB-4 replies: `size, command, data, checksum`.
//!
//! The size byte counts the whole frame. cmd p.3 and p.26 print `04h` above data
//! replies; Rcb4BaseLib and runs with a real board (an MOV reply with two data bytes
//! carried 5) agree on the whole frame length.
//!
//! A reply names only its command code, so a late reply to an equal request cannot be
//! told apart. A transport must resynchronise after every failure.

use super::types::MAX_REPLY;
use super::{ACK, NAK};
use crate::error::{Error, Result};

/// Length of the version string (cmd p.26).
pub const VERSION_LEN: usize = 32;

/// The reply a command is answered with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Expect {
    /// `04 cmd 06 sum`.
    Ack,
    /// `len` data bytes.
    Data(u8),
    /// Logic and arithmetic commands: cmd p.5-11 show the result of `len` bytes even
    /// for destinations other than COM. Accept that or an ACK.
    ResultOrAck(u8),
}

/// A checked reply frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reply<'a> {
    /// Command code the board answers.
    pub command: u8,
    /// Bytes between the command code and the checksum.
    pub payload: &'a [u8],
}

/// A reply interpreted against an [`Expect`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Response<'a> {
    /// The board accepted the frame. It says nothing about servo motion.
    Ack,
    /// The board refused: checksum or communication error, or unassigned servo.
    Nak,
    /// Data bytes.
    Data(&'a [u8]),
}

impl<'a> Reply<'a> {
    /// Check size and checksum of exactly one frame.
    pub fn decode(frame: &'a [u8]) -> Result<Self> {
        let n = frame.len();
        if n < 4 {
            return Err(Error::Truncated);
        }
        if n > MAX_REPLY || usize::from(frame[0]) != n {
            return Err(Error::Malformed("size byte"));
        }
        let expected = crate::checksum(&frame[..n - 1]);
        if expected != frame[n - 1] {
            return Err(Error::Checksum {
                expected,
                actual: frame[n - 1],
            });
        }
        Ok(Self {
            command: frame[1],
            payload: &frame[2..n - 1],
        })
    }

    /// Interpret the reply to the command `command`.
    ///
    /// A one byte data reply equal to `0x15` is bit for bit a NAK. It is reported as
    /// [`Response::Data`] when one byte is expected; read two bytes to avoid this.
    pub fn respond_to(&self, command: u8, expect: Expect) -> Result<Response<'a>> {
        if self.command != command {
            return Err(Error::Malformed("reply to another command"));
        }
        let p = self.payload;
        Ok(match expect {
            Expect::Data(len) if p.len() == usize::from(len) => Response::Data(p),
            Expect::ResultOrAck(len) if p.len() == usize::from(len) && len != 1 => {
                Response::Data(p)
            }
            _ if p == [NAK] => Response::Nak,
            Expect::Ack | Expect::ResultOrAck(_) if p == [ACK] => Response::Ack,
            Expect::ResultOrAck(1) if p.len() == 1 => Response::Data(p),
            _ => return Err(Error::Malformed("unexpected reply length")),
        })
    }
}
