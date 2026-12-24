//! Error types.

use core::fmt;

/// Error of the RCB protocol crate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A value is outside its documented range. Nothing is ever clamped.
    OutOfRange {
        /// What the value is.
        what: &'static str,
        /// The rejected value.
        value: i64,
    },
    /// The encoded command would exceed the board's limit.
    TooLong {
        /// Bytes needed.
        required: usize,
        /// Bytes allowed.
        limit: usize,
    },
    /// The bytes are fewer than the frame needs.
    Truncated,
    /// The checksum does not match.
    Checksum {
        /// Checksum computed over the received bytes.
        expected: u8,
        /// Checksum received.
        actual: u8,
    },
    /// The frame is not a defined command or reply.
    Malformed(&'static str),
    /// A position command names the same servo twice.
    Duplicate,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::OutOfRange { what, value } => write!(f, "{what} out of range: {value}"),
            Self::TooLong { required, limit } => {
                write!(f, "command too long: {required} bytes, limit {limit}")
            }
            Self::Truncated => write!(f, "truncated frame"),
            Self::Checksum { expected, actual } => {
                write!(
                    f,
                    "checksum mismatch: expected {expected:#04X}, got {actual:#04X}"
                )
            }
            Self::Malformed(why) => write!(f, "malformed frame: {why}"),
            Self::Duplicate => write!(f, "the same servo was given twice"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` alias for this crate.
pub type Result<T> = core::result::Result<T, Error>;
