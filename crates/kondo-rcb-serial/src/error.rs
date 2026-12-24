//! Error type.

use kondo_rcb::Hazard;
use thiserror::Error;

/// Error of the transport and CLI.
#[derive(Debug, Error)]
pub enum Error {
    /// Serial port error.
    #[error("serial port error: {0}")]
    Serial(#[from] serialport::Error),
    /// I/O error.
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    /// Protocol error: a bad value or a bad frame.
    #[error("RCB protocol error: {0}")]
    Protocol(#[from] kondo_rcb::Error),
    /// Nothing, or not enough, arrived in time.
    #[error("timeout: no complete reply")]
    Timeout,
    /// Bytes arrived that are not the expected reply.
    #[error("unexpected byte {0:#04X}")]
    Unexpected(u8),
    /// The board answered NAK.
    #[error("the board refused the command (NAK)")]
    Nak,
    /// An earlier exchange failed; a late reply may still arrive. Call `recover`.
    #[error("link desynchronised after an earlier failure; call recover")]
    Desynchronized,
    /// More bytes arrived than the reply has.
    #[error("more bytes than one reply")]
    Stray,
    /// A servo has no measured position to hold at.
    #[error("no measured position for ICS {0}")]
    NoPosition(u8),
    /// The measured positions are not refreshed, so none can be held.
    #[error("the ICS output is off (system register bit 0): measured values may be old")]
    IcsOutputOff,
    /// Mixing would shift the held target.
    #[error("mixing is active for ICS {0}: it would shift the target")]
    MixingActive(u8),
    /// The board on the port is not the one the command is for.
    #[error("another board answered on this port")]
    WrongBoard,
    /// Input did not become quiet.
    #[error("the line never became quiet")]
    Busy,
    /// The command needs explicit confirmation.
    #[error("refused without explicit confirmation: {0}")]
    NeedsConfirmation(Hazard),
}

/// `Result` alias of this crate.
pub type Result<T> = core::result::Result<T, Error>;
