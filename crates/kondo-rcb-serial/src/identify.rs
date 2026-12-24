//! Read-only identification, safe when the two USB ports may be swapped.

use crate::error::{Error, Result};
use crate::rcb3::Rcb3;
use crate::rcb4::{BaudRate, Rcb4};
use core::time::Duration;

/// Which board answered, with its version bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Board {
    /// RCB-4: 32 bytes.
    Rcb4(Vec<u8>),
    /// RCB-3: 64 bytes.
    Rcb3(Vec<u8>),
}

/// Identify the board on `path` at 115200 baud.
///
/// First the RCB-4 version request (`03 FD 00`, 8E1): an RCB-3 waits for `0x0D`,
/// which these bytes do not contain. Only if that gets no valid reply, the RCB-3
/// handshake (`0x0D`, 8N1), followed by the version request only when the board
/// answered `0x0D`. Nothing sent writes anything. `docs/rcb-coverage.md` says what
/// is unverified about the wrong-board case.
///
/// An RCB-4 configured for 625000 or 1250000 baud is not found here.
pub fn identify(path: &str, timeout: Duration) -> Result<Board> {
    {
        let mut board = Rcb4::open(path, BaudRate::B115200, timeout)?;
        match board.version() {
            Ok(v) => return Ok(Board::Rcb4(v)),
            Err(Error::Serial(e)) => return Err(e.into()),
            Err(Error::Io(e)) => return Err(e.into()),
            Err(_) => {}
        }
    }
    let mut board = Rcb3::open(path, timeout)?;
    Ok(Board::Rcb3(board.version()?.to_vec()))
}
