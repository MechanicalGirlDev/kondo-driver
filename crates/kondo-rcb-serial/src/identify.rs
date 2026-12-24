//! Read-only identification, safe when the two USB ports may be swapped.

use crate::error::{Error, Result};
use crate::rcb3::Rcb3;
use crate::rcb4::{BaudRate, Rcb4};
use core::time::Duration;
use std::time::Instant;

/// Which board answered, with its version bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Board {
    /// RCB-4: 32 bytes.
    Rcb4(Vec<u8>),
    /// RCB-3: 64 bytes.
    Rcb3(Vec<u8>),
}

/// Identify the board on `path`, within `timeout` in total.
///
/// Four probes of a quarter of the timeout each, the first that is answered wins:
/// the RCB-4 version request at 115200 (`03 FD 00`, 8E1; an RCB-3 waits for `0x0D`,
/// which is not in it), the RCB-3 handshake (`0x0D`, 8N1) with its version request
/// only when `0x0D` comes back, then the RCB-4 at 625000 and 1250000. An RCB-4 that
/// receives `0x0D` drops the unfinished command (fw p.9); what an RCB-3 makes of
/// bytes at a higher baud rate is not documented, so those come last. Nothing sent
/// writes anything.
///
/// Give at least 200 ms: the RCB-3 may take 20 ms to answer the handshake.
pub fn identify(path: &str, timeout: Duration) -> Result<Board> {
    let slice = timeout / 4;
    let rcb4 = |baud| -> Result<Option<Board>> {
        let mut board = Rcb4::open(path, baud, slice)?;
        match board.sync(Instant::now() + slice, slice / 4) {
            Ok(v) => Ok(Some(Board::Rcb4(v))),
            Err(e @ (Error::Serial(_) | Error::Io(_))) => Err(e),
            Err(_) => Ok(None),
        }
    };
    if let Some(found) = rcb4(BaudRate::B115200)? {
        return Ok(found);
    }
    match Rcb3::open(path, slice)?.sync(Instant::now() + slice, slice / 4) {
        Ok(v) => return Ok(Board::Rcb3(v.to_vec())),
        Err(e @ (Error::Serial(_) | Error::Io(_))) => return Err(e),
        Err(_) => {}
    }
    for baud in [BaudRate::B625000, BaudRate::B1250000] {
        if let Some(found) = rcb4(baud)? {
            return Ok(found);
        }
    }
    Err(Error::Timeout)
}
