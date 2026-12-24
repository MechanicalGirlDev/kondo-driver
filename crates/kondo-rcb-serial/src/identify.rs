//! Read-only identification, safe when the two USB ports may be swapped.

use crate::error::{Error, Result};
use crate::link::Link;
use crate::rcb3::{BAUD, Rcb3};
use crate::rcb4::{BaudRate, Rcb4};
use core::time::Duration;
use serialport::SerialPort;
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
/// Four probes, the first that is answered wins: the RCB-4 version request at 115200
/// (`03 FD 00`, 8E1; an RCB-3 waits for `0x0D`, which is not in it) with a quarter of
/// the time, the RCB-3 handshake (`0x0D`, 8N1) and its version request with half,
/// then the RCB-4 at 625000 and 1250000 with an eighth each. An RCB-4 that receives
/// `0x0D` drops the unfinished command (fw p.9); what an RCB-3 makes of bytes at a
/// higher baud rate is not documented, so those come last. Nothing sent writes
/// anything.
///
/// Give at least 200 ms. Replies may then be 30 ms late (10 ms for an RCB-4 at
/// 625000 or 1250000); the late reply times grow with the timeout.
pub fn identify(path: &str, timeout: Duration) -> Result<Board> {
    identify_by(|baud| Link::device(path, baud, timeout), timeout)
}

/// [`identify`] on ports from `open`, which is given the baud rate (tests).
#[cfg(any(test, feature = "testing"))]
pub fn identify_ports(
    open: impl FnMut(u32) -> Result<Box<dyn SerialPort>>,
    timeout: Duration,
) -> Result<Board> {
    identify_by(open, timeout)
}

fn identify_by(
    mut open: impl FnMut(u32) -> Result<Box<dyn SerialPort>>,
    timeout: Duration,
) -> Result<Board> {
    // Silence that ends a reply, which is first read up to its length.
    let quiet = timeout / 40;
    let rcb4 = |open: &mut dyn FnMut(u32) -> Result<Box<dyn SerialPort>>,
                baud: BaudRate,
                slice: Duration|
     -> Result<Option<Board>> {
        let mut board = Rcb4::adopt(open(baud.bps())?, baud, slice)?;
        match board.sync(Instant::now() + slice, quiet) {
            Ok(v) => Ok(Some(Board::Rcb4(v))),
            Err(e @ (Error::Serial(_) | Error::Io(_))) => Err(e),
            Err(_) => Ok(None),
        }
    };
    if let Some(found) = rcb4(&mut open, BaudRate::B115200, timeout / 4)? {
        return Ok(found);
    }
    // The RCB-3 has two replies to wait for and gets the largest share.
    let slice = timeout / 2;
    match Rcb3::adopt(open(BAUD)?, slice)?.sync(Instant::now() + slice, quiet) {
        Ok(v) => return Ok(Board::Rcb3(v.to_vec())),
        Err(e @ (Error::Serial(_) | Error::Io(_))) => return Err(e),
        Err(_) => {}
    }
    for baud in [BaudRate::B625000, BaudRate::B1250000] {
        if let Some(found) = rcb4(&mut open, baud, timeout / 8)? {
            return Ok(found);
        }
    }
    Err(Error::Timeout)
}
