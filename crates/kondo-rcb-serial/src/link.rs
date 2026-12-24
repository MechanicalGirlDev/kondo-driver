//! Byte-level access to a serial port.

// `core::io` is unstable, so `ErrorKind` comes from `std`.
#![allow(clippy::std_instead_of_core)]

use crate::error::{Error, Result};
use core::time::Duration;
use serialport::{ClearBuffer, DataBits, FlowControl, Parity, SerialPort, StopBits};
use std::io::{ErrorKind, Read, Write};

/// Upper bound on bytes discarded while waiting for silence.
const DRAIN_LIMIT: usize = 8192;

#[derive(Debug)]
pub(crate) struct Link {
    port: Box<dyn SerialPort>,
}

impl Link {
    pub(crate) fn open(path: &str, baud: u32, parity: Parity, timeout: Duration) -> Result<Self> {
        let port = serialport::new(path, baud)
            .timeout(timeout)
            .data_bits(DataBits::Eight)
            .parity(parity)
            .stop_bits(StopBits::One)
            .flow_control(FlowControl::None)
            .open()?;
        Ok(Self { port })
    }

    #[cfg(any(test, feature = "testing"))]
    pub(crate) fn from_port(port: Box<dyn SerialPort>) -> Self {
        Self { port }
    }

    /// One write, so that the bytes leave back to back (RCB-4 allows 150 us between
    /// them).
    pub(crate) fn send(&mut self, bytes: &[u8]) -> Result<()> {
        self.port.write_all(bytes)?;
        self.port.flush()?;
        Ok(())
    }

    /// Fill `buf`; silence for one port timeout is [`Error::Timeout`].
    pub(crate) fn read_exact(&mut self, buf: &mut [u8]) -> Result<()> {
        self.port.read_exact(buf).map_err(|e| {
            if e.kind() == ErrorKind::TimedOut {
                Error::Timeout
            } else {
                Error::Io(e)
            }
        })
    }

    pub(crate) fn read_byte(&mut self) -> Result<u8> {
        let mut b = [0u8; 1];
        self.read_exact(&mut b)?;
        Ok(b[0])
    }

    pub(crate) fn pending(&mut self) -> Result<bool> {
        Ok(self.port.bytes_to_read()? > 0)
    }

    pub(crate) fn clear_input(&mut self) -> Result<()> {
        self.port.clear(ClearBuffer::Input)?;
        Ok(())
    }

    /// Collect everything until the line is silent for one port timeout.
    pub(crate) fn read_until_quiet(&mut self) -> Result<Vec<u8>> {
        let mut all = Vec::new();
        let mut buf = [0u8; 256];
        loop {
            match self.port.read(&mut buf) {
                Ok(0) => return Ok(all),
                Ok(n) => all.extend_from_slice(&buf[..n]),
                Err(e) if e.kind() == ErrorKind::TimedOut => return Ok(all),
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(e) => return Err(e.into()),
            }
            if all.len() > DRAIN_LIMIT {
                return Err(Error::Busy);
            }
        }
    }
}
