//! Byte-level access to a serial port. Every operation is bounded by a deadline.

// `core::io` is unstable, so `ErrorKind` comes from `std`.
#![allow(clippy::std_instead_of_core)]

use crate::error::{Error, Result};
use core::time::Duration;
use serialport::{ClearBuffer, DataBits, FlowControl, Parity, SerialPort, StopBits};
use std::io::{ErrorKind, Read, Write};
use std::thread;
use std::time::Instant;

/// Upper bound on bytes discarded while waiting for silence.
const DRAIN_LIMIT: usize = 8192;

#[derive(Debug)]
pub(crate) struct Link {
    port: Box<dyn SerialPort>,
    timeout: Duration,
    baud: u32,
}

fn nonzero(timeout: Duration) -> Result<Duration> {
    if timeout.is_zero() {
        return Err(Error::Protocol(kondo_rcb::Error::OutOfRange {
            what: "timeout",
            value: 0,
        }));
    }
    Ok(timeout)
}

fn timed(e: std::io::Error) -> Error {
    if e.kind() == ErrorKind::TimedOut {
        Error::Timeout
    } else {
        Error::Io(e)
    }
}

/// 8 data bits, 1 stop bit, no flow control.
fn configure(port: &mut dyn SerialPort, baud: u32, parity: Parity) -> Result<()> {
    port.set_baud_rate(baud)?;
    port.set_data_bits(DataBits::Eight)?;
    port.set_parity(parity)?;
    port.set_stop_bits(StopBits::One)?;
    port.set_flow_control(FlowControl::None)?;
    Ok(())
}

impl Link {
    /// Open the device; [`Self::with_port`] sets the line.
    pub(crate) fn device(path: &str, baud: u32, timeout: Duration) -> Result<Box<dyn SerialPort>> {
        Ok(serialport::new(path, baud)
            .timeout(nonzero(timeout)?)
            .open()?)
    }

    pub(crate) fn with_port(
        mut port: Box<dyn SerialPort>,
        baud: u32,
        parity: Parity,
        timeout: Duration,
    ) -> Result<Self> {
        let timeout = nonzero(timeout)?;
        configure(port.as_mut(), baud, parity)?;
        Ok(Self {
            port,
            timeout,
            baud,
        })
    }

    pub(crate) fn timeout(&self) -> Duration {
        self.timeout
    }

    pub(crate) fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    /// The end of a call that starts now.
    pub(crate) fn deadline(&self) -> Instant {
        Instant::now() + self.timeout
    }

    /// Let the next port operation block until `deadline`, at most `cap`.
    fn arm(&mut self, deadline: Instant, cap: Option<Duration>) -> Result<()> {
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Err(Error::Timeout);
        }
        self.port.set_timeout(cap.map_or(left, |c| c.min(left)))?;
        Ok(())
    }

    /// One write call where the driver takes it all, so that the bytes leave back to
    /// back (RCB-4 allows 150 us between them). No `flush`: it waits without bound.
    pub(crate) fn send(&mut self, bytes: &[u8], deadline: Instant) -> Result<()> {
        let mut rest = bytes;
        while !rest.is_empty() {
            self.arm(deadline, None)?;
            match self.port.write(rest) {
                Ok(0) => return Err(Error::Io(ErrorKind::WriteZero.into())),
                Ok(n) => rest = rest.get(n..).unwrap_or_default(),
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(e) => return Err(timed(e)),
            }
        }
        Ok(())
    }

    /// Append what arrives next to `into`, waiting at most `wait`. `false`: nothing.
    pub(crate) fn read_more(
        &mut self,
        into: &mut Vec<u8>,
        wait: Duration,
        deadline: Instant,
    ) -> Result<bool> {
        let mut buf = [0u8; 256];
        loop {
            self.arm(deadline, Some(wait))?;
            match self.port.read(&mut buf) {
                Ok(0) => return Ok(false),
                Ok(n) => {
                    into.extend_from_slice(&buf[..n]);
                    return Ok(true);
                }
                Err(e) if e.kind() == ErrorKind::TimedOut => return Ok(false),
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(e) => return Err(e.into()),
            }
        }
    }

    pub(crate) fn read_exact(&mut self, buf: &mut [u8], deadline: Instant) -> Result<()> {
        let mut filled = 0;
        while filled < buf.len() {
            self.arm(deadline, None)?;
            match self.port.read(&mut buf[filled..]) {
                Ok(0) => return Err(Error::Timeout),
                Ok(n) => filled += n,
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(e) => return Err(timed(e)),
            }
        }
        Ok(())
    }

    pub(crate) fn read_byte(&mut self, deadline: Instant) -> Result<u8> {
        let mut b = [0u8; 1];
        self.read_exact(&mut b, deadline)?;
        Ok(b[0])
    }

    pub(crate) fn pending(&mut self) -> Result<bool> {
        Ok(self.port.bytes_to_read()? > 0)
    }

    /// Append everything to `all` until the line is silent for `quiet`. A line that
    /// does not become silent before `deadline` is [`Error::Busy`].
    pub(crate) fn read_until_quiet(
        &mut self,
        all: &mut Vec<u8>,
        quiet: Duration,
        deadline: Instant,
    ) -> Result<()> {
        loop {
            if deadline.saturating_duration_since(Instant::now()) < quiet {
                return Err(Error::Busy);
            }
            if !self.read_more(all, quiet, deadline)? {
                return Ok(());
            }
            if all.len() > DRAIN_LIMIT {
                return Err(Error::Busy);
            }
        }
    }

    /// Write each frame after its pause, reading nothing. Output still queued is
    /// discarded first. Bounded by the pauses, the line time and one timeout.
    pub(crate) fn send_unanswered(&mut self, steps: &[(Duration, &[u8])]) -> Result<()> {
        // 11 bits per byte covers 8E1.
        let line = |len: usize| Duration::from_secs_f64(len as f64 * 11.0 / f64::from(self.baud));
        let nominal: Duration = steps.iter().map(|(p, b)| *p + line(b.len())).sum();
        let times: Vec<Duration> = steps.iter().map(|(_, b)| line(b.len())).collect();
        let deadline = Instant::now() + nominal + self.timeout;
        // Best effort: a port that cannot discard can still be written to.
        let _ = self.port.clear(ClearBuffer::Output);
        for ((pause, bytes), time) in steps.iter().zip(times) {
            thread::sleep(*pause);
            if let Err(e) = self.send(bytes, deadline) {
                let _ = self.port.clear(ClearBuffer::Output);
                return Err(e);
            }
            thread::sleep(time);
        }
        Ok(())
    }
}
