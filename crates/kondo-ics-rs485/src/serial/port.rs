//! Serial port operations

use crate::error::{CliError, Result};
use core::time::Duration;
use serialport::SerialPort;
use std::io::{Read, Write};

/// ICS line settings: 8 data bits, even parity, 1 stop bit (manual v2.9 p.11).
fn settings(path: &str, baud_rate: u32, timeout: Duration) -> serialport::SerialPortBuilder {
    serialport::new(path, baud_rate)
        .timeout(timeout)
        .data_bits(serialport::DataBits::Eight)
        .parity(serialport::Parity::Even)
        .stop_bits(serialport::StopBits::One)
        .flow_control(serialport::FlowControl::None)
}

/// Serial port for ICS communication
#[derive(Debug)]
pub struct IcsSerialPort {
    port: Box<dyn SerialPort>,
    /// A reply was refused or missing, so bytes of it may still arrive.
    stale: bool,
    /// Position frames of a batch have been sent and their replies not read yet.
    batch_open: bool,
    /// Last position frame written without reading its reply, per servo ID.
    unanswered: [Option<[u8; 3]>; 32],
    /// Opened at 115200 bps, where servo 0 does not mask its position reply.
    legacy_speed: bool,
    /// Bit N: RAM parameters of servo N were written through this port.
    ram_written: u32,
}

impl IcsSerialPort {
    /// Open the serial port
    ///
    /// # Arguments
    /// * `port_path` - Serial port path (e.g., `/dev/ttyUSB0`)
    /// * `baud_rate` - Baud rate (115200, 625000, 1250000)
    /// * `timeout` - Timeout duration
    pub fn open(port_path: &str, baud_rate: u32, timeout: Duration) -> Result<Self> {
        let port = settings(port_path, baud_rate, timeout).open()?;

        Ok(Self::wrap(port))
    }

    fn wrap(port: Box<dyn SerialPort>) -> Self {
        let legacy_speed = port.baud_rate().is_ok_and(|baud| baud == 115_200);
        Self {
            legacy_speed,
            ram_written: 0,
            port,
            stale: false,
            batch_open: false,
            unanswered: [None; 32],
        }
    }

    /// Wrap an already-open port.
    ///
    /// Test-only seam: everything above this type (the whole ICS transaction layer,
    /// including the RS-485 echo handling and the resync scan) is otherwise reachable
    /// only through a physical serial device. See [`crate::serial::fake::FakePort`].
    ///
    /// Behind the `testing` feature so hs-hal's bus loop can be driven the same way.
    #[cfg(any(test, feature = "testing"))]
    pub fn from_port(port: Box<dyn SerialPort>) -> Self {
        Self::wrap(port)
    }

    /// The reply header of a position command, with the one documented exception
    /// undone: for compatibility with ICS2.0, servo 0 at 115200 bps answers a
    /// position command (only) with the MSB set, `0x80` (manual v2.9 pp.13, 15).
    /// The masked `0x00` stays accepted. Page 14's example note words the same
    /// exception confusingly; to be confirmed on a servo.
    pub(crate) fn position_header(&self, command: u8, header: u8) -> u8 {
        if self.is_legacy_position(command) && header == command {
            0x00
        } else {
            header
        }
    }

    /// Whether the reply to `command` may carry the same byte as `command`.
    pub(crate) fn is_legacy_position(&self, command: u8) -> bool {
        self.legacy_speed && command == 0x80
    }

    /// Whether bytes are waiting to be read.
    pub(crate) fn has_pending(&self) -> Result<bool> {
        Ok(self.port.bytes_to_read()? != 0)
    }

    /// Note a write to a servo's RAM parameters. It is never forgotten: reopen
    /// the port after power-cycling the servo.
    pub(crate) fn note_ram_write(&mut self, id: u8) {
        self.ram_written |= 1u32.checked_shl(u32::from(id)).unwrap_or(0);
    }

    /// Whether [`Self::note_ram_write`] was called for this servo.
    pub(crate) fn ram_written(&self, id: u8) -> bool {
        self.ram_written & 1u32.checked_shl(u32::from(id)).unwrap_or(0) != 0
    }

    /// Whether [`Self::note_ram_write`] was called for any servo.
    pub(crate) fn any_ram_written(&self) -> bool {
        self.ram_written != 0
    }

    /// Note that the receive stream can no longer be trusted.
    pub(crate) fn mark_stale(&mut self) {
        self.stale = true;
    }

    /// Whether [`Self::mark_stale`] was called since the last drain.
    pub(crate) fn is_stale(&self) -> bool {
        self.stale
    }

    /// Note whether a batch is waiting for its replies.
    pub(crate) fn set_batch_open(&mut self, open: bool) {
        self.batch_open = open;
    }

    /// Whether [`Self::set_batch_open`] said so, with no drain since.
    pub(crate) fn batch_open(&self) -> bool {
        self.batch_open
    }

    /// Remember a position frame whose reply is read later (batch mode).
    pub(crate) fn note_unanswered(&mut self, id: u8, frame: [u8; 3]) {
        if let Some(slot) = self.unanswered.get_mut(usize::from(id)) {
            *slot = Some(frame);
        }
    }

    /// The last frame noted by [`Self::note_unanswered`] for this servo.
    pub(crate) fn unanswered(&self, id: u8) -> Option<[u8; 3]> {
        self.unanswered.get(usize::from(id)).copied().flatten()
    }

    /// Send data
    pub fn write(&mut self, data: &[u8]) -> Result<()> {
        self.port.write_all(data)?;
        Ok(())
    }

    /// Flush the buffer
    pub fn flush(&mut self) -> Result<()> {
        self.port.flush()?;
        Ok(())
    }

    /// Read exactly the specified number of bytes
    pub fn read_exact(&mut self, buf: &mut [u8]) -> Result<()> {
        self.port.read_exact(buf)?;
        Ok(())
    }

    /// Check how many bytes are available and read them
    #[allow(dead_code)]
    pub fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        let n = self.port.read(buf)?;
        Ok(n)
    }

    /// Get the current timeout
    #[allow(dead_code)]
    pub fn timeout(&self) -> Duration {
        self.port.timeout()
    }

    /// Set the timeout
    #[allow(dead_code)]
    pub fn set_timeout(&mut self, timeout: Duration) -> Result<()> {
        self.port.set_timeout(timeout)?;
        Ok(())
    }

    /// Ensure the receive buffer is cleared (discard any remaining data)
    pub fn drain_input_buffer(&mut self) -> Result<()> {
        // First, clear the buffer at the OS level
        self.port.clear(serialport::ClearBuffer::Input)?;

        // Discard any remaining data
        loop {
            let bytes_available = self.port.bytes_to_read().unwrap_or(0);
            if bytes_available == 0 {
                break;
            }
            let mut discard = vec![0u8; bytes_available as usize];
            let _ = self.port.read(&mut discard);
        }
        self.stale = false;
        self.batch_open = false;
        Ok(())
    }

    /// Check whether this is a timeout error
    // `core::io` is unstable on stable Rust, so `ErrorKind` has to come from `std`.
    #[allow(clippy::std_instead_of_core)]
    pub fn is_timeout_error(err: &CliError) -> bool {
        match err {
            CliError::Io(io_err) => io_err.kind() == std::io::ErrorKind::TimedOut,
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_line_is_opened_8e1_without_flow_control() {
        let built = format!(
            "{:?}",
            settings("/dev/x", 1_250_000, Duration::from_millis(5))
        );
        for field in [
            "baud_rate: 1250000",
            "data_bits: Eight",
            "parity: Even",
            "stop_bits: One",
            "flow_control: None",
        ] {
            assert!(built.contains(field), "{field} missing in {built}");
        }
    }
}
