//! An in-memory [`SerialPort`] with scripted replies, for tests without a board.
//!
//! Each `write` consumes the next script entry. A read returns at most one chunk, so
//! split replies can be modelled. An empty queue times out, like a silent line.

use alloc::collections::VecDeque;
use alloc::sync::Arc;
use core::time::Duration;
use serialport::{ClearBuffer, DataBits, FlowControl, Parity, SerialPort, StopBits};
use std::io::{self, Read, Write};
use std::sync::Mutex;

/// What happens after a write.
#[derive(Debug, Clone)]
pub enum Step {
    /// These bytes arrive.
    Data(Vec<u8>),
    /// One read times out although more follows.
    Silence,
    /// These bytes arrive only after the next write: a late reply. They survive a
    /// clear of the input buffer.
    Late(Vec<u8>),
}

/// Everything written, one entry per `write` call.
pub type Log = Arc<Mutex<Vec<Vec<u8>>>>;

/// See the module docs.
#[derive(Debug)]
pub struct FakePort {
    rx: Mutex<VecDeque<Step>>,
    late: Vec<Step>,
    script: VecDeque<Vec<Step>>,
    log: Log,
}

impl FakePort {
    /// One script entry per expected write.
    #[must_use]
    pub fn new(script: Vec<Vec<Step>>) -> (Self, Log) {
        let log: Log = Arc::default();
        let port = Self {
            rx: Mutex::default(),
            late: Vec::new(),
            script: script.into(),
            log: Arc::clone(&log),
        };
        (port, log)
    }

    /// Bytes already in the input buffer.
    pub fn preload(&mut self, bytes: &[u8]) {
        self.queue().push_back(Step::Data(bytes.to_vec()));
    }

    fn queue(&self) -> std::sync::MutexGuard<'_, VecDeque<Step>> {
        self.rx.lock().unwrap_or_else(|e| e.into_inner())
    }
}

// `core::io` is unstable, so `ErrorKind` comes from `std`.
#[allow(clippy::std_instead_of_core)]
fn idle() -> io::Error {
    io::Error::new(io::ErrorKind::TimedOut, "fake port is idle")
}

impl Read for FakePort {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let mut rx = self.queue();
        match rx.pop_front() {
            Some(Step::Data(mut data)) => {
                let n = buf.len().min(data.len());
                buf[..n].copy_from_slice(&data[..n]);
                let rest = data.split_off(n);
                if !rest.is_empty() {
                    rx.push_front(Step::Data(rest));
                }
                Ok(n)
            }
            _ => Err(idle()),
        }
    }
}

impl Write for FakePort {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.log
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(buf.to_vec());
        let mut late = core::mem::take(&mut self.late);
        for step in self.script.pop_front().unwrap_or_default() {
            match step {
                Step::Late(data) => self.late.push(Step::Data(data)),
                other => late.push(other),
            }
        }
        self.queue().extend(late);
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl SerialPort for FakePort {
    fn name(&self) -> Option<String> {
        Some("fake".to_string())
    }
    fn baud_rate(&self) -> serialport::Result<u32> {
        Ok(115_200)
    }
    fn data_bits(&self) -> serialport::Result<DataBits> {
        Ok(DataBits::Eight)
    }
    fn flow_control(&self) -> serialport::Result<FlowControl> {
        Ok(FlowControl::None)
    }
    fn parity(&self) -> serialport::Result<Parity> {
        Ok(Parity::None)
    }
    fn stop_bits(&self) -> serialport::Result<StopBits> {
        Ok(StopBits::One)
    }
    fn timeout(&self) -> Duration {
        Duration::from_millis(1)
    }
    fn set_baud_rate(&mut self, _: u32) -> serialport::Result<()> {
        Ok(())
    }
    fn set_data_bits(&mut self, _: DataBits) -> serialport::Result<()> {
        Ok(())
    }
    fn set_flow_control(&mut self, _: FlowControl) -> serialport::Result<()> {
        Ok(())
    }
    fn set_parity(&mut self, _: Parity) -> serialport::Result<()> {
        Ok(())
    }
    fn set_stop_bits(&mut self, _: StopBits) -> serialport::Result<()> {
        Ok(())
    }
    fn set_timeout(&mut self, _: Duration) -> serialport::Result<()> {
        Ok(())
    }
    fn write_request_to_send(&mut self, _: bool) -> serialport::Result<()> {
        Ok(())
    }
    fn write_data_terminal_ready(&mut self, _: bool) -> serialport::Result<()> {
        Ok(())
    }
    fn read_clear_to_send(&mut self) -> serialport::Result<bool> {
        Ok(false)
    }
    fn read_data_set_ready(&mut self) -> serialport::Result<bool> {
        Ok(false)
    }
    fn read_ring_indicator(&mut self) -> serialport::Result<bool> {
        Ok(false)
    }
    fn read_carrier_detect(&mut self) -> serialport::Result<bool> {
        Ok(false)
    }
    fn bytes_to_read(&self) -> serialport::Result<u32> {
        Ok(match self.queue().front() {
            Some(Step::Data(d)) => d.len() as u32,
            _ => 0,
        })
    }
    fn bytes_to_write(&self) -> serialport::Result<u32> {
        Ok(0)
    }
    fn clear(&self, what: ClearBuffer) -> serialport::Result<()> {
        if matches!(what, ClearBuffer::Input | ClearBuffer::All) {
            self.queue().clear();
        }
        Ok(())
    }
    fn try_clone(&self) -> serialport::Result<Box<dyn SerialPort>> {
        Err(serialport::Error::new(
            serialport::ErrorKind::Unknown,
            "the fake port is not clonable",
        ))
    }
    fn set_break(&self) -> serialport::Result<()> {
        Ok(())
    }
    fn clear_break(&self) -> serialport::Result<()> {
        Ok(())
    }
}
