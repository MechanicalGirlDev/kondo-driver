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
    /// Nothing arrives for this long; a read with a shorter timeout times out.
    Delay(Duration),
    /// These bytes arrive again and again, one copy per period, for ever.
    Chatter(Duration, Vec<u8>),
}

/// Line settings applied to the port, and the largest write it accepts at once.
#[derive(Debug, Clone, Default)]
pub struct Settings {
    /// Last baud rate set.
    pub baud: Option<u32>,
    /// Last parity set.
    pub parity: Option<Parity>,
    /// Last data bits set.
    pub data_bits: Option<DataBits>,
    /// Last stop bits set.
    pub stop_bits: Option<StopBits>,
    /// Last flow control set.
    pub flow: Option<FlowControl>,
    /// 0: a write takes everything.
    pub max_write: usize,
    /// Every write fails.
    pub broken: bool,
    /// Every write is held up this long first, whatever the port timeout: a stalled
    /// host.
    pub stall: Duration,
    /// This many of the next writes time out.
    pub fail_writes: usize,
    /// Writes time out until the output buffer is cleared.
    pub stuck_output: bool,
    /// A read of a silent line takes the whole port timeout, as a real one does.
    pub real_time: bool,
    /// When each accepted write happened.
    pub written_at: Vec<std::time::Instant>,
}

/// Shared view of [`Settings`].
pub type SettingsHandle = Arc<Mutex<Settings>>;

/// Everything written, one entry per `write` call.
pub type Log = Arc<Mutex<Vec<Vec<u8>>>>;

/// See the module docs.
#[derive(Debug)]
pub struct FakePort {
    rx: Mutex<VecDeque<Step>>,
    late: Vec<Step>,
    script: VecDeque<Vec<Step>>,
    log: Log,
    settings: SettingsHandle,
    timeout: Duration,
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
            settings: Arc::default(),
            timeout: Duration::from_secs(1),
        };
        (port, log)
    }

    /// The settings the client applies, and the write limits of the port.
    #[must_use]
    pub fn settings(&self) -> SettingsHandle {
        Arc::clone(&self.settings)
    }

    fn lock_settings(&self) -> std::sync::MutexGuard<'_, Settings> {
        self.settings.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// What is on the way before anything is written.
    pub fn preload_steps(&mut self, steps: Vec<Step>) {
        self.queue().extend(steps);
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
        let timeout = self.timeout;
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
            Some(Step::Delay(wait)) => {
                std::thread::sleep(wait.min(timeout));
                if wait > timeout {
                    rx.push_front(Step::Delay(wait - timeout));
                    return Err(idle());
                }
                drop(rx);
                self.read(buf)
            }
            Some(Step::Chatter(period, data)) => {
                std::thread::sleep(period);
                let n = buf.len().min(data.len());
                buf[..n].copy_from_slice(&data[..n]);
                let rest = data[n..].to_vec();
                rx.push_front(Step::Chatter(period, data));
                if !rest.is_empty() {
                    rx.push_front(Step::Data(rest));
                }
                Ok(n)
            }
            _ => {
                drop(rx);
                if self.lock_settings().real_time {
                    std::thread::sleep(timeout);
                }
                Err(idle())
            }
        }
    }
}

impl Write for FakePort {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let stall = self.lock_settings().stall;
        std::thread::sleep(stall);
        let max = {
            let mut settings = self.lock_settings();
            if settings.broken || settings.stuck_output {
                return Err(idle());
            }
            if settings.fail_writes > 0 {
                settings.fail_writes -= 1;
                return Err(idle());
            }
            settings.written_at.push(std::time::Instant::now());
            settings.max_write
        };
        let taken = if max == 0 {
            buf.len()
        } else {
            buf.len().min(max)
        };
        self.log
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(buf[..taken].to_vec());
        let mut late = core::mem::take(&mut self.late);
        for step in self.script.pop_front().unwrap_or_default() {
            match step {
                Step::Late(data) => self.late.push(Step::Data(data)),
                other => late.push(other),
            }
        }
        self.queue().extend(late);
        Ok(taken)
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
        self.timeout
    }
    fn set_baud_rate(&mut self, baud: u32) -> serialport::Result<()> {
        self.lock_settings().baud = Some(baud);
        Ok(())
    }
    fn set_data_bits(&mut self, bits: DataBits) -> serialport::Result<()> {
        self.lock_settings().data_bits = Some(bits);
        Ok(())
    }
    fn set_flow_control(&mut self, flow: FlowControl) -> serialport::Result<()> {
        self.lock_settings().flow = Some(flow);
        Ok(())
    }
    fn set_parity(&mut self, parity: Parity) -> serialport::Result<()> {
        self.lock_settings().parity = Some(parity);
        Ok(())
    }
    fn set_stop_bits(&mut self, bits: StopBits) -> serialport::Result<()> {
        self.lock_settings().stop_bits = Some(bits);
        Ok(())
    }
    fn set_timeout(&mut self, timeout: Duration) -> serialport::Result<()> {
        self.timeout = timeout;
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
        if matches!(what, ClearBuffer::Output | ClearBuffer::All) {
            self.lock_settings().stuck_output = false;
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
