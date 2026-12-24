//! RCB-4 client.

use crate::error::{Error, Result};
use crate::link::Link;
use core::time::Duration;
use kondo_rcb::PersistentWrite;
use kondo_rcb::rcb4::ram::{self, BlockTable, ServoReading, SupplyVoltage, SystemRegister};
use kondo_rcb::rcb4::rom::{self, Layout};
use kondo_rcb::rcb4::{
    Command, FrameCount, IcsNumber, MAX_FRAME, MAX_REPLY, RamAddr, Reply, Response, ServoMap,
    ServoParam, ServoTarget, UpdateFlag, VERSION_LEN, code,
};
use serialport::Parity;

pub use kondo_rcb::rcb4::ram::BaudRate;

/// What the board answered. NAK is reported as [`Error::Nak`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    /// The frame was accepted. It says nothing about servo motion.
    Ack,
    /// Data bytes.
    Data(Vec<u8>),
}

/// Client for one RCB-4.
#[derive(Debug)]
pub struct Rcb4 {
    link: Link,
    /// Command code of the exchange that failed.
    failed: Option<u8>,
}

impl Rcb4 {
    /// Open `path` with 8E1. `timeout` is the longest silence accepted.
    pub fn open(path: &str, baud: BaudRate, timeout: Duration) -> Result<Self> {
        Ok(Self {
            link: Link::open(path, baud.bps(), Parity::Even, timeout)?,
            failed: None,
        })
    }

    /// Wrap an open port (tests).
    #[cfg(any(test, feature = "testing"))]
    #[must_use]
    pub fn from_port(port: Box<dyn serialport::SerialPort>) -> Self {
        Self {
            link: Link::from_port(port),
            failed: None,
        }
    }

    /// Whether [`Self::recover`] is needed.
    #[must_use]
    pub const fn is_desynchronized(&self) -> bool {
        self.failed.is_some()
    }

    /// Send a command that needs no confirmation.
    pub fn execute(&mut self, command: &Command) -> Result<Outcome> {
        if let Some(hazard) = command.hazard() {
            return Err(Error::NeedsConfirmation(hazard));
        }
        self.transact(command)
    }

    /// Send any command, including ROM writes, home positions and servo settings.
    pub fn execute_confirmed(
        &mut self,
        command: &Command,
        _confirmation: PersistentWrite,
    ) -> Result<Outcome> {
        self.transact(command)
    }

    fn transact(&mut self, command: &Command) -> Result<Outcome> {
        if self.failed.is_some() {
            return Err(Error::Desynchronized);
        }
        let mut buf = [0u8; MAX_FRAME];
        let frame = command.encode(&mut buf)?;
        let result = self.exchange(command, frame);
        if result.as_ref().is_err_and(|e| !matches!(e, Error::Nak)) {
            self.failed = Some(command.code());
        }
        result
    }

    fn exchange(&mut self, command: &Command, frame: &[u8]) -> Result<Outcome> {
        self.link.clear_input()?;
        self.link.send(frame)?;
        let mut reply = [0u8; MAX_REPLY];
        let size = self.link.read_byte()?;
        let n = usize::from(size);
        if !(4..=MAX_REPLY).contains(&n) {
            return Err(Error::Unexpected(size));
        }
        reply[0] = size;
        self.link.read_exact(&mut reply[1..n])?;
        let reply = Reply::decode(&reply[..n])?;
        match reply.respond_to(command.code(), command.expects())? {
            Response::Ack => Ok(Outcome::Ack),
            Response::Data(d) => Ok(Outcome::Data(d.to_vec())),
            Response::Nak => Err(Error::Nak),
        }
    }

    /// Resynchronise after a failure.
    ///
    /// Waits for silence, sends a probe whose command code differs from the failed
    /// one, and discards everything up to the probe's reply. The board handles
    /// commands in order, so nothing older can follow it.
    pub fn recover(&mut self) -> Result<()> {
        let probe = if self.failed == Some(code::VERSION) {
            Command::Acknowledge { long: true }
        } else {
            Command::Version
        };
        let len = if probe == Command::Version {
            VERSION_LEN + 3
        } else {
            4
        };
        // Until it succeeds, remember this probe as the failed exchange, so that a
        // repeated recover asks with the other one and cannot accept the late answer.
        self.failed = Some(probe.code());
        let _stale = self.link.read_until_quiet()?;
        let mut buf = [0u8; MAX_FRAME];
        self.link.send(probe.encode(&mut buf)?)?;
        let got = self.link.read_until_quiet()?;
        let tail = got.len().checked_sub(len).ok_or(Error::Timeout)?;
        let reply = Reply::decode(&got[tail..])?;
        match reply.respond_to(probe.code(), probe.expects())? {
            Response::Nak => Err(Error::Nak),
            _ => {
                self.failed = None;
                Ok(())
            }
        }
    }

    fn data(&mut self, command: &Command) -> Result<Vec<u8>> {
        match self.execute(command)? {
            Outcome::Data(d) => Ok(d),
            Outcome::Ack => Err(Error::Unexpected(kondo_rcb::rcb4::ACK)),
        }
    }

    /// The 32 byte version string. Also the read-only identification of the board.
    pub fn version(&mut self) -> Result<Vec<u8>> {
        self.data(&Command::Version)
    }

    /// Communication check.
    pub fn ping(&mut self) -> Result<()> {
        let _ = self.execute(&Command::Acknowledge { long: true })?;
        Ok(())
    }

    /// Read RAM. One byte reads are widened to two, so that data `0x15` is never
    /// mistaken for a NAK.
    pub fn read_ram(&mut self, address: u16, len: u8) -> Result<Vec<u8>> {
        if len != 1 {
            return self.data(&ram::read(address, len)?);
        }
        let first = RamAddr::new(address)?.value();
        let start = first.min(RamAddr::END - 2);
        let mut data = self.data(&ram::read(start, 2)?)?;
        Ok(vec![data.swap_remove(usize::from(first - start))])
    }

    /// The system register.
    pub fn system_register(&mut self) -> Result<SystemRegister> {
        let d = self.read_ram(ram::SYSTEM, 2)?;
        Ok(SystemRegister(u16::from_le_bytes([d[0], d[1]])))
    }

    fn system_write(&mut self, command: &Command) -> Result<()> {
        // Baud bits are preserved by the typed builders.
        let _ = self.execute_confirmed(command, PersistentWrite::i_intend_to_change_the_board())?;
        Ok(())
    }

    /// Stop the ROM program (and the jump vector); servo output stays on.
    pub fn suspend_rom_program(&mut self) -> Result<()> {
        let system = self.system_register()?;
        self.system_write(&rom::suspend(system)?)
    }

    /// Run the ROM program again, with jump vector and ICS on.
    pub fn resume_rom_program(&mut self) -> Result<()> {
        let system = self.system_register()?;
        self.system_write(&rom::resume(system)?)
    }

    /// Play a HeartToHeart4 motion: suspend, reset the program counter, CALL, resume.
    ///
    /// If a step fails the ROM program may be left suspended.
    pub fn play_motion(&mut self, layout: Layout, number: u8) -> Result<()> {
        let system = self.system_register()?;
        for command in layout.play_motion(number, system)? {
            self.system_write(&command)?;
        }
        Ok(())
    }

    /// Command one servo.
    pub fn set_servo(
        &mut self,
        ics: IcsNumber,
        frames: FrameCount,
        target: ServoTarget,
    ) -> Result<()> {
        let _ = self.execute(&Command::SingleServo {
            ics,
            update: UpdateFlag::Set,
            frames,
            target,
        })?;
        Ok(())
    }

    /// Command several servos in one frame.
    pub fn set_servos(
        &mut self,
        frames: FrameCount,
        targets: &ServoMap<ServoTarget>,
    ) -> Result<()> {
        let _ = self.execute(&Command::ConstFrameServo {
            update: UpdateFlag::Set,
            frames,
            targets: *targets,
        })?;
        Ok(())
    }

    fn all(&mut self, servos: &[IcsNumber], target: ServoTarget) -> Result<()> {
        let mut map = ServoMap::new();
        for ics in servos {
            let _ = map.insert(*ics, target);
        }
        self.set_servos(FrameCount::ONE, &map)
    }

    /// Ask the board to switch the servos' torque off. An ACK is not proof that they
    /// are limp.
    pub fn free(&mut self, servos: &[IcsNumber]) -> Result<()> {
        self.all(servos, ServoTarget::Free)
    }

    /// Ask the board to hold. See [`ServoTarget::Hold`] for how well this is known.
    pub fn hold(&mut self, servos: &[IcsNumber]) -> Result<()> {
        self.all(servos, ServoTarget::Hold)
    }

    /// Change stretch or speed of servos.
    pub fn set_servo_param(
        &mut self,
        param: ServoParam,
        values: &ServoMap<u8>,
        confirmation: PersistentWrite,
    ) -> Result<()> {
        let command = Command::SetServoParam {
            param,
            values: *values,
        };
        let _ = self.execute_confirmed(&command, confirmation)?;
        Ok(())
    }

    /// Supply voltage from AD0 and its reference register.
    pub fn supply_voltage(&mut self) -> Result<SupplyVoltage> {
        let d = self.read_ram(ram::AD_REFERENCE, SupplyVoltage::READ_LEN)?;
        Ok(SupplyVoltage::from_ram(&d)?)
    }

    /// The servo assignment table of the board.
    pub fn block_table(&mut self) -> Result<BlockTable> {
        let d = self.read_ram(ram::ICS_ASSIGNMENT, BlockTable::LEN)?;
        Ok(BlockTable::from_ram(&d)?)
    }

    /// Measured and output registers of `servos`, in as few reads as the 128 byte
    /// limit allows. Unassigned servos are absent from the result.
    pub fn read_positions(
        &mut self,
        table: &BlockTable,
        servos: &[IcsNumber],
    ) -> Result<ServoMap<ServoReading>> {
        let mut out = ServoMap::new();
        let mut from = 0;
        while let Some((start, len, next)) = table.next_read(servos, from) {
            let data = self.read_ram(start, len)?;
            for ics in servos.iter().filter(|s| (from..next).contains(&s.value())) {
                let Some(block) = table.address(*ics) else {
                    continue;
                };
                let at = usize::from(block + ServoReading::OFFSET - start);
                let Some(&[a, b, c, d]) = data.get(at..at + 4) else {
                    return Err(Error::Protocol(kondo_rcb::Error::Truncated));
                };
                let reading = ServoReading {
                    measured: i16::from_le_bytes([a, b]),
                    output: i16::from_le_bytes([c, d]),
                };
                let _ = out.insert(*ics, reading);
            }
            from = next;
        }
        Ok(out)
    }
}
