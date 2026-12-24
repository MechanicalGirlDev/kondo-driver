//! RCB-4 client.

use crate::error::{Error, Result};
use crate::link::Link;
use crate::sent::{REPEATS, Sent};
use core::time::Duration;
use kondo_rcb::rcb4::ram::{
    self, BlockTable, ServoBlock, ServoReading, SupplyVoltage, SystemRegister,
};
use kondo_rcb::rcb4::rom::{self, Layout};
use kondo_rcb::rcb4::{
    Command, Dest, FrameCount, IcsNumber, MAX_FRAME, MAX_REPLY, Position, RamAddr, Reply, Response,
    ServoMap, ServoParam, ServoTarget, UpdateFlag, VERSION_LEN, code,
};
use kondo_rcb::{Hazard, HoldMayFree, PersistentWrite};
use serialport::Parity;
use std::time::Instant;

pub use kondo_rcb::rcb4::ram::BaudRate;

/// Silence before each frame of the send-only path. fw p.9: the board gives up a
/// command when 150 us pass between two bytes; 20 ms also covers 128 bytes still on
/// the way through a USB adapter at 115200.
const RESYNC_PAUSE: Duration = Duration::from_millis(20);

/// What the board answered. NAK is reported as [`Error::Nak`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    /// The frame was accepted. It says nothing about servo motion.
    Ack,
    /// Data bytes.
    Data(Vec<u8>),
}

/// Client for one RCB-4.
///
/// A call that exchanges frames takes at most one timeout ([`Self::recover`]: four),
/// plus two for the probe of a new client. The `send_*` methods read nothing and do
/// not depend on the timeout.
///
/// For a command that can move or write, [`Error::ResultUnknown`] means it went out
/// and its fate is unknown; every other error means it was not sent, or the board
/// refused it ([`Error::Nak`]). Earlier steps of a call with several exchanges may
/// have taken effect.
#[derive(Debug)]
pub struct Rcb4 {
    link: Link,
    /// Command code of the exchange that failed.
    failed: Option<u8>,
    /// Nothing is known about what is still on the way from the board.
    fresh: bool,
}

impl Rcb4 {
    /// Open `path` with 8E1. `timeout` is the total time of one call.
    ///
    /// Nothing is sent here, so that the `send_*` methods work on a board that does
    /// not answer. The first other call drains the line and probes it first.
    pub fn open(path: &str, baud: BaudRate, timeout: Duration) -> Result<Self> {
        let port = Link::device(path, baud.bps(), timeout)?;
        Self::adopt(port, baud, timeout)
    }

    /// The line settings of this board, for a new client.
    pub(crate) fn adopt(
        port: Box<dyn serialport::SerialPort>,
        baud: BaudRate,
        timeout: Duration,
    ) -> Result<Self> {
        Ok(Self {
            link: Link::with_port(port, baud.bps(), Parity::Even, timeout)?,
            failed: None,
            fresh: true,
        })
    }

    /// Wrap an open port (tests): set up and treated like a newly opened one.
    #[cfg(any(test, feature = "testing"))]
    pub fn from_port(port: Box<dyn serialport::SerialPort>, baud: BaudRate) -> Result<Self> {
        Self::adopt(port, baud, Duration::from_secs(1))
    }

    /// Skip the probe of a new client. Only for a line known to carry nothing old.
    #[cfg(any(test, feature = "testing"))]
    pub fn assume_synchronized(&mut self) {
        self.fresh = false;
    }

    /// Change the total time of one call.
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.link.set_timeout(timeout);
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
        let deadline = self.start()?;
        self.transact(command, deadline)
    }

    /// Send a ROM write, home position, servo setting or board state command. A
    /// `0x7FFF` target is not confirmed by this; see [`Self::execute_7fff`].
    pub fn execute_confirmed(
        &mut self,
        command: &Command,
        _confirmation: PersistentWrite,
    ) -> Result<Outcome> {
        if command.hazard() == Some(Hazard::HoldMayFree) {
            return Err(Error::NeedsConfirmation(Hazard::HoldMayFree));
        }
        let deadline = self.start()?;
        self.transact(command, deadline)
    }

    /// Send a movement that contains `0x7FFF`.
    pub fn execute_7fff(
        &mut self,
        command: &Command,
        _confirmation: HoldMayFree,
    ) -> Result<Outcome> {
        match command.hazard() {
            Some(hazard) if hazard != Hazard::HoldMayFree => Err(Error::NeedsConfirmation(hazard)),
            _ => {
                let deadline = self.start()?;
                self.transact(command, deadline)
            }
        }
    }

    fn transact(&mut self, command: &Command, deadline: Instant) -> Result<Outcome> {
        if self.failed.is_some() {
            return Err(Error::Desynchronized);
        }
        let mut buf = [0u8; MAX_FRAME];
        let frame = command.encode(&mut buf)?;
        // Input nobody asked for, such as a second copy of a reply, means the line
        // cannot be trusted either.
        if self.link.pending()? {
            let _ = self.sync(deadline, self.link.timeout() / 4)?;
        }
        let acts = acts(command);
        // Only a later step of a call with several exchanges can get here this late.
        if acts && deadline.saturating_duration_since(Instant::now()) < self.link.timeout() / 2 {
            return Err(Error::TooLate);
        }
        match self.exchange(command, frame, deadline) {
            Err(Error::Nak) => Err(Error::Nak),
            Err(e) => {
                self.failed = Some(command.code());
                Err(if acts {
                    Error::ResultUnknown(Box::new(e))
                } else {
                    e
                })
            }
            ok => ok,
        }
    }

    /// The deadline of a call that starts now. A new client, or one with input
    /// nobody asked for, first drains and probes the line with two timeouts of its
    /// own, so that the probe takes nothing from the call.
    fn start(&mut self) -> Result<Instant> {
        if self.failed.is_some() {
            return Err(Error::Desynchronized);
        }
        if self.fresh || self.link.pending()? {
            let timeout = self.link.timeout();
            let _ = self.sync(Instant::now() + timeout * 2, timeout / 4)?;
        }
        Ok(self.link.deadline())
    }

    fn exchange(&mut self, command: &Command, frame: &[u8], deadline: Instant) -> Result<Outcome> {
        self.link.send(frame, deadline)?;
        let mut reply = [0u8; MAX_REPLY];
        let size = self.link.read_byte(deadline)?;
        let n = usize::from(size);
        if !(4..=MAX_REPLY).contains(&n) {
            return Err(Error::Unexpected(size));
        }
        reply[0] = size;
        self.link.read_exact(&mut reply[1..n], deadline)?;
        if self.link.pending()? {
            return Err(Error::Stray);
        }
        let reply = Reply::decode(&reply[..n])?;
        match reply.respond_to(command.code(), command.expects())? {
            Response::Ack => Ok(Outcome::Ack),
            Response::Data(d) => Ok(Outcome::Data(d.to_vec())),
            Response::Nak => Err(Error::Nak),
        }
    }

    /// Drain, probe, drain. Returns the data of the probe's reply.
    ///
    /// The probe's command code differs from the failed one. The board handles
    /// commands in order, so nothing older can follow its reply.
    pub(crate) fn sync(&mut self, deadline: Instant, quiet: Duration) -> Result<Vec<u8>> {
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
        self.link
            .read_until_quiet(&mut Vec::new(), quiet, deadline)?;
        let mut buf = [0u8; MAX_FRAME];
        self.link.send(probe.encode(&mut buf)?, deadline)?;
        let mut got = vec![self.link.read_byte(deadline)?];
        self.link.read_at_least(&mut got, len, deadline)?;
        self.link.read_until_quiet(&mut got, quiet, deadline)?;
        let tail = got.len().checked_sub(len).ok_or(Error::Timeout)?;
        let reply = Reply::decode(&got[tail..])?;
        match reply.respond_to(probe.code(), probe.expects())? {
            Response::Nak => Err(Error::Nak),
            response => {
                self.failed = None;
                self.fresh = false;
                Ok(match response {
                    Response::Data(d) => d.to_vec(),
                    _ => Vec::new(),
                })
            }
        }
    }

    /// Resynchronise after a failure. Takes at most four timeouts, and assumes that
    /// a late reply does not come after one timeout of silence.
    pub fn recover(&mut self) -> Result<()> {
        let timeout = self.link.timeout();
        let _ = self.sync(Instant::now() + timeout * 4, timeout)?;
        Ok(())
    }

    fn data(&mut self, command: &Command, deadline: Instant) -> Result<Vec<u8>> {
        if let Some(hazard) = command.hazard() {
            return Err(Error::NeedsConfirmation(hazard));
        }
        match self.transact(command, deadline)? {
            Outcome::Data(d) => Ok(d),
            Outcome::Ack => Err(Error::Unexpected(kondo_rcb::rcb4::ACK)),
        }
    }

    /// The 32 byte version string. Also the read-only identification of the board.
    pub fn version(&mut self) -> Result<Vec<u8>> {
        let deadline = self.start()?;
        self.data(&Command::Version, deadline)
    }

    /// Communication check.
    pub fn ping(&mut self) -> Result<()> {
        let _ = self.execute(&Command::Acknowledge { long: true })?;
        Ok(())
    }

    /// Read RAM. One byte reads are widened to two, so that data `0x15` is never
    /// mistaken for a NAK.
    pub fn read_ram(&mut self, address: u16, len: u8) -> Result<Vec<u8>> {
        let deadline = self.start()?;
        self.ram(address, len, deadline)
    }

    fn ram(&mut self, address: u16, len: u8, deadline: Instant) -> Result<Vec<u8>> {
        if len != 1 {
            return self.data(&ram::read(address, len)?, deadline);
        }
        let first = RamAddr::new(address)?.value();
        let start = first.min(RamAddr::END - 2);
        let mut data = self.data(&ram::read(start, 2)?, deadline)?;
        Ok(vec![data.swap_remove(usize::from(first - start))])
    }

    fn system(&mut self, deadline: Instant) -> Result<SystemRegister> {
        let d = self.ram(ram::SYSTEM, 2, deadline)?;
        Ok(SystemRegister(u16::from_le_bytes([d[0], d[1]])))
    }

    /// The system register.
    pub fn system_register(&mut self) -> Result<SystemRegister> {
        let deadline = self.start()?;
        self.system(deadline)
    }

    /// For the typed builders of [`rom`], which keep the baud bits.
    fn system_write(&mut self, command: &Command, deadline: Instant) -> Result<()> {
        let _ = self.transact(command, deadline)?;
        Ok(())
    }

    /// Stop the ROM program (and the jump vector); servo output stays on.
    pub fn suspend_rom_program(&mut self) -> Result<()> {
        let deadline = self.start()?;
        let system = self.system(deadline)?;
        self.system_write(&rom::suspend(system)?, deadline)
    }

    /// Run the ROM program again, with jump vector and ICS on.
    pub fn resume_rom_program(&mut self) -> Result<()> {
        let deadline = self.start()?;
        let system = self.system(deadline)?;
        self.system_write(&rom::resume(system)?, deadline)
    }

    /// Play a HeartToHeart4 motion: suspend, reset the program counter, CALL, resume.
    /// The five exchanges share one timeout.
    ///
    /// If a step fails the ROM program may be left suspended.
    pub fn play_motion(&mut self, layout: Layout, number: u8) -> Result<()> {
        let deadline = self.start()?;
        let system = self.system(deadline)?;
        for command in layout.play_motion(number, system)? {
            self.system_write(&command, deadline)?;
        }
        Ok(())
    }

    fn movement(&mut self, command: &Command, deadline: Instant) -> Result<()> {
        if let Some(hazard) = command.hazard() {
            return Err(Error::NeedsConfirmation(hazard));
        }
        let _ = self.transact(command, deadline)?;
        Ok(())
    }

    /// Command one servo.
    pub fn set_servo(
        &mut self,
        ics: IcsNumber,
        frames: FrameCount,
        target: ServoTarget,
    ) -> Result<()> {
        let command = Command::SingleServo {
            ics,
            update: UpdateFlag::Set,
            frames,
            target,
        };
        let deadline = self.start()?;
        self.movement(&command, deadline)
    }

    /// Command several servos in one frame.
    pub fn set_servos(
        &mut self,
        frames: FrameCount,
        targets: &ServoMap<ServoTarget>,
    ) -> Result<()> {
        let deadline = self.start()?;
        self.movement(&together(frames, targets), deadline)
    }

    /// Ask the board to switch the servos' torque off. An ACK is not proof that they
    /// are limp. If the board does not answer, use [`Self::send_free`].
    pub fn free(&mut self, servos: &[IcsNumber]) -> Result<()> {
        self.set_servos(FrameCount::ONE, &all(servos, ServoTarget::Free))
    }

    /// Hold by sending each servo the position last measured, and return them.
    ///
    /// Nothing is sent when the ICS output is off, when a servo has mixing with a
    /// gain other than 0, or without a measured position in range. The board gives
    /// no age for that register: a servo that stopped answering keeps an old value,
    /// and would be moved there.
    ///
    /// The checks and the write are separate exchanges. A running ROM program can
    /// switch the ICS output, change mixing or move a servo in between; use
    /// [`Self::suspend_rom_program`] first where that matters.
    pub fn hold_measured(&mut self, servos: &[IcsNumber]) -> Result<ServoMap<Position>> {
        // From the measured value to the second mixing gain (fw p.16).
        const FROM: u16 = ServoReading::OFFSET;
        const LEN: usize = ServoBlock::LEN - FROM as usize;
        let deadline = self.start()?;
        if !self.system(deadline)?.has(SystemRegister::ICS) {
            return Err(Error::IcsOutputOff);
        }
        let table = self.table(deadline)?;
        let blocks = self.blocks::<LEN>(&table, servos, FROM, deadline)?;
        let mut targets = ServoMap::new();
        let mut held = ServoMap::new();
        for ics in servos {
            let missing = || Error::NoPosition(ics.value());
            let block = blocks.get(*ics).ok_or_else(missing)?;
            // +16 and +19 of the block; bit 7 is the sign (fw p.18).
            let gains = [block[16 - FROM as usize], block[19 - FROM as usize]];
            if gains.iter().any(|g| g & 0x7F != 0) {
                return Err(Error::MixingActive(ics.value()));
            }
            let measured = ServoReading {
                measured: i16::from_le_bytes([block[0], block[1]]),
                output: 0,
            };
            let position = measured.measured_position().ok_or_else(missing)?;
            let _ = targets.insert(*ics, ServoTarget::Position(position));
            let _ = held.insert(*ics, position);
        }
        self.movement(&together(FrameCount::ONE, &targets), deadline)?;
        Ok(held)
    }

    /// Send the word `0x7FFF`. This is **not** the ordinary way to hold, which is
    /// [`Self::hold_measured`]: see [`HoldMayFree::TEXT`].
    pub fn send_7fff(&mut self, servos: &[IcsNumber], confirmation: HoldMayFree) -> Result<()> {
        let command = together(FrameCount::ONE, &all(servos, ServoTarget::Hold));
        let _ = self.execute_7fff(&command, confirmation)?;
        Ok(())
    }

    fn unanswered(&mut self, commands: &[Command]) -> Result<Sent> {
        let mut frames = Vec::new();
        for command in commands {
            let mut buf = [0u8; MAX_FRAME];
            frames.push(command.encode(&mut buf)?.to_vec());
        }
        // Replies may arrive later: whatever happens next has to recover first.
        if let Some(command) = commands.first() {
            let _ = self.failed.get_or_insert(command.code());
        }
        let mut steps = Vec::new();
        for _ in 0..REPEATS {
            steps.extend(frames.iter().map(|f| (RESYNC_PAUSE, f.as_slice())));
        }
        self.link.send_unanswered(&steps)?;
        Ok(Sent {
            frames: steps.len(),
        })
    }

    /// Send FREE without reading anything: works while desynchronised and with a
    /// dead reply line. Each frame goes out [`REPEATS`] times after a pause.
    ///
    /// A running ROM program can overwrite the targets; see
    /// [`Self::send_stop_and_free`].
    pub fn send_free(&mut self, servos: &[IcsNumber]) -> Result<Sent> {
        let free = together(FrameCount::ONE, &all(servos, ServoTarget::Free));
        self.unanswered(&[free])
    }

    /// Switch the ROM program and jump vector off without reading anything.
    pub fn send_stop_rom_program(&mut self) -> Result<Sent> {
        self.unanswered(&[rom::stop_rom_program()?])
    }

    /// Stop the ROM program, then FREE, without reading anything.
    pub fn send_stop_and_free(&mut self, servos: &[IcsNumber]) -> Result<Sent> {
        let free = together(FrameCount::ONE, &all(servos, ServoTarget::Free));
        self.unanswered(&[rom::stop_rom_program()?, free])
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

    fn table(&mut self, deadline: Instant) -> Result<BlockTable> {
        let d = self.ram(ram::ICS_ASSIGNMENT, BlockTable::LEN, deadline)?;
        Ok(BlockTable::from_ram(&d)?)
    }

    /// The servo assignment table of the board.
    pub fn block_table(&mut self) -> Result<BlockTable> {
        let deadline = self.start()?;
        self.table(deadline)
    }

    /// Measured and output registers of `servos`, in as few reads as the 128 byte
    /// limit allows, within one timeout. Unassigned servos are absent.
    pub fn read_positions(
        &mut self,
        table: &BlockTable,
        servos: &[IcsNumber],
    ) -> Result<ServoMap<ServoReading>> {
        let deadline = self.start()?;
        self.positions(table, servos, deadline)
    }

    fn positions(
        &mut self,
        table: &BlockTable,
        servos: &[IcsNumber],
        deadline: Instant,
    ) -> Result<ServoMap<ServoReading>> {
        let blocks = self.blocks::<4>(table, servos, ServoReading::OFFSET, deadline)?;
        let mut out = ServoMap::new();
        for (ics, [a, b, c, d]) in blocks.iter() {
            let reading = ServoReading {
                measured: i16::from_le_bytes([a, b]),
                output: i16::from_le_bytes([c, d]),
            };
            let _ = out.insert(ics, reading);
        }
        Ok(out)
    }

    /// `N` bytes at `offset` of each assigned servo's block.
    fn blocks<const N: usize>(
        &mut self,
        table: &BlockTable,
        servos: &[IcsNumber],
        offset: u16,
        deadline: Instant,
    ) -> Result<ServoMap<[u8; N]>> {
        let mut out = ServoMap::new();
        let mut from = 0;
        while let Some((start, len, next)) = table.next_span(servos, from, offset, N as u16) {
            let data = self.ram(start, len, deadline)?;
            for ics in servos.iter().filter(|s| (from..next).contains(&s.value())) {
                let Some(block) = table.address(*ics) else {
                    continue;
                };
                let at = usize::from(block + offset - start);
                let Some(&bytes) = data.get(at..).and_then(<[u8]>::first_chunk) else {
                    return Err(Error::Protocol(kondo_rcb::Error::Truncated));
                };
                let _ = out.insert(*ics, bytes);
            }
            from = next;
        }
        Ok(out)
    }
}

/// Whether a command can move a servo or write something.
const fn acts(command: &Command) -> bool {
    !matches!(
        command,
        Command::Mov { dst: Dest::Com, .. } | Command::Version | Command::Acknowledge { .. }
    )
}

fn all(servos: &[IcsNumber], target: ServoTarget) -> ServoMap<ServoTarget> {
    let mut map = ServoMap::new();
    for ics in servos {
        let _ = map.insert(*ics, target);
    }
    map
}

fn together(frames: FrameCount, targets: &ServoMap<ServoTarget>) -> Command {
    Command::ConstFrameServo {
        update: UpdateFlag::Set,
        frames,
        targets: *targets,
    }
}
