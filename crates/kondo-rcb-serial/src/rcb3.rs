//! RCB-3 client.

use crate::error::{Error, Result};
use crate::link::Link;
use alloc::collections::VecDeque;
use core::time::Duration;
use kondo_rcb::PersistentWrite;
use kondo_rcb::rcb3::notify::{self, Notification};
use kondo_rcb::rcb3::{
    Command, HANDSHAKE, MAX_FRAME, MotionNumber, Options, Param, Port, PortSet, Reply, ReplyKind,
    Speed, TaughtPositions, VERSION_LEN,
};
use serialport::Parity;

/// Line speed (p.8).
pub const BAUD: u32 = 115_200;
/// Notifications kept; older ones are dropped.
const QUEUE: usize = 32;

/// Client for one RCB-3.
#[derive(Debug)]
pub struct Rcb3 {
    link: Link,
    failed: bool,
    notifications: VecDeque<Notification>,
}

impl Rcb3 {
    /// Open `path` with 115200 8N1. `timeout` is the longest silence accepted; the
    /// board may take a frame (up to about 20 ms) to answer the handshake.
    pub fn open(path: &str, timeout: Duration) -> Result<Self> {
        Ok(Self::with_link(Link::open(
            path,
            BAUD,
            Parity::None,
            timeout,
        )?))
    }

    /// Wrap an open port (tests).
    #[cfg(any(test, feature = "testing"))]
    #[must_use]
    pub fn from_port(port: Box<dyn serialport::SerialPort>) -> Self {
        Self::with_link(Link::from_port(port))
    }

    fn with_link(link: Link) -> Self {
        Self {
            link,
            failed: false,
            notifications: VecDeque::new(),
        }
    }

    /// Whether [`Self::recover`] is needed.
    #[must_use]
    pub const fn is_desynchronized(&self) -> bool {
        self.failed
    }

    /// Send a command that needs no confirmation. `None`: the command did not ask
    /// for an ACK, so nothing is known about its fate.
    pub fn execute(&mut self, command: &Command) -> Result<Option<Reply>> {
        if let Some(hazard) = command.hazard() {
            return Err(Error::NeedsConfirmation(hazard));
        }
        self.transact(command)
    }

    /// Send any command, including EEPROM writes, home positions and servo settings.
    pub fn execute_confirmed(
        &mut self,
        command: &Command,
        _confirmation: PersistentWrite,
    ) -> Result<Option<Reply>> {
        self.transact(command)
    }

    fn transact(&mut self, command: &Command) -> Result<Option<Reply>> {
        if self.failed {
            return Err(Error::Desynchronized);
        }
        let mut buf = [0u8; MAX_FRAME];
        let frame = command.encode(&mut buf)?;
        let result = self.exchange(command.reply_kind(), frame);
        self.failed = result.is_err();
        result
    }

    fn take_notification(&mut self, first: u8) -> Result<()> {
        let len = notify::frame_len(first).ok_or(Error::Unexpected(first))?;
        let mut frame = [0u8; 32];
        frame[0] = first;
        self.link.read_exact(&mut frame[1..len])?;
        let n = Notification::decode(&frame[..len])?;
        if self.notifications.len() == QUEUE {
            let _ = self.notifications.pop_front();
        }
        self.notifications.push_back(n);
        Ok(())
    }

    /// Consume what the board sent on its own; other leftover bytes are discarded.
    fn read_pending(&mut self) -> Result<()> {
        for _ in 0..1024 {
            if !self.link.pending()? {
                return Ok(());
            }
            let first = self.link.read_byte()?;
            if notify::frame_len(first).is_some() {
                // A damaged one is dropped here; no request is waiting for it.
                match self.take_notification(first) {
                    Ok(()) | Err(Error::Protocol(_) | Error::Timeout) => {}
                    Err(e) => return Err(e),
                }
            }
        }
        Err(Error::Busy)
    }

    /// The first byte that does not start a notification.
    fn first_reply_byte(&mut self, skip_notifications: bool) -> Result<u8> {
        for _ in 0..QUEUE {
            let b = self.link.read_byte()?;
            if !skip_notifications || notify::frame_len(b).is_none() {
                return Ok(b);
            }
            self.take_notification(b)?;
        }
        Err(Error::Busy)
    }

    fn handshake(&mut self) -> Result<()> {
        self.link.send(&[HANDSHAKE])?;
        match self.first_reply_byte(true)? {
            HANDSHAKE => Ok(()),
            other => Err(Error::Unexpected(other)),
        }
    }

    fn exchange(&mut self, kind: Option<ReplyKind>, frame: &[u8]) -> Result<Option<Reply>> {
        self.read_pending()?;
        // Without the handshake answer the command is not sent.
        self.handshake()?;
        self.link.send(frame)?;
        let Some(kind) = kind else {
            return Ok(None);
        };
        let mut reply = [0u8; VERSION_LEN + 1];
        reply[0] = self.first_reply_byte(!kind.may_start_like_notification())?;
        self.link.read_exact(&mut reply[1..kind.len()])?;
        Ok(Some(Reply::decode(kind, &reply[..kind.len()])?))
    }

    /// Notifications received so far, oldest first.
    pub fn poll_notifications(&mut self) -> Result<Vec<Notification>> {
        self.read_pending()?;
        Ok(self.notifications.drain(..).collect())
    }

    /// Resynchronise after a failure: wait for silence, handshake, ask for the
    /// version and require its 65 byte block to be the last thing received.
    ///
    /// The documents do not say what a board still waiting for a command does with
    /// the handshake byte; if this fails, power cycle the board.
    pub fn recover(&mut self) -> Result<()> {
        self.failed = true;
        let _stale = self.link.read_until_quiet()?;
        self.link.send(&[HANDSHAKE])?;
        if self.link.read_until_quiet()?.last() != Some(&HANDSHAKE) {
            return Err(Error::Timeout);
        }
        let mut buf = [0u8; MAX_FRAME];
        self.link.send(Command::Version.encode(&mut buf)?)?;
        let got = self.link.read_until_quiet()?;
        let len = ReplyKind::Version.len();
        let tail = got.len().checked_sub(len).ok_or(Error::Timeout)?;
        let _ = Reply::decode(ReplyKind::Version, &got[tail..])?;
        self.failed = false;
        Ok(())
    }

    fn reply(&mut self, command: &Command) -> Result<Reply> {
        self.execute(command)?.ok_or(Error::Timeout)
    }

    fn ack(&mut self, command: &Command) -> Result<()> {
        match self.reply(command)? {
            Reply::Ack => Ok(()),
            _ => Err(Error::Protocol(kondo_rcb::Error::Malformed("not an ACK"))),
        }
    }

    /// The 64 byte version block. Also the read-only identification of the board:
    /// nothing but the handshake byte is sent unless the board answers it.
    pub fn version(&mut self) -> Result<[u8; VERSION_LEN]> {
        match self.reply(&Command::Version)? {
            Reply::Version(v) => Ok(v),
            _ => Err(Error::Protocol(kondo_rcb::Error::Malformed(
                "not a version",
            ))),
        }
    }

    /// Angles measured by the teaching function. Ask a port's value with the set of
    /// teach capable ports; see [`TaughtPositions`].
    pub fn taught_positions(&mut self) -> Result<TaughtPositions> {
        match self.reply(&Command::ReadTaught)? {
            Reply::Taught(t) => Ok(t),
            _ => Err(Error::Protocol(kondo_rcb::Error::Malformed(
                "not positions",
            ))),
        }
    }

    /// One parameter to one port.
    pub fn move_port(&mut self, port: Port, speed: Speed, param: Param) -> Result<()> {
        self.ack(&Command::MovePort {
            opt: Options::ACK,
            port,
            speed,
            param,
        })
    }

    /// Parameters for all ports at once through RAM; [`Param::Nop`] leaves a port.
    /// That command #8 with the RAM option moves at once is an interpretation of p.20.
    pub fn move_ports(&mut self, speed: Speed, params: &[Param; 24]) -> Result<()> {
        self.ack(&Command::SetFrame {
            opt: Options::ACK,
            motion: MotionNumber::motion(1)?,
            position: 0,
            speed,
            params: *params,
        })
    }

    /// Send the FREE parameter to `ports`. The HeartToHeart3 manual says only Kondo
    /// robot servos obey it; a generic PWM servo may keep its torque. An ACK is not
    /// proof that anything is limp.
    pub fn free(&mut self, ports: PortSet, speed: Speed) -> Result<()> {
        let mut params = [Param::Nop; 24];
        for port in ports.iter() {
            params[usize::from(port.index())] = Param::Free;
        }
        self.move_ports(speed, &params)
    }

    /// Stop moving ports (command #6). The RCB-3 has no HOLD parameter.
    pub fn stop(&mut self, ports: PortSet) -> Result<()> {
        self.ack(&Command::Stop {
            opt: Options::ACK,
            ports,
        })
    }

    /// Play a stored motion or scenario.
    pub fn play(&mut self, number: MotionNumber) -> Result<()> {
        self.ack(&Command::Play {
            opt: Options::ACK,
            number,
        })
    }
}
