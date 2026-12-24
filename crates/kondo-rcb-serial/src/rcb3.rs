//! RCB-3 client.

use crate::error::{Error, Result};
use crate::link::Link;
use crate::sent::{REPEATS, Sent};
use alloc::collections::VecDeque;
use core::time::Duration;
use kondo_rcb::PersistentWrite;
use kondo_rcb::rcb3::notify::{self, Notification};
use kondo_rcb::rcb3::{
    Command, HANDSHAKE, MAX_FRAME, MotionNumber, Options, Param, Port, PortSet, Reply, ReplyKind,
    Speed, TaughtPositions, VERSION_LEN,
};
use serialport::Parity;
use std::time::Instant;

/// Line speed (p.8).
pub const BAUD: u32 = 115_200;
/// Notifications kept; older ones are dropped.
const QUEUE: usize = 32;
/// Pause before each handshake of the send-only path.
const RESYNC_PAUSE: Duration = Duration::from_millis(20);
/// Wait after the handshake instead of reading its answer (p.8: up to a frame).
const HANDSHAKE_WAIT: Duration = Duration::from_millis(25);
/// Silence after which bytes that start like a notification are taken as a reply.
const SETTLE: Duration = Duration::from_millis(20);

/// Client for one RCB-3.
///
/// A call takes at most one timeout ([`Self::recover`]: four), plus two for the
/// probe of a new client, plus half of one when the handshake answer of a command
/// that acts comes late. The `send_*` methods read nothing.
///
/// For a command that moves or writes, [`Error::ResultUnknown`] means it went out and
/// its fate is unknown; every other error means it was not sent.
#[derive(Debug)]
pub struct Rcb3 {
    link: Link,
    failed: bool,
    /// Nothing is known about what is still on the way from the board.
    fresh: bool,
    notifications: VecDeque<Notification>,
}

impl Rcb3 {
    /// Open `path` with 115200 8N1. `timeout` is the total time of one call; the
    /// board may take a frame (up to about 20 ms) to answer the handshake.
    ///
    /// Nothing is sent here. The first call that expects an answer drains the line
    /// and probes it first.
    pub fn open(path: &str, timeout: Duration) -> Result<Self> {
        let port = Link::device(path, BAUD, timeout)?;
        Self::adopt(port, timeout)
    }

    /// The line settings of this board, for a new client.
    pub(crate) fn adopt(port: Box<dyn serialport::SerialPort>, timeout: Duration) -> Result<Self> {
        Ok(Self {
            link: Link::with_port(port, BAUD, Parity::None, timeout)?,
            failed: false,
            fresh: true,
            notifications: VecDeque::new(),
        })
    }

    /// Wrap an open port (tests): set up and treated like a newly opened one.
    #[cfg(any(test, feature = "testing"))]
    pub fn from_port(port: Box<dyn serialport::SerialPort>) -> Result<Self> {
        Self::adopt(port, Duration::from_secs(1))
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
        if self.fresh {
            // The probe has two timeouts of its own.
            let timeout = self.link.timeout();
            let _ = self.sync(Instant::now() + timeout * 2, timeout / 4)?;
        }
        let deadline = self.link.deadline();
        let result = self.exchange(command.reply_kind(), frame, deadline);
        self.failed = result.is_err();
        result
    }

    fn keep(&mut self, notification: Notification) {
        if self.notifications.len() == QUEUE {
            let _ = self.notifications.pop_front();
        }
        self.notifications.push_back(notification);
    }

    fn take_notification(&mut self, first: u8, deadline: Instant) -> Result<()> {
        let len = notify::frame_len(first).ok_or(Error::Unexpected(first))?;
        let mut frame = [0u8; 32];
        frame[0] = first;
        self.link.read_exact(&mut frame[1..len], deadline)?;
        let n = Notification::decode(&frame[..len])?;
        self.keep(n);
        Ok(())
    }

    /// Consume what the board sent on its own; other leftover bytes are discarded.
    fn read_pending(&mut self, deadline: Instant) -> Result<()> {
        for _ in 0..1024 {
            if !self.link.pending()? {
                return Ok(());
            }
            let first = self.link.read_byte(deadline)?;
            if notify::frame_len(first).is_some() {
                // A damaged one is dropped here; no request is waiting for it.
                match self.take_notification(first, deadline) {
                    Ok(()) | Err(Error::Protocol(_) | Error::Timeout) => {}
                    Err(e) => return Err(e),
                }
            }
        }
        Err(Error::Busy)
    }

    /// The first byte that does not start a notification.
    fn first_reply_byte(&mut self, deadline: Instant) -> Result<u8> {
        for _ in 0..QUEUE {
            let b = self.link.read_byte(deadline)?;
            if notify::frame_len(b).is_none() {
                return Ok(b);
            }
            self.take_notification(b, deadline)?;
        }
        Err(Error::Busy)
    }

    fn fill(&mut self, got: &mut Vec<u8>, len: usize, deadline: Instant) -> Result<()> {
        while got.len() < len {
            if !self.link.read_more(got, self.link.timeout(), deadline)? {
                return Err(Error::Timeout);
            }
        }
        Ok(())
    }

    /// A data reply, whose first byte may be anything, with notifications possibly in
    /// front of it. A notification is one only if something follows it.
    fn data_reply(&mut self, kind: ReplyKind, deadline: Instant) -> Result<Reply> {
        let len = kind.len();
        let settle = SETTLE.min(self.link.timeout() / 4);
        let mut got = Vec::new();
        // #23 starts with the high byte of the supply word (p.28), which no supply
        // brings to 0xFD: such a byte always starts a notification.
        if kind == ReplyKind::Analog {
            got.push(self.first_reply_byte(deadline)?);
        }
        for _ in 0..=QUEUE {
            self.fill(&mut got, 1, deadline)?;
            let note = notify::frame_len(got[0]);
            self.fill(&mut got, len, deadline)?;
            let reply = Reply::decode(kind, &got[..len]);
            if let Some(n) = note {
                if reply.is_ok() {
                    // Until there is enough for a notification and something follows
                    // the reply, or the line is silent.
                    while got.len() < n.max(len + 1)
                        && self.link.read_more(&mut got, settle, deadline)?
                    {}
                    if got.len() == len {
                        return Ok(reply?);
                    }
                    // "This reply, then a notification" and "a notification, then
                    // more" can both fit, e.g. #15 answering 254. Do not guess.
                    let next = got.get(len).and_then(|b| notify::frame_len(*b));
                    let note_fits = got
                        .get(..n)
                        .is_some_and(|f| Notification::decode(f).is_ok());
                    if next.is_some() && note_fits {
                        return Err(Error::Stray);
                    }
                } else {
                    self.fill(&mut got, n, deadline)?;
                }
                if let Some(Ok(notification)) = got.get(..n).map(Notification::decode) {
                    self.keep(notification);
                    let _ = got.drain(..n);
                    continue;
                }
            }
            // Only a notification may follow a reply.
            let mut rest = got.split_off(len);
            if let Some(&first) = rest.first() {
                let n = notify::frame_len(first).ok_or(Error::Stray)?;
                self.fill(&mut rest, n, deadline)?;
                self.keep(Notification::decode(&rest[..n])?);
            }
            return Ok(reply?);
        }
        Err(Error::Busy)
    }

    fn handshake(&mut self, deadline: Instant) -> Result<()> {
        self.link.send(&[HANDSHAKE], deadline)?;
        match self.first_reply_byte(deadline)? {
            HANDSHAKE => Ok(()),
            other => Err(Error::Unexpected(other)),
        }
    }

    fn exchange(
        &mut self,
        kind: Option<ReplyKind>,
        frame: &[u8],
        deadline: Instant,
    ) -> Result<Option<Reply>> {
        self.read_pending(deadline)?;
        // Without the handshake answer the command is not sent.
        self.handshake(deadline)?;
        // Commands that move or write answer with an ACK or not at all. The board is
        // already waiting, so a late handshake does not shorten their reply's time:
        // it gets at least half a timeout.
        let acts = matches!(kind, None | Some(ReplyKind::Ack));
        let deadline = if acts {
            deadline.max(Instant::now() + self.link.timeout() / 2)
        } else {
            deadline
        };
        self.deliver(kind, frame, deadline).map_err(|e| {
            if acts {
                Error::ResultUnknown(Box::new(e))
            } else {
                e
            }
        })
    }

    fn deliver(
        &mut self,
        kind: Option<ReplyKind>,
        frame: &[u8],
        deadline: Instant,
    ) -> Result<Option<Reply>> {
        self.link.send(frame, deadline)?;
        let Some(kind) = kind else {
            return Ok(None);
        };
        if kind == ReplyKind::Ack {
            let byte = self.first_reply_byte(deadline)?;
            return Ok(Some(Reply::decode(kind, &[byte])?));
        }
        Ok(Some(self.data_reply(kind, deadline)?))
    }

    /// Notifications received so far, oldest first.
    pub fn poll_notifications(&mut self) -> Result<Vec<Notification>> {
        let deadline = self.link.deadline();
        self.read_pending(deadline)?;
        Ok(self.notifications.drain(..).collect())
    }

    /// Drain, handshake, ask for the version and require its 65 byte block to be the
    /// last thing received. Returns the block.
    pub(crate) fn sync(&mut self, deadline: Instant, quiet: Duration) -> Result<[u8; VERSION_LEN]> {
        self.failed = true;
        self.link
            .read_until_quiet(&mut Vec::new(), quiet, deadline)?;
        self.link.send(&[HANDSHAKE], deadline)?;
        let mut got = vec![self.link.read_byte(deadline)?];
        self.link.read_until_quiet(&mut got, quiet, deadline)?;
        if got.last() != Some(&HANDSHAKE) {
            return Err(Error::Timeout);
        }
        let mut buf = [0u8; MAX_FRAME];
        self.link
            .send(Command::Version.encode(&mut buf)?, deadline)?;
        let len = ReplyKind::Version.len();
        let mut got = vec![self.link.read_byte(deadline)?];
        self.link.read_at_least(&mut got, len, deadline)?;
        self.link.read_until_quiet(&mut got, quiet, deadline)?;
        let tail = got.len().checked_sub(len).ok_or(Error::Timeout)?;
        let Reply::Version(version) = Reply::decode(ReplyKind::Version, &got[tail..])? else {
            return Err(Error::Protocol(kondo_rcb::Error::Malformed(
                "not a version",
            )));
        };
        self.failed = false;
        self.fresh = false;
        Ok(version)
    }

    /// Resynchronise after a failure. Takes at most four timeouts.
    ///
    /// The documents do not say what a board still waiting for a command does with
    /// the handshake byte; if this fails, power cycle the board.
    pub fn recover(&mut self) -> Result<()> {
        let timeout = self.link.timeout();
        let _ = self.sync(Instant::now() + timeout * 4, timeout)?;
        Ok(())
    }

    /// Handshake and command, [`REPEATS`] times, reading nothing.
    fn unanswered(&mut self, commands: &[Command]) -> Result<Sent> {
        let mut frames = Vec::new();
        for command in commands {
            let mut buf = [0u8; MAX_FRAME];
            frames.push(command.encode(&mut buf)?.to_vec());
        }
        self.failed = true;
        let mut steps: Vec<(Duration, &[u8])> = Vec::new();
        for _ in 0..REPEATS {
            for frame in &frames {
                steps.push((RESYNC_PAUSE, &[HANDSHAKE]));
                steps.push((HANDSHAKE_WAIT, frame));
            }
        }
        self.link.send_unanswered(&steps)?;
        Ok(Sent {
            frames: REPEATS * frames.len(),
        })
    }

    /// Send FREE without reading anything or asking for an ACK: works while
    /// desynchronised and with a dead reply line. A motion that is playing can
    /// overwrite it; see [`Self::send_stop_and_free`].
    ///
    /// p.8 gives no timeout for an unfinished command. If the board still waits for
    /// the rest of one, the first copy completes it with whatever it holds; the
    /// later copies are then read from their start.
    pub fn send_free(&mut self, ports: PortSet) -> Result<Sent> {
        self.unanswered(&[free_frame(ports)?])
    }

    /// Command #6 without reading anything.
    ///
    /// **It can have no effect**: the three copies are 21 bytes with their
    /// handshakes, and a board still waiting for the rest of a longer command (up to
    /// 54 bytes) takes all of them as its data. Use [`Self::send_stop_and_free`] or
    /// [`Self::send_free`], whose frames are long enough. No zero padding: the
    /// documents do not say what the board does with such bytes, and they would
    /// complete the unfinished command with zeros.
    pub fn send_stop(&mut self, ports: PortSet) -> Result<Sent> {
        self.unanswered(&[stop_frame(ports)?])
    }

    /// Stop, then FREE, without reading anything.
    pub fn send_stop_and_free(&mut self, ports: PortSet) -> Result<Sent> {
        self.unanswered(&[stop_frame(ports)?, free_frame(ports)?])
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

/// Options of the send-only path: no ACK, RAM.
const SILENT: Options = Options {
    ack: false,
    eeprom: false,
    force: false,
};

fn some(ports: PortSet) -> Result<PortSet> {
    if ports == PortSet::EMPTY {
        return Err(Error::Protocol(kondo_rcb::Error::OutOfRange {
            what: "number of ports",
            value: 0,
        }));
    }
    Ok(ports)
}

fn stop_frame(ports: PortSet) -> Result<Command> {
    Ok(Command::Stop {
        opt: SILENT,
        ports: some(ports)?,
    })
}

fn free_frame(ports: PortSet) -> Result<Command> {
    let mut params = [Param::Nop; 24];
    for port in some(ports)?.iter() {
        params[usize::from(port.index())] = Param::Free;
    }
    Ok(Command::SetFrame {
        opt: SILENT,
        motion: MotionNumber::motion(1)?,
        position: 0,
        speed: Speed::new(100)?,
        params,
    })
}
