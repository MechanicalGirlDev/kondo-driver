//! RCB-4 request frames: `size, command, payload, checksum` (cmd p.2-27).

use super::code;
use super::types::{
    Bytes, FrameCount, IcsNumber, MAX_FRAME, RamAddr, RomAddr, ServoMap, ServoTarget,
};
use super::{Expect, ram};
use crate::error::{Error, Result};
use crate::hazard::Hazard;

/// Destination of MOV and of the four arithmetic commands (cmd p.2, p.10).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dest {
    /// RAM.
    Ram(RamAddr),
    /// A byte offset inside an ICS device's register block.
    Ics {
        /// Device.
        ics: IcsNumber,
        /// Offset in the block.
        offset: u8,
    },
    /// Send the result back on COM.
    Com,
    /// ROM (EEPROM).
    Rom(RomAddr),
}

/// Destination of the logic, NOT and SHIFT commands; COM is prohibited (cmd p.4-8).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operand {
    /// RAM.
    Ram(RamAddr),
    /// A byte offset inside an ICS device's register block.
    Ics {
        /// Device.
        ics: IcsNumber,
        /// Offset in the block.
        offset: u8,
    },
    /// ROM (EEPROM).
    Rom(RomAddr),
}

impl From<Operand> for Dest {
    fn from(o: Operand) -> Self {
        match o {
            Operand::Ram(a) => Self::Ram(a),
            Operand::Ics { ics, offset } => Self::Ics { ics, offset },
            Operand::Rom(a) => Self::Rom(a),
        }
    }
}

/// Source operand. `len` is 1..=128 bytes (1 or 2 for arithmetic).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(variant_size_differences)]
pub enum Source {
    /// Bytes from RAM.
    Ram {
        /// First byte.
        addr: RamAddr,
        /// Count.
        len: u8,
    },
    /// Bytes from an ICS register block.
    Ics {
        /// Device.
        ics: IcsNumber,
        /// Offset in the block.
        offset: u8,
        /// Count.
        len: u8,
    },
    /// Bytes carried in the command.
    Literal(Bytes),
    /// Bytes from ROM.
    Rom {
        /// First byte.
        addr: RomAddr,
        /// Count.
        len: u8,
    },
}

impl Source {
    /// Number of data bytes this source supplies.
    #[must_use]
    pub fn len(&self) -> u8 {
        match self {
            Self::Ram { len, .. } | Self::Ics { len, .. } | Self::Rom { len, .. } => *len,
            Self::Literal(b) => b.as_slice().len() as u8,
        }
    }

    /// Whether the source supplies no data; never true for a valid source.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    const fn kind(&self) -> u8 {
        match self {
            Self::Ram { .. } => 0,
            Self::Ics { .. } => 1,
            Self::Literal(_) => 2,
            Self::Rom { .. } => 3,
        }
    }
}

/// AND, OR or XOR.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogicOp {
    /// And.
    And,
    /// Or.
    Or,
    /// Exclusive or.
    Xor,
}

/// Arithmetic operation (cmd p.10-11).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArithOp {
    /// Add.
    Add,
    /// Subtract.
    Sub,
    /// Multiply.
    Mul,
    /// Divide.
    Div,
    /// Remainder.
    Mod,
}

/// Flag condition of JUMP and CALL (cmd p.13). `None` ignores that flag.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Condition {
    /// Required value of the zero flag.
    pub zero: Option<bool>,
    /// Required value of the carry flag.
    pub carry: Option<bool>,
}

impl Condition {
    /// Unconditional.
    pub const ALWAYS: Self = Self {
        zero: None,
        carry: None,
    };

    fn byte(self) -> u8 {
        u8::from(self.zero == Some(true))
            | u8::from(self.carry == Some(true)) << 1
            | u8::from(self.zero.is_some()) << 2
            | u8::from(self.carry.is_some()) << 3
    }

    fn from_byte(b: u8) -> Result<Self> {
        let out = Self {
            zero: (b & 4 != 0).then_some(b & 1 != 0),
            carry: (b & 8 != 0).then_some(b & 2 != 0),
        };
        if out.byte() == b {
            Ok(out)
        } else {
            Err(Error::Malformed("condition byte"))
        }
    }
}

/// Bit 7 of the servo selection (cmd p.16, p.18).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UpdateFlag {
    /// Bit 0: set the update flag of the addressed servos (normal use).
    #[default]
    Set,
    /// Bit 1: leave the update flags alone.
    Leave,
}

impl UpdateFlag {
    const fn bit(self) -> u8 {
        match self {
            Self::Set => 0,
            Self::Leave => 0x80,
        }
    }

    const fn from_byte(b: u8) -> Self {
        if b & 0x80 == 0 {
            Self::Set
        } else {
            Self::Leave
        }
    }
}

/// Sub command of 0x12 with its values, each 1..=127 (cmd p.23-24).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServoParam {
    /// Stretch, sub command 1.
    Stretch,
    /// Speed, sub command 2.
    Speed,
}

/// Every RCB-4 command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(variant_size_differences, clippy::large_enum_variant)]
pub enum Command {
    /// 0x00: copy `src` to `dst` (cmd p.2-3).
    Mov {
        /// Destination.
        dst: Dest,
        /// Source.
        src: Source,
    },
    /// 0x01-0x03: `dst = dst op src` (cmd p.4-5).
    Logic {
        /// Operation.
        op: LogicOp,
        /// Update only the flags, not `dst` (type bit 7).
        flags_only: bool,
        /// Destination and first operand.
        dst: Operand,
        /// Second operand.
        src: Source,
    },
    /// 0x04: invert `len` bytes (cmd p.6-7).
    Not {
        /// Update only the flags.
        flags_only: bool,
        /// Data to invert.
        dst: Operand,
        /// 1..=128 bytes.
        len: u8,
    },
    /// 0x05: shift `len` bytes (cmd p.8-9).
    Shift {
        /// Update only the flags.
        flags_only: bool,
        /// Data to shift.
        dst: Operand,
        /// 1..=128 bytes.
        len: u8,
        /// Positive shifts right, negative shifts left.
        count: i8,
    },
    /// 0x06-0x0A: `dst = dst op src` on 1 or 2 byte values (cmd p.10-12).
    Arith {
        /// Operation.
        op: ArithOp,
        /// Update only the flags.
        flags_only: bool,
        /// Destination and first operand.
        dst: Dest,
        /// Second operand.
        src: Source,
    },
    /// 0x0B: jump in the ROM program (cmd p.13).
    Jump {
        /// Target.
        target: RomAddr,
        /// Condition.
        condition: Condition,
    },
    /// 0x0C: call in the ROM program; how motions are played (cmd p.13).
    Call {
        /// Target.
        target: RomAddr,
        /// Condition.
        condition: Condition,
    },
    /// 0x0D: return from a call (cmd p.14).
    Return,
    /// 0x0E: ICS exchange through RAM buffers. **Kondo: "must not be used"** (cmd p.15).
    IcsExchangeForbidden {
        /// Device.
        ics: IcsNumber,
        /// Bytes to send, 1..=64.
        tx_len: u8,
        /// Buffer to send from.
        tx: RamAddr,
        /// Buffer to receive into.
        rx: RamAddr,
    },
    /// 0x0F: move one servo (cmd p.16).
    SingleServo {
        /// Device.
        ics: IcsNumber,
        /// Selection bit 7.
        update: UpdateFlag,
        /// Frames.
        frames: FrameCount,
        /// Target.
        target: ServoTarget,
    },
    /// 0x10: move several servos with one frame count (cmd p.17-19).
    ConstFrameServo {
        /// Selection bit 7.
        update: UpdateFlag,
        /// Frames.
        frames: FrameCount,
        /// Targets; at least one.
        targets: ServoMap<ServoTarget>,
    },
    /// 0x11: move several servos, each with its own frame count (cmd p.20-22).
    IndividualFrameServo {
        /// Selection bit 7.
        update: UpdateFlag,
        /// Frames and target per servo; at least one.
        targets: ServoMap<(FrameCount, ServoTarget)>,
    },
    /// 0x12: change stretch or speed (cmd p.23-25).
    SetServoParam {
        /// Which parameter.
        param: ServoParam,
        /// Values 1..=127; at least one.
        values: ServoMap<u8>,
    },
    /// 0xFD: version string (cmd p.26).
    Version,
    /// 0xFE: communication check (cmd p.27).
    Acknowledge {
        /// Send the four byte form `04 FE 06 08` (cmd p.27 note; Rcb4BaseLib).
        long: bool,
    },
}

struct Writer<'a> {
    buf: &'a mut [u8; MAX_FRAME],
    len: usize,
}

impl Writer<'_> {
    fn put(&mut self, bytes: &[u8]) -> Result<()> {
        let end = self.len + bytes.len();
        // One byte stays free for the checksum.
        if end >= MAX_FRAME {
            return Err(Error::TooLong {
                required: end + 1,
                limit: MAX_FRAME,
            });
        }
        self.buf[self.len..end].copy_from_slice(bytes);
        self.len = end;
        Ok(())
    }
}

fn data_len(len: u8, max: u8) -> Result<u8> {
    if (1..=max).contains(&len) {
        Ok(len)
    } else {
        Err(Error::OutOfRange {
            what: "data length",
            value: i64::from(len),
        })
    }
}

fn ram_span(addr: RamAddr, len: u8) -> Result<()> {
    let end = u32::from(addr.value()) + u32::from(len);
    if end <= u32::from(RamAddr::END) {
        Ok(())
    } else {
        Err(Error::OutOfRange {
            what: "RAM range end",
            value: i64::from(end),
        })
    }
}

fn dest_bytes(dst: Dest, len: u8) -> Result<(u8, [u8; 3])> {
    Ok(match dst {
        Dest::Ram(a) => {
            ram_span(a, len)?;
            let [l, h] = a.value().to_le_bytes();
            (0, [l, h, 0])
        }
        Dest::Ics { ics, offset } => (1, [offset, ics.value(), 0]),
        Dest::Com => (2, [0, 0, 0]),
        Dest::Rom(a) => (3, a.bytes()),
    })
}

fn put_source(w: &mut Writer<'_>, src: &Source, max: u8) -> Result<()> {
    let len = data_len(src.len(), max)?;
    match src {
        Source::Ram { addr, .. } => {
            ram_span(*addr, len)?;
            let [l, h] = addr.value().to_le_bytes();
            w.put(&[l, h, len])
        }
        Source::Ics { ics, offset, .. } => w.put(&[*offset, ics.value(), len]),
        Source::Literal(b) => w.put(b.as_slice()),
        Source::Rom { addr, .. } => {
            w.put(&addr.bytes())?;
            w.put(&[len])
        }
    }
}

impl Command {
    /// The command code, byte 2 of the frame.
    #[must_use]
    pub const fn code(&self) -> u8 {
        match self {
            Self::Mov { .. } => code::MOV,
            Self::Logic {
                op: LogicOp::And, ..
            } => code::AND,
            Self::Logic {
                op: LogicOp::Or, ..
            } => code::OR,
            Self::Logic {
                op: LogicOp::Xor, ..
            } => code::XOR,
            Self::Not { .. } => code::NOT,
            Self::Shift { .. } => code::SHIFT,
            Self::Arith {
                op: ArithOp::Add, ..
            } => code::ADD,
            Self::Arith {
                op: ArithOp::Sub, ..
            } => code::SUB,
            Self::Arith {
                op: ArithOp::Mul, ..
            } => code::MUL,
            Self::Arith {
                op: ArithOp::Div, ..
            } => code::DIV,
            Self::Arith {
                op: ArithOp::Mod, ..
            } => code::MOD,
            Self::Jump { .. } => code::JUMP,
            Self::Call { .. } => code::CALL,
            Self::Return => code::RETURN,
            Self::IcsExchangeForbidden { .. } => code::ICS,
            Self::SingleServo { .. } => code::SINGLE_SERVO,
            Self::ConstFrameServo { .. } => code::CONST_FRAME_SERVO,
            Self::IndividualFrameServo { .. } => code::INDIVIDUAL_FRAME_SERVO,
            Self::SetServoParam { .. } => code::SERVO_PARAM,
            Self::Version => code::VERSION,
            Self::Acknowledge { .. } => code::ACKNOWLEDGE,
        }
    }

    /// Encode into `buf` and return the frame.
    ///
    /// A movement with an unlisted word, or FREE or `0x7FFF` with a frame count other
    /// than 1, is an error: it decodes, but is never produced.
    pub fn encode<'a>(&self, buf: &'a mut [u8; MAX_FRAME]) -> Result<&'a [u8]> {
        self.check_targets()?;
        self.encode_any(buf)
    }

    fn check_targets(&self) -> Result<()> {
        let check = |frames: FrameCount, target: ServoTarget| match target {
            ServoTarget::Unlisted(u) => Err(Error::OutOfRange {
                what: "servo target word",
                value: i64::from(u.raw()),
            }),
            ServoTarget::Free | ServoTarget::Hold if frames != FrameCount::ONE => {
                Err(Error::OutOfRange {
                    what: "frame count for FREE or 0x7FFF",
                    value: i64::from(frames.value()),
                })
            }
            _ => Ok(()),
        };
        match self {
            Self::SingleServo { frames, target, .. } => check(*frames, *target),
            Self::ConstFrameServo {
                frames, targets, ..
            } => targets.iter().try_for_each(|(_, t)| check(*frames, t)),
            Self::IndividualFrameServo { targets, .. } => {
                targets.iter().try_for_each(|(_, (f, t))| check(f, t))
            }
            _ => Ok(()),
        }
    }

    fn encode_any<'a>(&self, buf: &'a mut [u8; MAX_FRAME]) -> Result<&'a [u8]> {
        let mut w = Writer { buf, len: 0 };
        w.put(&[0, self.code()])?;
        match self {
            Self::Mov { dst, src } => {
                let len = data_len(src.len(), 128)?;
                let (kind, bytes) = dest_bytes(*dst, len)?;
                w.put(&[kind << 4 | src.kind()])?;
                w.put(&bytes)?;
                put_source(&mut w, src, 128)?;
            }
            Self::Logic {
                flags_only,
                dst,
                src,
                ..
            } => {
                let len = data_len(src.len(), 128)?;
                let (kind, bytes) = dest_bytes((*dst).into(), len)?;
                w.put(&[u8::from(*flags_only) << 7 | kind << 4 | src.kind()])?;
                w.put(&bytes)?;
                put_source(&mut w, src, 128)?;
            }
            Self::Not {
                flags_only,
                dst,
                len,
            } => {
                let len = data_len(*len, 128)?;
                let (kind, bytes) = dest_bytes((*dst).into(), len)?;
                w.put(&[u8::from(*flags_only) << 7 | kind << 4])?;
                w.put(&bytes)?;
                w.put(&[0, 0, len])?;
            }
            Self::Shift {
                flags_only,
                dst,
                len,
                count,
            } => {
                let len = data_len(*len, 128)?;
                let (kind, bytes) = dest_bytes((*dst).into(), len)?;
                w.put(&[u8::from(*flags_only) << 7 | kind << 4])?;
                w.put(&bytes)?;
                w.put(&[0, count.to_le_bytes()[0], len])?;
            }
            Self::Arith {
                flags_only,
                dst,
                src,
                ..
            } => {
                let len = data_len(src.len(), 2)?;
                let (kind, bytes) = dest_bytes(*dst, len)?;
                w.put(&[u8::from(*flags_only) << 7 | kind << 4 | src.kind()])?;
                w.put(&bytes)?;
                put_source(&mut w, src, 2)?;
            }
            Self::Jump { target, condition } | Self::Call { target, condition } => {
                w.put(&target.bytes())?;
                w.put(&[condition.byte()])?;
            }
            Self::Return | Self::Version => {}
            Self::IcsExchangeForbidden {
                ics,
                tx_len,
                tx,
                rx,
            } => {
                let len = data_len(*tx_len, 64)?;
                ram_span(*tx, len)?;
                w.put(&[ics.value(), len])?;
                w.put(&tx.value().to_le_bytes())?;
                w.put(&rx.value().to_le_bytes())?;
            }
            Self::SingleServo {
                ics,
                update,
                frames,
                target,
            } => {
                w.put(&[ics.value() | update.bit(), frames.value()])?;
                w.put(&target.word().to_le_bytes())?;
            }
            Self::ConstFrameServo {
                update,
                frames,
                targets,
            } => {
                put_mask(&mut w, targets, *update)?;
                w.put(&[frames.value()])?;
                for (_, t) in targets.iter() {
                    w.put(&t.word().to_le_bytes())?;
                }
            }
            Self::IndividualFrameServo { update, targets } => {
                put_mask(&mut w, targets, *update)?;
                for (_, (frames, t)) in targets.iter() {
                    w.put(&[frames.value()])?;
                    w.put(&t.word().to_le_bytes())?;
                }
            }
            Self::SetServoParam { param, values } => {
                // Bits 4..=7 of the fifth selection byte are zero here (cmd p.24).
                put_mask(&mut w, values, UpdateFlag::Set)?;
                w.put(&[match param {
                    ServoParam::Stretch => 1,
                    ServoParam::Speed => 2,
                }])?;
                for (_, v) in values.iter() {
                    if !(1..=127).contains(&v) {
                        return Err(Error::OutOfRange {
                            what: "stretch or speed",
                            value: i64::from(v),
                        });
                    }
                    w.put(&[v])?;
                }
            }
            Self::Acknowledge { long } => {
                if *long {
                    w.put(&[super::ACK])?;
                }
            }
        }
        let len = w.len;
        buf[0] = (len + 1) as u8;
        buf[len] = crate::checksum(&buf[..len]);
        Ok(&buf[..=len])
    }

    /// Decode exactly one request frame.
    pub fn decode(frame: &[u8]) -> Result<Self> {
        let n = frame.len();
        if n < 3 {
            return Err(Error::Truncated);
        }
        if n > MAX_FRAME || usize::from(frame[0]) != n {
            return Err(Error::Malformed("size byte"));
        }
        let expected = crate::checksum(&frame[..n - 1]);
        if expected != frame[n - 1] {
            return Err(Error::Checksum {
                expected,
                actual: frame[n - 1],
            });
        }
        let command = decode_body(frame[1], &frame[2..n - 1])?;
        // Every reserved byte and bit must be what the encoder writes.
        let mut buf = [0u8; MAX_FRAME];
        if command.encode_any(&mut buf)? != frame {
            return Err(Error::Malformed("reserved bytes or length"));
        }
        Ok(command)
    }

    /// The reply this command is answered with.
    #[must_use]
    pub fn expects(&self) -> Expect {
        match self {
            Self::Mov {
                dst: Dest::Com,
                src,
            }
            | Self::Arith {
                dst: Dest::Com,
                src,
                ..
            } => Expect::Data(src.len()),
            Self::Logic { src, .. } | Self::Arith { src, .. } => Expect::ResultOrAck(src.len()),
            Self::Not { len, .. } | Self::Shift { len, .. } => Expect::ResultOrAck(*len),
            Self::Version => Expect::Data(super::VERSION_LEN as u8),
            _ => Expect::Ack,
        }
    }

    /// Why this command needs confirmation, if it does.
    #[must_use]
    pub fn hazard(&self) -> Option<Hazard> {
        match self {
            Self::Mov { dst, src } => write_hazard(*dst, src.len()),
            Self::Logic {
                flags_only: false,
                dst,
                src,
                ..
            } => write_hazard((*dst).into(), src.len()),
            Self::Arith {
                flags_only: false,
                dst,
                src,
                ..
            } => write_hazard(*dst, src.len()),
            Self::Not {
                flags_only: false,
                dst,
                len,
            }
            | Self::Shift {
                flags_only: false,
                dst,
                len,
                ..
            } => write_hazard((*dst).into(), *len),
            // They move the program counter, like a write to it (cmd p.13-14).
            Self::Jump { .. } | Self::Call { .. } | Self::Return => Some(Hazard::SystemState),
            Self::IcsExchangeForbidden { .. } => Some(Hazard::Forbidden),
            Self::SetServoParam { .. } => Some(Hazard::ServoSettings),
            Self::SingleServo {
                target: ServoTarget::Hold,
                ..
            } => Some(Hazard::HoldMayFree),
            Self::ConstFrameServo { targets, .. }
                if targets.iter().any(|(_, t)| t == ServoTarget::Hold) =>
            {
                Some(Hazard::HoldMayFree)
            }
            Self::IndividualFrameServo { targets, .. }
                if targets.iter().any(|(_, (_, t))| t == ServoTarget::Hold) =>
            {
                Some(Hazard::HoldMayFree)
            }
            _ => None,
        }
    }
}

fn put_mask<T: Copy>(w: &mut Writer<'_>, map: &ServoMap<T>, update: UpdateFlag) -> Result<()> {
    if map.is_empty() {
        return Err(Error::OutOfRange {
            what: "number of servos",
            value: 0,
        });
    }
    let mut mask = map.mask();
    mask[4] |= update.bit();
    w.put(&mask)
}

/// Hazard of writing `len` bytes to `dst`.
fn write_hazard(dst: Dest, len: u8) -> Option<Hazard> {
    match dst {
        Dest::Com => None,
        Dest::Rom(_) => Some(Hazard::Storage),
        // Trim (bytes 2 and 3) is the home position of the servo.
        Dest::Ics { offset, .. } => {
            let end = u16::from(offset) + u16::from(len);
            Some(if offset < 4 && end > 2 {
                Hazard::HomePosition
            } else {
                Hazard::SystemState
            })
        }
        Dest::Ram(addr) => {
            let (start, end) = (addr.value(), addr.value() + u16::from(len));
            let (a, b) = ram::UNGUARDED;
            let free = start >= a && end <= b;
            (!free).then_some(Hazard::SystemState)
        }
    }
}

fn three(b: &[u8]) -> Result<[u8; 3]> {
    match b {
        [a, b, c, ..] => Ok([*a, *b, *c]),
        _ => Err(Error::Truncated),
    }
}

fn parse_dest(kind: u8, b: [u8; 3]) -> Result<Dest> {
    Ok(match kind {
        0 => Dest::Ram(RamAddr::new(u16::from_le_bytes([b[0], b[1]]))?),
        1 => Dest::Ics {
            ics: IcsNumber::new(b[1])?,
            offset: b[0],
        },
        2 => Dest::Com,
        _ => Dest::Rom(RomAddr::from_bytes(b)?),
    })
}

fn parse_operand(kind: u8, b: [u8; 3]) -> Result<Operand> {
    Ok(match parse_dest(kind, b)? {
        Dest::Ram(a) => Operand::Ram(a),
        Dest::Ics { ics, offset } => Operand::Ics { ics, offset },
        Dest::Rom(a) => Operand::Rom(a),
        Dest::Com => return Err(Error::Malformed("COM destination is prohibited")),
    })
}

fn parse_source(kind: u8, b: &[u8]) -> Result<Source> {
    Ok(match kind {
        0 => {
            let [l, h, len] = three(b)?;
            Source::Ram {
                addr: RamAddr::new(u16::from_le_bytes([l, h]))?,
                len,
            }
        }
        1 => {
            let [offset, ics, len] = three(b)?;
            Source::Ics {
                ics: IcsNumber::new(ics)?,
                offset,
                len,
            }
        }
        2 => Source::Literal(Bytes::new(b)?),
        _ => {
            let addr = RomAddr::from_bytes(three(b)?)?;
            let len = *b.get(3).ok_or(Error::Truncated)?;
            Source::Rom { addr, len }
        }
    })
}

fn parse_mask(b: &[u8]) -> Result<([IcsNumber; 36], usize, UpdateFlag)> {
    let mask = b.get(..5).ok_or(Error::Truncated)?;
    if mask[4] & 0x70 != 0 {
        return Err(Error::Malformed("servo selection"));
    }
    let mut list = [IcsNumber::new(0)?; 36];
    let mut n = 0;
    for ics in IcsNumber::all() {
        if mask[usize::from(ics.value() / 8)] & (1 << (ics.value() % 8)) != 0 {
            list[n] = ics;
            n += 1;
        }
    }
    Ok((list, n, UpdateFlag::from_byte(mask[4])))
}

fn decode_body(cmd: u8, p: &[u8]) -> Result<Command> {
    let byte = |i: usize| p.get(i).copied().ok_or(Error::Truncated);
    let tail = |i: usize| p.get(i..).ok_or(Error::Truncated);
    Ok(match cmd {
        code::MOV => Command::Mov {
            dst: parse_dest(byte(0)? >> 4 & 3, three(tail(1)?)?)?,
            src: parse_source(byte(0)? & 3, tail(4)?)?,
        },
        code::AND | code::OR | code::XOR => Command::Logic {
            op: match cmd {
                code::AND => LogicOp::And,
                code::OR => LogicOp::Or,
                _ => LogicOp::Xor,
            },
            flags_only: byte(0)? & 0x80 != 0,
            dst: parse_operand(byte(0)? >> 4 & 3, three(tail(1)?)?)?,
            src: parse_source(byte(0)? & 3, tail(4)?)?,
        },
        code::NOT => Command::Not {
            flags_only: byte(0)? & 0x80 != 0,
            dst: parse_operand(byte(0)? >> 4 & 3, three(tail(1)?)?)?,
            len: byte(6)?,
        },
        code::SHIFT => Command::Shift {
            flags_only: byte(0)? & 0x80 != 0,
            dst: parse_operand(byte(0)? >> 4 & 3, three(tail(1)?)?)?,
            count: i8::from_le_bytes([byte(5)?]),
            len: byte(6)?,
        },
        code::ADD..=code::MOD => Command::Arith {
            op: match cmd {
                code::ADD => ArithOp::Add,
                code::SUB => ArithOp::Sub,
                code::MUL => ArithOp::Mul,
                code::DIV => ArithOp::Div,
                _ => ArithOp::Mod,
            },
            flags_only: byte(0)? & 0x80 != 0,
            dst: parse_dest(byte(0)? >> 4 & 3, three(tail(1)?)?)?,
            src: parse_source(byte(0)? & 3, tail(4)?)?,
        },
        code::JUMP | code::CALL => {
            let target = RomAddr::from_bytes(three(p)?)?;
            let condition = Condition::from_byte(byte(3)?)?;
            if cmd == code::JUMP {
                Command::Jump { target, condition }
            } else {
                Command::Call { target, condition }
            }
        }
        code::RETURN => Command::Return,
        code::ICS => Command::IcsExchangeForbidden {
            ics: IcsNumber::new(byte(0)?)?,
            tx_len: byte(1)?,
            tx: RamAddr::new(u16::from_le_bytes([byte(2)?, byte(3)?]))?,
            rx: RamAddr::new(u16::from_le_bytes([byte(4)?, byte(5)?]))?,
        },
        code::SINGLE_SERVO => Command::SingleServo {
            ics: IcsNumber::new(byte(0)? & 0x7F)?,
            update: UpdateFlag::from_byte(byte(0)?),
            frames: FrameCount::new(byte(1)?)?,
            target: ServoTarget::from_word(u16::from_le_bytes([byte(2)?, byte(3)?])),
        },
        code::CONST_FRAME_SERVO => {
            let (list, n, update) = parse_mask(p)?;
            let frames = FrameCount::new(byte(5)?)?;
            let mut targets = ServoMap::new();
            for (i, ics) in list[..n].iter().enumerate() {
                let word = u16::from_le_bytes([byte(6 + 2 * i)?, byte(7 + 2 * i)?]);
                let _ = targets.insert(*ics, ServoTarget::from_word(word));
            }
            Command::ConstFrameServo {
                update,
                frames,
                targets,
            }
        }
        code::INDIVIDUAL_FRAME_SERVO => {
            let (list, n, update) = parse_mask(p)?;
            let mut targets = ServoMap::new();
            for (i, ics) in list[..n].iter().enumerate() {
                let at = 5 + 3 * i;
                let word = u16::from_le_bytes([byte(at + 1)?, byte(at + 2)?]);
                let value = (FrameCount::new(byte(at)?)?, ServoTarget::from_word(word));
                let _ = targets.insert(*ics, value);
            }
            Command::IndividualFrameServo { update, targets }
        }
        code::SERVO_PARAM => {
            let (list, n, _) = parse_mask(p)?;
            let param = match byte(5)? {
                1 => ServoParam::Stretch,
                2 => ServoParam::Speed,
                _ => return Err(Error::Malformed("servo parameter sub command")),
            };
            let mut values = ServoMap::new();
            for (i, ics) in list[..n].iter().enumerate() {
                let _ = values.insert(*ics, byte(6 + i)?);
            }
            Command::SetServoParam { param, values }
        }
        code::VERSION => Command::Version,
        code::ACKNOWLEDGE => Command::Acknowledge {
            long: !p.is_empty(),
        },
        _ => return Err(Error::Malformed("unknown command code")),
    })
}
