//! Typed access to the RAM map, registers and the servo register block (fw p.3-19).

use super::command::{Command, Dest, Source};
use super::types::{IcsNumber, Position, RamAddr};
use crate::error::{Error, Result};

/// System register (fw p.3, p.5-6).
pub const SYSTEM: u16 = 0x0000;
/// Program counter, 3 bytes.
pub const PROGRAM_COUNTER: u16 = 0x0002;
/// Stack pointer count.
pub const STACK_COUNT: u16 = 0x0005;
/// EEPROM update flags, 5 bytes.
pub const ROM_UPDATE: u16 = 0x0007;
/// First A/D reference register.
pub const AD_REFERENCE: u16 = 0x000C;
/// First A/D value register.
pub const AD_VALUE: u16 = 0x0022;
/// PIO direction.
pub const PIO_DIRECTION: u16 = 0x0038;
/// PIO value.
pub const PIO_VALUE: u16 = 0x003A;
/// First down timer.
pub const TIMER: u16 = 0x003C;
/// ICS0 assignment address. fw p.3 and prog p.2 say 0x0044; fw p.16 says 0x0042,
/// which is timer 3. 0x0044 is used here. If p.16 is right, every entry read from
/// here belongs to the servo one below: read `0x0042..0x008C` to decide.
pub const ICS_ASSIGNMENT: u16 = 0x0044;
/// Jump vector table pointer.
pub const JUMP_VECTOR: u16 = 0x008C;
/// First byte of the user area.
pub const USER: u16 = 0x0090;
/// Size of a servo register block.
pub const SERVO_BLOCK: u16 = 20;
/// First byte after the 36 servo blocks of the HeartToHeart4 layout.
pub const USER_FREE: u16 = USER + 36 * SERVO_BLOCK;

/// The half-open RAM range a raw write may touch without confirmation: PIO and
/// timers 0 to 2. Timer 3 at `0x0042` needs confirmation, because fw p.16 puts the
/// assignment of servo 0 there.
///
/// Everything else can act on motion: the A/D references (fw p.11), and in the
/// HeartToHeart4 layout the vector jump table with its ROM CALL targets at
/// `0x0357..0x0457` and the counters and variables behind it (prog p.4-6).
pub const UNGUARDED: (u16, u16) = (PIO_DIRECTION, ICS_ASSIGNMENT - 2);

fn ram(address: u16) -> Result<RamAddr> {
    RamAddr::new(address)
}

/// `MOV RAM -> COM`.
pub fn read(address: u16, len: u8) -> Result<Command> {
    Ok(Command::Mov {
        dst: Dest::Com,
        src: Source::Ram {
            addr: ram(address)?,
            len,
        },
    })
}

/// `MOV literal -> RAM`.
pub fn write(address: u16, data: &[u8]) -> Result<Command> {
    Ok(Command::Mov {
        dst: Dest::Ram(ram(address)?),
        src: Source::Literal(super::Bytes::new(data)?),
    })
}

/// The system register word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SystemRegister(pub u16);

/// COM or ICS baud rate field of the system register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaudRate {
    /// 115200.
    B115200,
    /// 625000.
    B625000,
    /// 1250000.
    B1250000,
}

impl BaudRate {
    /// Bits per second.
    #[must_use]
    pub const fn bps(self) -> u32 {
        match self {
            Self::B115200 => 115_200,
            Self::B625000 => 625_000,
            Self::B1250000 => 1_250_000,
        }
    }

    const fn from_bits(bits: u16) -> Self {
        match bits & 3 {
            1 => Self::B625000,
            2 => Self::B1250000,
            _ => Self::B115200,
        }
    }
}

impl SystemRegister {
    /// Bit 0: ICS communication (servo output) on.
    pub const ICS: u16 = 1 << 0;
    /// Bit 1: ROM program runs.
    pub const ROM_PROGRAM: u16 = 1 << 1;
    /// Bit 2: message on COM when an interpolation ends (format undocumented).
    pub const END_MESSAGE: u16 = 1 << 2;
    /// Bit 3: jump vector on.
    pub const VECTOR_JUMP: u16 = 1 << 3;
    /// Bit 8: zero flag.
    pub const ZERO: u16 = 1 << 8;
    /// Bit 9: carry flag.
    pub const CARRY: u16 = 1 << 9;
    /// Bit 10: ROM program error.
    pub const PROGRAM_ERROR: u16 = 1 << 10;
    /// Bit 15: green LED.
    pub const LED: u16 = 1 << 15;
    /// Both baud rate fields (bits 6-7 and 13-14).
    pub const BAUD_MASK: u16 = 0x60C0;

    /// Whether all bits of `flag` are set.
    #[must_use]
    pub const fn has(self, flag: u16) -> bool {
        self.0 & flag == flag
    }

    /// Frame period in milliseconds (bits 4-5).
    #[must_use]
    pub const fn cycle_ms(self) -> u8 {
        10 + 5 * ((self.0 >> 4) & 3) as u8
    }

    /// COM baud rate (bits 6-7).
    #[must_use]
    pub const fn com_baud(self) -> BaudRate {
        BaudRate::from_bits(self.0 >> 6)
    }

    /// ICS baud rate (bits 13-14).
    #[must_use]
    pub const fn ics_baud(self) -> BaudRate {
        BaudRate::from_bits(self.0 >> 13)
    }

    /// Stop the ROM program before the program counter is rewritten (fw p.4).
    /// Also switches the jump vector off. ICS output and baud rates are unchanged.
    #[must_use]
    pub const fn suspended(self) -> Self {
        Self(self.0 & !(Self::ROM_PROGRAM | Self::VECTOR_JUMP))
    }

    /// Run the ROM program with jump vector and ICS on, as Rcb4BaseLib resumes.
    #[must_use]
    pub const fn resumed(self) -> Self {
        Self((self.0 | Self::ROM_PROGRAM | Self::VECTOR_JUMP | Self::ICS) & !Self::END_MESSAGE)
    }
}

/// Supply voltage from AD0 (fw p.11).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SupplyVoltage {
    /// AD0 value register: the converter result minus the reference.
    pub value: i16,
    /// AD0 reference register; fw p.11 says to keep it 0.
    pub reference: i16,
}

impl SupplyVoltage {
    /// RAM bytes to read, from the AD0 reference to the AD0 value.
    pub const READ_LEN: u8 = (AD_VALUE - AD_REFERENCE + 2) as u8;

    /// Decode [`Self::READ_LEN`] bytes read at [`AD_REFERENCE`].
    pub fn from_ram(data: &[u8]) -> Result<Self> {
        if data.len() != usize::from(Self::READ_LEN) {
            return Err(Error::Truncated);
        }
        let at = usize::from(AD_VALUE - AD_REFERENCE);
        Ok(Self {
            value: i16::from_le_bytes([data[at], data[at + 1]]),
            reference: i16::from_le_bytes([data[0], data[1]]),
        })
    }

    /// `(value + reference) * 25000 / 1024` mV (fw p.11: "value * 25 / 1024 V").
    /// Rcb4BaseLib scales by 24.5 instead; measure against a meter.
    #[must_use]
    pub fn millivolts(self) -> i32 {
        (i32::from(self.value) + i32::from(self.reference)) * 25_000 / 1024
    }
}

/// A/D port 0..=10; 0 is the supply.
pub fn ad_value_address(port: u8) -> Result<RamAddr> {
    if port > 10 {
        return Err(Error::OutOfRange {
            what: "A/D port",
            value: i64::from(port),
        });
    }
    ram(AD_VALUE + 2 * u16::from(port))
}

/// Reference register of A/D port 0..=10.
pub fn ad_reference_address(port: u8) -> Result<RamAddr> {
    let _ = ad_value_address(port)?;
    ram(AD_REFERENCE + 2 * u16::from(port))
}

/// Ten PIO lines as a bit set; bit 0 is PIO1 (fw p.10).
pub fn pio_bits(bits: u16) -> Result<[u8; 2]> {
    if bits > 0x03FF {
        return Err(Error::OutOfRange {
            what: "PIO bits",
            value: i64::from(bits),
        });
    }
    Ok(bits.to_le_bytes())
}

/// A down timer register: 100 ms ticks (fw p.12).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timer {
    /// Remaining ticks, up to 32767.
    pub count: u16,
    /// Stop bit (bit 15). fw p.12 numbers timer 3 as bits 0-15 and 16; treated like
    /// timers 0-2.
    pub stopped: bool,
}

impl Timer {
    /// Address of timer 0..=3.
    pub fn address(timer: u8) -> Result<RamAddr> {
        if timer > 3 {
            return Err(Error::OutOfRange {
                what: "timer",
                value: i64::from(timer),
            });
        }
        ram(TIMER + 2 * u16::from(timer))
    }

    /// Register word.
    pub fn to_bytes(self) -> Result<[u8; 2]> {
        if self.count > 0x7FFF {
            return Err(Error::OutOfRange {
                what: "timer count",
                value: i64::from(self.count),
            });
        }
        Ok((self.count | u16::from(self.stopped) << 15).to_le_bytes())
    }

    /// From the register word.
    #[must_use]
    pub const fn from_bytes(b: [u8; 2]) -> Self {
        let w = u16::from_le_bytes(b);
        Self {
            count: w & 0x7FFF,
            stopped: w & 0x8000 != 0,
        }
    }
}

/// Assignment table address of one ICS number.
#[must_use]
pub const fn assignment_address(ics: IcsNumber) -> u16 {
    ICS_ASSIGNMENT + 2 * ics.value() as u16
}

/// Servo block address in the HeartToHeart4 layout (prog p.3). The board's assignment
/// table is authoritative; read it with [`ICS_ASSIGNMENT`].
#[must_use]
pub const fn default_block_address(ics: IcsNumber) -> u16 {
    USER + SERVO_BLOCK * ics.value() as u16
}

/// Operand of a jump vector comparison (fw p.14).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompareOperand {
    /// RAM address.
    Ram(RamAddr),
    /// Byte offset in an ICS block.
    Ics {
        /// Device.
        ics: IcsNumber,
        /// Offset.
        offset: u8,
    },
    /// Constant; only valid as the source.
    Literal(u16),
}

impl CompareOperand {
    fn word(self) -> u16 {
        match self {
            Self::Ram(a) => a.value(),
            Self::Ics { ics, offset } => 0x8000 | u16::from(ics.value()) << 8 | u16::from(offset),
            Self::Literal(v) => v,
        }
    }

    fn parse(word: u16, literal: bool) -> Result<Self> {
        Ok(if literal {
            Self::Literal(word)
        } else if word & 0x8000 != 0 {
            Self::Ics {
                ics: IcsNumber::new(((word >> 8) & 0x7F) as u8)?,
                offset: word as u8,
            }
        } else {
            Self::Ram(RamAddr::new(word)?)
        })
    }
}

/// One 8 byte jump vector entry (fw p.13-15): the board computes `target - source`
/// and jumps or calls when the flags match.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JumpVector {
    /// Last entry of the table.
    pub last: bool,
    /// Jump instead of call.
    pub jump: bool,
    /// Compare words instead of bytes.
    pub word: bool,
    /// Required zero flag.
    pub zero: Option<bool>,
    /// Required carry flag.
    pub carry: Option<bool>,
    /// Left operand (not a literal).
    pub target: CompareOperand,
    /// Right operand.
    pub source: CompareOperand,
    /// ROM address to go to.
    pub address: super::RomAddr,
}

impl JumpVector {
    /// The entry bytes.
    pub fn to_bytes(self) -> Result<[u8; 8]> {
        if matches!(self.target, CompareOperand::Literal(_)) {
            return Err(Error::Malformed("the left operand cannot be a literal"));
        }
        let literal = matches!(self.source, CompareOperand::Literal(_));
        let condition = u8::from(self.last) << 7
            | u8::from(self.jump) << 6
            | u8::from(self.word) << 5
            | u8::from(literal) << 4
            | u8::from(self.carry.is_some()) << 3
            | u8::from(self.zero.is_some()) << 2
            | u8::from(self.carry == Some(true)) << 1
            | u8::from(self.zero == Some(true));
        let [tl, th] = self.target.word().to_le_bytes();
        let [sl, sh] = self.source.word().to_le_bytes();
        let [a, b, c] = self.address.bytes();
        Ok([condition, tl, th, sl, sh, a, b, c])
    }

    /// Parse an entry. Condition bits of a disabled flag are dropped.
    pub fn from_bytes(e: [u8; 8]) -> Result<Self> {
        let c = e[0];
        Ok(Self {
            last: c & 0x80 != 0,
            jump: c & 0x40 != 0,
            word: c & 0x20 != 0,
            carry: (c & 0x08 != 0).then_some(c & 0x02 != 0),
            zero: (c & 0x04 != 0).then_some(c & 0x01 != 0),
            target: CompareOperand::parse(u16::from_le_bytes([e[1], e[2]]), false)?,
            source: CompareOperand::parse(u16::from_le_bytes([e[3], e[4]]), c & 0x10 != 0)?,
            address: super::RomAddr::from_bytes([e[5], e[6], e[7]])?,
        })
    }
}

/// Data a servo output is mixed with (fw p.18).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mixing {
    /// Raw source word: bit 15 ICS, bit 14 word size, then address or
    /// number (bits 8-13) and offset.
    pub source: u16,
    /// Sign (bit 7) and magnitude of the gain; bit layout is an interpretation.
    pub gain: u8,
}

/// The 20 byte servo register block (fw p.16-18). Words are low byte first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ServoBlock {
    /// +0: block type, 0 for a servo.
    pub kind: u8,
    /// +1: ICS ID.
    pub id: u8,
    /// +2: trim (home position offset).
    pub trim: i16,
    /// +4: measured position minus trim.
    pub measured: i16,
    /// +6: output position.
    pub output: i16,
    /// +8: interpolation speed.
    pub speed: u8,
    /// +9: interpolation end position.
    pub end: u16,
    /// +11: remaining interpolation steps.
    pub steps: u8,
    /// +12: interpolation width.
    pub width: i16,
    /// +14 to +16.
    pub mixing1: Mixing,
    /// +17 to +19.
    pub mixing2: Mixing,
}

impl ServoBlock {
    /// Block size in bytes.
    pub const LEN: usize = 20;

    /// Parse a block.
    #[must_use]
    pub const fn from_bytes(b: &[u8; 20]) -> Self {
        Self {
            kind: b[0],
            id: b[1],
            trim: i16::from_le_bytes([b[2], b[3]]),
            measured: i16::from_le_bytes([b[4], b[5]]),
            output: i16::from_le_bytes([b[6], b[7]]),
            speed: b[8],
            end: u16::from_le_bytes([b[9], b[10]]),
            steps: b[11],
            width: i16::from_le_bytes([b[12], b[13]]),
            mixing1: Mixing {
                source: u16::from_le_bytes([b[14], b[15]]),
                gain: b[16],
            },
            mixing2: Mixing {
                source: u16::from_le_bytes([b[17], b[18]]),
                gain: b[19],
            },
        }
    }

    /// The block bytes.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 20] {
        let mut b = [0u8; 20];
        b[0] = self.kind;
        b[1] = self.id;
        b[2..4].copy_from_slice(&self.trim.to_le_bytes());
        b[4..6].copy_from_slice(&self.measured.to_le_bytes());
        b[6..8].copy_from_slice(&self.output.to_le_bytes());
        b[8] = self.speed;
        b[9..11].copy_from_slice(&self.end.to_le_bytes());
        b[11] = self.steps;
        b[12..14].copy_from_slice(&self.width.to_le_bytes());
        b[14..16].copy_from_slice(&self.mixing1.source.to_le_bytes());
        b[16] = self.mixing1.gain;
        b[17..19].copy_from_slice(&self.mixing2.source.to_le_bytes());
        b[19] = self.mixing2.gain;
        b
    }
}

/// Measured and output position registers of one servo (block offsets 4 to 7).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ServoReading {
    /// Measured position minus trim, as the board last stored it. The documents give
    /// no validity flag or age: a servo that never answered keeps an old or zero value.
    pub measured: i16,
    /// Output register.
    pub output: i16,
}

impl ServoReading {
    /// Block offset of the first byte read.
    pub const OFFSET: u16 = 4;
    /// Bytes read per servo.
    pub const LEN: u16 = 4;

    /// Measured word as a position, if it is one. `measured` excludes the trim.
    #[must_use]
    pub fn measured_position(self) -> Option<Position> {
        u16::try_from(self.measured)
            .ok()
            .and_then(|v| Position::new(v).ok())
    }

    /// Whether the output register is `0x8000`, FREE in every source.
    #[must_use]
    pub const fn output_is_free(self) -> bool {
        self.output == i16::MIN
    }

    /// Whether the output register is `0x7FFF`: FREE according to fw p.17, HOLD
    /// according to Rcb4BaseLib. Do not take it for either.
    #[must_use]
    pub const fn output_is_7fff(self) -> bool {
        self.output == i16::MAX
    }
}

/// Where the board keeps each servo's block, from the assignment table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlockTable {
    addresses: [Option<u16>; IcsNumber::COUNT],
}

impl BlockTable {
    /// Bytes of the table in RAM.
    pub const LEN: u8 = 72;

    /// Parse [`Self::LEN`] bytes read at [`ICS_ASSIGNMENT`]; 0xFFFF is unassigned.
    pub fn from_ram(data: &[u8]) -> Result<Self> {
        if data.len() != usize::from(Self::LEN) {
            return Err(Error::Truncated);
        }
        let mut addresses = [None; IcsNumber::COUNT];
        for (slot, pair) in addresses.iter_mut().zip(data.chunks_exact(2)) {
            let a = u16::from_le_bytes([pair[0], pair[1]]);
            if a != 0xFFFF {
                if !(USER..=RamAddr::END - SERVO_BLOCK).contains(&a) {
                    return Err(Error::OutOfRange {
                        what: "servo block address",
                        value: i64::from(a),
                    });
                }
                *slot = Some(a);
            }
        }
        Ok(Self { addresses })
    }

    /// The table HeartToHeart4 writes for the given servos.
    #[must_use]
    pub fn heart_to_heart4(assigned: impl IntoIterator<Item = IcsNumber>) -> Self {
        let mut addresses = [None; IcsNumber::COUNT];
        for ics in assigned {
            addresses[usize::from(ics.value())] = Some(default_block_address(ics));
        }
        Self { addresses }
    }

    /// Block address of one servo.
    #[must_use]
    pub fn address(&self, ics: IcsNumber) -> Option<u16> {
        self.addresses[usize::from(ics.value())]
    }

    /// The next RAM read covering servos of `wanted` numbered `from` or higher:
    /// `(address, len, next)`. `len` keeps the whole reply within 128 bytes.
    #[must_use]
    pub fn next_read(&self, wanted: &[IcsNumber], from: u8) -> Option<(u16, u8, u8)> {
        self.next_span(wanted, from, ServoReading::OFFSET, ServoReading::LEN)
    }

    /// Like [`Self::next_read`], for the `len` bytes at `offset` of each block.
    #[must_use]
    pub fn next_span(
        &self,
        wanted: &[IcsNumber],
        from: u8,
        offset: u16,
        len: u16,
    ) -> Option<(u16, u8, u8)> {
        const MAX_DATA: u16 = 125;
        let mut span: Option<(u16, u16)> = None;
        let mut next = 36;
        for ics in IcsNumber::all().filter(|n| n.value() >= from && wanted.contains(n)) {
            let Some(block) = self.address(ics) else {
                continue;
            };
            let lo = block + offset;
            let hi = lo + len;
            let merged = match span {
                None => (lo, hi),
                Some((a, b)) => (a.min(lo), b.max(hi)),
            };
            if merged.1 - merged.0 > MAX_DATA {
                next = ics.value();
                break;
            }
            span = Some(merged);
        }
        span.map(|(a, b)| (a, (b - a) as u8, next))
    }
}
