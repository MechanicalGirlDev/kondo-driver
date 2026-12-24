//! RCB-3 request frames: the 50 numbered commands of p.6-7 and p.13-42.
//!
//! Variant docs give `#table number`, command byte and page.

use super::param::Param;
use super::reply::ReplyKind;
use super::types::{Analog, MotionNumber, Port, PortSet, Speed};
use super::{MAX_FRAME, MotionTag};
use crate::error::{Error, Result};
use crate::hazard::Hazard;

/// The option byte (p.9).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Options {
    /// Bit 0: ask for an ACK.
    pub ack: bool,
    /// Bit 1: use EEPROM instead of RAM.
    pub eeprom: bool,
    /// Bit 2: play even if something is already playing.
    pub force: bool,
}

impl Options {
    /// ACK requested, RAM.
    pub const ACK: Self = Self {
        ack: true,
        eeprom: false,
        force: false,
    };
    /// ACK requested, EEPROM.
    pub const EEPROM: Self = Self {
        ack: true,
        eeprom: true,
        force: false,
    };

    /// The byte.
    #[must_use]
    pub const fn byte(self) -> u8 {
        self.ack as u8 | (self.eeprom as u8) << 1 | (self.force as u8) << 2
    }
}

/// Software switches (p.14).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Switches {
    /// SWH: see the `HIGH_*` bits.
    pub high: u8,
    /// SWL: see the `LOW_*` bits; bits 5-7 are the cycle.
    pub low: u8,
}

impl Switches {
    /// Send the analog notification every 0.5 s.
    pub const HIGH_NOTIFY_ANALOG: u8 = 1 << 0;
    /// Send the motion end notification.
    pub const HIGH_NOTIFY_MOTION_END: u8 = 1 << 1;
    /// Play a motion on low supply voltage.
    pub const HIGH_LOW_VOLTAGE_MOTION: u8 = 1 << 2;
    /// Play a motion at power on.
    pub const HIGH_POWER_ON_MOTION: u8 = 1 << 3;
    /// Play a motion from the start switch.
    pub const HIGH_START_SWITCH_MOTION: u8 = 1 << 4;
    /// Obey the radio receiver.
    pub const HIGH_RECEIVER: u8 = 1 << 5;
    /// Boot into ICS mode.
    pub const HIGH_ICS_MODE: u8 = 1 << 6;
    /// Sleep (no meaning in EEPROM).
    pub const LOW_SLEEP: u8 = 1 << 0;
    /// Pause interpolation (no meaning in EEPROM).
    pub const LOW_PAUSE: u8 = 1 << 1;
    /// Send the receiver notification (no meaning in EEPROM).
    pub const LOW_NOTIFY_RECEIVER: u8 = 1 << 2;
    /// Low speed serial of KRC-1/RCB-1 instead of the extended one.
    pub const LOW_OLD_SERIAL: u8 = 1 << 3;

    /// Cycle period in tenths of a millisecond: 150 + 25 * n (not on RCB-3J).
    #[must_use]
    pub const fn cycle_tenths_ms(self) -> u16 {
        150 + 25 * (self.low >> 5) as u16
    }
}

/// Settings of a "RedVersion" servo (p.36).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RedServo {
    /// Backup character: 0x5A default, 0x00 initialise.
    pub backup: u8,
    /// Stretch of characteristic 1-3, each 1..=5.
    pub stretch: [u8; 3],
    /// Speed of characteristic 1-3, each 1..=3.
    pub speed: [u8; 3],
    /// 1..=3.
    pub punch: u8,
    /// 1..=5.
    pub dead_band: u8,
    /// 1..=2.
    pub damping: u8,
    /// 1..=10.
    pub protection: u8,
    /// Flag byte; bit 0 reverse.
    pub flags: u8,
    /// 1700..=2300.
    pub upper_limit: u16,
    /// 700..=1300.
    pub lower_limit: u16,
    /// Torque-off timer; no range documented.
    pub free_timer: u8,
}

/// Settings of a serial (ICS) servo (p.37).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SerialServo {
    /// Backup character: 0x5A default, 0x00 initialise.
    pub backup: u8,
    /// Stretch 1, 2, 3, each 1..=127.
    pub stretch: [u8; 3],
    /// Speed 1, 2, 3, each 1..=127.
    pub speed: [u8; 3],
    /// 1..=3.
    pub punch: u8,
    /// 1..=5.
    pub dead_band: u8,
    /// 1..=2.
    pub damping: u8,
    /// 1..=10.
    pub protection: u8,
    /// Flag byte; bit 0 reverse.
    pub flags: u8,
    /// 8000..=11500.
    pub upper_limit: u16,
    /// 3500..=6000.
    pub lower_limit: u16,
    /// 112..=255.
    pub free_timer: u8,
    /// SPD0, 1..=127.
    pub speed0: u8,
    /// STR0, 1..=127.
    pub stretch0: u8,
    /// P1; meaning not documented.
    pub p1: u16,
    /// P2; meaning not documented.
    pub p2: u16,
    /// N1; meaning not documented.
    pub n1: u16,
    /// N2; meaning not documented.
    pub n2: u16,
    /// 190..=250, 220 is none.
    pub offset: u8,
    /// ICS ID, 0..=31.
    pub id: u8,
}

/// Settings of a PDS servo (p.38).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PdsServo {
    /// Backup character: 0x5A default, 0x00 initialise.
    pub backup: u8,
    /// 1..=5.
    pub stretch: u8,
    /// 1..=3.
    pub speed: u8,
    /// 1..=3.
    pub punch: u8,
    /// 1..=5.
    pub dead_band: u8,
    /// 1..=2.
    pub damping: u8,
    /// Fail safe timer 1..=10.
    pub fail_safe: u8,
    /// 1700..=2200.
    pub upper_limit: u16,
    /// 800..=1300.
    pub lower_limit: u16,
}

/// Every RCB-3 command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(variant_size_differences, clippy::large_enum_variant)]
pub enum Command {
    /// #1, 0xF2, p.14.
    SetSwitches {
        /// Options.
        opt: Options,
        /// Switches.
        switches: Switches,
    },
    /// #2, 0xF1, p.14.
    GetSwitches {
        /// Options.
        opt: Options,
    },
    /// #3, 0xF6, p.18.
    SetMotionTag {
        /// Options.
        opt: Options,
        /// Motion or scenario.
        number: MotionNumber,
        /// Tag.
        tag: MotionTag,
    },
    /// #4, 0xF5, p.18.
    GetMotionTag {
        /// Motion or scenario.
        number: MotionNumber,
    },
    /// #5, 0xF4, p.19.
    Play {
        /// Options.
        opt: Options,
        /// Motion or scenario.
        number: MotionNumber,
    },
    /// #6, 0xF3, p.19: stop moving ports. This is not FREE.
    Stop {
        /// Options.
        opt: Options,
        /// Ports to stop.
        ports: PortSet,
    },
    /// #7, 0xFE, p.20: one parameter to one port.
    MovePort {
        /// Options.
        opt: Options,
        /// Port.
        port: Port,
        /// Speed.
        speed: Speed,
        /// Parameter.
        param: Param,
    },
    /// #8, 0xFD, p.20: parameters of all ports, to RAM (moves now) or a motion.
    SetFrame {
        /// Options.
        opt: Options,
        /// Motion M1..M80.
        motion: MotionNumber,
        /// Position 0..=29 in the motion; ignored for RAM.
        position: u8,
        /// Speed.
        speed: Speed,
        /// CH1..CH24.
        params: [Param; 24],
    },
    /// #9, 0xFC, p.20.
    GetFrame {
        /// Options.
        opt: Options,
        /// Motion M1..M80.
        motion: MotionNumber,
        /// Position 0..=29.
        position: u8,
    },
    /// #10, 0xFB, p.21.
    SetPortHome {
        /// Options.
        opt: Options,
        /// Port.
        port: Port,
        /// Parameter.
        param: Param,
    },
    /// #11, 0xFA, p.21.
    SetHome {
        /// Options.
        opt: Options,
        /// CH1..CH24.
        params: [Param; 24],
    },
    /// #12, 0xF9, p.21.
    GetHome {
        /// Options.
        opt: Options,
    },
    /// #13, 0xF0, p.22: angles measured by the teaching function.
    ReadTaught,
    /// #14, 0xF8, p.23.
    SetScenarioStep {
        /// Options.
        opt: Options,
        /// Scenario 0..=4.
        scenario: u8,
        /// Step 0..=199.
        step: u8,
        /// Motion to play there.
        motion: MotionNumber,
    },
    /// #15, 0xF7, p.23.
    GetScenarioStep {
        /// Scenario 0..=4.
        scenario: u8,
        /// Step 0..=199.
        step: u8,
    },
    /// #16, 0xEF, p.24.
    SetStartup {
        /// Options.
        opt: Options,
        /// Played by the start switch.
        button: MotionNumber,
        /// Played at power on.
        power_on: MotionNumber,
    },
    /// #17, 0xEE, p.24.
    GetStartup,
    /// #18, 0xEC, p.25.
    SetLowVoltage {
        /// Options.
        opt: Options,
        /// Played below the level.
        motion: MotionNumber,
        /// 10 bit level, 0.01539 V per step.
        level: u16,
    },
    /// #19, 0xEB, p.25.
    GetLowVoltage,
    /// #20, 0xEA, p.26.
    SetSerialPorts {
        /// Options.
        opt: Options,
        /// Ports with serial servos.
        ports: PortSet,
    },
    /// #21, 0xE9, p.26.
    GetSerialPorts,
    /// #22, 0xFF, p.27.
    Version,
    /// #23, 0xE8, p.28.
    ReadAnalog,
    /// #24, 0xE7, p.29.
    SetAnalogReference {
        /// Options.
        opt: Options,
        /// Input.
        input: Analog,
        /// 0..=1023, or 0xFFFF to calibrate (RAM only).
        value: u16,
    },
    /// #25, 0xE6, p.29.
    SetAnalogReferences {
        /// Options.
        opt: Options,
        /// AD1..AD3.
        values: [u16; 3],
    },
    /// #26, 0xE5, p.29.
    GetAnalogReferences {
        /// Options.
        opt: Options,
    },
    /// #27, 0xE4, p.30.
    SetMixing {
        /// Options.
        opt: Options,
        /// Input.
        input: Analog,
        /// CH1..CH24.
        mix: [super::Mix; 24],
    },
    /// #28, 0xE3, p.30. p.30 prints 0xE5, which p.29 gives to #26; 0xE3 is the
    /// unused code in the sequence. Unverified.
    GetMixing {
        /// Options.
        opt: Options,
        /// Input.
        input: Analog,
    },
    /// #29, 0xE2, p.13.
    SetAnalogMotion {
        /// Options.
        opt: Options,
        /// Motion per condition.
        motions: [MotionNumber; 6],
        /// Per condition: bits 0-9 level, bit 14 reverse, bit 15 on.
        levels: [u16; 6],
    },
    /// #30, 0xE1, p.13.
    GetAnalogMotion {
        /// Options.
        opt: Options,
    },
    /// #31, 0xED, p.32.
    ReadReceiver,
    /// #50, 0xDE, p.32. RCV1 is fixed to 0x80.
    SetReceiver {
        /// Options.
        opt: Options,
        /// RCV2..RCV7: 0..=127, or `None` to keep (0xFF).
        data: [Option<u8>; 6],
    },
    /// #32, 0xE0, p.34.
    SetExtAnalogReference {
        /// Options.
        opt: Options,
        /// PA1..PA4: 0..=127, or 0xFF to calibrate (RAM only).
        values: [u8; 4],
    },
    /// #33, 0xDF, p.34.
    GetExtAnalogReference {
        /// Options.
        opt: Options,
    },
    /// #34, 0xDD, p.35.
    SetIcsPorts {
        /// Options.
        opt: Options,
        /// Ports for ICS mode.
        ports: PortSet,
    },
    /// #35, 0xDC, p.35.
    GetIcsPorts,
    /// #36, 0xDB, p.36.
    SetRedServo {
        /// Port.
        port: Port,
        /// Settings.
        settings: RedServo,
    },
    /// #37, 0xDA, p.36.
    GetRedServo {
        /// Port.
        port: Port,
    },
    /// #38, 0xD9, p.37.
    SetSerialServo {
        /// Port.
        port: Port,
        /// Settings.
        settings: SerialServo,
    },
    /// #39, 0xD8, p.37.
    GetSerialServo {
        /// Port.
        port: Port,
    },
    /// #40, 0xD7, p.38.
    SetPdsServo {
        /// Port.
        port: Port,
        /// Settings.
        settings: PdsServo,
    },
    /// #41, 0xD6, p.38.
    GetPdsServo {
        /// Port.
        port: Port,
    },
    /// #42, 0xD5, p.39.
    SetPdsPorts {
        /// Options.
        opt: Options,
        /// Ports with PDS servos.
        ports: PortSet,
    },
    /// #43, 0xD4, p.39.
    GetPdsPorts,
    /// #44, 0xD2, p.40.
    GetDefaultPosition,
    /// #45, 0xD3, p.40.
    SetDefaultPosition {
        /// Options (only ACK is used).
        opt: Options,
        /// CH1..CH24.
        params: [Param; 24],
    },
    /// #46, 0xD0, p.41.
    GetPortName {
        /// NUM; undefined on p.41, taken as the port index.
        port: Port,
    },
    /// #47, 0xD1, p.41.
    SetPortName {
        /// Options.
        opt: Options,
        /// NUM.
        port: Port,
        /// 32 bytes; encoding not documented.
        name: [u8; 32],
    },
    /// #48, 0xCF, p.42.
    GetStretch,
    /// #49, 0xCE, p.42.
    GetSpeed,
}

struct Writer<'a> {
    buf: &'a mut [u8; MAX_FRAME],
    len: usize,
}

impl Writer<'_> {
    // Every command has a fixed length of at most MAX_FRAME.
    fn put(&mut self, bytes: &[u8]) {
        let end = self.len + bytes.len();
        self.buf[self.len..end].copy_from_slice(bytes);
        self.len = end;
    }

    fn word(&mut self, w: u16) {
        self.put(&w.to_be_bytes());
    }

    fn params(&mut self, params: &[Param; 24]) -> Result<()> {
        for p in params {
            self.word(p.to_word()?);
        }
        Ok(())
    }
}

fn check(what: &'static str, value: u16, min: u16, max: u16) -> Result<()> {
    if (min..=max).contains(&value) {
        Ok(())
    } else {
        Err(Error::OutOfRange {
            what,
            value: i64::from(value),
        })
    }
}

fn check8(what: &'static str, value: u8, min: u8, max: u8) -> Result<()> {
    check(what, value.into(), min.into(), max.into())
}

fn motion_only(n: MotionNumber) -> Result<u8> {
    check8("motion", n.raw(), 0, 79)?;
    Ok(n.raw())
}

fn reference(v: u16, opt: Options) -> Result<u16> {
    if v == 0xFFFF && !opt.eeprom {
        return Ok(v);
    }
    check("analog reference", v, 0, 1023)?;
    Ok(v)
}

impl Command {
    /// The command byte.
    #[must_use]
    pub const fn code(&self) -> u8 {
        match self {
            Self::SetSwitches { .. } => 0xF2,
            Self::GetSwitches { .. } => 0xF1,
            Self::SetMotionTag { .. } => 0xF6,
            Self::GetMotionTag { .. } => 0xF5,
            Self::Play { .. } => 0xF4,
            Self::Stop { .. } => 0xF3,
            Self::MovePort { .. } => 0xFE,
            Self::SetFrame { .. } => 0xFD,
            Self::GetFrame { .. } => 0xFC,
            Self::SetPortHome { .. } => 0xFB,
            Self::SetHome { .. } => 0xFA,
            Self::GetHome { .. } => 0xF9,
            Self::ReadTaught => 0xF0,
            Self::SetScenarioStep { .. } => 0xF8,
            Self::GetScenarioStep { .. } => 0xF7,
            Self::SetStartup { .. } => 0xEF,
            Self::GetStartup => 0xEE,
            Self::SetLowVoltage { .. } => 0xEC,
            Self::GetLowVoltage => 0xEB,
            Self::SetSerialPorts { .. } => 0xEA,
            Self::GetSerialPorts => 0xE9,
            Self::Version => 0xFF,
            Self::ReadAnalog => 0xE8,
            Self::SetAnalogReference { .. } => 0xE7,
            Self::SetAnalogReferences { .. } => 0xE6,
            Self::GetAnalogReferences { .. } => 0xE5,
            Self::SetMixing { .. } => 0xE4,
            Self::GetMixing { .. } => 0xE3,
            Self::SetAnalogMotion { .. } => 0xE2,
            Self::GetAnalogMotion { .. } => 0xE1,
            Self::ReadReceiver => 0xED,
            Self::SetReceiver { .. } => 0xDE,
            Self::SetExtAnalogReference { .. } => 0xE0,
            Self::GetExtAnalogReference { .. } => 0xDF,
            Self::SetIcsPorts { .. } => 0xDD,
            Self::GetIcsPorts => 0xDC,
            Self::SetRedServo { .. } => 0xDB,
            Self::GetRedServo { .. } => 0xDA,
            Self::SetSerialServo { .. } => 0xD9,
            Self::GetSerialServo { .. } => 0xD8,
            Self::SetPdsServo { .. } => 0xD7,
            Self::GetPdsServo { .. } => 0xD6,
            Self::SetPdsPorts { .. } => 0xD5,
            Self::GetPdsPorts => 0xD4,
            Self::GetDefaultPosition => 0xD2,
            Self::SetDefaultPosition { .. } => 0xD3,
            Self::GetPortName { .. } => 0xD0,
            Self::SetPortName { .. } => 0xD1,
            Self::GetStretch => 0xCF,
            Self::GetSpeed => 0xCE,
        }
    }

    /// Encode into `buf` and return the frame (without the handshake byte).
    pub fn encode<'a>(&self, buf: &'a mut [u8; MAX_FRAME]) -> Result<&'a [u8]> {
        let mut w = Writer { buf, len: 0 };
        w.put(&[self.code()]);
        match self {
            Self::SetSwitches { opt, switches } => {
                // SWH bit 7 and SWL bit 4 are fixed to 0 (p.14).
                check8("switch high byte", switches.high, 0, 0x7F)?;
                if switches.low & 0x10 != 0 {
                    return Err(Error::Malformed("SWL bit 4 is fixed to 0"));
                }
                w.put(&[opt.byte(), switches.high, switches.low]);
            }
            Self::GetSwitches { opt }
            | Self::GetHome { opt }
            | Self::GetAnalogReferences { opt }
            | Self::GetAnalogMotion { opt }
            | Self::GetExtAnalogReference { opt } => w.put(&[opt.byte()]),
            Self::SetMotionTag { opt, number, tag } => {
                w.put(&[opt.byte(), number.raw(), tag.count]);
                w.put(&tag.ports.to_bytes());
                w.put(&tag.stamp);
                w.word(tag.button);
                w.put(&tag.name);
            }
            Self::GetMotionTag { number } => w.put(&[number.raw()]),
            Self::Play { opt, number } => w.put(&[opt.byte(), number.raw()]),
            Self::Stop { opt, ports }
            | Self::SetSerialPorts { opt, ports }
            | Self::SetIcsPorts { opt, ports }
            | Self::SetPdsPorts { opt, ports } => {
                w.put(&[opt.byte()]);
                w.put(&ports.to_bytes());
            }
            Self::MovePort {
                opt,
                port,
                speed,
                param,
            } => {
                w.put(&[opt.byte(), port.index(), speed.value()]);
                w.word(param.to_word()?);
            }
            Self::SetFrame {
                opt,
                motion,
                position,
                speed,
                params,
            } => {
                check8("position number", *position, 0, 29)?;
                w.put(&[opt.byte(), motion_only(*motion)?, *position, speed.value()]);
                w.params(params)?;
            }
            Self::GetFrame {
                opt,
                motion,
                position,
            } => {
                check8("position number", *position, 0, 29)?;
                w.put(&[opt.byte(), motion_only(*motion)?, *position]);
            }
            Self::SetPortHome { opt, port, param } => {
                w.put(&[opt.byte(), port.index()]);
                w.word(param.to_word()?);
            }
            Self::SetHome { opt, params } | Self::SetDefaultPosition { opt, params } => {
                w.put(&[opt.byte()]);
                w.params(params)?;
            }
            Self::SetScenarioStep {
                opt,
                scenario,
                step,
                motion,
            } => {
                check8("scenario", *scenario, 0, 4)?;
                check8("scenario step", *step, 0, 199)?;
                w.put(&[opt.byte(), *scenario, *step, motion_only(*motion)?]);
            }
            Self::GetScenarioStep { scenario, step } => {
                check8("scenario", *scenario, 0, 4)?;
                check8("scenario step", *step, 0, 199)?;
                w.put(&[*scenario, *step]);
            }
            Self::SetStartup {
                opt,
                button,
                power_on,
            } => w.put(&[opt.byte(), button.raw(), power_on.raw()]),
            Self::SetLowVoltage { opt, motion, level } => {
                check("voltage level", *level, 0, 1023)?;
                w.put(&[opt.byte(), motion.raw()]);
                w.word(*level);
            }
            Self::SetAnalogReference { opt, input, value } => {
                w.put(&[opt.byte(), input.index()]);
                w.word(reference(*value, *opt)?);
            }
            Self::SetAnalogReferences { opt, values } => {
                w.put(&[opt.byte()]);
                for v in values {
                    w.word(reference(*v, *opt)?);
                }
            }
            Self::SetMixing { opt, input, mix } => {
                w.put(&[opt.byte(), input.index()]);
                for m in mix {
                    w.put(&[m.to_byte()]);
                }
            }
            Self::GetMixing { opt, input } => w.put(&[opt.byte(), input.index()]),
            Self::SetAnalogMotion {
                opt,
                motions,
                levels,
            } => {
                w.put(&[opt.byte()]);
                for m in motions {
                    w.put(&[m.raw()]);
                }
                for l in levels {
                    // Bits 10-13 are fixed to 0 (p.13).
                    if l & 0x3C00 != 0 {
                        return Err(Error::Malformed("level bits 10-13 are fixed to 0"));
                    }
                    w.word(*l);
                }
            }
            Self::SetReceiver { opt, data } => {
                w.put(&[opt.byte(), 0x80]);
                for d in data {
                    if let Some(v) = d {
                        check8("receiver byte", *v, 0, 127)?;
                    }
                    w.put(&[d.unwrap_or(0xFF)]);
                }
            }
            Self::SetExtAnalogReference { opt, values } => {
                w.put(&[opt.byte()]);
                for v in values {
                    if !(*v == 0xFF && !opt.eeprom) {
                        check8("receiver reference", *v, 0, 127)?;
                    }
                }
                w.put(values);
            }
            Self::SetRedServo { port, settings: s } => {
                for i in 0..3 {
                    check8("stretch", s.stretch[i], 1, 5)?;
                    check8("speed", s.speed[i], 1, 3)?;
                }
                check8("punch", s.punch, 1, 3)?;
                check8("dead band", s.dead_band, 1, 5)?;
                check8("damping", s.damping, 1, 2)?;
                check8("protection", s.protection, 1, 10)?;
                check8("flags", s.flags, 0, 1)?;
                check("upper limit", s.upper_limit, 1700, 2300)?;
                check("lower limit", s.lower_limit, 700, 1300)?;
                w.put(&[port.index(), s.backup, s.stretch[0], s.speed[0]]);
                w.put(&[s.punch, s.dead_band, s.damping, s.protection, s.flags]);
                w.word(s.upper_limit);
                w.word(s.lower_limit);
                w.put(&[
                    s.free_timer,
                    s.stretch[1],
                    s.speed[1],
                    s.stretch[2],
                    s.speed[2],
                ]);
            }
            Self::SetSerialServo { port, settings: s } => {
                for i in 0..3 {
                    check8("stretch", s.stretch[i], 1, 127)?;
                    check8("speed", s.speed[i], 1, 127)?;
                }
                check8("stretch", s.stretch0, 1, 127)?;
                check8("speed", s.speed0, 1, 127)?;
                check8("punch", s.punch, 1, 3)?;
                check8("dead band", s.dead_band, 1, 5)?;
                check8("damping", s.damping, 1, 2)?;
                check8("protection", s.protection, 1, 10)?;
                check8("flags", s.flags, 0, 1)?;
                check("upper limit", s.upper_limit, 8000, 11500)?;
                check("lower limit", s.lower_limit, 3500, 6000)?;
                check8("free timer", s.free_timer, 112, 255)?;
                check8("offset", s.offset, 190, 250)?;
                check8("servo ID", s.id, 0, 31)?;
                w.put(&[port.index(), s.backup, s.stretch[0], s.speed[0]]);
                w.put(&[s.punch, s.dead_band, s.damping, s.protection, s.flags]);
                w.word(s.upper_limit);
                w.word(s.lower_limit);
                w.put(&[
                    s.free_timer,
                    s.stretch[1],
                    s.speed[1],
                    s.stretch[2],
                    s.speed[2],
                ]);
                w.put(&[s.speed0, s.stretch0]);
                w.word(s.p1);
                w.word(s.p2);
                w.word(s.n1);
                w.word(s.n2);
                w.put(&[s.offset, s.id]);
            }
            Self::SetPdsServo { port, settings: s } => {
                check8("stretch", s.stretch, 1, 5)?;
                check8("speed", s.speed, 1, 3)?;
                check8("punch", s.punch, 1, 3)?;
                check8("dead band", s.dead_band, 1, 5)?;
                check8("damping", s.damping, 1, 2)?;
                check8("fail safe", s.fail_safe, 1, 10)?;
                check("upper limit", s.upper_limit, 1700, 2200)?;
                check("lower limit", s.lower_limit, 800, 1300)?;
                w.put(&[port.index(), s.backup, s.stretch, s.speed]);
                w.put(&[s.punch, s.dead_band, s.damping, s.fail_safe, 0]);
                w.word(s.upper_limit);
                w.word(s.lower_limit);
            }
            Self::GetRedServo { port }
            | Self::GetSerialServo { port }
            | Self::GetPdsServo { port }
            | Self::GetPortName { port } => w.put(&[port.index()]),
            Self::SetPortName { opt, port, name } => {
                w.put(&[opt.byte(), port.index()]);
                w.put(name);
            }
            Self::ReadTaught
            | Self::GetStartup
            | Self::GetLowVoltage
            | Self::GetSerialPorts
            | Self::Version
            | Self::ReadAnalog
            | Self::ReadReceiver
            | Self::GetIcsPorts
            | Self::GetPdsPorts
            | Self::GetDefaultPosition
            | Self::GetStretch
            | Self::GetSpeed => {}
        }
        let len = w.len;
        buf[len] = crate::checksum(&buf[..len]);
        Ok(&buf[..=len])
    }

    /// The option byte, for commands that have one.
    #[must_use]
    pub const fn options(&self) -> Option<Options> {
        match self {
            Self::SetSwitches { opt, .. }
            | Self::GetSwitches { opt }
            | Self::SetMotionTag { opt, .. }
            | Self::Play { opt, .. }
            | Self::Stop { opt, .. }
            | Self::MovePort { opt, .. }
            | Self::SetFrame { opt, .. }
            | Self::GetFrame { opt, .. }
            | Self::SetPortHome { opt, .. }
            | Self::SetHome { opt, .. }
            | Self::GetHome { opt }
            | Self::SetScenarioStep { opt, .. }
            | Self::SetStartup { opt, .. }
            | Self::SetLowVoltage { opt, .. }
            | Self::SetSerialPorts { opt, .. }
            | Self::SetAnalogReference { opt, .. }
            | Self::SetAnalogReferences { opt, .. }
            | Self::GetAnalogReferences { opt }
            | Self::SetMixing { opt, .. }
            | Self::GetMixing { opt, .. }
            | Self::SetAnalogMotion { opt, .. }
            | Self::GetAnalogMotion { opt }
            | Self::SetReceiver { opt, .. }
            | Self::SetExtAnalogReference { opt, .. }
            | Self::GetExtAnalogReference { opt }
            | Self::SetIcsPorts { opt, .. }
            | Self::SetPdsPorts { opt, .. }
            | Self::SetDefaultPosition { opt, .. }
            | Self::SetPortName { opt, .. } => Some(*opt),
            _ => None,
        }
    }

    /// What the board sends back; `None` when a write does not ask for an ACK.
    #[must_use]
    pub fn reply_kind(&self) -> Option<ReplyKind> {
        use ReplyKind as R;
        Some(match self {
            Self::GetSwitches { .. } => R::Switches,
            Self::GetMotionTag { .. } => R::MotionTag,
            Self::GetFrame { .. } => R::Frame,
            Self::GetHome { .. } => R::Home,
            Self::ReadTaught => R::Taught,
            Self::GetScenarioStep { .. } => R::ScenarioStep,
            Self::GetStartup => R::Startup,
            Self::GetLowVoltage => R::LowVoltage,
            Self::GetSerialPorts | Self::GetIcsPorts | Self::GetPdsPorts => R::Ports,
            Self::Version => R::Version,
            Self::ReadAnalog => R::Analog,
            Self::GetAnalogReferences { .. } => R::AnalogReferences,
            Self::GetMixing { .. } => R::Mixing,
            Self::GetAnalogMotion { .. } => R::AnalogMotion,
            Self::ReadReceiver => R::Receiver,
            Self::GetExtAnalogReference { .. } => R::ExtAnalogReference,
            Self::GetRedServo { .. } => R::RedServo,
            Self::GetSerialServo { .. } => R::SerialServo,
            Self::GetPdsServo { .. } => R::PdsServo,
            Self::GetDefaultPosition => R::DefaultPosition,
            Self::GetPortName { .. } => R::PortName,
            Self::GetStretch => R::Stretch,
            Self::GetSpeed => R::Speed,
            _ => {
                if self.options().is_some_and(|o| !o.ack) {
                    return None;
                }
                R::Ack
            }
        })
    }

    /// Why this command needs confirmation, if it does.
    #[must_use]
    pub fn hazard(&self) -> Option<Hazard> {
        match self {
            Self::SetPortHome { .. } | Self::SetHome { .. } => Some(Hazard::HomePosition),
            Self::SetRedServo { .. } | Self::SetSerialServo { .. } | Self::SetPdsServo { .. } => {
                Some(Hazard::ServoSettings)
            }
            // No RAM/EEPROM choice in the table of p.6: taken as stored.
            Self::SetMotionTag { .. }
            | Self::SetScenarioStep { .. }
            | Self::SetStartup { .. }
            | Self::SetLowVoltage { .. }
            | Self::SetSerialPorts { .. }
            | Self::SetIcsPorts { .. }
            | Self::SetPdsPorts { .. }
            | Self::SetDefaultPosition { .. }
            | Self::SetPortName { .. } => Some(Hazard::Storage),
            Self::SetSwitches { opt, .. }
            | Self::SetFrame { opt, .. }
            | Self::SetAnalogReference { opt, .. }
            | Self::SetAnalogReferences { opt, .. }
            | Self::SetMixing { opt, .. }
            | Self::SetAnalogMotion { opt, .. }
            | Self::SetExtAnalogReference { opt, .. }
                if opt.eeprom =>
            {
                Some(Hazard::Storage)
            }
            // Bit 1 has no documented meaning for these; refuse it unconfirmed.
            Self::Play { opt, .. }
            | Self::Stop { opt, .. }
            | Self::MovePort { opt, .. }
            | Self::SetReceiver { opt, .. }
                if opt.eeprom =>
            {
                Some(Hazard::Storage)
            }
            _ => None,
        }
    }
}
