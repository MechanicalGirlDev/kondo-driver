//! RCB-3 replies: data followed by one checksum byte, or a lone ACK.
//!
//! Replies carry neither a command code nor a length. Nothing distinguishes a late
//! reply from the reply to the next request of the same length; a transport must
//! resynchronise after every failure.

use super::ACK;
use super::command::{PdsServo, RedServo, SerialServo, Switches};
use super::param::Mix;
use super::types::{Angle, Port, PortSet};
use crate::error::{Error, Result};

/// Length of the version block (p.27).
pub const VERSION_LEN: usize = 64;

/// Which reply to expect.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplyKind {
    /// Lone `0x06`.
    Ack,
    /// p.14.
    Switches,
    /// p.18.
    MotionTag,
    /// p.20.
    Frame,
    /// p.21.
    Home,
    /// p.22.
    Taught,
    /// p.23.
    ScenarioStep,
    /// p.24.
    Startup,
    /// p.25.
    LowVoltage,
    /// p.26, p.35, p.39.
    Ports,
    /// p.27.
    Version,
    /// p.28.
    Analog,
    /// p.29.
    AnalogReferences,
    /// p.30.
    Mixing,
    /// p.13.
    AnalogMotion,
    /// p.32.
    Receiver,
    /// p.34.
    ExtAnalogReference,
    /// p.36.
    RedServo,
    /// p.37.
    SerialServo,
    /// p.38.
    PdsServo,
    /// p.40.
    DefaultPosition,
    /// p.41.
    PortName,
    /// p.42.
    Stretch,
    /// p.42.
    Speed,
}

impl ReplyKind {
    /// Bytes on the wire, checksum included.
    #[must_use]
    #[allow(clippy::len_without_is_empty)]
    pub const fn len(self) -> usize {
        match self {
            Self::Ack => 1,
            Self::Switches => 3,
            Self::MotionTag => 43,
            Self::Frame => 50,
            Self::Home | Self::Taught | Self::DefaultPosition => 49,
            Self::ScenarioStep => 2,
            Self::Startup => 3,
            Self::LowVoltage | Self::Ports => 4,
            Self::Version => VERSION_LEN + 1,
            Self::Analog => 9,
            Self::AnalogReferences => 7,
            Self::Mixing | Self::Stretch | Self::Speed => 25,
            Self::AnalogMotion => 19,
            Self::Receiver => 8,
            Self::ExtAnalogReference => 5,
            Self::RedServo => 18,
            Self::SerialServo => 30,
            Self::PdsServo => 13,
            Self::PortName => 33,
        }
    }

    /// Whether the first byte of this reply can be 0xFD or above, which would make it
    /// look like the start of a notification (p.15-17).
    #[must_use]
    pub const fn may_start_like_notification(self) -> bool {
        matches!(
            self,
            Self::MotionTag
                | Self::Version
                | Self::Mixing
                | Self::PortName
                | Self::Stretch
                | Self::Speed
                | Self::ExtAnalogReference
                | Self::RedServo
                | Self::SerialServo
                | Self::PdsServo
        )
    }
}

/// Motion data tag (p.18).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotionTag {
    /// Positions in a motion, or motions in a scenario.
    pub count: u8,
    /// Ports the motion uses.
    pub ports: PortSet,
    /// Month, day, hour, minute as written by HeartToHeart3.
    pub stamp: [u8; 4],
    /// Receiver button word that starts it.
    pub button: u16,
    /// Name; encoding not documented.
    pub name: [u8; 32],
}

/// What teaching reported for one port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TaughtPosition {
    /// A value from a port the caller declared able to report.
    Reported(Angle),
    /// The port was not declared able to report, so the reply word means nothing.
    NotCapable,
    /// A declared port answered with a word outside 1..=32767.
    Invalid(u16),
}

/// Reply to command #13 (p.22).
///
/// p.22 says each port returns the angle of its servo and does **not** say which
/// servo types can. The HeartToHeart3 manual (p.41) requires "Red Version" servos
/// and says servos without the teaching function cannot be used. A PWM servo without
/// it has no way to report, yet the reply still carries a word for its port, so a
/// position is only handed out for ports the caller declares teach capable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TaughtPositions {
    words: [u16; 24],
}

impl TaughtPositions {
    /// Position of `port`, given the ports whose servos support teaching.
    #[must_use]
    pub fn position(&self, port: Port, teach_capable: PortSet) -> TaughtPosition {
        if !teach_capable.contains(port) {
            return TaughtPosition::NotCapable;
        }
        let w = self.words[usize::from(port.index())];
        Angle::new(w).map_or(TaughtPosition::Invalid(w), TaughtPosition::Reported)
    }

    /// The word on the wire, for diagnosis. Not a position.
    #[must_use]
    pub fn wire_word(&self, port: Port) -> u16 {
        self.words[usize::from(port.index())]
    }
}

/// A decoded reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(variant_size_differences, clippy::large_enum_variant)]
pub enum Reply {
    /// The board accepted the frame. It says nothing about servo motion.
    Ack,
    /// Software switches.
    Switches(Switches),
    /// Motion tag.
    MotionTag(MotionTag),
    /// Speed and parameter words of one motion position.
    Frame {
        /// Speed byte.
        speed: u8,
        /// CH1..CH24; see [`super::Param::from_word`].
        params: [u16; 24],
    },
    /// Home parameter words.
    Home([u16; 24]),
    /// Teaching result.
    Taught(TaughtPositions),
    /// Motion number at a scenario step.
    ScenarioStep(u8),
    /// Start switch and power on motions.
    Startup {
        /// Start switch.
        button: u8,
        /// Power on.
        power_on: u8,
    },
    /// Low voltage setting.
    LowVoltage {
        /// Motion.
        motion: u8,
        /// Level.
        level: u16,
    },
    /// Serial, ICS mode or PDS ports.
    Ports(PortSet),
    /// Version block.
    Version([u8; VERSION_LEN]),
    /// Converter values.
    Analog {
        /// Supply, 0.01539 V per step.
        supply: u16,
        /// AD1..AD3, 0.00532 V per step.
        inputs: [u16; 3],
    },
    /// AD1..AD3 references.
    AnalogReferences([u16; 3]),
    /// Real time mixing of CH1..CH24.
    Mixing([Mix; 24]),
    /// Analog change playback settings.
    AnalogMotion {
        /// Motion per condition.
        motions: [u8; 6],
        /// Level word per condition.
        levels: [u16; 6],
    },
    /// RCV1..RCV7.
    Receiver([u8; 7]),
    /// PA1..PA4 references.
    ExtAnalogReference([u8; 4]),
    /// RedVersion servo settings, unchecked.
    RedServo(RedServo),
    /// Serial servo settings, unchecked.
    SerialServo(SerialServo),
    /// PDS servo settings, unchecked.
    PdsServo(PdsServo),
    /// Default position parameter words.
    DefaultPosition([u16; 24]),
    /// Port name bytes.
    PortName([u8; 32]),
    /// Stretch or speed per port; `None` where the board reports failure (0xFF).
    ServoValues([Option<u8>; 24]),
}

fn word(b: &[u8], at: usize) -> u16 {
    u16::from_be_bytes([b[at], b[at + 1]])
}

fn words<const N: usize>(b: &[u8], at: usize) -> [u16; N] {
    core::array::from_fn(|i| word(b, at + 2 * i))
}

fn array<const N: usize>(b: &[u8], at: usize) -> [u8; N] {
    core::array::from_fn(|i| b[at + i])
}

impl Reply {
    /// Decode exactly [`ReplyKind::len`] bytes.
    pub fn decode(kind: ReplyKind, bytes: &[u8]) -> Result<Self> {
        if bytes.len() != kind.len() {
            return Err(Error::Truncated);
        }
        if kind == ReplyKind::Ack {
            return if bytes[0] == ACK {
                Ok(Self::Ack)
            } else {
                Err(Error::Malformed("not an ACK"))
            };
        }
        let (d, sum) = bytes.split_at(bytes.len() - 1);
        let expected = crate::checksum(d);
        if expected != sum[0] {
            return Err(Error::Checksum {
                expected,
                actual: sum[0],
            });
        }
        use ReplyKind as K;
        Ok(match kind {
            K::Ack => Self::Ack,
            K::Switches => Self::Switches(Switches {
                high: d[0],
                low: d[1],
            }),
            K::MotionTag => Self::MotionTag(MotionTag {
                count: d[0],
                ports: PortSet::from_bytes(array(d, 1)),
                stamp: array(d, 4),
                button: word(d, 8),
                name: array(d, 10),
            }),
            K::Frame => Self::Frame {
                speed: d[0],
                params: words(d, 1),
            },
            K::Home => Self::Home(words(d, 0)),
            K::Taught => Self::Taught(TaughtPositions { words: words(d, 0) }),
            K::ScenarioStep => Self::ScenarioStep(d[0]),
            K::Startup => Self::Startup {
                button: d[0],
                power_on: d[1],
            },
            K::LowVoltage => Self::LowVoltage {
                motion: d[0],
                level: word(d, 1),
            },
            K::Ports => Self::Ports(PortSet::from_bytes(array(d, 0))),
            K::Version => Self::Version(array(d, 0)),
            K::Analog => Self::Analog {
                supply: word(d, 0),
                inputs: words(d, 2),
            },
            K::AnalogReferences => Self::AnalogReferences(words(d, 0)),
            K::Mixing => Self::Mixing(core::array::from_fn(|i| Mix::from_byte(d[i]))),
            K::AnalogMotion => Self::AnalogMotion {
                motions: array(d, 0),
                levels: words(d, 6),
            },
            K::Receiver => Self::Receiver(array(d, 0)),
            K::ExtAnalogReference => Self::ExtAnalogReference(array(d, 0)),
            K::RedServo => Self::RedServo(RedServo {
                backup: d[0],
                stretch: [d[1], d[13], d[15]],
                speed: [d[2], d[14], d[16]],
                punch: d[3],
                dead_band: d[4],
                damping: d[5],
                protection: d[6],
                flags: d[7],
                upper_limit: word(d, 8),
                lower_limit: word(d, 10),
                free_timer: d[12],
            }),
            K::SerialServo => Self::SerialServo(SerialServo {
                backup: d[0],
                stretch: [d[1], d[13], d[15]],
                speed: [d[2], d[14], d[16]],
                punch: d[3],
                dead_band: d[4],
                damping: d[5],
                protection: d[6],
                flags: d[7],
                upper_limit: word(d, 8),
                lower_limit: word(d, 10),
                free_timer: d[12],
                speed0: d[17],
                stretch0: d[18],
                p1: word(d, 19),
                p2: word(d, 21),
                n1: word(d, 23),
                n2: word(d, 25),
                offset: d[27],
                id: d[28],
            }),
            K::PdsServo => Self::PdsServo(PdsServo {
                backup: d[0],
                stretch: d[1],
                speed: d[2],
                punch: d[3],
                dead_band: d[4],
                damping: d[5],
                fail_safe: d[6],
                upper_limit: word(d, 8),
                lower_limit: word(d, 10),
            }),
            K::DefaultPosition => Self::DefaultPosition(words(d, 0)),
            K::PortName => Self::PortName(array(d, 0)),
            K::Stretch | K::Speed => {
                Self::ServoValues(core::array::from_fn(|i| (d[i] != 0xFF).then_some(d[i])))
            }
        })
    }
}
