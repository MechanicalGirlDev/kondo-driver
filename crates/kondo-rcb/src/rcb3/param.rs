//! The 16 bit motion parameter (p.10-12).

use super::types::{Analog, Angle};
use crate::error::{Error, Result};

/// A mixing setting byte (p.12): bit 7 on, bit 6 reverse, bits 0-5 gain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mix {
    /// Mixing on.
    pub enabled: bool,
    /// Reversed.
    pub reverse: bool,
    gain: u8,
}

impl Mix {
    /// Gain 0..=63.
    pub const fn new(enabled: bool, reverse: bool, gain: u8) -> Result<Self> {
        if gain > 63 {
            return Err(Error::OutOfRange {
                what: "mixing gain",
                value: gain as i64,
            });
        }
        Ok(Self {
            enabled,
            reverse,
            gain,
        })
    }

    /// Gain.
    #[must_use]
    pub const fn gain(self) -> u8 {
        self.gain
    }

    /// The setting byte.
    #[must_use]
    pub const fn to_byte(self) -> u8 {
        (self.enabled as u8) << 7 | (self.reverse as u8) << 6 | self.gain
    }

    /// From the setting byte.
    #[must_use]
    pub const fn from_byte(b: u8) -> Self {
        Self {
            enabled: b & 0x80 != 0,
            reverse: b & 0x40 != 0,
            gain: b & 0x3F,
        }
    }
}

/// What a port is told to do by one motion parameter (p.10-11).
///
/// The special values are separate variants; [`Param::Angle`] cannot produce them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Param {
    /// 0: do nothing.
    Nop,
    /// 1..=32767: relative angle.
    Angle(Angle),
    /// 32768: TTL output low.
    TtlLow,
    /// 32769: TTL output high.
    TtlHigh,
    /// 32770: FREE (torque off request; per the HeartToHeart3 manual only Kondo
    /// robot servos obey it).
    Free,
    /// 32771: servo characteristic set 1 (PWM only).
    Set1,
    /// 32772: set 2 (PWM only).
    Set2,
    /// 32773: set 3 (PWM only).
    Set3,
    /// 32774: use the value measured by teaching.
    UseTaught,
    /// 32775..=32902: speed switch 0..=127 (serial servos only).
    ServoSpeed(u8),
    /// 32903..=33030: stretch switch 0..=127 (serial servos only).
    ServoStretch(u8),
    /// 33031..=33286: jump to motion data index.
    Jump(u8),
    /// 33287..=33542: set the loop counter.
    SetLoopCounter(u8),
    /// 33543..=33798: decrement the loop counter, jump to the index unless zero.
    LoopJump(u8),
    /// 35846 + 256 * AD: jump when the AD change exceeds the compare register.
    AnalogJump(Analog, u8),
    /// 36614 + 256 * AD: motion mixing setting.
    AnalogMotionMix(Analog, Mix),
    /// 37382 + 256 * (PA 0..=3): jump when the PA change exceeds the compare register.
    ReceiverJump(u8, u8),
    /// 38406 + 256 * (PA 0..=3): motion mixing setting.
    ReceiverMotionMix(u8, Mix),
    /// 39430..=39685: jump when the button low byte equals the compare register.
    ButtonsAllJump(u8),
    /// 39686..=39941: jump when any compare register bit is in the button low byte.
    ButtonsAnyJump(u8),
    /// 39942..=57348: set the compare register to -1023..=16383.
    SetCompare(i16),
    /// 64496.
    MultitaskOn,
    /// 64497.
    MultitaskOff,
    /// 64498: motion playback from the receiver on.
    ReceiverPlayOn,
    /// 64499: off.
    ReceiverPlayOff,
    /// 64500 + 256 * AD: real time mixing setting.
    AnalogRealtimeMix(Analog, Mix),
    /// 65268 + AD: calibrate the reference value.
    CalibrateAnalog(Analog),
    /// 65271..=65526: analog change playback switches SC1..SC6 (p.31).
    AnalogPlaybackSwitches(u8),
    /// 65527..=65534: cycle 15 ms + 2.5 ms * n.
    Cycle(u8),
    /// 65535: end of motion data.
    End,
    /// 33799..=35845 (unused) or 57349..=64495 (not listed). Only from decoding.
    Undefined(Undefined),
}

/// A parameter value the document assigns no meaning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Undefined(u16);

impl Undefined {
    /// The raw word.
    #[must_use]
    pub const fn raw(self) -> u16 {
        self.0
    }
}

const fn analog(i: u16) -> Analog {
    match i {
        0 => Analog::Ad1,
        1 => Analog::Ad2,
        _ => Analog::Ad3,
    }
}

fn clamp_free(value: u8, max: u8, what: &'static str) -> Result<u16> {
    if value > max {
        Err(Error::OutOfRange {
            what,
            value: i64::from(value),
        })
    } else {
        Ok(u16::from(value))
    }
}

impl Param {
    /// The wire word; errors for out-of-range indices, never adjusts them, and for
    /// [`Param::Undefined`].
    pub fn to_word(self) -> Result<u16> {
        let block = |base: u16, i: u16, low: u8| base + 256 * i + u16::from(low);
        let ad = |a: Analog| u16::from(a.index());
        Ok(match self {
            Self::Nop => 0,
            Self::Angle(a) => a.raw(),
            Self::TtlLow => 32768,
            Self::TtlHigh => 32769,
            Self::Free => 32770,
            Self::Set1 => 32771,
            Self::Set2 => 32772,
            Self::Set3 => 32773,
            Self::UseTaught => 32774,
            Self::ServoSpeed(v) => 32775 + clamp_free(v, 127, "servo speed switch")?,
            Self::ServoStretch(v) => 32903 + clamp_free(v, 127, "servo stretch switch")?,
            Self::Jump(i) => block(33031, 0, i),
            Self::SetLoopCounter(i) => block(33287, 0, i),
            Self::LoopJump(i) => block(33543, 0, i),
            Self::AnalogJump(a, i) => block(35846, ad(a), i),
            Self::AnalogMotionMix(a, m) => block(36614, ad(a), m.to_byte()),
            Self::ReceiverJump(pa, i) => block(37382, clamp_free(pa, 3, "receiver channel")?, i),
            Self::ReceiverMotionMix(pa, m) => {
                block(38406, clamp_free(pa, 3, "receiver channel")?, m.to_byte())
            }
            Self::ButtonsAllJump(i) => block(39430, 0, i),
            Self::ButtonsAnyJump(i) => block(39686, 0, i),
            Self::SetCompare(v) => {
                if !(-1023..=16383).contains(&v) {
                    return Err(Error::OutOfRange {
                        what: "compare value",
                        value: i64::from(v),
                    });
                }
                (40965 + i32::from(v)) as u16
            }
            Self::MultitaskOn => 64496,
            Self::MultitaskOff => 64497,
            Self::ReceiverPlayOn => 64498,
            Self::ReceiverPlayOff => 64499,
            Self::AnalogRealtimeMix(a, m) => block(64500, ad(a), m.to_byte()),
            Self::CalibrateAnalog(a) => 65268 + ad(a),
            Self::AnalogPlaybackSwitches(bits) => block(65271, 0, bits),
            Self::Cycle(n) => 65527 + clamp_free(n, 7, "cycle")?,
            Self::End => 65535,
            Self::Undefined(u) => {
                return Err(Error::OutOfRange {
                    what: "undefined parameter word",
                    value: i64::from(u.raw()),
                });
            }
        })
    }

    /// Classify a wire word; every word has exactly one meaning. Not public: a
    /// number must not turn into a command. Replies give [`super::Reply::param`].
    ///
    /// ```compile_fail
    /// let param = kondo_rcb::rcb3::Param::from_word(32770);
    /// ```
    pub(crate) fn from_word(w: u16) -> Self {
        let low = |base: u16| ((w - base) % 256) as u8;
        let index = |base: u16| (w - base) / 256;
        match w {
            0 => Self::Nop,
            1..=32767 => Angle::new(w).map_or(Self::Nop, Self::Angle),
            32768 => Self::TtlLow,
            32769 => Self::TtlHigh,
            32770 => Self::Free,
            32771 => Self::Set1,
            32772 => Self::Set2,
            32773 => Self::Set3,
            32774 => Self::UseTaught,
            32775..=32902 => Self::ServoSpeed(low(32775)),
            32903..=33030 => Self::ServoStretch(low(32903)),
            33031..=33286 => Self::Jump(low(33031)),
            33287..=33542 => Self::SetLoopCounter(low(33287)),
            33543..=33798 => Self::LoopJump(low(33543)),
            35846..=36613 => Self::AnalogJump(analog(index(35846)), low(35846)),
            36614..=37381 => {
                Self::AnalogMotionMix(analog(index(36614)), Mix::from_byte(low(36614)))
            }
            37382..=38405 => Self::ReceiverJump(index(37382) as u8, low(37382)),
            38406..=39429 => {
                Self::ReceiverMotionMix(index(38406) as u8, Mix::from_byte(low(38406)))
            }
            39430..=39685 => Self::ButtonsAllJump(low(39430)),
            39686..=39941 => Self::ButtonsAnyJump(low(39686)),
            39942..=57348 => Self::SetCompare((i32::from(w) - 40965) as i16),
            64496 => Self::MultitaskOn,
            64497 => Self::MultitaskOff,
            64498 => Self::ReceiverPlayOn,
            64499 => Self::ReceiverPlayOff,
            64500..=65267 => {
                Self::AnalogRealtimeMix(analog(index(64500)), Mix::from_byte(low(64500)))
            }
            65268..=65270 => Self::CalibrateAnalog(analog(w - 65268)),
            65271..=65526 => Self::AnalogPlaybackSwitches(low(65271)),
            65527..=65534 => Self::Cycle((w - 65527) as u8),
            65535 => Self::End,
            33799..=35845 | 57349..=64495 => Self::Undefined(Undefined(w)),
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    #[test]
    fn every_parameter_word_has_one_meaning() {
        for word in 0..=u16::MAX {
            let param = Param::from_word(word);
            if let Param::Undefined(u) = param {
                assert_eq!(u.raw(), word);
                assert!((33799..=35845).contains(&word) || (57349..=64495).contains(&word));
                assert!(param.to_word().is_err());
            } else {
                assert_eq!(param.to_word(), Ok(word), "{param:?}");
            }
            assert_eq!(
                matches!(param, Param::Angle(_)),
                (1..=32767).contains(&word)
            );
            assert_eq!(param == Param::Free, word == 32770);
        }
    }
}
