//! HeartToHeart4 ROM layout and the motion call sequence (prog p.7-28).

use super::command::{Command, Condition, LogicOp, Operand, Source};
use super::ram::{self, SystemRegister};
use super::types::{Bytes, RamAddr, RomAddr};
use crate::error::{Error, Result};

/// HeartToHeart4 version family that wrote the ROM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layout {
    /// Up to 1.3: 50 motions of 4864 bytes from 0x0BB8 (prog p.10-11).
    Hth4V13,
    /// Up to 2.1: 120 motions of 2048 bytes from 0x0BB8 (prog p.16-18).
    Hth4V21,
    /// 2.2 and later: 120 motions of 2048 bytes from 0x0B80 (prog p.23-26).
    Hth4V22,
}

/// Startup motion call (HeartToHeart4 2.0 and later).
pub const STARTUP_CALL: u32 = 0x0444;
/// Main loop (HeartToHeart4 2.0 and later).
pub const MAIN_LOOP: u32 = 0x044B;
/// Configuration data.
pub const CONFIG_DATA: u32 = 0x05DC;
/// Servo block assignment data.
pub const SERVO_ASSIGNMENT_DATA: u32 = 0x05DE;
/// First servo block image (20 bytes per ICS number).
pub const SERVO_DATA: u32 = 0x0626;
/// A/D reference data.
pub const AD_REFERENCE_DATA: u32 = 0x08F6;
/// Project title, 32 bytes (2.0 and later).
pub const PROJECT_TITLE: u32 = 0x0A1B;

impl Layout {
    /// Number of motion slots.
    #[must_use]
    pub const fn motions(self) -> u8 {
        match self {
            Self::Hth4V13 => 50,
            _ => 120,
        }
    }

    /// Bytes of one motion slot.
    #[must_use]
    pub const fn slot_len(self) -> u32 {
        match self {
            Self::Hth4V13 => 4864,
            _ => 2048,
        }
    }

    /// Start of motion `number`, counted from 1.
    pub fn motion_address(self, number: u8) -> Result<RomAddr> {
        if number == 0 || number > self.motions() {
            return Err(Error::OutOfRange {
                what: "motion number",
                value: i64::from(number),
            });
        }
        let base = match self {
            Self::Hth4V22 => 0x0B80,
            _ => 0x0BB8,
        };
        RomAddr::new(base + u32::from(number - 1) * self.slot_len())
    }

    /// The four commands that start motion `number` (prog p.28, order of
    /// Rcb4BaseLib `motionPlay`): stop the ROM program, reset program counter and
    /// stack, CALL the motion, resume.
    ///
    /// `system` is the current system register; its baud bits are preserved.
    /// Versions before 2.0 have no documented main loop address here.
    pub fn play_motion(self, number: u8, system: SystemRegister) -> Result<[Command; 4]> {
        if self == Self::Hth4V13 {
            return Err(Error::Malformed("motion call needs the 2.x main loop"));
        }
        let target = self.motion_address(number)?;
        Ok([
            suspend(system)?,
            reset_program_counter()?,
            Command::Call {
                target,
                condition: Condition::ALWAYS,
            },
            resume(system)?,
        ])
    }
}

/// Write the suspended system register.
pub fn suspend(system: SystemRegister) -> Result<Command> {
    ram::write(ram::SYSTEM, &system.suspended().0.to_le_bytes())
}

/// Switch the ROM program and the jump vector off without reading the system
/// register first: `AND` of its low byte with a mask (cmd p.4), which leaves ICS
/// output, frame period and baud rates as they are. For a link that no longer
/// answers.
pub fn stop_rom_program() -> Result<Command> {
    let mask = !(SystemRegister::ROM_PROGRAM | SystemRegister::VECTOR_JUMP);
    Ok(Command::Logic {
        op: LogicOp::And,
        flags_only: false,
        dst: Operand::Ram(RamAddr::new(ram::SYSTEM)?),
        src: Source::Literal(Bytes::new(&[mask.to_le_bytes()[0]])?),
    })
}

/// Write the resumed system register.
pub fn resume(system: SystemRegister) -> Result<Command> {
    ram::write(ram::SYSTEM, &system.resumed().0.to_le_bytes())
}

/// Set the program counter to the main loop and clear the stack count, the unused
/// byte and the update flags (Rcb4BaseLib `resetProgramCounter`).
pub fn reset_program_counter() -> Result<Command> {
    let [a, b, c, _] = MAIN_LOOP.to_le_bytes();
    ram::write(ram::PROGRAM_COUNTER, &[a, b, c, 0, 0, 0, 0, 0, 0, 0])
}
