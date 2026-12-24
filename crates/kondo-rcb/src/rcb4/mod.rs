//! RCB-4HV protocol.
//!
//! Page numbers refer to Kondo's "RCB-4HV command reference" (cmd, 2025-03-03),
//! "firmware reference" (fw, 2013-10-18) and "programming manual" (prog, 2013-10-18).
//!
//! COM port: 8 data bits, even parity, 1 stop bit at 115200, 625000 or 1250000 baud;
//! bytes of one command must follow within 150 us; at most 128 bytes per command
//! (fw p.9).

mod command;
mod reply;
mod types;

pub mod ram;
pub mod rom;

pub use command::{
    ArithOp, Command, Condition, Dest, LogicOp, Operand, ServoParam, Source, UpdateFlag,
};
pub use reply::{Expect, Reply, Response, VERSION_LEN};
pub use types::{
    Bytes, FrameCount, IcsNumber, MAX_FRAME, MAX_REPLY, Position, RamAddr, RomAddr, ServoMap,
    ServoTarget, SioBank, Unlisted,
};

/// Command codes (cmd p.2-27).
pub mod code {
    /// Copy data.
    pub const MOV: u8 = 0x00;
    /// Bitwise and.
    pub const AND: u8 = 0x01;
    /// Bitwise or.
    pub const OR: u8 = 0x02;
    /// Bitwise exclusive or.
    pub const XOR: u8 = 0x03;
    /// Bitwise not.
    pub const NOT: u8 = 0x04;
    /// Shift.
    pub const SHIFT: u8 = 0x05;
    /// Addition.
    pub const ADD: u8 = 0x06;
    /// Subtraction.
    pub const SUB: u8 = 0x07;
    /// Multiplication.
    pub const MUL: u8 = 0x08;
    /// Division.
    pub const DIV: u8 = 0x09;
    /// Remainder.
    pub const MOD: u8 = 0x0A;
    /// Jump in the ROM program.
    pub const JUMP: u8 = 0x0B;
    /// Call in the ROM program (motion playback).
    pub const CALL: u8 = 0x0C;
    /// Return from a call.
    pub const RETURN: u8 = 0x0D;
    /// ICS exchange; documented as "must not be used".
    pub const ICS: u8 = 0x0E;
    /// Move one servo.
    pub const SINGLE_SERVO: u8 = 0x0F;
    /// Move several servos with one frame count.
    pub const CONST_FRAME_SERVO: u8 = 0x10;
    /// Move several servos with individual frame counts.
    pub const INDIVIDUAL_FRAME_SERVO: u8 = 0x11;
    /// Change stretch or speed.
    pub const SERVO_PARAM: u8 = 0x12;
    /// Version string.
    pub const VERSION: u8 = 0xFD;
    /// Communication check.
    pub const ACKNOWLEDGE: u8 = 0xFE;
}

/// ACK byte of a reply.
pub const ACK: u8 = 0x06;
/// NAK byte of a reply.
pub const NAK: u8 = 0x15;
