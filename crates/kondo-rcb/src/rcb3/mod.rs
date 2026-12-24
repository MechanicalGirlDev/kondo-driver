//! RCB-3 / RCB-3J protocol.
//!
//! Page numbers refer to Kondo's "RCB-3/RCB-3J command reference" Ver1.0
//! (2006-07-15). No separate RCB-3HV command reference was found.
//!
//! COM: 115200 baud, 8 data bits, no parity, 1 stop bit (p.8). The host sends
//! `0x0D`, waits for `0x0D`, then sends the command (p.8). 16 bit values are high
//! byte first. The documents never define the checksum; it is taken as the low byte
//! of the sum of all preceding bytes of the frame, command byte included (an older C#
//! experiment frames it so, marked unchecked there).

mod command;
mod param;
mod reply;
mod types;

pub mod lowspeed;
pub mod notify;

pub use command::{Command, Options, PdsServo, RedServo, SerialServo, Switches};
pub use param::{Mix, Param};
pub use reply::{MotionTag, Reply, ReplyKind, TaughtPosition, TaughtPositions, VERSION_LEN};
pub use types::{Analog, Angle, MotionNumber, Port, PortSet, Speed};

/// Handshake byte sent before every command, and its answer (p.8).
pub const HANDSHAKE: u8 = 0x0D;
/// Acknowledge byte. The document defines no negative acknowledge.
pub const ACK: u8 = 0x06;
/// Number of ports.
pub const PORTS: usize = 24;
/// Longest request frame (command 8, p.20).
pub const MAX_FRAME: usize = 54;
