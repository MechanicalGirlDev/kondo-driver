//! Kondo RCB-4 and RCB-3 control-board protocols: types, encoding and decoding.
//!
//! No I/O. The two boards share nothing on the wire:
//!
//! * [`rcb4`]: 8E1; `size, command, payload, checksum` frames.
//! * [`rcb3`]: 115200 8N1; a `0x0D` handshake, then `command, payload, checksum`.
//!
//! An ACK from either board only says that the board accepted a frame. It does not say
//! that a servo moved, stopped or went limp.
//!
//! `docs/rcb-coverage.md` maps every documented command to a function and a test, and
//! lists every choice that rests on interpretation.

#![cfg_attr(not(feature = "std"), no_std)]

pub mod error;
pub mod hazard;
pub mod rcb3;
pub mod rcb4;

pub use error::{Error, Result};
pub use hazard::{Hazard, HoldMayFree, PersistentWrite};

/// Low byte of the sum of `bytes`; the checksum of both boards.
#[must_use]
pub fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |sum, b| sum.wrapping_add(*b))
}
