//! Former name of [`kondo_ics_serial`], kept so that existing users still build.
//!
//! Nothing in the transport is specific to RS-485: it drives any serial port. Use
//! `kondo-ics-serial` in new code. Every item here is the same item, not a copy.

pub use kondo_ics_serial::*;
