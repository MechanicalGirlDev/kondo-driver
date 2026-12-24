//! The checks in front of an EEPROM write (manual v2.9 p.16, pp.18-19, p.23).

use crate::error::{CliError, Result};
use kondo_ics::{Eeprom, ServoId};

/// What the caller states before an EEPROM write.
///
/// The default refuses every write.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct EepromWrite {
    /// The servo has been power-cycled since the last stretch, speed, current
    /// limit, temperature limit or generic write to it, by any program.
    ///
    /// Reading EEPROM returns the RAM copy (manual p.16), so an image read after
    /// such a write would make the temporary values permanent. The driver can
    /// see only the writes made through its own port, and refuses those.
    pub power_cycled_since_parameter_writes: bool,
    /// The image may change the baud rate (applied at the next power-on).
    pub change_baud_rate: bool,
}

/// Bytes the manual marks "do not change" (factory correction data), 0-based:
/// BYTE 25-26, 33-50 and 55-56.
const RESERVED: [core::ops::Range<usize>; 3] = [24..26, 32..50, 54..56];
/// BYTE 27-28.
const BAUD: core::ops::Range<usize> = 26..28;
/// BYTE 57-58. (p.23 prints the range as 0x00-0x31; IDs are 0-31.)
const ID: core::ops::Range<usize> = 56..58;
/// Low nibble of the flags, BYTE 16, and its bits.
const FLAGS_LOW: usize = 15;
const FIXED_BIT: u8 = 0b0100;
const FREE_BIT: u8 = 0b0010;

fn refused(why: &str) -> CliError {
    CliError::InvalidArgument(format!("EEPROM write refused: {why}"))
}

/// Compare the image to be written with one just read from the same servo.
pub(super) fn check_change(
    id: ServoId,
    current: &Eeprom,
    new: &Eeprom,
    confirm: EepromWrite,
) -> Result<()> {
    if !current.validate_backup_character() || current.id() != Ok(id) {
        return Err(refused(
            "the image read from the servo has no 0x5A mark or another ID",
        ));
    }
    let (old, new_bytes) = (current.as_bytes(), new.as_bytes());
    let changed = |range: core::ops::Range<usize>| old.get(range.clone()) != new_bytes.get(range);
    if RESERVED.into_iter().any(changed) {
        return Err(refused("reserved calibration bytes would change"));
    }
    if changed(ID) {
        return Err(refused("the ID would change; use the ID command"));
    }
    if changed(BAUD) {
        if !confirm.change_baud_rate {
            return Err(refused("the baud rate would change"));
        }
        if new.baud_rate().is_none() {
            return Err(refused("unknown baud rate code"));
        }
    }
    if new_bytes[FLAGS_LOW] & FIXED_BIT == 0 {
        return Err(refused("flag bit 2 must stay 1"));
    }
    Ok(())
}

/// Whether a read-back shows the written image. The read returns RAM (p.16), so
/// this says nothing about the non-volatile memory. The FREE flag is read-only
/// and reports the servo's state (p.25), so it is not compared.
pub(super) fn matches_written(written: &Eeprom, read: &Eeprom) -> bool {
    let mut read = *read.as_bytes();
    read[FLAGS_LOW] &= !FREE_BIT;
    let mut written = *written.as_bytes();
    written[FLAGS_LOW] &= !FREE_BIT;
    read == written
}
