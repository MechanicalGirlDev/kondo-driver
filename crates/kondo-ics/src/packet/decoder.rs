//! Packet decoder

#![allow(clippy::indexing_slicing, clippy::arithmetic_side_effects)]

use crate::command::{SubCommand, extract_servo_id};
use crate::error::{Error, Result};
use crate::types::{
    Current, CurrentLimit, Eeprom, Position, ServoId, Speed, Stretch, Temperature, nibble,
};

/// Sub-command byte of the generic (virtual memory map) commands.
const GENERIC: u8 = 0x7F;

/// Top three bits of a reply header (manual v2.9 pp.13-22).
///
/// The servo clears the MSB of the command it answers, except for ID commands.
const POSITION_REPLY: u8 = 0b000;
const READ_REPLY: u8 = 0b001;
const WRITE_REPLY: u8 = 0b010;
const ID_REPLY: u8 = 0b111;

/// Refuse a frame whose header is not the reply this decoder is for. Without
/// this an echoed command or a shifted byte decodes as a value.
const fn check_header(header: u8, kind: u8) -> Result<()> {
    if header >> 5 == kind {
        Ok(())
    } else {
        Err(Error::DecodeError)
    }
}

const fn check_len(data: &[u8], expected: usize) -> Result<()> {
    if data.len() < expected {
        Err(Error::InvalidDataLength {
            expected,
            actual: data.len(),
        })
    } else {
        Ok(())
    }
}

/// Every byte after the header is 7-bit (manual p.12).
fn check_data(data: &[u8]) -> Result<()> {
    if data.iter().any(|b| b & 0x80 != 0) {
        Err(Error::DecodeError)
    } else {
        Ok(())
    }
}

/// Parameter byte of a single-parameter reply ([R_CMD][SC][PARAM])
fn read_param_byte(data: &[u8], kind: u8, sc: SubCommand) -> Result<u8> {
    check_len(data, 3)?;
    check_header(data[0], kind)?;
    check_data(&data[1..3])?;
    if data[1] != sc.as_u8() {
        return Err(Error::DecodeError);
    }
    Ok(data[2])
}

/// Join the two 7-bit halves of a reported angle into its 14-bit value
const fn join_angle(high: u8, low: u8) -> Result<u16> {
    if (high | low) & 0x80 != 0 {
        return Err(Error::DecodeError);
    }
    Ok(((high as u16) << 7) | (low as u16))
}

/// Decode a position response, returning the reported angle unchecked
///
/// Same frame as [`decode_position_response`], but any 14-bit value
/// (0..=16383, manual p.14) is returned. A servo turned by hand while free can
/// report an angle outside the range [`Position`] allows for commands.
///
/// The header must be `0b000iiiii`. The one documented exception, servo 0 at
/// 115200 bps answering `0x80` (manual pp.13, 15), depends on the link speed and
/// is left to the transport.
pub fn decode_position_response_raw(data: &[u8]) -> Result<(ServoId, u16)> {
    check_len(data, 3)?;
    check_header(data[0], POSITION_REPLY)?;

    let id = ServoId::new(extract_servo_id(data[0]))?;
    Ok((id, join_angle(data[1], data[2])?))
}

/// Decode a position response
///
/// # Structure
/// - RX: [R_CMD][TCH_H][TCH_L]
/// - R_CMD: 0b000XXXXX (the command header with its MSB cleared)
/// - TCH_H/TCH_L: current angle (split into 7-bit parts)
pub fn decode_position_response(data: &[u8]) -> Result<(ServoId, Position)> {
    let (id, raw) = decode_position_response_raw(data)?;
    Ok((id, Position::new(raw)?))
}

/// Decode a stretch read response
///
/// # Structure
/// - RX: [R_CMD][SC][STRC]
pub fn decode_read_stretch_response(data: &[u8]) -> Result<Stretch> {
    Stretch::new(read_param_byte(data, READ_REPLY, SubCommand::Stretch)?)
}

/// Decode a speed read response
///
/// # Structure
/// - RX: [R_CMD][SC][SPD]
pub fn decode_read_speed_response(data: &[u8]) -> Result<Speed> {
    Speed::new(read_param_byte(data, READ_REPLY, SubCommand::Speed)?)
}

/// Decode a current value read response
///
/// # Structure
/// - RX: [R_CMD][SC][CUR]
pub fn decode_read_current_response(data: &[u8]) -> Result<Current> {
    Current::new(read_param_byte(data, READ_REPLY, SubCommand::Current)?)
}

/// Decode a temperature value read response
///
/// # Structure
/// - RX: [R_CMD][SC][TMP]
pub fn decode_read_temperature_response(data: &[u8]) -> Result<Temperature> {
    Temperature::from_reading(read_param_byte(data, READ_REPLY, SubCommand::Temperature)?)
}

/// Decode an angle read response (ICS3.6 only)
///
/// # Structure
/// - RX: [R_CMD][SC][TCH_H][TCH_L]
pub fn decode_read_touch_response(data: &[u8]) -> Result<Position> {
    Position::new(decode_read_touch_response_raw(data)?)
}

/// Decode an angle read response (ICS3.6 only), returning the angle unchecked
///
/// Same frame as [`decode_read_touch_response`], but any 14-bit value
/// (0..=16383, manual p.14) is returned.
pub fn decode_read_touch_response_raw(data: &[u8]) -> Result<u16> {
    check_len(data, 4)?;
    check_header(data[0], READ_REPLY)?;
    if data[1] != SubCommand::Touch.as_u8() {
        return Err(Error::DecodeError);
    }

    join_angle(data[2], data[3])
}

/// Decode an ID read response
///
/// # Structure
/// - RX: [R_CMD]
/// - R_CMD: 0b111XXXXX (MSB not masked; ID command is an exception)
///
/// # Note
/// For ID commands, the MSB is not masked.
pub fn decode_read_id_response(data: &[u8]) -> Result<ServoId> {
    if data.is_empty() {
        return Err(Error::InvalidDataLength {
            expected: 1,
            actual: data.len(),
        });
    }

    let r_cmd = data[0];
    // Manual v2.9 p.21 says ID replies keep their MSB and p.22's examples are
    // 0xF4; p.22's prose ("the MSB becomes 0") contradicts its own 0xF3 example
    // and is not followed.
    check_header(r_cmd, ID_REPLY)?;

    // ID commands are returned without MSB masking (0b111XXXXX format)
    // Extract the lower 5 bits
    let id_val = r_cmd & 0b11111;
    ServoId::new(id_val)
}

/// Decode an ID write response
///
/// # Structure
/// - RX: [R_CMD]
/// - R_CMD: 0b111XXXXX (written ID)
pub fn decode_write_id_response(data: &[u8]) -> Result<ServoId> {
    // Same structure as a read
    decode_read_id_response(data)
}

/// Decode an EEPROM read response
///
/// # Structure
/// - RX: [R_CMD][SC][EEPROM 64bytes]
pub fn decode_read_eeprom_response(data: &[u8]) -> Result<Eeprom> {
    let expected = 2 + Eeprom::SIZE; // R_CMD + SC + EEPROM
    if data.len() < expected {
        return Err(Error::InvalidDataLength {
            expected,
            actual: data.len(),
        });
    }

    check_header(data[0], READ_REPLY)?;
    if data[1] != SubCommand::Eeprom.as_u8() {
        return Err(Error::DecodeError);
    }
    check_data(&data[2..66])?;

    // Skip R_CMD + SC
    let eeprom_data = &data[2..66];
    Eeprom::from_slice(eeprom_data)
}

/// Decode a stretch write response
///
/// # Structure
/// - RX: [R_CMD][SC][STRC]
pub fn decode_write_stretch_response(data: &[u8]) -> Result<Stretch> {
    Stretch::new(read_param_byte(data, WRITE_REPLY, SubCommand::Stretch)?)
}

/// Decode a speed write response
///
/// # Structure
/// - RX: [R_CMD][SC][SPD]
pub fn decode_write_speed_response(data: &[u8]) -> Result<Speed> {
    Speed::new(read_param_byte(data, WRITE_REPLY, SubCommand::Speed)?)
}

/// Decode a current limit write response
///
/// # Structure
/// - RX: [R_CMD][SC][CURLIM]
pub fn decode_write_current_limit_response(data: &[u8]) -> Result<CurrentLimit> {
    CurrentLimit::new(read_param_byte(data, WRITE_REPLY, SubCommand::Current)?)
}

/// Decode a temperature limit write response
///
/// # Structure
/// - RX: [R_CMD][SC][TMPLIM]
pub fn decode_write_temperature_limit_response(data: &[u8]) -> Result<Temperature> {
    Temperature::new(read_param_byte(data, WRITE_REPLY, SubCommand::Temperature)?)
}

/// Decode an EEPROM write response
///
/// # Structure
/// - RX: [R_CMD][SC]
pub const fn decode_write_eeprom_response(data: &[u8]) -> Result<()> {
    let expected = 2; // R_CMD + SC
    if data.len() < expected {
        return Err(Error::InvalidDataLength {
            expected,
            actual: data.len(),
        });
    }
    if data[0] >> 5 != WRITE_REPLY || data[1] != SubCommand::Eeprom.as_u8() {
        return Err(Error::DecodeError);
    }
    Ok(())
}

/// Decode a general read response
///
/// # Structure
/// - RX: [R_CMD][0x7F][ADDR][BYTE][DATA...]
/// - DATA: Each byte is split into upper and lower 4-bit parts
pub fn decode_generic_read_response(data: &[u8], out_buf: &mut [u8]) -> Result<usize> {
    // Minimum size check: R_CMD + 0x7F + ADDR + BYTE
    if data.len() < 4 {
        return Err(Error::InvalidDataLength {
            expected: 4,
            actual: data.len(),
        });
    }

    check_header(data[0], READ_REPLY)?;
    check_data(&data[1..4])?;
    if data[1] != GENERIC {
        return Err(Error::DecodeError);
    }

    let byte_count = data[3]; // BYTE
    let data_start = 4;

    // Each data byte is split into 2 bytes, so 2×byte_count are required
    let expected = data_start + (byte_count as usize * 2);
    if data.len() < expected {
        return Err(Error::InvalidDataLength {
            expected,
            actual: data.len(),
        });
    }

    if out_buf.len() < byte_count as usize {
        return Err(Error::BufferTooSmall {
            required: byte_count as usize,
            available: out_buf.len(),
        });
    }

    // Each half is a nibble: the upper four bits are 0 (manual p.28)
    if data[data_start..expected].iter().any(|b| b & 0xF0 != 0) {
        return Err(Error::DecodeError);
    }

    // Combine the split data
    for (i, out) in out_buf.iter_mut().enumerate().take(byte_count as usize) {
        let offset = data_start + (i * 2);
        *out = nibble::merge(data[offset], data[offset + 1]);
    }

    Ok(byte_count as usize)
}

/// Decode a general write response
///
/// # Structure
/// - RX: [R_CMD][0x7F][ADDR][BYTE]
pub const fn decode_generic_write_response(data: &[u8]) -> Result<()> {
    // Minimum size check: R_CMD + 0x7F + ADDR + BYTE
    let expected = 4;
    if data.len() < expected {
        return Err(Error::InvalidDataLength {
            expected,
            actual: data.len(),
        });
    }
    if data[0] >> 5 != WRITE_REPLY || data[1] != GENERIC || (data[2] | data[3]) & 0x80 != 0 {
        return Err(Error::DecodeError);
    }
    Ok(())
}
