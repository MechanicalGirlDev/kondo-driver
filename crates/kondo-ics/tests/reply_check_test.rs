//! Replies whose header, sub-command or data bytes contradict the manual (v2.9
//! pp.13-22) are refused, never decoded into a value.
#![allow(clippy::expect_used)]

use kondo_ics::*;

#[test]
fn position_reply_header_must_be_000iiiii() {
    assert!(decode_position_response(&[0x01, 0x3A, 0x4C]).is_ok());
    // 0x81 is our own command, 0x21/0x41 are read/write replies, 0xE1 an ID reply.
    for header in [0x21, 0x41, 0x61, 0x81, 0xA1, 0xC1, 0xE1] {
        let frame = [header, 0x3A, 0x4C];
        assert_eq!(decode_position_response(&frame), Err(Error::DecodeError));
        assert_eq!(
            decode_position_response_raw(&frame),
            Err(Error::DecodeError)
        );
    }
}

#[test]
fn position_data_bytes_must_have_the_top_bit_clear() {
    for frame in [[0x01, 0x3A, 0xCC], [0x01, 0xBA, 0x4C]] {
        assert_eq!(decode_position_response(&frame), Err(Error::DecodeError));
    }
}

#[test]
fn angle_reply_checks_header_sub_command_and_data() {
    assert!(decode_read_touch_response(&[0x21, 0x05, 0x3A, 0x4C]).is_ok());
    for frame in [
        [0x01, 0x05, 0x3A, 0x4C],
        [0x41, 0x05, 0x3A, 0x4C],
        [0x21, 0x04, 0x3A, 0x4C],
        [0x21, 0x05, 0x3A, 0xCC],
    ] {
        assert_eq!(decode_read_touch_response(&frame), Err(Error::DecodeError));
        assert_eq!(
            decode_read_touch_response_raw(&frame),
            Err(Error::DecodeError)
        );
    }
}

/// Every one-parameter decoder, with its reply header, sub-command and a legal value.
type Decode = fn(&[u8]) -> bool;

#[test]
fn parameter_replies_check_header_and_sub_command() {
    let cases: [(&str, Decode, u8, u8); 8] = [
        (
            "read stretch",
            |d| decode_read_stretch_response(d).is_ok(),
            0x21,
            1,
        ),
        (
            "read speed",
            |d| decode_read_speed_response(d).is_ok(),
            0x21,
            2,
        ),
        (
            "read current",
            |d| decode_read_current_response(d).is_ok(),
            0x21,
            3,
        ),
        (
            "read temperature",
            |d| decode_read_temperature_response(d).is_ok(),
            0x21,
            4,
        ),
        (
            "write stretch",
            |d| decode_write_stretch_response(d).is_ok(),
            0x41,
            1,
        ),
        (
            "write speed",
            |d| decode_write_speed_response(d).is_ok(),
            0x41,
            2,
        ),
        (
            "write current",
            |d| decode_write_current_limit_response(d).is_ok(),
            0x41,
            3,
        ),
        (
            "write temperature",
            |d| decode_write_temperature_limit_response(d).is_ok(),
            0x41,
            4,
        ),
    ];
    for (name, decode, header, sc) in cases {
        assert!(decode(&[header, sc, 30]), "{name}");
        assert!(!decode(&[header ^ 0x60, sc, 30]), "{name}: header");
        assert!(!decode(&[header | 0x80, sc, 30]), "{name}: our own command");
        assert!(!decode(&[header, sc ^ 0x07, 30]), "{name}: sub-command");
        assert!(!decode(&[header, sc, 0x80 | 30]), "{name}: data MSB");
    }
}

#[test]
fn id_reply_must_keep_its_three_top_bits() {
    assert_eq!(decode_read_id_response(&[0xF4]).map(ServoId::value), Ok(20));
    for byte in [0x00, 0x14, 0x74, 0x94, 0xB4, 0xD4] {
        assert_eq!(decode_read_id_response(&[byte]), Err(Error::DecodeError));
        assert_eq!(decode_write_id_response(&[byte]), Err(Error::DecodeError));
    }
}

#[test]
fn eeprom_replies_check_header_sub_command_and_data() {
    let mut read = [0u8; 66];
    read[0] = 0x21;
    assert!(decode_read_eeprom_response(&read).is_ok());
    for (index, byte) in [(0, 0x01), (1, 0x01), (2, 0x80), (65, 0x80)] {
        let mut bad = read;
        bad[index] = byte;
        assert_eq!(decode_read_eeprom_response(&bad), Err(Error::DecodeError));
    }

    assert_eq!(decode_write_eeprom_response(&[0x41, 0x00]), Ok(()));
    for ack in [[0xC1, 0x00], [0x21, 0x00], [0x41, 0x01], [0xFF, 0xFF]] {
        assert_eq!(decode_write_eeprom_response(&ack), Err(Error::DecodeError));
    }
}

#[test]
fn generic_replies_check_header_marker_and_nibbles() {
    let mut out = [0u8; 1];
    let good = [0x21, 0x7F, 0x00, 0x01, 0x0A, 0x0B];
    assert_eq!(decode_generic_read_response(&good, &mut out), Ok(1));
    for (index, byte) in [(0, 0x41), (1, 0x00), (2, 0x80), (4, 0x1A), (5, 0x8B)] {
        let mut bad = good;
        bad[index] = byte;
        assert_eq!(
            decode_generic_read_response(&bad, &mut out),
            Err(Error::DecodeError),
            "byte {index}"
        );
    }

    assert_eq!(
        decode_generic_write_response(&[0x41, 0x7F, 0x00, 0x01]),
        Ok(())
    );
    for ack in [
        [0x21, 0x7F, 0x00, 0x01],
        [0x41, 0x00, 0x00, 0x01],
        [0x41, 0x7F, 0x80, 0x01],
        [0x41, 0x7F, 0x00, 0x81],
    ] {
        assert_eq!(decode_generic_write_response(&ack), Err(Error::DecodeError));
    }
}
