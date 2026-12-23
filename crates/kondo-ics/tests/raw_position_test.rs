//! Raw current-angle decoding (manual p.14: the angle range is 0..=16383).
#![allow(clippy::expect_used)]

use kondo_ics::*;

#[test]
fn position_reply_outside_the_command_range_is_returned_as_is() {
    for (high, low, raw) in [
        (0x00, 0x01, 1),
        (0x1B, 0x2B, 3499),
        (0x59, 0x6D, 11501),
        (0x7F, 0x7F, 16383),
    ] {
        let (id, pos) = decode_position_response_raw(&[0x05, high, low]).expect("decode");
        assert_eq!((id.value(), pos), (5, raw));
        assert_eq!(
            decode_position_response(&[0x05, high, low]),
            Err(Error::InvalidPosition(raw))
        );
    }
}

#[test]
fn touch_reply_outside_the_command_range_is_returned_as_is() {
    assert_eq!(
        decode_read_touch_response_raw(&[0x21, 0x05, 0x7F, 0x7F]),
        Ok(16383)
    );
    assert_eq!(
        decode_read_touch_response_raw(&[0x21, 0x05, 0x3A, 0x4C]),
        Ok(7500)
    );
}

#[test]
fn raw_decoders_reject_short_replies() {
    assert_eq!(
        decode_position_response_raw(&[0x05, 0x00]),
        Err(Error::InvalidDataLength {
            expected: 3,
            actual: 2
        })
    );
    assert_eq!(
        decode_read_touch_response_raw(&[0x21, 0x05, 0x00]),
        Err(Error::InvalidDataLength {
            expected: 4,
            actual: 3
        })
    );
}

#[test]
fn raw_decoders_reject_data_bytes_with_the_msb_set() {
    // Both data bytes are 7-bit; a set MSB means the frame is corrupt.
    for (high, low) in [(0x80, 0x00), (0x00, 0x80)] {
        assert_eq!(
            decode_position_response_raw(&[0x05, high, low]),
            Err(Error::DecodeError)
        );
        assert_eq!(
            decode_read_touch_response_raw(&[0x21, 0x05, high, low]),
            Err(Error::DecodeError)
        );
    }
}
