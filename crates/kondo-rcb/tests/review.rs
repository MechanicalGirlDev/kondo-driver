//! Review findings on values, hazards and the 0x7FFF word.
#![allow(clippy::unwrap_used, missing_docs)]

use kondo_rcb::rcb4::ram::{self, ServoReading};
use kondo_rcb::rcb4::*;

fn encodes(command: &Command) -> bool {
    let mut buf = [0u8; MAX_FRAME];
    command.encode(&mut buf).is_ok()
}

fn framed(body: &[u8]) -> Vec<u8> {
    let mut f = body.to_vec();
    f.push(kondo_rcb::checksum(&f));
    f
}

// Words that are no position and no special value may be read, never sent.
#[test]
fn unlisted_words_are_decoded_but_not_encoded() {
    for word in [0u16, 3499, 11501, 65535, 0x8001, 0x7FFE] {
        let [l, h] = word.to_le_bytes();
        let frame = framed(&[0x07, 0x0F, 0x00, 0x01, l, h]);
        let command = Command::decode(&frame).unwrap();
        assert!(!encodes(&command), "{word:#06X}");
    }
}

#[test]
fn free_and_7fff_take_exactly_one_frame() {
    for target in [[0x00, 0x80], [0xFF, 0x7F]] {
        for (frames, ok) in [(1u8, true), (2, false), (255, false)] {
            let single = framed(&[0x07, 0x0F, 0x00, frames, target[0], target[1]]);
            let many = framed(&[0x0B, 0x10, 1, 0, 0, 0, 0, frames, target[0], target[1]]);
            let each = framed(&[0x0B, 0x11, 1, 0, 0, 0, 0, frames, target[0], target[1]]);
            for frame in [single, many, each] {
                let command = Command::decode(&frame).unwrap();
                assert_eq!(encodes(&command), ok, "{command:?}");
            }
        }
    }
}

#[test]
fn a_7fff_target_is_hazardous() {
    let frame = framed(&[0x07, 0x0F, 0x00, 0x01, 0xFF, 0x7F]);
    assert!(Command::decode(&frame).unwrap().hazard().is_some());
}

#[test]
fn output_is_free_is_only_8000() {
    let reading = |output| ServoReading {
        measured: 7500,
        output,
    };
    assert!(reading(i16::MIN).output_is_free());
    assert!(!reading(i16::MAX).output_is_free());
}

// prog p.4-6: 0x357..0x456 is the vector jump table, 0x457.. counters and user
// variables; fw p.11: the A/D references act on what the board reads.
#[test]
fn jump_table_variables_and_references_need_confirmation() {
    let hazard = |a, n: usize| ram::write(a, &vec![0; n]).unwrap().hazard();
    for address in [
        0x000C, 0x0021, 0x0090, 0x0357, 0x0360, 0x0456, 0x0457, 0x048F,
    ] {
        assert!(hazard(address, 1).is_some(), "{address:#06X}");
    }
}
