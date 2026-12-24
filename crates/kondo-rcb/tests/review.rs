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

#[test]
fn rcb3_writes_that_are_kept_need_confirmation() {
    use kondo_rcb::Hazard;
    use kondo_rcb::rcb3::*;
    let port = Port::channel(1).unwrap();
    let play = MotionNumber::motion(1).unwrap();
    let move_port = |opt| Command::MovePort {
        opt,
        port,
        speed: Speed::new(1).unwrap(),
        param: Param::Nop,
    };
    assert_eq!(move_port(Options::ACK).hazard(), None);
    assert_eq!(move_port(Options::EEPROM).hazard(), Some(Hazard::Storage));
    let startup = Command::SetStartup {
        opt: Options::ACK,
        button: play,
        power_on: play,
    };
    assert_eq!(startup.hazard(), Some(Hazard::Storage));
}

// p.29: 0xFFFF calibrates, in RAM only.
#[test]
fn rcb3_calibration_cannot_go_to_eeprom() {
    use kondo_rcb::rcb3::*;
    let mut buf = [0u8; MAX_FRAME];
    let mut set = |opt| {
        Command::SetAnalogReference {
            opt,
            input: Analog::Ad1,
            value: 0xFFFF,
        }
        .encode(&mut buf)
        .is_ok()
    };
    assert!(set(Options::ACK));
    assert!(!set(Options::EEPROM));
}

#[test]
fn resume_switches_the_end_message_off() {
    use kondo_rcb::rcb4::ram::SystemRegister;
    let with = SystemRegister(SystemRegister::END_MESSAGE);
    assert!(!with.resumed().has(SystemRegister::END_MESSAGE));
    assert!(with.suspended().has(SystemRegister::END_MESSAGE));
}

#[test]
fn servo_block_addresses_stay_inside_ram() {
    let table = |a: u16| {
        let mut t = [0xFF; 72];
        t[..2].copy_from_slice(&a.to_le_bytes());
        ram::BlockTable::from_ram(&t)
    };
    assert!(table(0x90).is_ok() && table(0x490 - 20).is_ok());
    assert!(table(0x8F).is_err() && table(0x490 - 19).is_err());
}

// One read carries at most 125 data bytes, so that the reply stays within 128.
#[test]
fn a_position_read_is_at_most_125_bytes() {
    let ics = |n| IcsNumber::new(n).unwrap();
    for (distance, len) in [(121u16, 125u8), (122, 4)] {
        let mut t = [0xFF; 72];
        t[..2].copy_from_slice(&0x90u16.to_le_bytes());
        t[2..4].copy_from_slice(&(0x90 + distance).to_le_bytes());
        let table = ram::BlockTable::from_ram(&t).unwrap();
        let (_, got, next) = table.next_read(&[ics(0), ics(1)], 0).unwrap();
        assert_eq!((got, next), (len, if len == 4 { 1 } else { 36 }));
    }
}

#[test]
fn replies_longer_than_the_largest_are_refused() {
    let mut f = vec![0u8; MAX_REPLY + 1];
    f[0] = (MAX_REPLY + 1) as u8;
    let n = f.len() - 1;
    f[n] = kondo_rcb::checksum(&f[..n]);
    assert!(Reply::decode(&f).is_err());
    assert!(Reply::decode(&f[..4]).is_err());
}

// cmd p.4-5 allow result data or ACK; one byte that reads as either is taken as that.
#[test]
fn a_one_byte_result_that_is_ack_or_nak_is_ack_or_nak() {
    for (byte, expected) in [(0x06, "Ack"), (0x15, "Nak"), (0x42, "Data([66])")] {
        let frame = framed(&[0x04, 0x06, byte]);
        let reply = Reply::decode(&frame).unwrap();
        let got = reply.respond_to(0x06, Expect::ResultOrAck(1)).unwrap();
        assert_eq!(format!("{got:?}"), expected);
    }
}

// fw p.16 draws the assignment table from 0x0042, fw p.3 puts timer 3 there.
#[test]
fn timer_3_may_be_the_assignment_of_servo_0() {
    let hazard = |a, n: usize| ram::write(a, &vec![0; n]).unwrap().hazard();
    assert!(hazard(0x0042, 2).is_some());
    assert!(hazard(0x0041, 2).is_some());
    assert!(hazard(0x0040, 2).is_none());
}

// cmd p.13-14: each moves the program counter, so the ROM program may move servos.
#[test]
fn jump_call_and_return_need_confirmation() {
    for body in [
        &[0x07, 0x0B, 0x80, 0x0B, 0x00, 0x00][..],
        &[0x07, 0x0C, 0x80, 0x0B, 0x00, 0x00],
        &[0x03, 0x0D],
    ] {
        let command = Command::decode(&framed(body)).unwrap();
        assert!(command.hazard().is_some(), "{command:?}");
    }
}
