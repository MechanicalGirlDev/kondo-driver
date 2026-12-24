//! Golden request and reply bytes of the RCB-4.
//!
//! Every expected frame is a literal typed from the documents, never produced by the
//! encoder. Three frames are printed by Kondo (marked "printed"); all others are
//! derived by hand from the field diagrams of the command reference (cmd) at the page
//! given, with the checksum added by hand.
#![allow(clippy::unwrap_used, missing_docs)]

use kondo_rcb::rcb4::*;

fn ram(a: u16) -> RamAddr {
    RamAddr::new(a).unwrap()
}
fn rom(a: u32) -> RomAddr {
    RomAddr::new(a).unwrap()
}
fn ics(n: u8) -> IcsNumber {
    IcsNumber::new(n).unwrap()
}
fn frames(n: u8) -> FrameCount {
    FrameCount::new(n).unwrap()
}
fn pos(p: u16) -> ServoTarget {
    ServoTarget::Position(Position::new(p).unwrap())
}
fn lit(b: &[u8]) -> Source {
    Source::Literal(Bytes::new(b).unwrap())
}

#[track_caller]
fn golden(command: Command, expected: &[u8]) {
    let mut buf = [0u8; MAX_FRAME];
    assert_eq!(command.encode(&mut buf).unwrap(), expected, "{command:?}");
    assert_eq!(Command::decode(expected).unwrap(), command);
}

// prog p.13 (HeartToHeart4 2.1 table, "TimerWaitCmd" lines).
#[test]
fn printed_frames_of_the_programming_manual() {
    // MOV literal 16 -> timer 0.
    golden(
        Command::Mov {
            dst: Dest::Ram(ram(0x003C)),
            src: lit(&[0x10, 0x00]),
        },
        &[0x09, 0x00, 0x02, 0x3C, 0x00, 0x00, 0x10, 0x00, 0x57],
    );
    // SUB flags only: timer 0 against 0x8000.
    golden(
        Command::Arith {
            op: ArithOp::Sub,
            flags_only: true,
            dst: Dest::Ram(ram(0x003C)),
            src: lit(&[0x00, 0x80]),
        },
        &[0x09, 0x07, 0x82, 0x3C, 0x00, 0x00, 0x00, 0x80, 0x4E],
    );
    // JUMP to 0x000349 while the zero flag is clear.
    golden(
        Command::Jump {
            target: rom(0x0349),
            condition: Condition {
                zero: Some(false),
                carry: None,
            },
        },
        &[0x07, 0x0B, 0x49, 0x03, 0x00, 0x04, 0x62],
    );
}

// cmd p.2-3: all destination and source kinds.
#[test]
fn mov_all_sixteen_combinations() {
    let dsts = [
        Dest::Ram(ram(0x0123)), // 23 01 00
        Dest::Ics {
            ics: ics(35),
            offset: 6,
        }, // 06 23 00
        Dest::Com,              // 00 00 00
        Dest::Rom(rom(0x01_2345)), // 45 23 01
    ];
    let srcs = [
        Source::Ram {
            addr: ram(0x0456),
            len: 2,
        }, // 56 04 02
        Source::Ics {
            ics: ics(3),
            offset: 4,
            len: 2,
        }, // 04 03 02
        lit(&[0xAA, 0xBB]),
        Source::Rom {
            addr: rom(0x03_FEDC),
            len: 2,
        }, // DC FE 03 02
    ];
    #[rustfmt::skip]
    let expected: [[&[u8]; 4]; 4] = [
        [
            &[0x0A, 0, 0x00, 0x23, 0x01, 0, 0x56, 0x04, 0x02, 0x8A],
            &[0x0A, 0, 0x01, 0x23, 0x01, 0, 0x04, 0x03, 0x02, 0x38],
            &[0x09, 0, 0x02, 0x23, 0x01, 0, 0xAA, 0xBB, 0x94],
            &[0x0B, 0, 0x03, 0x23, 0x01, 0, 0xDC, 0xFE, 0x03, 0x02, 0x11],
        ],
        [
            &[0x0A, 0, 0x10, 0x06, 0x23, 0, 0x56, 0x04, 0x02, 0x9F],
            &[0x0A, 0, 0x11, 0x06, 0x23, 0, 0x04, 0x03, 0x02, 0x4D],
            &[0x09, 0, 0x12, 0x06, 0x23, 0, 0xAA, 0xBB, 0xA9],
            &[0x0B, 0, 0x13, 0x06, 0x23, 0, 0xDC, 0xFE, 0x03, 0x02, 0x26],
        ],
        [
            &[0x0A, 0, 0x20, 0, 0, 0, 0x56, 0x04, 0x02, 0x86],
            &[0x0A, 0, 0x21, 0, 0, 0, 0x04, 0x03, 0x02, 0x34],
            &[0x09, 0, 0x22, 0, 0, 0, 0xAA, 0xBB, 0x90],
            &[0x0B, 0, 0x23, 0, 0, 0, 0xDC, 0xFE, 0x03, 0x02, 0x0D],
        ],
        [
            &[0x0A, 0, 0x30, 0x45, 0x23, 0x01, 0x56, 0x04, 0x02, 0xFF],
            &[0x0A, 0, 0x31, 0x45, 0x23, 0x01, 0x04, 0x03, 0x02, 0xAD],
            &[0x09, 0, 0x32, 0x45, 0x23, 0x01, 0xAA, 0xBB, 0x09],
            &[0x0B, 0, 0x33, 0x45, 0x23, 0x01, 0xDC, 0xFE, 0x03, 0x02, 0x86],
        ],
    ];
    for (d, dst) in dsts.into_iter().enumerate() {
        for (s, src) in srcs.into_iter().enumerate() {
            golden(Command::Mov { dst, src }, expected[d][s]);
        }
    }
}

// cmd p.4-5.
#[test]
fn and_or_xor() {
    golden(
        Command::Logic {
            op: LogicOp::And,
            flags_only: false,
            dst: Operand::Ram(ram(0x0123)),
            src: lit(&[0x0F]),
        },
        &[0x08, 0x01, 0x02, 0x23, 0x01, 0x00, 0x0F, 0x3E],
    );
    golden(
        Command::Logic {
            op: LogicOp::Or,
            flags_only: true,
            dst: Operand::Ics {
                ics: ics(35),
                offset: 6,
            },
            src: Source::Ram {
                addr: ram(0x0456),
                len: 1,
            },
        },
        &[0x0A, 0x02, 0x90, 0x06, 0x23, 0x00, 0x56, 0x04, 0x01, 0x20],
    );
    golden(
        Command::Logic {
            op: LogicOp::Xor,
            flags_only: false,
            dst: Operand::Rom(rom(0x01_2345)),
            src: Source::Ics {
                ics: ics(3),
                offset: 4,
                len: 1,
            },
        },
        &[0x0A, 0x03, 0x31, 0x45, 0x23, 0x01, 0x04, 0x03, 0x01, 0xAF],
    );
}

// cmd p.6: [size 04 type dst(3) 00 00 len sum].
#[test]
fn not() {
    golden(
        Command::Not {
            flags_only: false,
            dst: Operand::Ram(ram(0x0123)),
            len: 2,
        },
        &[0x0A, 0x04, 0x00, 0x23, 0x01, 0x00, 0x00, 0x00, 0x02, 0x34],
    );
    golden(
        Command::Not {
            flags_only: true,
            dst: Operand::Ics {
                ics: ics(35),
                offset: 6,
            },
            len: 1,
        },
        &[0x0A, 0x04, 0x90, 0x06, 0x23, 0x00, 0x00, 0x00, 0x01, 0xC8],
    );
}

// cmd p.8: [size 05 type dst(3) 00 count len sum]; 1..127 right, 255..128 left.
#[test]
fn shift() {
    golden(
        Command::Shift {
            flags_only: false,
            dst: Operand::Ram(ram(0x0123)),
            len: 2,
            count: 1,
        },
        &[0x0A, 0x05, 0x00, 0x23, 0x01, 0x00, 0x00, 0x01, 0x02, 0x36],
    );
    golden(
        Command::Shift {
            flags_only: false,
            dst: Operand::Rom(rom(0x01_2345)),
            len: 128,
            count: -1,
        },
        &[0x0A, 0x05, 0x30, 0x45, 0x23, 0x01, 0x00, 0xFF, 0x80, 0x27],
    );
}

// cmd p.10-12. SUB is covered by the printed frame above.
#[test]
fn add_mul_div_mod() {
    golden(
        Command::Arith {
            op: ArithOp::Add,
            flags_only: false,
            dst: Dest::Ram(ram(0x0123)),
            src: Source::Ram {
                addr: ram(0x0456),
                len: 2,
            },
        },
        &[0x0A, 0x06, 0x00, 0x23, 0x01, 0x00, 0x56, 0x04, 0x02, 0x90],
    );
    golden(
        Command::Arith {
            op: ArithOp::Mul,
            flags_only: false,
            dst: Dest::Com,
            src: lit(&[0x03, 0x00]),
        },
        &[0x09, 0x08, 0x22, 0x00, 0x00, 0x00, 0x03, 0x00, 0x36],
    );
    golden(
        Command::Arith {
            op: ArithOp::Div,
            flags_only: false,
            dst: Dest::Ics {
                ics: ics(35),
                offset: 6,
            },
            src: Source::Ics {
                ics: ics(3),
                offset: 4,
                len: 2,
            },
        },
        &[0x0A, 0x09, 0x11, 0x06, 0x23, 0x00, 0x04, 0x03, 0x02, 0x56],
    );
    golden(
        Command::Arith {
            op: ArithOp::Mod,
            flags_only: false,
            dst: Dest::Ram(ram(0x0123)),
            src: Source::Rom {
                addr: rom(0x03_FEDC),
                len: 1,
            },
        },
        &[
            0x0B, 0x0A, 0x03, 0x23, 0x01, 0x00, 0xDC, 0xFE, 0x03, 0x01, 0x1A,
        ],
    );
}

// cmd p.13-14.
#[test]
fn jump_call_return() {
    golden(
        Command::Call {
            target: rom(0x0B80),
            condition: Condition::ALWAYS,
        },
        &[0x07, 0x0C, 0x80, 0x0B, 0x00, 0x00, 0x9E],
    );
    golden(
        Command::Jump {
            target: rom(0x01_2345),
            condition: Condition {
                zero: Some(true),
                carry: Some(true),
            },
        },
        &[0x07, 0x0B, 0x45, 0x23, 0x01, 0x0F, 0x8A],
    );
    golden(Command::Return, &[0x03, 0x0D, 0x10]);
}

// cmd p.13: bit0 Z value, bit1 C value, bit2 compare Z, bit3 compare C. One flag at a
// time, so that exchanged bits cannot cancel out. Sum of `07 0B 80 0B 00` is 0x9D.
#[test]
fn jump_conditions_one_flag_at_a_time() {
    for (zero, carry, byte, sum) in [
        (Some(true), None, 0x05, 0xA2),
        (None, Some(true), 0x0A, 0xA7),
        (None, Some(false), 0x08, 0xA5),
        (Some(false), Some(true), 0x0E, 0xAB),
    ] {
        golden(
            Command::Jump {
                target: rom(0x0B80),
                condition: Condition { zero, carry },
            },
            &[0x07, 0x0B, 0x80, 0x0B, 0x00, byte, sum],
        );
    }
}

// fw p.11: the supply voltage read, RAM 0x000C..0x0023 to COM.
#[test]
fn supply_voltage_read() {
    golden(
        ram::read(0x000C, 24).unwrap(),
        &[0x0A, 0x00, 0x20, 0x00, 0x00, 0x00, 0x0C, 0x00, 0x18, 0x4E],
    );
}

// cmd p.15: [09 0E ics len tx_L tx_H rx_L rx_H sum].
#[test]
fn ics_exchange() {
    golden(
        Command::IcsExchangeForbidden {
            ics: ics(35),
            tx_len: 2,
            tx: ram(0x0401),
            rx: ram(0x0412),
        },
        &[0x09, 0x0E, 0x23, 0x02, 0x01, 0x04, 0x12, 0x04, 0x57],
    );
}

// cmd p.16: [07 0F ics|flag frames pos_L pos_H sum].
#[test]
fn single_servo() {
    golden(
        Command::SingleServo {
            ics: ics(0),
            update: UpdateFlag::Set,
            frames: frames(100),
            target: pos(7500),
        },
        &[0x07, 0x0F, 0x00, 0x64, 0x4C, 0x1D, 0xE3],
    );
    golden(
        Command::SingleServo {
            ics: ics(35),
            update: UpdateFlag::Leave,
            frames: frames(1),
            target: ServoTarget::Free,
        },
        &[0x07, 0x0F, 0xA3, 0x01, 0x00, 0x80, 0x3A],
    );
    golden(
        Command::SingleServo {
            ics: ics(5),
            update: UpdateFlag::Set,
            frames: frames(255),
            target: ServoTarget::Hold,
        },
        &[0x07, 0x0F, 0x05, 0xFF, 0xFF, 0x7F, 0x98],
    );
}

// cmd p.17-19: five selection bytes, one frame count, positions in ICS order.
#[test]
fn const_frame_servo() {
    let mut targets = ServoMap::new();
    // Inserted out of order on purpose.
    let _ = targets.insert(ics(35), pos(11500));
    let _ = targets.insert(ics(0), pos(3500));
    let _ = targets.insert(ics(8), pos(7500));
    golden(
        Command::ConstFrameServo {
            update: UpdateFlag::Set,
            frames: frames(20),
            targets,
        },
        &[
            0x0F, 0x10, 0x01, 0x01, 0x00, 0x00, 0x08, 0x14, 0xAC, 0x0D, 0x4C, 0x1D, 0xEC, 0x2C,
            0x77,
        ],
    );
}

// cmd p.20-22.
#[test]
fn individual_frame_servo() {
    let mut targets = ServoMap::new();
    let _ = targets.insert(ics(34), (frames(200), ServoTarget::Free));
    let _ = targets.insert(ics(1), (frames(10), pos(7500)));
    golden(
        Command::IndividualFrameServo {
            update: UpdateFlag::Set,
            targets,
        },
        &[
            0x0E, 0x11, 0x02, 0x00, 0x00, 0x00, 0x04, 0x0A, 0x4C, 0x1D, 0xC8, 0x00, 0x80, 0xE0,
        ],
    );
}

// cmd p.23-25: sub command 1 stretch, 2 speed.
#[test]
fn stretch_and_speed() {
    let mut values = ServoMap::new();
    let _ = values.insert(ics(33), 127);
    let _ = values.insert(ics(2), 1);
    golden(
        Command::SetServoParam {
            param: ServoParam::Stretch,
            values,
        },
        &[
            0x0B, 0x12, 0x04, 0x00, 0x00, 0x00, 0x02, 0x01, 0x01, 0x7F, 0xA4,
        ],
    );
    let mut values = ServoMap::new();
    let _ = values.insert(ics(0), 127);
    golden(
        Command::SetServoParam {
            param: ServoParam::Speed,
            values,
        },
        &[0x0A, 0x12, 0x01, 0x00, 0x00, 0x00, 0x00, 0x02, 0x7F, 0x9E],
    );
}

// cmd p.26-27. `04 FE 06 08` is printed on p.27.
#[test]
fn version_and_acknowledge() {
    golden(Command::Version, &[0x03, 0xFD, 0x00]);
    golden(Command::Acknowledge { long: false }, &[0x03, 0xFE, 0x01]);
    golden(
        Command::Acknowledge { long: true },
        &[0x04, 0xFE, 0x06, 0x08],
    );
}

// cmd p.3, p.26, p.27. Size byte = whole frame.
#[test]
fn replies() {
    let ack = [0x04, 0x10, 0x06, 0x1A];
    let reply = Reply::decode(&ack).unwrap();
    assert_eq!(reply.respond_to(0x10, Expect::Ack), Ok(Response::Ack));
    let nak = [0x04, 0x00, 0x15, 0x19];
    let reply = Reply::decode(&nak).unwrap();
    assert_eq!(reply.respond_to(0x00, Expect::Data(2)), Ok(Response::Nak));
    assert_eq!(reply.respond_to(0x00, Expect::Ack), Ok(Response::Nak));
    // Two data bytes: size 5, as a real board answered.
    let data = [0x05, 0x00, 0x4C, 0x1D, 0x6E];
    let reply = Reply::decode(&data).unwrap();
    assert_eq!(
        reply.respond_to(0x00, Expect::Data(2)),
        Ok(Response::Data(&[0x4C, 0x1D]))
    );
    assert!(reply.respond_to(0x10, Expect::Data(2)).is_err());
    assert!(reply.respond_to(0x00, Expect::Data(3)).is_err());
    assert!(reply.respond_to(0x00, Expect::Ack).is_err());
    // The printed "04h" size with two data bytes is refused.
    assert!(Reply::decode(&[0x04, 0x00, 0x4C, 0x1D, 0x6D]).is_err());
    let mut version = [0x20u8; 35];
    version[0] = 35;
    version[1] = 0xFD;
    version[34] = 0x20; // 35 + 253 + 32 * 32 = 1312 = 0x520
    let reply = Reply::decode(&version).unwrap();
    assert_eq!(
        reply.respond_to(0xFD, Expect::Data(32)),
        Ok(Response::Data(&[0x20; 32]))
    );
}
