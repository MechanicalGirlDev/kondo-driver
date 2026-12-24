//! Two sets of vectors. `rcb4baselib.hex` is the output of Kondo's Rcb4BaseLib.py, an
//! outside source. `project_shapes.hex` holds synthetic frames made by the author of
//! this crate: they are no outside evidence and only exercise the decoder.
#![allow(clippy::unwrap_used, clippy::expect_used, missing_docs)]

use kondo_rcb::rcb4::*;
extern crate alloc;

use alloc::collections::BTreeMap;

fn bytes(hex: &str) -> Vec<u8> {
    hex.split_whitespace()
        .map(|b| u8::from_str_radix(b, 16).unwrap())
        .collect()
}

fn targets_of(command: &Command) -> Vec<ServoTarget> {
    match command {
        Command::ConstFrameServo { targets, .. } => targets.iter().map(|(_, t)| t).collect(),
        _ => Vec::new(),
    }
}

#[test]
fn project_frames_decode_and_re_encode_identically() {
    let mut count = 0;
    for line in include_str!("data/project_shapes.hex").lines() {
        if line.starts_with('#') {
            continue;
        }
        let frame = bytes(line);
        let command = Command::decode(&frame).unwrap_or_else(|e| panic!("{e}: {line}"));
        let targets = targets_of(&command);
        if targets
            .iter()
            .any(|t| matches!(t, ServoTarget::Unlisted(_)))
        {
            // Read but never sent. The words are the last 2 n bytes before the sum.
            let words = &frame[frame.len() - 1 - 2 * targets.len()..frame.len() - 1];
            let decoded: Vec<u8> = targets
                .iter()
                .flat_map(|t| t.word().to_le_bytes())
                .collect();
            assert_eq!(decoded, words, "{line}");
        } else {
            let mut buf = [0u8; MAX_FRAME];
            assert_eq!(command.encode(&mut buf).unwrap(), frame, "{line}");
        }
        count += 1;
    }
    assert_eq!(count, 39);
}

fn ics(n: u8) -> IcsNumber {
    IcsNumber::new(n).unwrap()
}

fn single(n: u8, frames: u8, target: ServoTarget) -> Command {
    Command::SingleServo {
        ics: ics(n),
        update: UpdateFlag::Set,
        frames: FrameCount::new(frames).unwrap(),
        target,
    }
}

fn pos(p: u16) -> ServoTarget {
    ServoTarget::Position(Position::new(p).unwrap())
}

fn param(param: ServoParam) -> Command {
    let mut values = ServoMap::new();
    let _ = values.insert(ics(2), 1);
    let _ = values.insert(ics(33), 127);
    Command::SetServoParam { param, values }
}

#[test]
fn same_bytes_as_rcb4baselib() {
    let lit = |b: &[u8]| Source::Literal(Bytes::new(b).unwrap());
    let ram = |a| RamAddr::new(a).unwrap();
    let to_ram = |a, b: &[u8]| Command::Mov {
        dst: Dest::Ram(ram(a)),
        src: lit(b),
    };
    let call = |a| Command::Call {
        target: RomAddr::new(a).unwrap(),
        condition: Condition::ALWAYS,
    };
    let mut many = ServoMap::new();
    for (n, p) in [(35, 11500), (0, 3500), (8, 7500), (24, 8000)] {
        let _ = many.insert(ics(n), pos(p));
    }
    let commands: BTreeMap<&str, Command> = [
        ("ack", Command::Acknowledge { long: true }),
        ("mov_com_ram_1", to_ram(0x003A, &[0x55])),
        (
            "mov_com_ram_10",
            to_ram(0x0002, &[0x4B, 0x04, 0, 0, 0, 0, 0, 0, 0, 0]),
        ),
        ("mov_ram_com", ram::read(0x0022, 22).unwrap()),
        (
            "mov_ics_com",
            Command::Mov {
                dst: Dest::Com,
                src: Source::Ics {
                    ics: ics(35),
                    offset: 4,
                    len: 2,
                },
            },
        ),
        (
            "mov_com_ics",
            Command::Mov {
                dst: Dest::Ics {
                    ics: ics(3),
                    offset: 2,
                },
                src: lit(&[0x34, 0x12]),
            },
        ),
        ("call", call(0x000B80)),
        ("call_high", call(0x012345)),
        ("single", single(35, 100, pos(7500))),
        ("single_free", single(0, 1, ServoTarget::Free)),
        ("single_hold", single(3, 1, ServoTarget::Hold)),
        (
            "const",
            Command::ConstFrameServo {
                update: UpdateFlag::Set,
                frames: FrameCount::new(20).unwrap(),
                targets: many,
            },
        ),
        ("stretch", param(ServoParam::Stretch)),
        ("speed", param(ServoParam::Speed)),
    ]
    .into();
    let mut checked = 0;
    for line in include_str!("data/rcb4baselib.hex").lines() {
        if line.starts_with('#') {
            continue;
        }
        let (label, rest) = line.split_once(": ").unwrap();
        if let Some(port) = label.strip_prefix("ad_address_") {
            let address = ram::ad_value_address(port.parse().unwrap()).unwrap();
            assert_eq!(
                address.value(),
                u16::from_str_radix(rest, 16).unwrap(),
                "{label}"
            );
            continue;
        }
        let command = commands.get(label).expect(label);
        let mut buf = [0u8; MAX_FRAME];
        assert_eq!(command.encode(&mut buf).unwrap(), bytes(rest), "{label}");
        checked += 1;
    }
    assert_eq!(checked, commands.len());
}
