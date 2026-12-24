//! Field boundaries, special values and typed register layouts.
#![allow(clippy::unwrap_used, missing_docs)]

use kondo_rcb::rcb3::{self, Param, Port, PortSet};
use kondo_rcb::rcb4::ram::*;
use kondo_rcb::rcb4::rom::Layout;
use kondo_rcb::rcb4::*;
use kondo_rcb::{Error, Hazard};

fn ics(n: u8) -> IcsNumber {
    IcsNumber::new(n).unwrap()
}

fn encode(command: &Command) -> Result<Vec<u8>, Error> {
    let mut buf = [0u8; MAX_FRAME];
    command.encode(&mut buf).map(<[u8]>::to_vec)
}

#[test]
fn ics_numbers_0_and_35() {
    assert!(IcsNumber::new(35).is_ok());
    assert!(IcsNumber::new(36).is_err());
    for (id, bank, n) in [
        (0, SioBank::Sio1To4, 0),
        (0, SioBank::Sio5To8, 1),
        (1, SioBank::Sio1To4, 2),
        (17, SioBank::Sio1To4, 34),
        (17, SioBank::Sio5To8, 35),
    ] {
        assert_eq!(IcsNumber::from_servo(id, bank).unwrap().value(), n);
        assert_eq!(ics(n).servo(), (id, bank));
    }
    assert!(IcsNumber::from_servo(18, SioBank::Sio1To4).is_err());
    let mut map = ServoMap::new();
    let _ = map.insert(ics(0), ());
    let _ = map.insert(ics(35), ());
    assert_eq!(map.mask(), [1, 0, 0, 0, 8]);
}

#[test]
fn positions_never_collide_with_free_or_hold() {
    assert!(Position::new(3499).is_err());
    assert!(Position::new(3500).is_ok());
    assert!(Position::new(11500).is_ok());
    assert!(Position::new(11501).is_err());
    for word in 0..=u16::MAX {
        let target = ServoTarget::from_word(word);
        assert_eq!(target.word(), word);
        match target {
            ServoTarget::Free => assert_eq!(word, 0x8000),
            ServoTarget::Hold => assert_eq!(word, 0x7FFF),
            ServoTarget::Position(p) => {
                assert!((3500..=11500).contains(&word) && p.value() == word);
            }
            ServoTarget::Unlisted(u) => {
                assert!(u.raw() == word && !(3500..=11500).contains(&word));
                assert!(word != 0x7FFF && word != 0x8000);
            }
        }
    }
    for neighbour in [0x7FFE, 0x8001, 0, 0xFFFF] {
        assert!(matches!(
            ServoTarget::from_word(neighbour),
            ServoTarget::Unlisted(_)
        ));
    }
}

#[test]
fn frame_counts() {
    assert!(FrameCount::new(0).is_err());
    assert_eq!(FrameCount::new(255).unwrap().value(), 255);
    // A frame with frame count 0 is not decoded into a movement.
    assert!(Command::decode(&[0x07, 0x0F, 0x00, 0x00, 0x4C, 0x1D, 0x7F]).is_err());
}

fn literal(len: usize) -> Command {
    Command::Mov {
        dst: Dest::Ram(RamAddr::new(0x0360).unwrap()),
        src: Source::Literal(Bytes::new(&vec![0; len]).unwrap()),
    }
}

#[test]
fn the_128_byte_limit() {
    assert_eq!(encode(&literal(121)).unwrap().len(), 128);
    assert!(matches!(
        encode(&literal(122)),
        Err(Error::TooLong { limit: 128, .. })
    ));
    assert!(matches!(encode(&literal(128)), Err(Error::TooLong { .. })));
    assert!(Bytes::new(&[0; 129]).is_err());
    assert!(Bytes::new(&[]).is_err());
    // All 36 servos fit in both movement commands except the individual one.
    let mut all = ServoMap::new();
    let mut each = ServoMap::new();
    for n in IcsNumber::all() {
        let _ = all.insert(n, ServoTarget::Hold);
        let _ = each.insert(n, (FrameCount::ONE, ServoTarget::Hold));
    }
    let frame = encode(&Command::ConstFrameServo {
        update: UpdateFlag::Set,
        frames: FrameCount::ONE,
        targets: all,
    })
    .unwrap();
    assert_eq!(frame.len(), 81);
    let frame = encode(&Command::IndividualFrameServo {
        update: UpdateFlag::Set,
        targets: each,
    })
    .unwrap();
    assert_eq!(frame.len(), 116);
    let empty = Command::ConstFrameServo {
        update: UpdateFlag::Set,
        frames: FrameCount::ONE,
        targets: ServoMap::new(),
    };
    assert!(encode(&empty).is_err());
}

#[test]
fn address_and_length_limits() {
    assert!(RamAddr::new(0x048F).is_ok());
    assert!(RamAddr::new(0x0490).is_err());
    assert!(RomAddr::new(0x3_FFFF).is_ok());
    assert!(RomAddr::new(0x4_0000).is_err());
    assert!(encode(&read(0x048F, 1).unwrap()).is_ok());
    assert!(encode(&read(0x048F, 2).unwrap()).is_err());
    assert!(encode(&read(0, 0).unwrap()).is_err());
    assert!(encode(&read(0, 128).unwrap()).is_ok());
    assert!(encode(&read(0, 129).unwrap()).is_err());
    let exchange = |tx_len| Command::IcsExchangeForbidden {
        ics: ics(0),
        tx_len,
        tx: RamAddr::new(0x0400).unwrap(),
        rx: RamAddr::new(0x0440).unwrap(),
    };
    assert!(encode(&exchange(64)).is_ok());
    assert!(encode(&exchange(65)).is_err());
    let mut values = ServoMap::new();
    let _ = values.insert(ics(0), 128);
    let speed = |values| Command::SetServoParam {
        param: ServoParam::Speed,
        values,
    };
    assert!(encode(&speed(values)).is_err());
    let _ = values.insert(ics(0), 0);
    assert!(encode(&speed(values)).is_err());
}

#[test]
fn hazards_of_rcb4_writes() {
    let hazard = |address, data: &[u8]| write(address, data).unwrap().hazard();
    // Guarded: system register, program counter, assignment table, servo blocks.
    for address in [0x0000, 0x0001, 0x0002, 0x0044, 0x008C, 0x0090, 0x035F] {
        assert_eq!(
            hazard(address, &[0]),
            Some(Hazard::SystemState),
            "{address:#X}"
        );
    }
    for address in [0x000C, 0x0021, 0x0038, 0x003A, 0x0043, 0x0360, 0x048F] {
        assert_eq!(hazard(address, &[0]), None, "{address:#X}");
    }
    // A range that runs into guarded RAM is guarded.
    assert!(hazard(0x0043, &[0, 0]).is_some());
    assert!(hazard(0x0021, &[0, 0]).is_some());
    let to = |dst| Command::Mov {
        dst,
        src: Source::Literal(Bytes::new(&[0]).unwrap()),
    };
    assert_eq!(
        to(Dest::Rom(RomAddr::new(0).unwrap())).hazard(),
        Some(Hazard::Storage)
    );
    let trim = |offset| {
        to(Dest::Ics {
            ics: ics(0),
            offset,
        })
        .hazard()
    };
    assert_eq!(trim(2), Some(Hazard::HomePosition));
    assert_eq!(trim(3), Some(Hazard::HomePosition));
    assert_eq!(trim(4), Some(Hazard::SystemState));
    // Logic and arithmetic writes are guarded too, unless only flags change.
    for flags_only in [false, true] {
        let command = Command::Logic {
            op: LogicOp::Xor,
            flags_only,
            dst: Operand::Ram(RamAddr::new(0).unwrap()),
            src: Source::Literal(Bytes::new(&[0xC0]).unwrap()),
        };
        assert_eq!(command.hazard().is_some(), !flags_only);
    }
    assert_eq!(read(0, 2).unwrap().hazard(), None);
}

#[test]
fn system_register_and_motion_call() {
    let system = SystemRegister(0x831B);
    assert!(system.has(SystemRegister::ICS) && system.has(SystemRegister::LED));
    assert_eq!(system.cycle_ms(), 15);
    assert_eq!(system.com_baud(), BaudRate::B115200);
    assert_eq!(SystemRegister(1 << 6).com_baud(), BaudRate::B625000);
    assert_eq!(SystemRegister(2 << 6).com_baud(), BaudRate::B1250000);
    assert_eq!(SystemRegister(2 << 13).ics_baud(), BaudRate::B1250000);
    assert_eq!(system.suspended().0, 0x8311);
    assert_eq!(system.suspended().resumed().0, 0x831B);
    for word in 0..=u16::MAX {
        let s = SystemRegister(word);
        for new in [s.suspended(), s.resumed()] {
            assert_eq!(
                new.0 & SystemRegister::BAUD_MASK,
                word & SystemRegister::BAUD_MASK
            );
        }
    }
    let commands = Layout::Hth4V22.play_motion(2, system).unwrap();
    let frames: Vec<_> = commands.iter().map(|c| encode(c).unwrap()).collect();
    // prog p.28 order: stop, program counter, CALL, resume.
    assert_eq!(
        frames[0],
        [0x09, 0x00, 0x02, 0x00, 0x00, 0x00, 0x11, 0x83, 0x9F]
    );
    assert_eq!(
        frames[1],
        [
            0x11, 0x00, 0x02, 0x02, 0x00, 0x00, 0x4B, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0x64
        ]
    );
    assert_eq!(frames[2], [0x07, 0x0C, 0x80, 0x13, 0x00, 0x00, 0xA6]);
    assert_eq!(
        frames[3],
        [0x09, 0x00, 0x02, 0x00, 0x00, 0x00, 0x1B, 0x83, 0xA9]
    );
    assert!(Layout::Hth4V13.play_motion(1, system).is_err());
    let start = |l: Layout, n| l.motion_address(n).map(RomAddr::value);
    assert_eq!(start(Layout::Hth4V13, 2), Ok(0x1EB8));
    // prog p.11: Motion 49 starts at 0x39BB8, 50 at 0x3AEB8.
    assert_eq!(start(Layout::Hth4V13, 50), Ok(0x3_AEB8));
    assert_eq!(start(Layout::Hth4V21, 120), Ok(0x3_C3B8));
    assert_eq!(start(Layout::Hth4V22, 120), Ok(0x3_C380));
    assert!(start(Layout::Hth4V13, 51).is_err());
    assert!(start(Layout::Hth4V22, 121).is_err());
    assert!(start(Layout::Hth4V22, 0).is_err());
}

#[test]
fn supply_voltage_fw_p11() {
    let mut ram = [0u8; 24];
    // AD0 = 0x01EC (492) -> 492 * 25000 / 1024 = 12011 mV.
    ram[22] = 0xEC;
    ram[23] = 0x01;
    let v = SupplyVoltage::from_ram(&ram).unwrap();
    assert_eq!((v.value, v.reference, v.millivolts()), (492, 0, 12011));
    // A non zero reference was subtracted by the board and is added back.
    ram[0] = 12;
    ram[22] = 0xE0;
    assert_eq!(SupplyVoltage::from_ram(&ram).unwrap().millivolts(), 12011);
    assert!(SupplyVoltage::from_ram(&ram[..23]).is_err());
    assert!(ad_value_address(10).is_ok());
    assert!(ad_value_address(11).is_err());
    assert_eq!(ad_reference_address(10).unwrap().value(), 0x20);
}

#[test]
fn registers() {
    assert_eq!(pio_bits(0x3FF), Ok([0xFF, 0x03]));
    assert!(pio_bits(0x400).is_err());
    let timer = Timer {
        count: 0x7FFF,
        stopped: true,
    };
    assert_eq!(timer.to_bytes(), Ok([0xFF, 0xFF]));
    assert_eq!(Timer::from_bytes([0x10, 0x80]).count, 16);
    assert!(
        Timer {
            count: 0x8000,
            stopped: false
        }
        .to_bytes()
        .is_err()
    );
    assert_eq!(Timer::address(3).unwrap().value(), 0x42);
    assert!(Timer::address(4).is_err());
    assert_eq!(assignment_address(ics(0)), 0x44);
    assert_eq!(assignment_address(ics(35)), 0x8A);
    assert_eq!(default_block_address(ics(35)), 0x34C);
}

// fw p.15 example. p.15 explains the second entry as "C=0, Z=0", but 0xBD has the
// zero condition set to 1.
#[test]
fn jump_vector_example_of_fw_p15() {
    let first = [0x45, 0x90, 0x00, 0x91, 0x00, 0x21, 0x43, 0x00];
    let v = JumpVector::from_bytes(first).unwrap();
    assert!(!v.last && v.jump && !v.word);
    assert_eq!((v.zero, v.carry), (Some(true), None));
    assert_eq!(v.target, CompareOperand::Ram(RamAddr::new(0x90).unwrap()));
    assert_eq!(v.source, CompareOperand::Ram(RamAddr::new(0x91).unwrap()));
    assert_eq!(v.address.value(), 0x4321);
    assert_eq!(v.to_bytes(), Ok(first));
    let second = [0xBD, 0x02, 0x80, 0x0A, 0x05, 0x00, 0x00, 0x00];
    let v = JumpVector::from_bytes(second).unwrap();
    assert!(v.last && !v.jump && v.word);
    assert_eq!(
        v.target,
        CompareOperand::Ics {
            ics: ics(0),
            offset: 2
        }
    );
    assert_eq!(v.source, CompareOperand::Literal(0x050A));
    assert_eq!((v.zero, v.carry), (Some(true), Some(false)));
    assert_eq!(v.to_bytes(), Ok(second));
}

#[test]
fn servo_block_layout_fw_p16() {
    let bytes: [u8; 20] = core::array::from_fn(|i| i as u8 + 1);
    let b = ServoBlock::from_bytes(&bytes);
    assert_eq!((b.kind, b.id, b.trim), (1, 2, 0x0403));
    assert_eq!((b.measured, b.output), (0x0605, 0x0807));
    assert_eq!((b.speed, b.end, b.steps, b.width), (9, 0x0B0A, 12, 0x0E0D));
    assert_eq!((b.mixing1.source, b.mixing1.gain), (0x100F, 17));
    assert_eq!((b.mixing2.source, b.mixing2.gain), (0x1312, 20));
    assert_eq!(b.to_bytes(), bytes);
}

#[test]
fn position_reads_respect_the_reply_limit() {
    let all: Vec<_> = IcsNumber::all().collect();
    let table = BlockTable::heart_to_heart4(all.clone());
    let mut from = 0;
    let mut reads = Vec::new();
    while let Some((start, len, next)) = table.next_read(&all, from) {
        assert!(usize::from(len) + 3 <= 128);
        reads.push((start, len));
        from = next;
    }
    // Seven servos per read: 6 * 20 + 4 = 124 bytes.
    assert_eq!(reads.len(), 6);
    assert_eq!(reads[0], (0x94, 124));
    assert_eq!(reads[5], (0x94 + 35 * 20, 4));
    let mut image = [0xFF; 72];
    assert_eq!(BlockTable::from_ram(&image).unwrap().address(ics(0)), None);
    image[0] = 0x90;
    image[1] = 0x00;
    assert_eq!(
        BlockTable::from_ram(&image).unwrap().address(ics(0)),
        Some(0x90)
    );
    image[0] = 0x8F;
    assert!(BlockTable::from_ram(&image).is_err());
}

#[test]
fn rcb3_ports_1_and_24_and_bit_order() {
    assert!(Port::channel(0).is_err());
    assert!(Port::channel(25).is_err());
    assert_eq!(Port::channel(1).unwrap().index(), 0);
    assert_eq!(Port::channel(24).unwrap().index(), 23);
    let set = |ch: u8| PortSet::EMPTY.with(Port::channel(ch).unwrap()).to_bytes();
    assert_eq!(set(1), [0x01, 0, 0]);
    assert_eq!(set(8), [0x80, 0, 0]);
    assert_eq!(set(9), [0, 0x01, 0]);
    assert_eq!(set(17), [0, 0, 0x01]);
    assert_eq!(set(24), [0, 0, 0x80]);
    assert_eq!(PortSet::ALL.to_bytes(), [0xFF; 3]);
}

#[test]
fn rcb3_every_parameter_word_has_one_meaning() {
    for word in 0..=u16::MAX {
        let param = Param::from_word(word);
        assert_eq!(param.to_word(), Ok(word), "{param:?}");
        assert_eq!(
            matches!(param, Param::Angle(_)),
            (1..=32767).contains(&word)
        );
        assert_eq!(param == Param::Free, word == 32770);
    }
    assert!(rcb3::Angle::new(0).is_err());
    assert!(rcb3::Angle::new(32768).is_err());
    assert!(rcb3::Angle::from_offset(16384).is_err());
    assert_eq!(rcb3::Angle::from_offset(16383).unwrap().raw(), 32767);
    assert_eq!(rcb3::Angle::from_offset(-16383).unwrap().raw(), 1);
    assert!(Param::ServoSpeed(128).to_word().is_err());
    assert!(Param::Cycle(8).to_word().is_err());
    assert!(Param::SetCompare(-1024).to_word().is_err());
    assert!(Param::SetCompare(16384).to_word().is_err());
    assert!(Param::ReceiverJump(4, 0).to_word().is_err());
}

// Values printed in the reference: p.10-11 range ends and the p.12 example.
#[test]
fn rcb3_parameter_values_of_p10_to_p12() {
    use rcb3::{Analog, Mix};
    let mix = Mix::new(true, true, 30).unwrap();
    let max = Mix::from_byte(0xFF);
    let cases = [
        (32768, Param::TtlLow),
        (32769, Param::TtlHigh),
        (32770, Param::Free),
        (32771, Param::Set1),
        (32773, Param::Set3),
        (32774, Param::UseTaught),
        (32775, Param::ServoSpeed(0)),
        (32902, Param::ServoSpeed(127)),
        (32903, Param::ServoStretch(0)),
        (33030, Param::ServoStretch(127)),
        (33031, Param::Jump(0)),
        (33286, Param::Jump(255)),
        (33287, Param::SetLoopCounter(0)),
        (33798, Param::LoopJump(255)),
        (35846, Param::AnalogJump(Analog::Ad1, 0)),
        (36613, Param::AnalogJump(Analog::Ad3, 255)),
        (36836, Param::AnalogMotionMix(Analog::Ad1, mix)),
        (37382, Param::ReceiverJump(0, 0)),
        (38405, Param::ReceiverJump(3, 255)),
        (38406, Param::ReceiverMotionMix(0, Mix::from_byte(0))),
        (39429, Param::ReceiverMotionMix(3, max)),
        (39430, Param::ButtonsAllJump(0)),
        (39941, Param::ButtonsAnyJump(255)),
        (39942, Param::SetCompare(-1023)),
        (40964, Param::SetCompare(-1)),
        (40965, Param::SetCompare(0)),
        (57348, Param::SetCompare(16383)),
        (64496, Param::MultitaskOn),
        (64499, Param::ReceiverPlayOff),
        (
            64500,
            Param::AnalogRealtimeMix(Analog::Ad1, Mix::from_byte(0)),
        ),
        (65267, Param::AnalogRealtimeMix(Analog::Ad3, max)),
        (65268, Param::CalibrateAnalog(Analog::Ad1)),
        (65270, Param::CalibrateAnalog(Analog::Ad3)),
        (65271, Param::AnalogPlaybackSwitches(0)),
        (65526, Param::AnalogPlaybackSwitches(255)),
        (65527, Param::Cycle(0)),
        (65534, Param::Cycle(7)),
        (65535, Param::End),
    ];
    for (word, param) in cases {
        assert_eq!(param.to_word(), Ok(word), "{param:?}");
    }
    for word in [33799, 35845, 57349, 64495] {
        assert!(matches!(Param::from_word(word), Param::Undefined(_)));
    }
}

#[test]
fn rcb3_hazards_and_ranges() {
    use rcb3::{Command, MotionNumber, Options, Speed, Switches};
    let switches = |opt| Command::SetSwitches {
        opt,
        switches: Switches::default(),
    };
    assert_eq!(switches(Options::ACK).hazard(), None);
    assert_eq!(switches(Options::EEPROM).hazard(), Some(Hazard::Storage));
    let home = Command::SetPortHome {
        opt: Options::ACK,
        port: Port::channel(1).unwrap(),
        param: Param::Nop,
    };
    assert_eq!(home.hazard(), Some(Hazard::HomePosition));
    let play = Command::Play {
        opt: Options {
            ack: false,
            ..Options::ACK
        },
        number: MotionNumber::new(0).unwrap(),
    };
    assert_eq!(play.reply_kind(), None);
    assert!(MotionNumber::new(85).is_err());
    assert_eq!(MotionNumber::motion(80).unwrap().raw(), 79);
    assert_eq!(MotionNumber::scenario(1).unwrap().raw(), 80);
    assert!(Speed::new(0).is_err());
    assert_eq!(Speed::new(255).unwrap().value(), 255);
    let mut buf = [0u8; rcb3::MAX_FRAME];
    let step = |scenario, step| Command::GetScenarioStep { scenario, step };
    assert!(step(5, 0).encode(&mut buf).is_err());
    assert!(step(0, 200).encode(&mut buf).is_err());
}
