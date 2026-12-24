//! Golden bytes of all 50 RCB-3 commands, their replies and the board's own frames.
//!
//! The command reference prints layouts, not examples (except the mixing byte of
//! p.12), so every frame here is derived by hand from the layout on the page given,
//! and the checksum (low byte of the sum, command byte included: an assumption, the
//! documents do not define it) is added by hand. `#n` is the number in the table of
//! p.6-7.
#![allow(clippy::unwrap_used, missing_docs)]

use kondo_rcb::rcb3::lowspeed::ReceiverFrame;
use kondo_rcb::rcb3::notify::Notification;
use kondo_rcb::rcb3::*;

fn port(ch: u8) -> Port {
    Port::channel(ch).unwrap()
}
fn ports(ch: &[u8]) -> PortSet {
    ch.iter().map(|c| port(*c)).collect()
}
fn number(n: u8) -> MotionNumber {
    MotionNumber::new(n).unwrap()
}
fn angle(a: u16) -> Param {
    Param::Angle(Angle::new(a).unwrap())
}

#[track_caller]
fn golden(command: Command, expected: &[u8]) {
    let mut buf = [0u8; MAX_FRAME];
    assert_eq!(command.encode(&mut buf).unwrap(), expected, "{command:?}");
}

/// A frame that is zero except for `head` at the start, `tail` before the checksum.
fn sparse(len: usize, head: &[u8], tail: &[u8], sum: u8) -> Vec<u8> {
    let mut f = vec![0u8; len];
    f[..head.len()].copy_from_slice(head);
    f[len - 1 - tail.len()..len - 1].copy_from_slice(tail);
    f[len - 1] = sum;
    f
}

const ACK: Options = Options::ACK;
const ROM: Options = Options::EEPROM;

#[test]
fn switches_01_02_p14() {
    let switches = Switches {
        high: 0x05,
        low: 0x08,
    };
    golden(
        Command::SetSwitches { opt: ACK, switches },
        &[0xF2, 0x01, 0x05, 0x08, 0x00],
    );
    golden(Command::GetSwitches { opt: ACK }, &[0xF1, 0x01, 0xF2]);
}

#[test]
fn motion_tag_03_04_p18() {
    let mut name = [0u8; 32];
    name[0] = 0x41;
    let tag = MotionTag {
        count: 5,
        ports: ports(&[1, 9, 24]),
        stamp: [0x0C, 0x1F, 0x17, 0x3B],
        button: 0x1234,
        name,
    };
    // CMD OPT NUM CT PE1 PE2 PE3 TG1-4 BTH BTL ST1-32 SUM = 46 bytes.
    let mut expected = vec![
        0xF6, 0x01, 0x02, 0x05, 0x01, 0x01, 0x80, 0x0C, 0x1F, 0x17, 0x3B, 0x12, 0x34, 0x41,
    ];
    expected.resize(45, 0);
    expected.push(0x84);
    golden(
        Command::SetMotionTag {
            opt: ACK,
            number: number(2),
            tag,
        },
        &expected,
    );
    golden(
        Command::GetMotionTag { number: number(79) },
        &[0xF5, 0x4F, 0x44],
    );
}

#[test]
fn play_and_stop_05_06_p19() {
    let force = Options {
        ack: true,
        eeprom: false,
        force: true,
    };
    golden(
        Command::Play {
            opt: force,
            number: number(84),
        },
        &[0xF4, 0x05, 0x54, 0x4D],
    );
    golden(
        Command::Stop {
            opt: ACK,
            ports: ports(&[1, 8, 17]),
        },
        &[0xF3, 0x01, 0x81, 0x00, 0x01, 0x76],
    );
}

#[test]
fn parameters_07_08_09_p20() {
    golden(
        Command::MovePort {
            opt: ACK,
            port: port(24),
            speed: Speed::new(255).unwrap(),
            param: Param::Free,
        },
        &[0xFE, 0x01, 0x17, 0xFF, 0x80, 0x02, 0x97],
    );
    let mut params = [Param::Nop; 24];
    params[0] = angle(0x1234);
    params[1] = Param::Free;
    params[23] = angle(16384);
    golden(
        Command::SetFrame {
            opt: ROM,
            motion: number(2),
            position: 29,
            speed: Speed::new(1).unwrap(),
            params,
        },
        &sparse(
            54,
            &[0xFD, 0x03, 0x02, 0x1D, 0x01, 0x12, 0x34, 0x80, 0x02],
            &[0x40, 0x00],
            0x28,
        ),
    );
    golden(
        Command::GetFrame {
            opt: ACK,
            motion: number(0),
            position: 0,
        },
        &[0xFC, 0x01, 0x00, 0x00, 0xFD],
    );
}

#[test]
fn home_10_11_12_p21() {
    golden(
        Command::SetPortHome {
            opt: ACK,
            port: port(1),
            param: angle(16384),
        },
        &[0xFB, 0x01, 0x00, 0x40, 0x00, 0x3C],
    );
    let mut params = [Param::Nop; 24];
    params[0] = angle(0x3FFF);
    params[23] = angle(1);
    golden(
        Command::SetHome { opt: ROM, params },
        &sparse(51, &[0xFA, 0x03, 0x3F, 0xFF], &[0x00, 0x01], 0x3C),
    );
    golden(Command::GetHome { opt: ROM }, &[0xF9, 0x03, 0xFC]);
}

#[test]
fn teaching_13_p22() {
    golden(Command::ReadTaught, &[0xF0, 0xF0]);
}

#[test]
fn scenario_14_15_p23() {
    golden(
        Command::SetScenarioStep {
            opt: ACK,
            scenario: 4,
            step: 199,
            motion: number(79),
        },
        &[0xF8, 0x01, 0x04, 0xC7, 0x4F, 0x13],
    );
    golden(
        Command::GetScenarioStep {
            scenario: 4,
            step: 199,
        },
        &[0xF7, 0x04, 0xC7, 0xC2],
    );
}

#[test]
fn startup_and_low_voltage_16_to_19_p24_p25() {
    golden(
        Command::SetStartup {
            opt: ACK,
            button: number(0),
            power_on: number(84),
        },
        &[0xEF, 0x01, 0x00, 0x54, 0x44],
    );
    golden(Command::GetStartup, &[0xEE, 0xEE]);
    golden(
        Command::SetLowVoltage {
            opt: ACK,
            motion: number(80),
            level: 0x0234,
        },
        &[0xEC, 0x01, 0x50, 0x02, 0x34, 0x73],
    );
    golden(Command::GetLowVoltage, &[0xEB, 0xEB]);
}

#[test]
fn serial_ports_version_analog_20_to_23_p26_to_p28() {
    golden(
        Command::SetSerialPorts {
            opt: ACK,
            ports: ports(&[1, 10, 24]),
        },
        &[0xEA, 0x01, 0x01, 0x02, 0x80, 0x6E],
    );
    golden(Command::GetSerialPorts, &[0xE9, 0xE9]);
    golden(Command::Version, &[0xFF, 0xFF]);
    golden(Command::ReadAnalog, &[0xE8, 0xE8]);
}

#[test]
fn analog_references_24_25_26_p29() {
    golden(
        Command::SetAnalogReference {
            opt: ACK,
            input: Analog::Ad3,
            value: 1023,
        },
        &[0xE7, 0x01, 0x02, 0x03, 0xFF, 0xEC],
    );
    golden(
        Command::SetAnalogReferences {
            opt: ACK,
            values: [1, 512, 0xFFFF],
        },
        &[0xE6, 0x01, 0x00, 0x01, 0x02, 0x00, 0xFF, 0xFF, 0xE8],
    );
    golden(
        Command::GetAnalogReferences { opt: ROM },
        &[0xE5, 0x03, 0xE8],
    );
}

#[test]
fn mixing_27_28_p30() {
    let mut mix = [Mix::from_byte(0); 24];
    // p.12: on, reverse, 30 times = 0xDE.
    mix[0] = Mix::new(true, true, 30).unwrap();
    mix[23] = Mix::new(false, false, 63).unwrap();
    golden(
        Command::SetMixing {
            opt: ACK,
            input: Analog::Ad2,
            mix,
        },
        &sparse(28, &[0xE4, 0x01, 0x01, 0xDE], &[0x3F], 0x03),
    );
    golden(
        Command::GetMixing {
            opt: ACK,
            input: Analog::Ad1,
        },
        &[0xE3, 0x01, 0x00, 0xE4],
    );
}

#[test]
fn analog_motion_29_30_p13() {
    golden(
        Command::SetAnalogMotion {
            opt: ACK,
            motions: [0, 1, 2, 3, 4, 84].map(number),
            levels: [0x83FF, 0x4001, 0, 0, 0, 0x0002],
        },
        &[
            0xE2, 0x01, 0x00, 0x01, 0x02, 0x03, 0x04, 0x54, 0x83, 0xFF, 0x40, 0x01, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x06,
        ],
    );
    golden(Command::GetAnalogMotion { opt: ACK }, &[0xE1, 0x01, 0xE2]);
}

#[test]
fn receiver_31_50_p32() {
    golden(Command::ReadReceiver, &[0xED, 0xED]);
    golden(
        Command::SetReceiver {
            opt: ACK,
            data: [Some(0), Some(127), None, None, Some(64), None],
        },
        &[0xDE, 0x01, 0x80, 0x00, 0x7F, 0xFF, 0xFF, 0x40, 0xFF, 0x1B],
    );
}

#[test]
fn receiver_reference_32_33_p34() {
    golden(
        Command::SetExtAnalogReference {
            opt: ACK,
            values: [0, 64, 127, 0xFF],
        },
        &[0xE0, 0x01, 0x00, 0x40, 0x7F, 0xFF, 0x9F],
    );
    golden(
        Command::GetExtAnalogReference { opt: ACK },
        &[0xDF, 0x01, 0xE0],
    );
}

#[test]
fn ics_ports_34_35_p35() {
    golden(
        Command::SetIcsPorts {
            opt: ACK,
            ports: ports(&[1, 2, 3, 4, 5, 6, 7, 8]),
        },
        &[0xDD, 0x01, 0xFF, 0x00, 0x00, 0xDD],
    );
    golden(Command::GetIcsPorts, &[0xDC, 0xDC]);
}

const RED: RedServo = RedServo {
    backup: 0x5A,
    stretch: [5, 1, 2],
    speed: [3, 1, 2],
    punch: 3,
    dead_band: 5,
    damping: 2,
    protection: 10,
    flags: 1,
    upper_limit: 2300,
    lower_limit: 700,
    free_timer: 0x20,
};

#[test]
fn red_servo_36_37_p36() {
    golden(
        Command::SetRedServo {
            port: port(2),
            settings: RED,
        },
        &[
            0xDB, 0x01, 0x5A, 0x05, 0x03, 0x03, 0x05, 0x02, 0x0A, 0x01, 0x08, 0xFC, 0x02, 0xBC,
            0x20, 0x01, 0x01, 0x02, 0x02, 0x3B,
        ],
    );
    golden(Command::GetRedServo { port: port(24) }, &[0xDA, 0x17, 0xF1]);
}

const SERIAL: SerialServo = SerialServo {
    backup: 0x5A,
    stretch: [127, 1, 2],
    speed: [3, 4, 5],
    punch: 1,
    dead_band: 1,
    damping: 1,
    protection: 1,
    flags: 0,
    upper_limit: 11500,
    lower_limit: 3500,
    free_timer: 112,
    speed0: 6,
    stretch0: 7,
    p1: 0x0102,
    p2: 0x0304,
    n1: 0x0506,
    n2: 0x0708,
    offset: 220,
    id: 31,
};

#[test]
fn serial_servo_38_39_p37() {
    golden(
        Command::SetSerialServo {
            port: port(1),
            settings: SERIAL,
        },
        &[
            0xD9, 0x00, 0x5A, 0x7F, 0x03, 0x01, 0x01, 0x01, 0x01, 0x00, 0x2C, 0xEC, 0x0D, 0xAC,
            0x70, 0x01, 0x04, 0x02, 0x05, 0x06, 0x07, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
            0x08, 0xDC, 0x1F, 0x32,
        ],
    );
    golden(
        Command::GetSerialServo { port: port(1) },
        &[0xD8, 0x00, 0xD8],
    );
}

const PDS: PdsServo = PdsServo {
    backup: 0,
    stretch: 5,
    speed: 3,
    punch: 2,
    dead_band: 4,
    damping: 1,
    fail_safe: 10,
    upper_limit: 2200,
    lower_limit: 800,
};

#[test]
fn pds_40_to_43_p38_p39() {
    golden(
        Command::SetPdsServo {
            port: port(3),
            settings: PDS,
        },
        &[
            0xD7, 0x02, 0x00, 0x05, 0x03, 0x02, 0x04, 0x01, 0x0A, 0x00, 0x08, 0x98, 0x03, 0x20,
            0xB5,
        ],
    );
    golden(Command::GetPdsServo { port: port(3) }, &[0xD6, 0x02, 0xD8]);
    golden(
        Command::SetPdsPorts {
            opt: ACK,
            ports: ports(&[24]),
        },
        &[0xD5, 0x01, 0x00, 0x00, 0x80, 0x56],
    );
    golden(Command::GetPdsPorts, &[0xD4, 0xD4]);
}

#[test]
fn default_position_44_45_p40() {
    golden(Command::GetDefaultPosition, &[0xD2, 0xD2]);
    let mut params = [Param::Nop; 24];
    params[0] = angle(16384);
    params[23] = Param::Free;
    golden(
        Command::SetDefaultPosition { opt: ACK, params },
        &sparse(51, &[0xD3, 0x01, 0x40, 0x00], &[0x80, 0x02], 0x96),
    );
}

#[test]
fn port_name_46_47_p41() {
    golden(Command::GetPortName { port: port(24) }, &[0xD0, 0x17, 0xE7]);
    let mut name = [0u8; 32];
    name[..2].copy_from_slice(b"AB");
    golden(
        Command::SetPortName {
            opt: ACK,
            port: port(1),
            name,
        },
        &sparse(36, &[0xD1, 0x01, 0x00, 0x41, 0x42], &[], 0x55),
    );
}

#[test]
fn stretch_speed_48_49_p42() {
    golden(Command::GetStretch, &[0xCF, 0xCF]);
    golden(Command::GetSpeed, &[0xCE, 0xCE]);
}

#[track_caller]
fn reply(kind: ReplyKind, bytes: &[u8]) -> Reply {
    Reply::decode(kind, bytes).unwrap()
}

#[test]
fn every_reply_layout() {
    use ReplyKind as K;
    assert_eq!(reply(K::Ack, &[0x06]), Reply::Ack);
    assert!(Reply::decode(K::Ack, &[0x15]).is_err());
    assert_eq!(
        reply(K::Switches, &[0x05, 0x08, 0x0D]),
        Reply::Switches(Switches { high: 5, low: 8 })
    );
    // p.18: CT PE1-3 TG1-4 BTH BTL ST1-32.
    let mut tag = sparse(
        43,
        &[5, 1, 0, 0x80, 1, 2, 3, 4, 0x12, 0x34, 0x41],
        &[0x42],
        0,
    );
    tag[42] = 0x59; // 5+1+128+10+70+65+66 = 345
    let Reply::MotionTag(t) = reply(K::MotionTag, &tag) else {
        panic!("tag");
    };
    assert_eq!(
        (t.count, t.button, t.name[0], t.name[31]),
        (5, 0x1234, 0x41, 0x42)
    );
    assert_eq!(t.ports, ports(&[1, 24]));
    // p.20: SPD P1H P1L .. P24H P24L.
    let frame = sparse(50, &[0x64, 0x12, 0x34], &[0x80, 0x02], 0x2C);
    let Reply::Frame { speed, params } = reply(K::Frame, &frame) else {
        panic!("frame");
    };
    assert_eq!((speed, params[0], params[23]), (100, 0x1234, 0x8002));
    // p.21, p.22, p.40: P1H P1L .. P24H P24L.
    let words = sparse(49, &[0x40, 0x00, 0x00, 0x01], &[0x7F, 0xFF], 0xBF);
    let Reply::Home(home) = reply(K::Home, &words) else {
        panic!("home");
    };
    assert_eq!((home[0], home[1], home[23]), (16384, 1, 32767));
    let Reply::DefaultPosition(d) = reply(K::DefaultPosition, &words) else {
        panic!("default");
    };
    assert_eq!(d, home);
    let Reply::Taught(taught) = reply(K::Taught, &words) else {
        panic!("taught");
    };
    let capable = ports(&[1, 3, 24]);
    assert_eq!(
        taught.position(port(1), capable),
        TaughtPosition::Reported(Angle::HOME)
    );
    assert_eq!(
        taught.position(port(2), capable),
        TaughtPosition::NotCapable
    );
    assert_eq!(
        taught.position(port(3), capable),
        TaughtPosition::Invalid(0)
    );
    assert_eq!(
        taught.position(port(24), capable),
        TaughtPosition::Reported(Angle::new(32767).unwrap())
    );
    assert_eq!(
        taught.position(port(1), PortSet::EMPTY),
        TaughtPosition::NotCapable
    );
    assert_eq!(
        reply(K::ScenarioStep, &[0x4F, 0x4F]),
        Reply::ScenarioStep(79)
    );
    assert_eq!(
        reply(K::Startup, &[0x01, 0x54, 0x55]),
        Reply::Startup {
            button: 1,
            power_on: 84
        }
    );
    assert_eq!(
        reply(K::LowVoltage, &[0x50, 0x02, 0x34, 0x86]),
        Reply::LowVoltage {
            motion: 80,
            level: 0x0234
        }
    );
    assert_eq!(
        reply(K::Ports, &[0x01, 0x02, 0x80, 0x83]),
        Reply::Ports(ports(&[1, 10, 24]))
    );
    let mut version = [0x41u8; 65];
    version[64] = 0x40; // 64 * 65 = 0x1040
    assert_eq!(reply(K::Version, &version), Reply::Version([0x41; 64]));
    assert_eq!(
        reply(
            K::Analog,
            &[0x02, 0x10, 0x00, 0x01, 0x00, 0x02, 0x03, 0xFF, 0x17]
        ),
        Reply::Analog {
            supply: 0x0210,
            inputs: [1, 2, 1023]
        }
    );
    assert_eq!(
        reply(
            K::AnalogReferences,
            &[0x00, 0x01, 0x02, 0x00, 0x03, 0xFF, 0x05]
        ),
        Reply::AnalogReferences([1, 512, 1023])
    );
    let mixing = sparse(25, &[0xDE], &[0x3F], 0x1D);
    let Reply::Mixing(m) = reply(K::Mixing, &mixing) else {
        panic!("mixing");
    };
    assert_eq!((m[0].to_byte(), m[23].gain()), (0xDE, 63));
    assert_eq!(
        reply(
            K::AnalogMotion,
            &[
                0, 1, 2, 3, 4, 84, 0x83, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0x40, 0x01, 0x21
            ]
        ),
        Reply::AnalogMotion {
            motions: [0, 1, 2, 3, 4, 84],
            levels: [0x83FF, 0, 0, 0, 0, 0x4001]
        }
    );
    assert_eq!(
        reply(K::Receiver, &[0x80, 1, 2, 3, 4, 5, 6, 0x95]),
        Reply::Receiver([0x80, 1, 2, 3, 4, 5, 6])
    );
    assert_eq!(
        reply(K::ExtAnalogReference, &[0, 64, 127, 5, 0xC4]),
        Reply::ExtAnalogReference([0, 64, 127, 5])
    );
    // p.36: the request of #36 without CMD and PT.
    assert_eq!(
        reply(
            K::RedServo,
            &[
                0x5A, 5, 3, 3, 5, 2, 10, 1, 0x08, 0xFC, 0x02, 0xBC, 0x20, 1, 1, 2, 2, 0x5F
            ]
        ),
        Reply::RedServo(RED)
    );
    // p.37.
    assert_eq!(
        reply(
            K::SerialServo,
            &[
                0x5A, 0x7F, 3, 1, 1, 1, 1, 0, 0x2C, 0xEC, 0x0D, 0xAC, 0x70, 1, 4, 2, 5, 6, 7, 1, 2,
                3, 4, 5, 6, 7, 8, 0xDC, 0x1F, 0x59
            ]
        ),
        Reply::SerialServo(SERIAL)
    );
    // p.38.
    assert_eq!(
        reply(
            K::PdsServo,
            &[0, 5, 3, 2, 4, 1, 10, 0, 0x08, 0x98, 0x03, 0x20, 0xDC]
        ),
        Reply::PdsServo(PDS)
    );
    let name = sparse(33, &[0x41], &[0x42], 0x83);
    let Reply::PortName(n) = reply(K::PortName, &name) else {
        panic!("name");
    };
    assert_eq!((n[0], n[31]), (0x41, 0x42));
    // p.42: 0xFF means the read failed.
    let values = sparse(25, &[0x7F, 0xFF], &[0x01], 0x7F);
    for kind in [K::Stretch, K::Speed] {
        let Reply::ServoValues(v) = reply(kind, &values) else {
            panic!("values");
        };
        assert_eq!((v[0], v[1], v[23]), (Some(127), None, Some(1)));
    }
}

#[test]
fn notifications_p15_p16_p17() {
    assert_eq!(
        Notification::decode(&[0xFE, 0x02, 0x10, 0x00, 0x01, 0x00, 0x02, 0x03, 0xFF, 0x15]),
        Ok(Notification::Analog {
            values: [0x0210, 1, 2, 1023]
        })
    );
    let end = sparse(32, &[0xFF, 0x01, 0, 0, 0, 0, 0x08], &[0x4F], 0x57);
    let mut motions = [0u8; 24];
    motions[23] = 79;
    assert_eq!(
        Notification::decode(&end),
        Ok(Notification::MotionEnd {
            ended: ports(&[1, 24]),
            motions
        })
    );
    // 0xFD + 0x15 = 0x112, bit 7 cleared.
    assert_eq!(
        Notification::decode(&[0xFD, 0, 1, 2, 3, 4, 5, 6, 0x12]),
        Ok(Notification::Receiver {
            data: [0, 1, 2, 3, 4, 5, 6]
        })
    );
}

// p.15: bit 7 of the checksum is cleared. 0xFE plus eight zero bytes sums to 0xFE.
#[test]
fn notification_checksum_has_bit_7_cleared() {
    let good = [0xFE, 0, 0, 0, 0, 0, 0, 0, 0, 0x7E];
    assert_eq!(
        Notification::decode(&good),
        Ok(Notification::Analog { values: [0; 4] })
    );
    let mut uncleared = good;
    uncleared[9] = 0xFE;
    assert!(Notification::decode(&uncleared).is_err());
}

#[test]
fn low_speed_serial_p33() {
    let frame = ReceiverFrame {
        command: 1,
        buttons: [2, 3],
        analog: [4, 5, 6, 127],
    };
    let bytes = [0x81, 0x02, 0x03, 0x04, 0x05, 0x06, 0x7F, 0x14];
    assert_eq!(frame.encode(), Ok(bytes));
    assert_eq!(ReceiverFrame::decode(bytes), Ok(frame));
}
