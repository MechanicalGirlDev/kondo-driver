//! Behaviour that no other test fixed: each test here fails under one of the
//! mutations listed in the review.
#![cfg(feature = "testing")]
#![allow(clippy::unwrap_used, missing_docs)]

use core::time::Duration;
use kondo_rcb::rcb3::notify::Notification;
use kondo_rcb::rcb3::{Port, PortSet, Speed};
use kondo_rcb::rcb4::{FrameCount, IcsNumber, Position, ServoTarget};
use kondo_rcb_serial::fake::{FakePort, Log, SettingsHandle, Step};
use kondo_rcb_serial::rcb4::BaudRate;
use kondo_rcb_serial::{Error, Rcb3, Rcb4, identify};
use serialport::{DataBits, FlowControl, Parity, StopBits};

fn sum(b: &[u8]) -> u8 {
    b.iter().fold(0u8, |a, b| a.wrapping_add(*b))
}

/// `size cmd payload sum`.
fn frame(command: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![(payload.len() + 3) as u8, command];
    f.extend_from_slice(payload);
    f.push(sum(&f));
    f
}

fn data(b: &[u8]) -> Step {
    Step::Data(b.to_vec())
}

fn version() -> Vec<u8> {
    frame(0xFD, &[0x41; 32])
}

fn ack(command: u8) -> Step {
    Step::Data(frame(command, &[0x06]))
}

fn ics(n: u8) -> IcsNumber {
    IcsNumber::new(n).unwrap()
}

fn arm(preload: &[u8], script: Vec<Vec<Step>>) -> (Rcb4, Log) {
    let (mut port, log) = FakePort::new(script);
    if !preload.is_empty() {
        port.preload(preload);
    }
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.assume_synchronized();
    (board, log)
}

fn hand(preload: &[u8], script: Vec<Vec<Step>>) -> (Rcb3, Log) {
    let (mut port, log) = FakePort::new(script);
    if !preload.is_empty() {
        port.preload(preload);
    }
    let mut board = Rcb3::from_port(Box::new(port)).unwrap();
    board.assume_synchronized();
    (board, log)
}

fn written(log: &Log) -> Vec<Vec<u8>> {
    log.lock().unwrap().clone()
}

fn line(settings: &SettingsHandle) -> (u32, Parity, DataBits, StopBits, FlowControl) {
    let s = settings.lock().unwrap();
    (
        s.baud.unwrap(),
        s.parity.unwrap(),
        s.data_bits.unwrap(),
        s.stop_bits.unwrap(),
        s.flow.unwrap(),
    )
}

#[test]
fn line_settings_of_both_boards() {
    let rest = |baud, parity| {
        (
            baud,
            parity,
            DataBits::Eight,
            StopBits::One,
            FlowControl::None,
        )
    };
    for (baud, bps) in [
        (BaudRate::B115200, 115_200),
        (BaudRate::B625000, 625_000),
        (BaudRate::B1250000, 1_250_000),
    ] {
        let (port, _) = FakePort::new(vec![]);
        let settings = port.settings();
        let _ = Rcb4::from_port(Box::new(port), baud).unwrap();
        assert_eq!(line(&settings), rest(bps, Parity::Even));
    }
    let (port, _) = FakePort::new(vec![]);
    let settings = port.settings();
    let _ = Rcb3::from_port(Box::new(port)).unwrap();
    assert_eq!(line(&settings), rest(115_200, Parity::None));
}

#[test]
fn a_zero_timeout_and_a_missing_device_are_errors() {
    let zero = Duration::ZERO;
    for result in [
        Rcb4::open("/nonexistent-rcb", BaudRate::B115200, zero).map(|_| ()),
        Rcb3::open("/nonexistent-rcb", zero).map(|_| ()),
    ] {
        assert!(matches!(result, Err(Error::Protocol(_))));
    }
    assert!(matches!(
        identify("/nonexistent-rcb", Duration::from_millis(400)),
        Err(Error::Serial(_))
    ));
}

#[test]
fn a_port_that_takes_a_few_bytes_at_a_time_still_gets_the_whole_frame() {
    let (port, log) = FakePort::new(vec![vec![ack(0xFE)]]);
    port.settings().lock().unwrap().max_write = 3;
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.assume_synchronized();
    board.ping().unwrap();
    assert_eq!(written(&log).concat(), [0x04, 0xFE, 0x06, 0x08]);
}

#[test]
fn a_size_below_four_is_not_a_reply() {
    let (mut board, _) = arm(&[], vec![vec![data(&[0x03, 0xFE, 0x01])]]);
    assert!(matches!(board.ping(), Err(Error::Unexpected(3))));
}

#[test]
fn recover_drains_a_lot_of_old_input_first() {
    let (mut board, _) = arm(&[0x55; 2000], vec![vec![data(&version())]]);
    board.recover().unwrap();
}

#[test]
fn recover_does_not_take_an_old_probe_reply() {
    // The probe gets no answer; only the input from before it looks like one.
    let (mut board, _) = arm(&version(), vec![vec![]]);
    assert!(board.recover().is_err());
    assert!(board.is_desynchronized());
}

#[test]
fn recover_reads_a_split_reply_and_ignores_what_precedes_it() {
    let v = version();
    let (mut board, _) = arm(
        &[],
        vec![vec![data(&[0x01, 0x02]), data(&v[..10]), data(&v[10..])]],
    );
    board.recover().unwrap();
}

#[test]
fn a_nak_to_the_probe_is_not_success() {
    // A failed version request makes the probe an acknowledge.
    let (mut board, _) = arm(&[], vec![vec![], vec![data(&frame(0xFE, &[0x15]))]]);
    assert!(board.version().is_err());
    assert!(matches!(board.recover(), Err(Error::Nak)));
    assert!(board.is_desynchronized());
}

#[test]
fn single_servo_sets_the_update_flag() {
    let (mut board, log) = arm(&[], vec![vec![ack(0x0F)]]);
    let target = ServoTarget::Position(Position::new(7500).unwrap());
    board.set_servo(ics(0), FrameCount::ONE, target).unwrap();
    // 07+0F+00+01+4C+1D = 0x80.
    assert_eq!(written(&log)[0], [0x07, 0x0F, 0x00, 0x01, 0x4C, 0x1D, 0x80]);
}

#[test]
fn positions_of_eight_servos_take_two_reads() {
    // Blocks as HeartToHeart4 lays them out: ICS n at 0x90 + 20 n.
    let mut table = [0xFFu8; 72];
    for n in 0..8u16 {
        let at = 2 * usize::from(n);
        table[at..at + 2].copy_from_slice(&(0x90 + 20 * n).to_le_bytes());
    }
    let mut first = vec![0u8; 124];
    for n in 0..7 {
        first[20 * n..20 * n + 2].copy_from_slice(&(7000 + n as u16).to_le_bytes());
    }
    let mut second = vec![0u8; 4];
    second[..2].copy_from_slice(&7007u16.to_le_bytes());
    let (mut board, log) = arm(
        &[],
        vec![
            vec![data(&frame(0x00, &table))],
            vec![data(&frame(0x00, &first))],
            vec![data(&frame(0x00, &second))],
        ],
    );
    let table = board.block_table().unwrap();
    let servos: Vec<_> = (0..8).map(ics).collect();
    let got = board.read_positions(&table, &servos).unwrap();
    let measured: Vec<_> = got.iter().map(|(_, r)| r.measured).collect();
    assert_eq!(measured, (7000..7008).collect::<Vec<i16>>());
    assert_eq!(written(&log).len(), 3);
}

#[test]
fn hold_sends_the_measured_positions_or_nothing() {
    let mut table = [0xFFu8; 72];
    table[0..2].copy_from_slice(&[0x90, 0x00]);
    table[4..6].copy_from_slice(&[0xB8, 0x00]);
    let system = || vec![data(&frame(0x00, &[0x01, 0x00]))];
    let block = |second: u16| {
        let mut b = vec![0u8; 56];
        b[0..2].copy_from_slice(&6000u16.to_le_bytes());
        b[40..42].copy_from_slice(&second.to_le_bytes());
        vec![data(&frame(0x00, &b))]
    };
    let both = [ics(0), ics(2)];
    let (mut board, log) = arm(
        &[],
        vec![
            system(),
            vec![data(&frame(0x00, &table))],
            block(9000),
            vec![ack(0x10)],
        ],
    );
    let held = board.hold_measured(&both).unwrap();
    assert_eq!(held.get(ics(2)), Some(Position::new(9000).unwrap()));
    // cmd p.17: ICS 0 and 2, one frame, 6000 = 70 17, 9000 = 28 23.
    assert_eq!(
        written(&log)[3],
        [0x0D, 0x10, 5, 0, 0, 0, 0, 1, 0x70, 0x17, 0x28, 0x23, 0xF5]
    );
    // One servo without a position, and one that is not assigned: nothing moves.
    for (servos, reply) in [(both.to_vec(), 0), (vec![ics(1)], 9000)] {
        let (mut board, log) = arm(
            &[],
            vec![system(), vec![data(&frame(0x00, &table))], block(reply)],
        );
        assert!(matches!(
            board.hold_measured(&servos),
            Err(Error::NoPosition(_))
        ));
        assert!(written(&log).iter().all(|f| f[1] == 0x00));
    }
}

#[test]
fn several_exchanges_share_one_timeout() {
    let slow = |b: Vec<u8>| vec![Step::Delay(Duration::from_millis(60)), Step::Data(b)];
    let mut table = [0xFFu8; 72];
    table[0..2].copy_from_slice(&[0x90, 0x00]);
    let (mut board, _) = arm(
        &[],
        vec![
            slow(frame(0x00, &[0x01, 0x00])),
            slow(frame(0x00, &table)),
            slow(frame(0x00, &[0; 16])),
            slow(frame(0x10, &[0x06])),
        ],
    );
    board.set_timeout(Duration::from_millis(150));
    assert!(matches!(
        board.hold_measured(&[ics(0)]),
        Err(Error::Timeout)
    ));
}

fn handshake() -> Vec<Step> {
    vec![data(&[0x0D])]
}

#[test]
fn stale_bytes_are_not_the_handshake_answer() {
    let (mut board, _) = hand(&[0x55], vec![handshake(), vec![data(&[0x06])]]);
    board.stop(PortSet::ALL).unwrap();
}

fn block() -> Vec<u8> {
    let mut v = vec![0x41; 65];
    v[64] = 0x40;
    v
}

#[test]
fn rcb3_recover_needs_the_handshake_answer() {
    let (mut board, log) = hand(&[], vec![vec![data(&[0x55])], vec![data(&block())]]);
    assert!(board.recover().is_err());
    assert!(board.is_desynchronized());
    assert_eq!(written(&log), [[0x0D]]);
}

#[test]
fn rcb3_recover_does_not_take_an_old_handshake_answer() {
    let (mut board, log) = hand(&[0x0D], vec![vec![], vec![data(&block())]]);
    assert!(board.recover().is_err());
    assert_eq!(written(&log).len(), 1);
}

/// A receiver notification carrying `n`; the checksum has bit 7 cleared.
fn note(n: u8) -> Vec<u8> {
    let mut f = vec![0xFD, n, 0, 0, 0, 0, 0, 0];
    f.push(sum(&f) & 0x7F);
    f
}

#[test]
fn the_notification_queue_drops_the_oldest() {
    let (mut port, _) = FakePort::new(vec![]);
    port.preload(&(0..40).flat_map(note).collect::<Vec<u8>>());
    let mut board = Rcb3::from_port(Box::new(port)).unwrap();
    let got = board.poll_notifications().unwrap();
    let first = |n: &Notification| match n {
        Notification::Receiver { data } => data[0],
        _ => 0xFF,
    };
    assert_eq!(got.len(), 32);
    assert_eq!((first(&got[0]), first(&got[31])), (8, 39));
}

#[test]
fn endless_notifications_instead_of_a_reply_are_busy() {
    let notes: Vec<u8> = (0..40).flat_map(note).collect();
    let (mut board, _) = hand(&[], vec![handshake(), vec![data(&notes), data(&[0x06])]]);
    assert!(matches!(
        board.stop(PortSet::ALL),
        Err(Error::ResultUnknown(e)) if matches!(*e, Error::Busy)
    ));
    assert!(board.is_desynchronized());
}

#[test]
fn a_data_reply_followed_by_something_else_is_refused() {
    let get = kondo_rcb::rcb3::Command::GetSerialPorts;
    let (mut board, _) = hand(
        &[],
        vec![handshake(), vec![data(&[0x01, 0x02, 0x03, 0x06, 0x55])]],
    );
    assert!(matches!(board.execute(&get), Err(Error::Stray)));
    // A notification right behind the reply is kept.
    let mut both = vec![0x01, 0x02, 0x03, 0x06];
    both.extend(note(7));
    let (mut board, _) = hand(&[], vec![handshake(), vec![data(&both)]]);
    assert!(board.execute(&get).is_ok());
    assert_eq!(board.poll_notifications().unwrap().len(), 1);
}

#[test]
fn rcb3_free_sends_the_speed_it_was_given() {
    let (mut board, log) = hand(&[], vec![handshake(), vec![data(&[0x06])]]);
    let one = PortSet::EMPTY.with(Port::channel(24).unwrap());
    board.free(one, Speed::new(7).unwrap()).unwrap();
    let f = &written(&log)[1];
    assert_eq!((f[1], f[4], f[51], f[52]), (0x01, 7, 0x80, 0x02));
}

// A notification whose first four bytes happen to be a valid port reply.
#[test]
fn a_notification_is_not_taken_for_a_short_reply() {
    // FD 00 00 FD: the sum fits. The whole note: (FD+FD) & 0x7F = 0x7A.
    let note = [0xFD, 0x00, 0x00, 0xFD, 0x00, 0x00, 0x00, 0x00, 0x7A];
    let reply = [0x01, 0x02, 0x03, 0x06];
    let (mut board, _) = hand(
        &[],
        vec![
            handshake(),
            vec![data(&note[..4]), data(&note[4..]), data(&reply)],
        ],
    );
    let got = board.execute(&kondo_rcb::rcb3::Command::GetSerialPorts);
    let ports = PortSet::from_bytes([0x01, 0x02, 0x03]);
    assert_eq!(got.unwrap(), Some(kondo_rcb::rcb3::Reply::Ports(ports)));
    assert_eq!(board.poll_notifications().unwrap().len(), 1);
}

// The fake port's chatter ignores the port timeout; only the call's deadline ends it.
#[test]
fn a_port_that_never_times_out_cannot_stretch_one_call() {
    let trickle = vec![Step::Chatter(Duration::from_millis(30), vec![0x83])];
    let (mut board, _) = arm(&[], vec![trickle]);
    board.set_timeout(Duration::from_millis(100));
    let start = std::time::Instant::now();
    assert!(matches!(board.ping(), Err(Error::Timeout)));
    assert!(start.elapsed() < Duration::from_secs(1));
}

#[test]
fn neither_confirmation_stands_in_for_the_other() {
    use kondo_rcb::rcb4::{Command, ServoMap, ServoParam, UpdateFlag};
    use kondo_rcb::{Hazard, HoldMayFree, PersistentWrite};
    let (mut board, log) = arm(&[], vec![]);
    let hold = Command::SingleServo {
        ics: ics(0),
        update: UpdateFlag::Set,
        frames: FrameCount::ONE,
        target: ServoTarget::Hold,
    };
    let token = PersistentWrite::i_intend_to_change_the_board();
    assert!(matches!(
        board.execute_confirmed(&hold, token),
        Err(Error::NeedsConfirmation(Hazard::HoldMayFree))
    ));
    assert!(matches!(
        board.execute(&hold),
        Err(Error::NeedsConfirmation(Hazard::HoldMayFree))
    ));
    let mut values = ServoMap::new();
    let _ = values.insert(ics(0), 1);
    let speed = Command::SetServoParam {
        param: ServoParam::Speed,
        values,
    };
    let token = HoldMayFree::i_accept_that_0x7fff_may_free_the_servo();
    assert!(matches!(
        board.execute_7fff(&speed, token),
        Err(Error::NeedsConfirmation(Hazard::ServoSettings))
    ));
    assert!(written(&log).is_empty());
}

#[test]
fn rcb3_send_only_leaves_a_healthy_client_desynchronised() {
    let (mut board, _) = hand(&[], vec![]);
    let one = PortSet::EMPTY.with(Port::channel(1).unwrap());
    let _ = board.send_free(one).unwrap();
    assert!(board.is_desynchronized());
}

// Supply 0xFD10 = 64784 and inputs 0: these nine bytes are also a valid reply to #23.
#[test]
fn a_late_analog_reply_is_not_replaced_by_a_notification() {
    let note = [0xFD, 0x10, 0, 0, 0, 0, 0, 0, 0x0D];
    let mut reply = vec![0x01, 0xF4, 0, 1, 0, 2, 0, 3];
    reply.push(sum(&reply));
    let late = Step::Delay(Duration::from_millis(60));
    let (mut board, _) = hand(
        &[],
        vec![handshake(), vec![data(&note), late, data(&reply)]],
    );
    let got = board
        .execute(&kondo_rcb::rcb3::Command::ReadAnalog)
        .unwrap();
    assert_eq!(
        got,
        Some(kondo_rcb::rcb3::Reply::Analog {
            supply: 500,
            inputs: [1, 2, 3],
        })
    );
    assert_eq!(board.poll_notifications().unwrap().len(), 1);
}

/// Assignment table with ICS 0 at 0x90, and the bytes +4..+20 of its block.
fn held_servo(system: u8, gain1: u8, gain2: u8) -> Vec<Vec<Step>> {
    let mut table = [0xFFu8; 72];
    table[0..2].copy_from_slice(&[0x90, 0x00]);
    let mut block = [0u8; 16];
    block[0..2].copy_from_slice(&6000u16.to_le_bytes());
    block[12] = gain1;
    block[15] = gain2;
    vec![
        vec![data(&frame(0x00, &[system, 0]))],
        vec![data(&frame(0x00, &table))],
        vec![data(&frame(0x00, &block))],
        vec![ack(0x10)],
    ]
}

#[test]
fn hold_is_refused_when_the_measured_value_cannot_be_the_target() {
    // ICS output off; mixing 1 on; mixing 2 on with a negative sign.
    for (system, gain1, gain2, reason) in [
        (0x02, 0, 0, "ICS output"),
        (0x01, 1, 0, "mixing"),
        (0x01, 0, 0x81, "mixing"),
    ] {
        let (mut board, log) = arm(&[], held_servo(system, gain1, gain2));
        let error = board.hold_measured(&[ics(0)]).unwrap_err().to_string();
        assert!(error.contains(reason), "{error}");
        assert!(written(&log).iter().all(|f| f[1] == 0x00), "{reason}");
        assert!(!board.is_desynchronized());
    }
    // A sign bit with gain 0 adds nothing.
    let (mut board, log) = arm(&[], held_servo(0x01, 0x80, 0));
    let _ = board.hold_measured(&[ics(0)]).unwrap();
    assert_eq!(written(&log)[3][1], 0x10);
    // MOV RAM -> COM of 16 bytes from 0x94.
    assert_eq!(written(&log)[2][6..9], [0x94, 0x00, 16]);
}
