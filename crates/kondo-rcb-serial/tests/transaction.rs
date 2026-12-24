//! Transactions against the in-memory port: late, split, missing and wrong replies.
#![cfg(feature = "testing")]
#![allow(clippy::unwrap_used, missing_docs)]

use kondo_rcb::rcb3::notify::Notification;
use kondo_rcb::rcb3::{Command as C3, Options, Param, Port, PortSet, Reply, Speed, TaughtPosition};
use kondo_rcb::rcb4::rom::Layout;
use kondo_rcb::rcb4::{Command, IcsNumber, RomAddr, ServoMap, ServoParam};
use kondo_rcb::{HoldMayFree, PersistentWrite};
use kondo_rcb_serial::fake::{FakePort, Log, Step};
use kondo_rcb_serial::rcb4::BaudRate;
use kondo_rcb_serial::{Error, Rcb3, Rcb4};

fn data(b: &[u8]) -> Step {
    Step::Data(b.to_vec())
}

/// `size cmd payload sum`.
fn frame(command: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![(payload.len() + 3) as u8, command];
    f.extend_from_slice(payload);
    f.push(f.iter().fold(0u8, |a, b| a.wrapping_add(*b)));
    f
}

fn ack(command: u8) -> Step {
    Step::Data(frame(command, &[0x06]))
}

fn rcb4(script: Vec<Vec<Step>>) -> (Rcb4, Log) {
    let (port, log) = FakePort::new(script);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.assume_synchronized();
    (board, log)
}

fn rcb3(script: Vec<Vec<Step>>) -> (Rcb3, Log) {
    let (port, log) = FakePort::new(script);
    let mut board = Rcb3::from_port(Box::new(port)).unwrap();
    board.assume_synchronized();
    (board, log)
}

fn written(log: &Log) -> Vec<Vec<u8>> {
    log.lock().unwrap().clone()
}

fn ics(n: u8) -> IcsNumber {
    IcsNumber::new(n).unwrap()
}

#[test]
fn rcb4_split_reply_is_assembled() {
    let version = frame(0xFD, &[0x41; 32]);
    let script = vec![vec![
        data(&version[..1]),
        data(&version[1..5]),
        data(&version[5..]),
    ]];
    let (mut board, log) = rcb4(script);
    assert_eq!(board.version().unwrap(), vec![0x41; 32]);
    assert_eq!(written(&log), vec![vec![0x03, 0xFD, 0x00]]);
}

#[test]
fn rcb4_missing_reply_latches_and_nothing_more_is_sent() {
    let (mut board, log) = rcb4(vec![vec![]]);
    assert!(matches!(board.ping(), Err(Error::Timeout)));
    assert!(board.is_desynchronized());
    assert!(matches!(board.ping(), Err(Error::Desynchronized)));
    assert_eq!(written(&log).len(), 1);
}

#[test]
fn rcb4_late_reply_is_not_taken_as_the_next_answer() {
    // The read of timer 0 times out; its reply arrives after the next write (the
    // probe), before the probe's own answer.
    let old = frame(0x00, &[0x11, 0x11]);
    let new = frame(0x00, &[0x22, 0x22]);
    let (mut board, log) = rcb4(vec![
        vec![Step::Late(old)],
        vec![data(&frame(0xFD, &[0x41; 32]))],
        vec![data(&new)],
    ]);
    assert!(matches!(board.read_ram(0x3C, 2), Err(Error::Timeout)));
    assert!(matches!(
        board.read_ram(0x3C, 2),
        Err(Error::Desynchronized)
    ));
    board.recover().unwrap();
    assert_eq!(board.read_ram(0x3C, 2).unwrap(), vec![0x22, 0x22]);
    assert_eq!(written(&log)[1], vec![0x03, 0xFD, 0x00]);
}

#[test]
fn rcb4_recover_after_a_failed_version_uses_the_other_probe() {
    let (mut board, log) = rcb4(vec![
        vec![Step::Late(frame(0xFD, &[0x41; 32]))],
        vec![ack(0xFE)],
    ]);
    assert!(board.version().is_err());
    board.recover().unwrap();
    assert_eq!(written(&log)[1], vec![0x04, 0xFE, 0x06, 0x08]);
}

#[test]
fn rcb4_failed_recover_stays_latched() {
    let (mut board, log) = rcb4(vec![vec![], vec![], vec![]]);
    assert!(board.ping().is_err());
    assert!(board.recover().is_err());
    assert!(matches!(board.ping(), Err(Error::Desynchronized)));
    // Each retry asks with the other probe.
    assert!(board.recover().is_err());
    let codes: Vec<u8> = written(&log).iter().map(|f| f[1]).collect();
    assert_eq!(codes, [0xFE, 0xFD, 0xFE]);
}

#[test]
fn rcb4_stale_input_is_drained_and_probed_before_a_request() {
    let (mut port, log) =
        FakePort::new(vec![vec![data(&frame(0xFD, &[0x41; 32]))], vec![ack(0xFE)]]);
    port.preload(&frame(0xFE, &[0x15]));
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.assume_synchronized();
    board.ping().unwrap();
    assert_eq!(written(&log)[0], vec![0x03, 0xFD, 0x00]);
}

#[test]
fn rcb4_wrong_replies() {
    let mut bad_sum = frame(0xFE, &[0x06]);
    bad_sum[3] ^= 1;
    for reply in [
        bad_sum,
        frame(0x10, &[0x06]),
        frame(0xFE, &[0x07]),
        frame(0xFE, &[0x06, 0x06]),
        vec![0x03, 0xFE, 0x01],
        vec![0xFF],
        frame(0xFE, &[0x06])[..3].to_vec(),
    ] {
        let (mut board, _) = rcb4(vec![vec![data(&reply)]]);
        assert!(board.ping().is_err(), "{reply:02X?}");
        assert!(board.is_desynchronized(), "{reply:02X?}");
    }
}

#[test]
fn rcb4_nak_is_an_answer_not_a_desynchronisation() {
    let (mut board, _) = rcb4(vec![vec![data(&frame(0xFE, &[0x15]))], vec![ack(0xFE)]]);
    assert!(matches!(board.ping(), Err(Error::Nak)));
    assert!(!board.is_desynchronized());
    board.ping().unwrap();
}

#[test]
fn rcb4_one_byte_reads_are_widened() {
    let (mut board, log) = rcb4(vec![
        vec![data(&frame(0x00, &[0x15, 0x16]))],
        vec![data(&frame(0x00, &[0x17, 0x15]))],
    ]);
    assert_eq!(board.read_ram(0x0400, 1).unwrap(), vec![0x15]);
    assert_eq!(board.read_ram(0x048F, 1).unwrap(), vec![0x15]);
    assert_eq!(written(&log)[0][6..9], [0x00, 0x04, 2]);
    assert_eq!(written(&log)[1][6..9], [0x8E, 0x04, 2]);
}

#[test]
fn rcb4_hazards_are_refused_before_anything_is_written() {
    let (mut board, log) = rcb4(vec![vec![ack(0x12)]]);
    let mut values = ServoMap::new();
    let _ = values.insert(ics(0), 60);
    let speed = Command::SetServoParam {
        param: ServoParam::Speed,
        values,
    };
    let rom = Command::Mov {
        dst: kondo_rcb::rcb4::Dest::Rom(RomAddr::new(0).unwrap()),
        src: kondo_rcb::rcb4::Source::Literal(kondo_rcb::rcb4::Bytes::new(&[1]).unwrap()),
    };
    for command in [speed, rom] {
        assert!(matches!(
            board.execute(&command),
            Err(Error::NeedsConfirmation(_))
        ));
    }
    assert!(written(&log).is_empty());
    let token = PersistentWrite::i_intend_to_change_the_board();
    board
        .set_servo_param(ServoParam::Speed, &values, token)
        .unwrap();
}

#[test]
fn rcb4_free_and_hold_are_one_frame_each() {
    let (mut board, log) = rcb4(vec![vec![ack(0x10)], vec![ack(0x10)]]);
    board.free(&[ics(0), ics(2)]).unwrap();
    board
        .send_7fff(
            &[ics(0)],
            HoldMayFree::i_accept_that_0x7fff_may_free_the_servo(),
        )
        .unwrap();
    assert_eq!(
        written(&log),
        vec![
            vec![0x0D, 0x10, 5, 0, 0, 0, 0, 1, 0x00, 0x80, 0x00, 0x80, 0x23],
            vec![0x0B, 0x10, 1, 0, 0, 0, 0, 1, 0xFF, 0x7F, 0x9B],
        ]
    );
}

#[test]
fn rcb4_positions_are_read_from_the_assignment_table() {
    let mut table = [0xFFu8; 72];
    table[0..2].copy_from_slice(&[0x90, 0x00]); // ICS 0
    table[4..6].copy_from_slice(&[0xB8, 0x00]); // ICS 2
    let mut block = vec![0u8; 44];
    block[0..4].copy_from_slice(&[0x4C, 0x1D, 0x4D, 0x1D]);
    block[40..44].copy_from_slice(&[0xFF, 0xFF, 0x00, 0x80]);
    let (mut board, log) = rcb4(vec![
        vec![data(&frame(0x00, &table))],
        vec![data(&frame(0x00, &block))],
    ]);
    let table = board.block_table().unwrap();
    let got = board
        .read_positions(&table, &[ics(2), ics(1), ics(0)])
        .unwrap();
    let first = got.get(ics(0)).unwrap();
    assert_eq!((first.measured, first.output), (7500, 7501));
    let second = got.get(ics(2)).unwrap();
    assert_eq!((second.measured, second.output), (-1, i16::MIN));
    assert!(second.measured_position().is_none() && second.output_is_free());
    assert!(got.get(ics(1)).is_none());
    assert_eq!(written(&log)[1][6..9], [0x94, 0x00, 44]);
}

#[test]
fn rcb4_motion_call_sequence() {
    let (mut board, log) = rcb4(vec![
        vec![data(&frame(0x00, &[0x1B, 0x83]))],
        vec![ack(0x00)],
        vec![ack(0x00)],
        vec![ack(0x0C)],
        vec![ack(0x00)],
    ]);
    board.play_motion(Layout::Hth4V22, 1).unwrap();
    let codes: Vec<u8> = written(&log).iter().map(|f| f[1]).collect();
    assert_eq!(codes, [0x00, 0x00, 0x00, 0x0C, 0x00]);
}

/// Handshake answer to the first write, `reply` to the second.
fn exchange(reply: Vec<Step>) -> [Vec<Step>; 2] {
    [vec![data(&[0x0D])], reply]
}

fn script(parts: Vec<[Vec<Step>; 2]>) -> Vec<Vec<Step>> {
    parts.into_iter().flatten().collect()
}

fn version_block() -> Vec<u8> {
    let mut v = vec![0x41; 65];
    v[64] = 0x40;
    v
}

#[test]
fn rcb3_handshake_then_command_and_split_reply() {
    let v = version_block();
    let (mut board, log) = rcb3(script(vec![exchange(vec![data(&v[..10]), data(&v[10..])])]));
    assert_eq!(board.version().unwrap(), [0x41; 64]);
    assert_eq!(written(&log), vec![vec![0x0D], vec![0xFF, 0xFF]]);
}

#[test]
fn rcb3_command_is_not_sent_without_the_handshake_answer() {
    for answer in [vec![], vec![data(&[0x23, 0xFD, 0x00])]] {
        let (mut board, log) = rcb3(vec![answer]);
        assert!(board.version().is_err());
        assert_eq!(written(&log), vec![vec![0x0D]]);
        assert!(matches!(board.version(), Err(Error::Desynchronized)));
    }
}

#[test]
fn rcb3_wrong_ack() {
    let (mut board, _) = rcb3(script(vec![exchange(vec![data(&[0x15])])]));
    assert!(board.stop(PortSet::ALL).is_err());
    assert!(board.is_desynchronized());
}

#[test]
fn rcb3_late_ack_is_drained_by_recover() {
    let v = version_block();
    let (mut board, log) = rcb3(vec![
        vec![data(&[0x0D])],
        vec![Step::Late(vec![0x06])],
        vec![data(&[0x0D])],
        vec![data(&v)],
        vec![data(&[0x0D])],
        vec![],
    ]);
    assert!(matches!(
        board.stop(PortSet::ALL),
        Err(Error::ResultUnknown(_))
    ));
    assert!(matches!(
        board.stop(PortSet::ALL),
        Err(Error::Desynchronized)
    ));
    board.recover().unwrap();
    // The late ACK was consumed: the next request gets no answer and says so.
    assert!(matches!(
        board.stop(PortSet::ALL),
        Err(Error::ResultUnknown(_))
    ));
    assert_eq!(written(&log).len(), 6);
}

#[test]
fn rcb3_recover_fails_without_a_version_block() {
    let (mut board, _) = rcb3(vec![vec![data(&[0x0D])], vec![data(&[0x06])]]);
    assert!(board.recover().is_err());
    assert!(board.is_desynchronized());
}

#[test]
fn rcb3_notifications_between_replies_are_kept() {
    let note = [0xFD, 0, 1, 2, 3, 4, 5, 6, 0x12];
    let (port, _) = FakePort::new(vec![
        // One before the handshake answer, one before the ACK.
        vec![data(&note), data(&[0x0D])],
        vec![data(&note), data(&[0x06])],
    ]);
    let mut port = port;
    port.preload(&note);
    let mut board = Rcb3::from_port(Box::new(port)).unwrap();
    board.assume_synchronized();
    board.stop(PortSet::ALL).unwrap();
    let got = board.poll_notifications().unwrap();
    assert_eq!(got.len(), 3);
    assert!(matches!(got[0], Notification::Receiver { .. }));
}

#[test]
fn rcb3_no_ack_requested_reports_nothing() {
    let (mut board, _) = rcb3(vec![vec![data(&[0x0D])], vec![]]);
    let command = C3::MovePort {
        opt: Options::default(),
        port: Port::channel(1).unwrap(),
        speed: Speed::new(1).unwrap(),
        param: Param::Nop,
    };
    assert_eq!(board.execute(&command).unwrap(), None);
}

#[test]
fn rcb3_free_marks_only_the_chosen_ports() {
    let (mut board, log) = rcb3(script(vec![exchange(vec![data(&[0x06])])]));
    let chosen = PortSet::EMPTY
        .with(Port::channel(1).unwrap())
        .with(Port::channel(24).unwrap());
    board.free(chosen, Speed::new(100).unwrap()).unwrap();
    let f = &written(&log)[1];
    assert_eq!(f.len(), 54);
    assert_eq!(f[..7], [0xFD, 0x01, 0x00, 0x00, 0x64, 0x80, 0x02]);
    assert_eq!(f[51..53], [0x80, 0x02]);
    assert!(f[7..51].iter().all(|b| *b == 0));
}

#[test]
fn rcb3_teaching_and_hazards() {
    let mut reply = vec![0u8; 49];
    reply[0] = 0x40; // CH1 = 16384
    reply[48] = 0x40;
    let (mut board, log) = rcb3(script(vec![exchange(vec![data(&reply)])]));
    let taught = board.taught_positions().unwrap();
    let ch1 = Port::channel(1).unwrap();
    assert_eq!(
        taught.position(ch1, PortSet::EMPTY),
        TaughtPosition::NotCapable
    );
    assert!(matches!(
        taught.position(ch1, PortSet::ALL),
        TaughtPosition::Reported(_)
    ));
    let home = C3::SetPortHome {
        opt: Options::ACK,
        port: ch1,
        param: Param::Nop,
    };
    assert!(matches!(
        board.execute(&home),
        Err(Error::NeedsConfirmation(_))
    ));
    assert_eq!(written(&log).len(), 2);
    assert!(!board.is_desynchronized());
    let _ = Reply::Ack;
}
