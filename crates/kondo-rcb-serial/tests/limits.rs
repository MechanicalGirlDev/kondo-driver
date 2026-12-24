//! Stalled hosts, time budgets, identification shares and limits.
#![cfg(feature = "testing")]
#![allow(clippy::unwrap_used, missing_docs)]

use core::time::Duration;
use kondo_rcb::rcb3::{Command as C3, Port, PortSet, Reply};
use kondo_rcb::rcb4::rom::Layout;
use kondo_rcb::rcb4::{FrameCount, IcsNumber, Position, ServoMap, ServoTarget};
use kondo_rcb_serial::fake::{FakePort, Log, SettingsHandle, Step};
use kondo_rcb_serial::identify::identify_ports;
use kondo_rcb_serial::rcb4::BaudRate;
use kondo_rcb_serial::{Board, Error, Rcb3, Rcb4};
use std::time::Instant;

fn sum(b: &[u8]) -> u8 {
    b.iter().fold(0u8, |a, b| a.wrapping_add(*b))
}

fn frame(command: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![(payload.len() + 3) as u8, command];
    f.extend_from_slice(payload);
    f.push(sum(&f));
    f
}

const fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

fn data(b: &[u8]) -> Step {
    Step::Data(b.to_vec())
}

fn after(wait: u64, b: &[u8]) -> Vec<Step> {
    vec![Step::Delay(ms(wait)), data(b)]
}

fn version4() -> Vec<u8> {
    frame(0xFD, &[0x41; 32])
}

fn version3() -> Vec<u8> {
    let mut v = vec![0x41; 64];
    v.push(sum(&v));
    v
}

fn ics(n: u8) -> IcsNumber {
    IcsNumber::new(n).unwrap()
}

fn goal() -> ServoMap<ServoTarget> {
    let mut map = ServoMap::new();
    let _ = map.insert(ics(0), ServoTarget::Position(Position::new(7500).unwrap()));
    map
}

fn arm(script: Vec<Vec<Step>>, timeout: u64) -> (Rcb4, Log, SettingsHandle) {
    let (port, log) = FakePort::new(script);
    let settings = port.settings();
    settings.lock().unwrap().real_time = true;
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.set_timeout(ms(timeout));
    (board, log, settings)
}

fn hand(script: Vec<Vec<Step>>, timeout: u64) -> (Rcb3, Log, SettingsHandle) {
    let (port, log) = FakePort::new(script);
    let settings = port.settings();
    settings.lock().unwrap().real_time = true;
    let mut board = Rcb3::from_port(Box::new(port)).unwrap();
    board.set_timeout(ms(timeout));
    (board, log, settings)
}

fn one_port() -> PortSet {
    PortSet::EMPTY.with(Port::channel(1).unwrap())
}

// 1. The host stalls in every write for longer than the client's timeout.
#[test]
fn a_stalled_host_does_not_drop_send_only_frames() {
    let (mut board, log, settings) = arm(vec![], 40);
    settings.lock().unwrap().stall = ms(60);
    let sent = board.send_stop_and_free(&[ics(0)]).unwrap();
    assert_eq!((sent.frames, log.lock().unwrap().len()), (6, 6));
    let (mut board, log, settings) = hand(vec![], 40);
    settings.lock().unwrap().stall = ms(60);
    let _ = board.send_stop(one_port()).unwrap();
    assert_eq!(log.lock().unwrap().len(), 6);
}

#[test]
fn every_repeat_is_attempted_before_a_failure_is_reported() {
    let (mut board, log, settings) = arm(vec![], 100);
    settings.lock().unwrap().fail_writes = 2;
    let error = board.send_free(&[ics(0)]).unwrap_err().to_string();
    assert!(error.contains("2 of 3 writes failed"), "{error}");
    assert_eq!(log.lock().unwrap().len(), 1);
    assert!(board.is_desynchronized());
}

#[test]
fn queued_output_is_discarded_before_a_send_only_call() {
    let (mut board, log, settings) = arm(vec![], 100);
    settings.lock().unwrap().stuck_output = true;
    let _ = board.send_free(&[ics(0)]).unwrap();
    assert_eq!(log.lock().unwrap().len(), 3);
}

#[test]
fn rcb3_waits_after_the_handshake_it_does_not_read() {
    let (mut board, log, settings) = hand(vec![], 100);
    let _ = board.send_free(one_port()).unwrap();
    let at = settings.lock().unwrap().written_at.clone();
    let log = log.lock().unwrap();
    for (i, frame) in log.iter().enumerate() {
        if frame.len() > 1 {
            assert!(at[i] - at[i - 1] >= ms(25), "{:?}", at[i] - at[i - 1]);
        }
    }
}

// 2. The probe of a new client has its own time.
#[test]
fn the_probe_of_a_new_client_does_not_eat_the_call() {
    // Replies 60 ms late with a 200 ms timeout.
    let (mut board, _, _) = arm(
        vec![after(60, &version4()), after(60, &frame(0x10, &[0x06]))],
        200,
    );
    board.set_servos(FrameCount::ONE, &goal()).unwrap();
    let (mut board, _, _) = hand(
        vec![
            after(20, &[0x0D]),
            after(20, &version3()),
            after(20, &[0x0D]),
            after(20, &[0x06]),
        ],
        200,
    );
    board.stop(one_port()).unwrap();
}

#[test]
fn an_error_says_whether_the_command_went_out() {
    // Nothing answers the probe: not sent.
    let (mut board, log, _) = arm(vec![], 100);
    let error = board.free(&[ics(0)]).unwrap_err().to_string();
    assert!(!error.contains("result unknown"), "{error}");
    assert_eq!(log.lock().unwrap().len(), 1);
    // The command goes out and nothing comes back.
    let (mut board, log, _) = arm(vec![vec![data(&version4())]], 100);
    let error = board.free(&[ics(0)]).unwrap_err().to_string();
    assert!(error.contains("sent, result unknown"), "{error}");
    assert_eq!(log.lock().unwrap().len(), 2);
    // A read that fails is just a failed read.
    let (mut board, _, _) = arm(vec![vec![data(&version4())]], 100);
    let error = board.read_ram(0x3C, 2).unwrap_err().to_string();
    assert!(!error.contains("result unknown"), "{error}");
    // RCB-3: no handshake answer, then no ACK.
    for (script, unknown) in [(vec![], false), (vec![vec![data(&[0x0D])]], true)] {
        let (mut board, _, _) = hand(script, 100);
        board.assume_synchronized();
        let error = board.stop(one_port()).unwrap_err().to_string();
        assert_eq!(error.contains("result unknown"), unknown, "{error}");
    }
}

#[test]
fn a_late_handshake_leaves_the_rcb3_reply_its_own_time() {
    let (mut board, _, _) = hand(vec![after(300, &[0x0D]), after(150, &[0x06])], 400);
    board.assume_synchronized();
    board.stop(one_port()).unwrap();
}

#[test]
fn a_late_step_of_a_shared_deadline_is_not_sent() {
    let slow = |b: Vec<u8>| after(120, &b);
    let (mut board, log, _) = arm(
        vec![
            slow(frame(0x00, &[0x1B, 0x83])),
            slow(frame(0x00, &[0x06])),
            slow(frame(0x00, &[0x06])),
            slow(frame(0x0C, &[0x06])),
            slow(frame(0x00, &[0x06])),
        ],
        400,
    );
    board.assume_synchronized();
    let error = board
        .play_motion(Layout::Hth4V22, 1)
        .unwrap_err()
        .to_string();
    assert!(error.contains("not sent"), "{error}");
    // System register read and suspend; the program counter write was not sent.
    assert_eq!(log.lock().unwrap().len(), 2);
}

#[test]
fn a_hold_with_too_little_time_left_moves_nothing() {
    let slow = |b: Vec<u8>| after(100, &b);
    let mut table = [0xFFu8; 72];
    table[0..2].copy_from_slice(&[0x90, 0x00]);
    let mut block = [0u8; 16];
    block[0..2].copy_from_slice(&6000u16.to_le_bytes());
    let (mut board, log, _) = arm(
        vec![
            slow(frame(0x00, &[0x01, 0x00])),
            slow(frame(0x00, &table)),
            slow(frame(0x00, &block)),
            slow(frame(0x10, &[0x06])),
        ],
        400,
    );
    board.assume_synchronized();
    let error = board.hold_measured(&[ics(0)]).unwrap_err().to_string();
    assert!(error.contains("not sent"), "{error}");
    assert_eq!(log.lock().unwrap().len(), 3);
    assert!(!board.is_desynchronized());
}

// 7. Limits of recover and of the quiet wait.
#[test]
fn recover_takes_more_than_one_and_at_most_four_timeouts() {
    let (mut board, _, _) = arm(vec![after(150, &version4())], 100);
    board.recover().unwrap();
    let chatter = vec![Step::Chatter(ms(20), vec![0x55])];
    let (mut port, _) = FakePort::new(vec![]);
    port.preload_steps(chatter);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.set_timeout(ms(100));
    let start = Instant::now();
    assert!(board.recover().is_err());
    assert!(start.elapsed() < ms(900), "{:?}", start.elapsed());
}

#[test]
fn no_probe_when_the_line_cannot_be_seen_quiet_in_time() {
    // recover: 800 ms in all, quiet 200 ms. Input until 650 ms.
    let (mut port, log) = FakePort::new(vec![vec![data(&version4())]]);
    port.preload_steps(
        (0..5)
            .flat_map(|_| [Step::Delay(ms(130)), data(&[0x55])])
            .collect(),
    );
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.set_timeout(ms(200));
    assert!(matches!(board.recover(), Err(Error::Busy)));
    assert!(log.lock().unwrap().is_empty());
}

// 4. A short reply starting with FF, with a notification right behind it.
#[test]
fn a_short_reply_followed_by_a_notification_is_read() {
    // All ports: FF FF FF, sum FD. Notification FD: (FD+01) & 0x7F = 0x7E.
    let note = [0xFD, 0x01, 0, 0, 0, 0, 0, 0, 0x7E];
    let mut both = vec![0xFF, 0xFF, 0xFF, 0xFD];
    both.extend_from_slice(&note);
    let (mut board, _, _) = hand(vec![vec![data(&[0x0D])], vec![data(&both)]], 500);
    board.assume_synchronized();
    let got = board.execute(&C3::GetSerialPorts).unwrap();
    assert_eq!(got, Some(Reply::Ports(PortSet::ALL)));
    assert_eq!(board.poll_notifications().unwrap().len(), 1);
}

// 3 and 7. Identification.

/// The nth port opened answers with `answers[n]`; the baud rates are recorded.
fn identify(
    answers: Vec<Vec<Vec<Step>>>,
    timeout: u64,
) -> (kondo_rcb_serial::Result<Board>, Vec<u32>) {
    let mut answers = answers.into_iter();
    let mut bauds = Vec::new();
    let result = identify_ports(
        |baud| {
            bauds.push(baud);
            let (port, _) = FakePort::new(answers.next().unwrap_or_default());
            port.settings().lock().unwrap().real_time = true;
            Ok(Box::new(port))
        },
        ms(timeout),
    );
    (result, bauds)
}

#[test]
fn an_rcb3_with_two_slow_replies_is_identified() {
    // The shares and the quiet time scale with the timeout, so 80 ms at 800 is the
    // same case as 20 ms at 200, with room for a loaded machine.
    for (timeout, late) in [(500, 60), (800, 80)] {
        let rcb3 = vec![after(late, &[0x0D]), after(late, &version3())];
        let (got, _) = identify(vec![vec![], rcb3], timeout);
        assert_eq!(got.unwrap(), Board::Rcb3(vec![0x41; 64]), "{timeout}");
    }
}

#[test]
fn an_rcb4_is_identified_at_each_baud_rate() {
    // Shares and quiet time scale with the timeout: only the proportions are tested,
    // and a large timeout leaves 100 ms or more for a loaded machine.
    for (opened, baud, late) in [(1, 115_200, 500), (3, 625_000, 140), (4, 1_250_000, 140)] {
        let mut answers = vec![vec![]; opened - 1];
        answers.push(vec![after(late, &version4())]);
        let (got, bauds) = identify(answers, 3200);
        let got = got.unwrap_or_else(|e| panic!("{baud}: {e}"));
        assert_eq!(got, Board::Rcb4(vec![0x41; 32]), "{baud}");
        assert_eq!(bauds.last(), Some(&baud));
        assert_eq!(bauds.len(), opened);
    }
}

#[test]
fn identify_stays_within_its_timeout() {
    let start = Instant::now();
    let (got, bauds) = identify(vec![], 800);
    assert!(matches!(got, Err(Error::Timeout)));
    assert_eq!(bauds, [115_200, 115_200, 625_000, 1_250_000]);
    assert!(start.elapsed() < ms(1200), "{:?}", start.elapsed());
}

#[test]
fn a_port_that_cannot_be_opened_is_reported_by_identify() {
    for failing in 1..=4 {
        let mut opened = 0;
        let result = identify_ports(
            |_| {
                opened += 1;
                if opened == failing {
                    return Err(Error::Desynchronized);
                }
                Ok(Box::new(FakePort::new(vec![]).0))
            },
            ms(100),
        );
        assert!(matches!(result, Err(Error::Desynchronized)), "{failing}");
        assert_eq!(opened, failing);
    }
}

#[test]
fn a_send_only_frame_taken_in_pieces_is_completed() {
    let (mut board, log, settings) = arm(vec![], 100);
    settings.lock().unwrap().max_write = 3;
    let _ = board.send_free(&[ics(0)]).unwrap();
    // Three frames of 11 bytes.
    assert_eq!(log.lock().unwrap().concat().len(), 33);
}

// The probe may take longer than one timeout: it has two.
#[test]
fn the_probe_has_two_timeouts() {
    let (mut board, _, _) = arm(
        vec![after(250, &version4()), after(50, &frame(0x10, &[0x06]))],
        400,
    );
    board.set_servos(FrameCount::ONE, &goal()).unwrap();
}

// A reply in two pieces with a gap longer than the silence that ends one.
#[test]
fn a_probe_reply_is_read_to_its_length() {
    let split = |v: Vec<u8>| vec![data(&v[..10]), Step::Delay(ms(150)), data(&v[10..])];
    // A new client probes with a quarter of the timeout as that silence.
    let (mut board, _, _) = arm(vec![split(version4()), vec![data(&version4())]], 400);
    let _ = board.version().unwrap();
    let script = vec![
        vec![data(&[0x0D])],
        split(version3()),
        vec![data(&[0x0D])],
        vec![data(&version3())],
    ];
    let (mut board, _, _) = hand(script, 400);
    let _ = board.version().unwrap();
}

// Input nobody asked for makes the next call probe, with the probe's own time.
#[test]
fn a_probe_for_stray_input_does_not_eat_the_call() {
    let (mut port, _) = FakePort::new(vec![
        after(250, &version4()),
        after(50, &frame(0x10, &[0x06])),
    ]);
    port.settings().lock().unwrap().real_time = true;
    port.preload(&[0x55]);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.set_timeout(ms(400));
    board.assume_synchronized();
    board.set_servos(FrameCount::ONE, &goal()).unwrap();
}

// A notification and the start of a long reply whose first 25 bytes pass as a reply.
#[test]
fn a_notification_is_not_taken_for_a_long_reply() {
    let note = [0xFD, 0, 0, 0, 0, 0, 0, 0, 0x7D];
    // Byte 15 makes the sum of the first 25 bytes on the line fit: FD + 7D = 7A.
    let mut reply = vec![0u8; 24];
    reply[15] = 0x7A;
    reply.push(sum(&reply));
    let mut first = note.to_vec();
    first.extend_from_slice(&reply[..16]);
    let (mut board, _, _) = hand(
        vec![vec![data(&[0x0D])], vec![data(&first), data(&reply[16..])]],
        500,
    );
    board.assume_synchronized();
    let got = board
        .execute(&C3::GetMixing {
            opt: kondo_rcb::rcb3::Options::ACK,
            input: kondo_rcb::rcb3::Analog::Ad1,
        })
        .unwrap();
    let expected = Reply::decode(kondo_rcb::rcb3::ReplyKind::Mixing, &reply).unwrap();
    assert_eq!(got, Some(expected));
    assert_eq!(board.poll_notifications().unwrap().len(), 1);
}

// Item 2: the reply FE FE (step 254) and the note behind it also read as "a
// notification, then ...". Two readings are an error, never a guess.
#[test]
fn a_reply_that_is_also_a_notification_is_not_guessed() {
    // FE FE + 7 zero bytes + (FE+FE) & 7F = 7C is a valid analog notification whose
    // third byte starts another notification.
    let line = [0xFE, 0xFE, 0xFD, 0, 0, 0, 0, 0, 0, 0x79, 0x01, 0x01];
    let (mut board, _, _) = hand(vec![vec![data(&[0x0D])], vec![data(&line)]], 500);
    board.assume_synchronized();
    let got = board.execute(&C3::GetScenarioStep {
        scenario: 0,
        step: 0,
    });
    assert!(matches!(got, Err(Error::Stray)), "{got:?}");
    assert!(board.is_desynchronized());
}

// One write of the send-only path has 100 ms. Taken one byte per 30 ms, an 11 byte
// frame needs 330 ms. Load only makes it slower.
#[test]
fn a_send_only_write_gets_100_ms() {
    let (mut board, _, settings) = arm(vec![], 5000);
    {
        let mut s = settings.lock().unwrap();
        s.max_write = 1;
        s.stall = ms(30);
    }
    let error = board.send_free(&[ics(0)]).unwrap_err();
    assert!(
        matches!(error, Error::SendIncomplete { failed: 3, .. }),
        "{error}"
    );
}

// A movement that asks for no ACK still moves.
#[test]
fn an_rcb3_command_without_ack_is_unknown_when_its_write_fails() {
    let (mut board, _, settings) = hand(vec![vec![data(&[0x0D])]], 400);
    board.assume_synchronized();
    {
        let mut s = settings.lock().unwrap();
        s.max_write = 1;
        s.stall = ms(100);
    }
    let command = C3::MovePort {
        opt: kondo_rcb::rcb3::Options::default(),
        port: Port::channel(1).unwrap(),
        speed: kondo_rcb::rcb3::Speed::new(1).unwrap(),
        param: kondo_rcb::rcb3::Param::Nop,
    };
    let error = board.execute(&command).unwrap_err();
    assert!(matches!(error, Error::ResultUnknown(_)), "{error}");
}

// A notification whose first four bytes pass as a reply, arriving one byte longer
// than that reply first.
#[test]
fn a_notification_in_pieces_is_waited_for_beyond_the_reply_length() {
    let note = [0xFD, 0x00, 0x00, 0xFD, 0x00, 0x00, 0x00, 0x00, 0x7A];
    let reply = [0x01, 0x02, 0x03, 0x06];
    let (mut board, _, _) = hand(
        vec![
            vec![data(&[0x0D])],
            vec![data(&note[..5]), data(&note[5..]), data(&reply)],
        ],
        500,
    );
    board.assume_synchronized();
    let got = board.execute(&C3::GetSerialPorts).unwrap();
    let ports = PortSet::from_bytes([0x01, 0x02, 0x03]);
    assert_eq!(got, Some(Reply::Ports(ports)));
    assert_eq!(board.poll_notifications().unwrap().len(), 1);
}

// 625000 and 1250000 get an eighth of the timeout: a reply after 600 of 3200 ms is
// too late. Load only makes it later.
#[test]
fn an_rcb4_at_a_high_baud_rate_gets_an_eighth_of_the_time() {
    for opened in [3, 4] {
        let mut answers = vec![vec![]; opened - 1];
        answers.push(vec![after(600, &version4())]);
        let (got, _) = identify(answers, 3200);
        assert!(matches!(got, Err(Error::Timeout)), "{got:?}");
    }
}
