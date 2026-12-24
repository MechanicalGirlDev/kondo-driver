//! Review findings: total deadlines, FD..FF replies, late replies on a new client.
#![cfg(feature = "testing")]
#![allow(clippy::unwrap_used, missing_docs)]

use core::time::Duration;
use kondo_rcb::rcb3::Command as C3;
use kondo_rcb_serial::fake::{FakePort, Step};
use kondo_rcb_serial::rcb4::BaudRate;
use kondo_rcb_serial::{Rcb3, Rcb4};
use std::time::Instant;

use kondo_rcb::rcb3::{Options, Reply};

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

fn with_sum(mut data: Vec<u8>) -> Vec<u8> {
    data.push(sum(&data));
    data
}

#[test]
fn a_dribbled_reply_cannot_stretch_one_call() {
    let reply = frame(0x00, &[0x11; 128]);
    let steps = reply
        .iter()
        .flat_map(|b| [Step::Delay(Duration::from_millis(30)), Step::Data(vec![*b])])
        .collect();
    let (port, _) = FakePort::new(vec![vec![Step::Data(frame(0xFD, &[0x41; 32]))], steps]);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.set_timeout(Duration::from_millis(100));
    let start = Instant::now();
    assert!(board.read_ram(0x0400, 128).is_err());
    assert!(
        start.elapsed() < Duration::from_millis(400),
        "{:?}",
        start.elapsed()
    );
}

/// `FD`, six bytes, checksum with bit 7 cleared.
const NOTE: [u8; 9] = [0xFD, 0, 1, 2, 3, 4, 5, 6, 0x12];

#[test]
fn recover_ends_although_notifications_keep_coming() {
    let (port, _) = FakePort::new(vec![vec![Step::Chatter(
        Duration::from_millis(20),
        NOTE.to_vec(),
    )]]);
    let mut preloaded = port;
    preloaded.preload(&NOTE);
    let mut board = Rcb3::from_port(Box::new(preloaded)).unwrap();
    board.set_timeout(Duration::from_millis(100));
    let start = Instant::now();
    assert!(board.recover().is_err());
    assert!(
        start.elapsed() < Duration::from_millis(800),
        "{:?}",
        start.elapsed()
    );
}

#[test]
fn replies_that_start_like_a_notification_are_replies() {
    for first in [0xFD, 0xFE, 0xFF] {
        let ports = with_sum(vec![first, 0x00, 0x01]);
        let mut frame_reply = vec![first];
        frame_reply.extend_from_slice(&[0x40; 48]);
        let mut taught = vec![first];
        taught.extend_from_slice(&[0x00; 47]);
        for (command, reply) in [
            (C3::GetSerialPorts, ports.clone()),
            (C3::GetIcsPorts, ports.clone()),
            (C3::GetPdsPorts, ports.clone()),
            (
                C3::GetFrame {
                    opt: Options::ACK,
                    motion: kondo_rcb::rcb3::MotionNumber::motion(1).unwrap(),
                    position: 0,
                },
                with_sum(frame_reply.clone()),
            ),
            (C3::ReadTaught, with_sum(taught.clone())),
        ] {
            let (port, _) = FakePort::new(vec![
                vec![Step::Data(vec![0x0D])],
                vec![Step::Data(reply.clone())],
            ]);
            let mut board = Rcb3::from_port(Box::new(port)).unwrap();
            board.assume_synchronized();
            let got = board.execute(&command).unwrap();
            assert!(got.is_some(), "{command:?} {first:#X}");
            assert!(
                board.poll_notifications().unwrap().is_empty(),
                "{command:?}"
            );
            // The same reply behind a real notification.
            let (port, _) = FakePort::new(vec![
                vec![Step::Data(vec![0x0D])],
                vec![Step::Data(NOTE.to_vec()), Step::Data(reply)],
            ]);
            let mut board = Rcb3::from_port(Box::new(port)).unwrap();
            board.assume_synchronized();
            let behind = board.execute(&command).unwrap();
            assert_eq!(behind, got, "{command:?} {first:#X}");
            assert_eq!(board.poll_notifications().unwrap().len(), 1);
        }
    }
    let _ = Reply::Ack;
}

// A client that timed out is dropped; the next one must not take the late reply,
// which has the same command code and length, as the answer to its own read.
#[test]
fn a_new_client_does_not_take_the_late_reply_of_the_old_one() {
    let old = frame(0x00, &[0x11, 0x11]);
    let new = frame(0x00, &[0x22, 0x22]);
    let version = frame(0xFD, &[0x41; 32]);
    let (port, _) = FakePort::new(vec![
        vec![Step::Data(old), Step::Data(version)],
        vec![Step::Data(new)],
    ]);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    assert_eq!(board.read_ram(0x3C, 2).unwrap(), vec![0x22, 0x22]);
}

#[test]
fn a_duplicated_reply_is_noticed() {
    let ack = frame(0xFE, &[0x06]);
    let (port, _) = FakePort::new(vec![vec![Step::Data(ack.clone()), Step::Data(ack)]]);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.assume_synchronized();
    assert!(board.ping().is_err());
    assert!(board.is_desynchronized());
}
