//! Open real serial devices: a pseudo terminal pair stands in for the board.
//!
//! A PTY accepts the 8E1 and 8N1 settings but carries bytes without them: parity,
//! framing and baud rate are not tested here.
#![cfg(target_os = "linux")]
#![allow(clippy::unwrap_used, missing_docs)]

use core::time::Duration;
use kondo_rcb_serial::rcb4::BaudRate;
use kondo_rcb_serial::{Board, Rcb3, Rcb4, identify};
use serialport::{SerialPort, TTYPort};
use std::io::{Read, Write};
use std::thread;

const TIMEOUT: Duration = Duration::from_millis(800);

/// Serve `script`: read exactly the expected bytes, then write the answer.
fn board(script: Vec<(Vec<u8>, Vec<u8>)>) -> (String, TTYPort, thread::JoinHandle<()>) {
    let (mut master, slave) = TTYPort::pair().unwrap();
    master.set_timeout(Duration::from_secs(5)).unwrap();
    let path = slave.name().unwrap();
    // The caller keeps the slave open: without any open slave the board thread's
    // read fails before the client has opened the port.
    let handle = thread::spawn(move || {
        for (expect, answer) in script {
            let mut got = vec![0; expect.len()];
            master.read_exact(&mut got).unwrap();
            assert_eq!(got, expect);
            master.write_all(&answer).unwrap();
        }
        // Keep the master open until the client has read.
        thread::sleep(TIMEOUT * 3);
    });
    (path, slave, handle)
}

fn rcb4_version() -> Vec<u8> {
    let mut v = vec![35, 0xFD];
    v.extend_from_slice(&[0x20; 32]);
    v.push(0x20);
    v
}

fn rcb3_version() -> Vec<u8> {
    let mut v = vec![0x41; 65];
    v[64] = 0x40;
    v
}

#[test]
fn rcb4_over_a_pty_at_8e1() {
    // The new client probes first, then asks.
    let ask = (vec![0x03, 0xFD, 0x00], rcb4_version());
    let (path, slave, handle) = board(vec![ask.clone(), ask]);
    let mut client = Rcb4::open(&path, BaudRate::B115200, TIMEOUT).unwrap();
    assert_eq!(client.version().unwrap(), vec![0x20; 32]);
    drop(client);
    handle.join().unwrap();
    drop(slave);
}

#[test]
fn rcb3_over_a_pty_at_8n1() {
    let hand = (vec![0x0D], vec![0x0D]);
    let version = (vec![0xFF, 0xFF], rcb3_version());
    let (path, slave, handle) = board(vec![hand.clone(), version.clone(), hand, version]);
    let mut client = Rcb3::open(&path, TIMEOUT).unwrap();
    assert_eq!(client.version().unwrap(), [0x41; 64]);
    drop(client);
    handle.join().unwrap();
    drop(slave);
}

#[test]
fn identify_finds_either_board_and_writes_nothing_else() {
    let (path, slave, handle) = board(vec![(vec![0x03, 0xFD, 0x00], rcb4_version())]);
    assert_eq!(
        identify(&path, TIMEOUT).unwrap(),
        Board::Rcb4(vec![0x20; 32])
    );
    handle.join().unwrap();
    drop(slave);
    // An RCB-3 ignores the RCB-4 request and answers the handshake.
    let (path, slave, handle) = board(vec![
        (vec![0x03, 0xFD, 0x00], vec![]),
        (vec![0x0D], vec![0x0D]),
        (vec![0xFF, 0xFF], rcb3_version()),
    ]);
    assert_eq!(
        identify(&path, TIMEOUT).unwrap(),
        Board::Rcb3(vec![0x41; 64])
    );
    handle.join().unwrap();
    drop(slave);
}
