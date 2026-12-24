//! FREE and stopping the ROM program when nothing comes back.
//!
//! The board model below is written from fw p.9 alone: it takes bytes until the line
//! pauses (the board's limit is 150 us; a PTY cannot resolve that, so 8 ms stands in)
//! and then checks the size byte and checksum of what it got.
#![cfg(feature = "testing")]
#![allow(clippy::unwrap_used, missing_docs)]

use core::time::Duration;
use kondo_rcb::rcb3::{Port, PortSet};
use kondo_rcb::rcb4::IcsNumber;
use kondo_rcb_serial::fake::{FakePort, Step};
use kondo_rcb_serial::rcb4::BaudRate;
use kondo_rcb_serial::{Error, REPEATS, Rcb3, Rcb4};
use std::time::Instant;

fn ics(n: u8) -> IcsNumber {
    IcsNumber::new(n).unwrap()
}

/// cmd p.17: FREE for ICS 0 and 2, one frame. 0D+10+05+01+80+80 = 0x123.
const FREE: [u8; 13] = [0x0D, 0x10, 5, 0, 0, 0, 0, 1, 0, 0x80, 0, 0x80, 0x23];
/// cmd p.4: AND the byte at RAM 0x0000 with 0xF5 (ROM_F and VEC_F off).
/// 08+01+02+F5 = 0x100.
const STOP_ROM: [u8; 8] = [0x08, 0x01, 0x02, 0x00, 0x00, 0x00, 0xF5, 0x00];

fn summed(mut f: Vec<u8>) -> Vec<u8> {
    let last = f.len() - 1;
    f[last] = f[..last].iter().fold(0u8, |a, b| a.wrapping_add(*b));
    f
}

#[test]
fn free_is_sent_to_a_board_that_never_answers() {
    let (port, log) = FakePort::new(vec![]);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.set_timeout(Duration::from_millis(100));
    assert!(board.ping().is_err());
    assert!(board.is_desynchronized());
    assert!(board.recover().is_err());
    let before = log.lock().unwrap().len();

    let start = Instant::now();
    let sent = board.send_free(&[ics(0), ics(2)]).unwrap();
    assert!(start.elapsed() < Duration::from_millis(600));
    assert_eq!(sent.frames, REPEATS);
    assert_eq!(log.lock().unwrap()[before..], vec![FREE.to_vec(); 3]);
    // Sent, not acknowledged.
    assert!(board.is_desynchronized());
    assert!(matches!(board.ping(), Err(Error::Desynchronized)));
}

#[test]
fn a_healthy_link_needs_recovery_after_the_send_only_path() {
    let (port, log) = FakePort::new(vec![]);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    let _ = board.send_stop_and_free(&[ics(0), ics(2)]).unwrap();
    let pair = [STOP_ROM.to_vec(), FREE.to_vec()];
    assert_eq!(*log.lock().unwrap(), [&pair[..]; 3].concat());
    assert!(board.is_desynchronized());
    let _ = board.send_stop_rom_program().unwrap();
    assert_eq!(log.lock().unwrap().len(), 9);
}

#[test]
fn replies_that_arrive_late_do_not_delay_free() {
    let (port, log) = FakePort::new(vec![vec![Step::Late(summed(vec![4, 0xFE, 6, 0]))]]);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    board.set_timeout(Duration::from_millis(100));
    board.assume_synchronized();
    assert!(matches!(board.ping(), Err(Error::Timeout)));
    let _ = board.send_free(&[ics(0), ics(2)]).unwrap();
    assert_eq!(log.lock().unwrap()[1], FREE);
}

#[test]
fn a_port_that_refuses_writes_is_an_error_not_a_hang() {
    let (port, _) = FakePort::new(vec![]);
    port.settings().lock().unwrap().broken = true;
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    let start = Instant::now();
    assert!(board.send_free(&[ics(0)]).is_err());
    assert!(start.elapsed() < Duration::from_secs(2));
}

#[test]
fn an_empty_selection_is_an_error() {
    let (port, log) = FakePort::new(vec![]);
    let mut board = Rcb4::from_port(Box::new(port), BaudRate::B115200).unwrap();
    assert!(board.send_free(&[]).is_err());
    assert!(!board.is_desynchronized());
    let (port, _) = FakePort::new(vec![]);
    let mut hand = Rcb3::from_port(Box::new(port)).unwrap();
    assert!(hand.send_free(PortSet::EMPTY).is_err());
    assert!(hand.send_stop(PortSet::EMPTY).is_err());
    assert!(log.lock().unwrap().is_empty());
}

#[test]
fn rcb3_stop_and_free_need_no_handshake_answer() {
    let (port, log) = FakePort::new(vec![]);
    let mut board = Rcb3::from_port(Box::new(port)).unwrap();
    board.set_timeout(Duration::from_millis(100));
    assert!(board.version().is_err());
    let before = log.lock().unwrap().len();
    let ports = PortSet::EMPTY.with(Port::channel(1).unwrap());
    let sent = board.send_stop_and_free(ports).unwrap();
    assert_eq!(sent.frames, 6);
    let log = log.lock().unwrap();
    let written = &log[before..];
    assert_eq!(written.len(), 12);
    // r3 p.19: #6, F3, options 0 (no ACK), three port bytes.
    assert_eq!(written[0], [0x0D]);
    assert_eq!(written[1], [0xF3, 0x00, 0x01, 0x00, 0x00, 0xF4]);
    // r3 p.20: #8, FD, options 0, motion 0, position 0, speed 100, CH1 = 32770.
    assert_eq!(written[2], [0x0D]);
    assert_eq!(written[3][..7], [0xFD, 0x00, 0x00, 0x00, 0x64, 0x80, 0x02]);
    assert_eq!(written[3].len(), 54);
    assert_eq!(written[3][53], 0xE3);
    assert_eq!(written[8..], written[..4]);
    drop(log);
    let _ = board.send_free(ports).unwrap();
    let _ = board.send_stop(ports).unwrap();
    assert!(board.is_desynchronized());
}

#[cfg(target_os = "linux")]
mod pty {
    use super::*;
    use serialport::{SerialPort, TTYPort};
    use std::io::{Read, Write};
    use std::sync::mpsc;
    use std::thread;

    /// Frames the model accepted (size and checksum right) until `quit`.
    fn model(mut master: TTYPort, quit: mpsc::Receiver<()>) -> thread::JoinHandle<Vec<Vec<u8>>> {
        master.set_timeout(Duration::from_millis(8)).unwrap();
        thread::spawn(move || {
            let mut accepted = Vec::new();
            let mut frame = Vec::new();
            loop {
                let mut buf = [0u8; 256];
                match master.read(&mut buf) {
                    Ok(n) => frame.extend_from_slice(&buf[..n]),
                    Err(_) => {
                        if frame.len() >= 3
                            && usize::from(frame[0]) == frame.len()
                            && summed(frame.clone()) == frame
                        {
                            accepted.push(frame.clone());
                        }
                        frame.clear();
                        if quit.try_recv().is_ok() {
                            return accepted;
                        }
                    }
                }
            }
        })
    }

    #[test]
    fn free_reaches_a_board_that_holds_half_a_command() {
        let (master, slave) = TTYPort::pair().unwrap();
        let path = slave.name().unwrap();
        let (quit, on_quit) = mpsc::channel();
        let handle = model(master, on_quit);
        // An interrupted write: eight bytes of a 13 byte command.
        let mut broken = serialport::new(&path, 115_200).open().unwrap();
        broken.write_all(&FREE[..8]).unwrap();
        drop(broken);
        let mut board = Rcb4::open(&path, BaudRate::B115200, Duration::from_millis(200)).unwrap();
        let _ = board.send_free(&[ics(0), ics(2)]).unwrap();
        thread::sleep(Duration::from_millis(100));
        quit.send(()).unwrap();
        let accepted = handle.join().unwrap();
        assert!(!accepted.is_empty(), "no FREE got through");
        assert!(accepted.iter().all(|f| f[..] == FREE), "{accepted:02X?}");
        drop(slave);
    }

    #[test]
    fn a_line_nobody_reads_cannot_block_the_send() {
        let (master, slave) = TTYPort::pair().unwrap();
        let path = slave.name().unwrap();
        let mut filler = serialport::new(&path, 115_200)
            .timeout(Duration::from_millis(50))
            .open()
            .unwrap();
        // Fill the line until it takes nothing more.
        while filler.write(&[0u8; 512]).is_ok() {}
        drop(filler);
        let mut board = Rcb4::open(&path, BaudRate::B115200, Duration::from_millis(200)).unwrap();
        let (done, result) = mpsc::channel();
        let sender = thread::spawn(move || {
            let _ = done.send(board.send_free(&[ics(0)]).is_ok());
        });
        // Either it gets through after discarding the queue, or it reports failure;
        // it must not hang.
        let _ = result
            .recv_timeout(Duration::from_secs(3))
            .unwrap_or_else(|e| panic!("send_free blocked: {e}"));
        sender.join().unwrap();
        drop((master, slave));
    }
}
