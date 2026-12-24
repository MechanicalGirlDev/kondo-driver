//! The CLI against board models on a pseudo terminal: what really goes out.
//!
//! The models know only what the documents say a board does with these frames; a PTY
//! carries bytes without parity or baud rate.
#![cfg(target_os = "linux")]
#![allow(clippy::unwrap_used, missing_docs)]

use core::time::Duration;
use serialport::{SerialPort, TTYPort};
use std::io::{Read, Write};
use std::process::Command;
use std::sync::mpsc;
use std::thread;

fn sum(b: &[u8]) -> u8 {
    b.iter().fold(0u8, |a, b| a.wrapping_add(*b))
}

#[derive(Clone, Copy, PartialEq)]
enum Model {
    Rcb4,
    Rcb3,
    Silent4,
    Silent3,
}

fn reply(command: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![(payload.len() + 3) as u8, command];
    f.extend_from_slice(payload);
    f.push(sum(&f));
    f
}

/// The answer of an RCB-4 to one frame: version, RAM reads, ACK.
fn rcb4(f: &[u8]) -> Vec<u8> {
    if f.len() < 3 || usize::from(f[0]) != f.len() || sum(&f[..f.len() - 1]) != f[f.len() - 1] {
        return Vec::new();
    }
    match f[1] {
        0xFD => reply(0xFD, &[0x20; 32]),
        // MOV RAM -> COM (type 0x20): address at 6..8, length at 8.
        0x00 if f[2] == 0x20 => {
            let mut ram = vec![0u8; 0x490];
            // System register: ICS output on.
            ram[0] = 1;
            ram[0x44..0x8C].fill(0xFF);
            ram[0x44..0x46].copy_from_slice(&[0x90, 0x00]);
            ram[0x94..0x96].copy_from_slice(&6000u16.to_le_bytes());
            let at = usize::from(u16::from_le_bytes([f[6], f[7]]));
            reply(0x00, &ram[at..at + usize::from(f[8])])
        }
        command => reply(command, &[0x06]),
    }
}

/// Length of the first frame in `buf`, from the lengths the documents give. Two
/// writes may arrive in one read, so silence does not separate them.
fn frame_len(model: Model, buf: &[u8]) -> Option<usize> {
    let &first = buf.first()?;
    let len = match (model, first) {
        // The RCB-4 probe, which an RCB-3 sees too.
        (_, 0x03) if buf.get(1) == Some(&0xFD) => 3,
        // r3 p.8, p.19, p.20, p.27: handshake, version, #7, #8, #5, #6.
        (Model::Rcb3 | Model::Silent3, 0x0D) => 1,
        (Model::Rcb3 | Model::Silent3, 0xFF) => 2,
        (Model::Rcb3 | Model::Silent3, 0xFE) => 7,
        (Model::Rcb3 | Model::Silent3, 0xFD) => 54,
        (Model::Rcb3 | Model::Silent3, 0xF4) => 4,
        (Model::Rcb3 | Model::Silent3, 0xF3) => 6,
        // RCB-4: the size byte (cmd p.1).
        _ => usize::from(first),
    };
    (buf.len() >= len.max(1)).then_some(len.max(1))
}

/// The answer of an RCB-3 to one frame.
fn rcb3(f: &[u8]) -> Vec<u8> {
    match f {
        [0x0D] => vec![0x0D],
        [0xFF, 0xFF] => {
            let mut v = vec![0x41; 65];
            v[64] = 0x40;
            v
        }
        // The RCB-4 probe is not for this board.
        [0x03, 0xFD, 0x00] => Vec::new(),
        _ => vec![0x06],
    }
}

/// Run the CLI against `model`; returns success, output and what the board got.
fn run(model: Model, args: &[&str]) -> (bool, String, Vec<Vec<u8>>) {
    let (mut master, slave) = TTYPort::pair().unwrap();
    master.set_timeout(Duration::from_millis(5)).unwrap();
    let path = slave.name().unwrap();
    let (quit, on_quit) = mpsc::channel::<()>();
    let board = thread::spawn(move || {
        let mut got = Vec::new();
        let mut pending = Vec::new();
        loop {
            let mut buf = [0u8; 256];
            let read = master.read(&mut buf);
            if let Ok(n) = read {
                pending.extend_from_slice(&buf[..n]);
            }
            if let Some(n) = frame_len(model, &pending) {
                let frame: Vec<u8> = pending.drain(..n).collect();
                let answer = match model {
                    Model::Rcb4 => rcb4(&frame),
                    Model::Rcb3 => rcb3(&frame),
                    Model::Silent4 | Model::Silent3 => Vec::new(),
                };
                master.write_all(&answer).unwrap();
                got.push(frame);
            } else if read.is_err() && on_quit.try_recv().is_ok() {
                return got;
            }
        }
    });
    let out = Command::new(env!("CARGO_BIN_EXE_kondo-rcb-cli"))
        .args(["--port", &path, "--timeout", "800"])
        .args(args)
        .output()
        .unwrap();
    thread::sleep(Duration::from_millis(50));
    quit.send(()).unwrap();
    let got = board.join().unwrap();
    drop(slave);
    let text = [out.stdout, out.stderr].concat();
    (
        out.status.success(),
        String::from_utf8_lossy(&text).into(),
        got,
    )
}

/// The frames after identification.
fn acted(model: Model, args: &[&str]) -> Vec<Vec<u8>> {
    let (ok, text, got) = run(model, args);
    assert!(ok, "{args:?}: {text}");
    got.into_iter()
        .filter(|f| *f != [0x03, 0xFD, 0x00] && *f != [0x0D] && *f != [0xFF, 0xFF])
        .collect()
}

#[test]
fn free_sends_free_and_nothing_else() {
    // cmd p.17: ICS 0 and 2, one frame, 0x8000.
    let free = vec![0x0D, 0x10, 5, 0, 0, 0, 0, 1, 0, 0x80, 0, 0x80, 0x23];
    assert_eq!(acted(Model::Rcb4, &["rcb4", "free", "0", "2"]), [free]);
}

#[test]
fn move_and_hold() {
    // 7500 = 4C 1D, default 50 frames.
    assert_eq!(
        acted(Model::Rcb4, &["rcb4", "move", "0=7500"]),
        [vec![0x0B, 0x10, 1, 0, 0, 0, 0, 50, 0x4C, 0x1D, 0xB7]]
    );
    let frames = acted(Model::Rcb4, &["rcb4", "hold", "0"]);
    // The last frame moves ICS 0 to the 6000 = 70 17 it reported.
    assert_eq!(
        frames.last().unwrap(),
        &[0x0B, 0x10, 1, 0, 0, 0, 0, 1, 0x70, 0x17, 0xA4]
    );
}

#[test]
fn stretch_is_sub_command_1_and_speed_is_2() {
    for (word, sub) in [("stretch", 1u8), ("speed", 2)] {
        let frames = acted(
            Model::Rcb4,
            &["--allow-persistent-write", "rcb4", word, "0=10"],
        );
        assert_eq!(frames[0][7..9], [sub, 10], "{word}");
    }
}

#[test]
fn rom_layouts_reach_different_addresses() {
    // prog p.16 and p.23: motion 2 is 2048 bytes after 0x0BB8 (2.1) or 0x0B80 (2.2).
    for (layout, call) in [("v21", [0xB8, 0x13]), ("v22", [0x80, 0x13])] {
        let frames = acted(Model::Rcb4, &["rcb4", "motion", "2", "--layout", layout]);
        let sent = frames.iter().find(|f| f[1] == 0x0C).unwrap();
        assert_eq!(sent[2..4], call, "{layout}");
    }
}

#[test]
fn ram_addresses_may_be_hex() {
    let frames = acted(Model::Rcb4, &["rcb4", "read-ram", "0x90", "2"]);
    assert_eq!(frames[0][6..9], [0x90, 0x00, 2]);
}

#[test]
fn a_command_for_the_other_board_sends_nothing_that_acts() {
    // RCB-3 command, RCB-4 on the port: no handshake byte, no movement.
    for args in [
        &["rcb3", "free", "1", "2"][..],
        &["rcb3", "move", "1", "16384"],
        &["rcb3", "play", "1"],
        &["--allow-persistent-write", "rcb3", "set-home", "1", "16384"],
        &["rcb3", "stop", "1"],
    ] {
        let (ok, text, got) = run(Model::Rcb4, args);
        assert!(!ok && text.contains("another board"), "{text}");
        assert!(got.iter().all(|f| *f == [0x03, 0xFD, 0x00]), "{got:02X?}");
    }
    // RCB-4 command, RCB-3 on the port: only the version request.
    let (ok, _, got) = run(Model::Rcb3, &["rcb4", "free", "0", "2"]);
    assert!(!ok);
    assert!(got.iter().all(|f| *f == [0x03, 0xFD, 0x00]), "{got:02X?}");
}

#[test]
fn rcb3_channel_and_motion_numbers() {
    // r3 p.20: #7, CH3 is index 2, speed 100, angle 16384. FE+01+02+64+40 = 0x1A5.
    assert_eq!(
        acted(Model::Rcb3, &["rcb3", "move", "3", "16384"]),
        [vec![0xFE, 0x01, 0x02, 0x64, 0x40, 0x00, 0xA5]]
    );
    // r3 p.19: M1 is 0, S1 is 80, as RCB-4 motions count from 1.
    assert_eq!(
        acted(Model::Rcb3, &["rcb3", "play", "1"])[0][..3],
        [0xF4, 0x01, 0]
    );
    assert_eq!(
        acted(Model::Rcb3, &["rcb3", "play", "--scenario", "1"])[0][..3],
        [0xF4, 0x01, 80]
    );
}

#[test]
fn send_only_commands_need_no_board_answer() {
    let (ok, text, got) = run(
        Model::Silent4,
        &["rcb4", "free", "--no-reply", "--stop-rom", "0", "2"],
    );
    assert!(ok && text.contains("not acknowledged"), "{text}");
    assert_eq!(got.len(), 6, "{got:02X?}");
    assert!(got.iter().all(|f| f[1] == 0x01 || f[1] == 0x10));
    for (model, args) in [
        (Model::Silent4, &["rcb4", "suspend", "--no-reply"][..]),
        (Model::Silent3, &["rcb3", "free", "--no-reply", "1"]),
        (Model::Silent3, &["rcb3", "stop", "--no-reply", "1"]),
    ] {
        let (ok, text, got) = run(model, args);
        assert!(ok && !got.is_empty(), "{args:?}: {text}");
    }
}

#[test]
fn refused_before_anything_is_sent() {
    for args in [
        &["rcb4", "move", "0=7500", "0=11500"][..],
        &["--allow-persistent-write", "rcb4", "speed", "0=1", "0=2"],
        &["rcb4", "move", "0=3499"],
        &["rcb4", "move", "0=11501"],
        &["rcb4", "move", "0=7500", "--frames", "0"],
        &["rcb4", "send-7fff", "0"],
        &["rcb4", "motion", "121", "--layout", "v22"],
        &["rcb3", "play", "0"],
        &["rcb3", "free", "0", "2"],
    ] {
        let (ok, text, got) = run(Model::Rcb4, args);
        assert!(!ok && got.is_empty(), "{args:?}: {text} {got:02X?}");
    }
    let (ok, _, got) = run(Model::Rcb4, &["--timeout", "0", "rcb4", "free", "0"]);
    assert!(!ok && got.is_empty());
}

#[test]
fn free_without_replies_says_that_nothing_was_sent() {
    for (model, args) in [
        (Model::Silent4, &["rcb4", "free", "0"][..]),
        (Model::Silent3, &["rcb3", "free", "1"]),
        (Model::Silent4, &["rcb4", "suspend"]),
    ] {
        let (ok, text, got) = run(model, args);
        assert!(!ok && text.contains("was NOT sent"), "{args:?}: {text}");
        assert!(text.contains("--no-reply"), "{text}");
        // Only probes went out.
        assert!(
            got.iter().all(|f| f == &[0x03, 0xFD, 0x00] || f == &[0x0D]),
            "{got:02X?}"
        );
    }
}

// --no-reply sends without looking at the board: never offer it for the wrong one.
#[test]
fn the_wrong_board_is_not_offered_the_path_that_skips_identification() {
    let (ok, text, _) = run(Model::Rcb4, &["rcb3", "free", "1"]);
    assert!(!ok && text.contains("check the port"), "{text}");
    assert!(!text.contains("--no-reply"), "{text}");
    // An RCB-3 on the port of an RCB-4 command only shows as silence.
    let (ok, text, _) = run(Model::Rcb3, &["rcb4", "free", "0"]);
    assert!(!ok && text.contains("--no-reply"), "{text}");
    assert!(text.contains("make sure of the port"), "{text}");
}

// The board answers; that says nothing about torque.
#[test]
fn an_answered_free_is_not_reported_as_limp() {
    for (model, args) in [
        (Model::Rcb4, &["rcb4", "free", "0"][..]),
        (Model::Rcb3, &["rcb3", "free", "1"]),
    ] {
        let (ok, text, _) = run(model, args);
        assert!(ok && text.contains("torque off is not confirmed"), "{text}");
    }
}

#[test]
fn a_zero_timeout_is_refused_as_an_argument() {
    let out = Command::new(env!("CARGO_BIN_EXE_kondo-rcb-cli"))
        .args([
            "--port",
            "/nonexistent-rcb-port",
            "--timeout",
            "0",
            "rcb4",
            "version",
        ])
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success());
    assert!(text.contains("invalid value '0' for '--timeout"), "{text}");
}
