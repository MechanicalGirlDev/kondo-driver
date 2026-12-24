//! CLI: help, parsing, and the persistent write flag, without any port.
#![allow(clippy::unwrap_used, missing_docs)]

use std::process::Command;

fn run(args: &[&str]) -> (bool, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_kondo-rcb-cli"))
        .args(["--port", "/nonexistent-rcb-port"])
        .args(args)
        .output()
        .unwrap();
    let text = [out.stdout, out.stderr].concat();
    (out.status.success(), String::from_utf8_lossy(&text).into())
}

#[test]
fn help_lists_both_boards() {
    let (ok, text) = run(&["--help"]);
    assert!(ok);
    for word in ["identify", "rcb4", "rcb3", "--allow-persistent-write"] {
        assert!(text.contains(word), "{word}");
    }
}

#[test]
fn hazardous_commands_need_the_flag() {
    for args in [
        &["rcb4", "speed", "0=10"][..],
        &["rcb4", "stretch", "0=10"],
        &["rcb4", "write-ram", "0", "c000"],
        &["rcb4", "write-ram", "68", "9000"],
        &["rcb3", "set-home", "1", "16384"],
    ] {
        let (ok, text) = run(args);
        assert!(!ok && text.contains("confirmation"), "{args:?}: {text}");
        let flagged: Vec<&str> = ["--allow-persistent-write"]
            .iter()
            .chain(args)
            .copied()
            .collect();
        // With the flag the next thing to fail is opening the port.
        let (ok, text) = run(&flagged);
        assert!(!ok && text.contains("serial port"), "{args:?}: {text}");
    }
    // Harmless writes go straight to the port.
    let (_, text) = run(&["rcb4", "write-ram", "58", "0100"]);
    assert!(text.contains("serial port"), "{text}");
}
