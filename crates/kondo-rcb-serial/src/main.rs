//! Kondo RCB-4 / RCB-3 bring-up CLI

use clap::Parser;
use kondo_rcb_serial::cli::{Cli, run};

fn main() {
    if let Err(e) = run(&Cli::parse()) {
        eprintln!("Error: {e}");
        std::process::exit(1);
    }
}
