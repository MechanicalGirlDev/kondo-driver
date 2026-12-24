//! CLI argument definitions.

use clap::{Parser, Subcommand, ValueEnum};

/// Kondo RCB-4 / RCB-3 bring-up CLI
#[derive(Parser, Debug)]
#[command(name = "kondo-rcb")]
#[command(author, version, about = "Kondo RCB-4 / RCB-3 control board CLI", long_about = None)]
pub struct Cli {
    /// Serial port path
    #[arg(short, long, default_value = "/dev/ttyUSB0")]
    pub port: String,

    /// Total time of one exchange with the board (milliseconds, at least 1)
    #[arg(short, long, default_value_t = 500, value_parser = clap::value_parser!(u64).range(1..))]
    pub timeout: u64,

    /// Allow writing ROM/EEPROM, home positions, servo settings or board system state
    #[arg(long)]
    pub allow_persistent_write: bool,

    /// Subcommand
    #[command(subcommand)]
    pub command: Commands,
}

/// Subcommand
#[derive(Subcommand, Debug)]
pub enum Commands {
    /// Find out which board is on the port (read only)
    Identify,

    /// RCB-4 (8E1)
    Rcb4 {
        /// COM baud rate
        #[arg(short, long, value_enum, default_value_t = Baud::B115200)]
        baud: Baud,

        /// Command
        #[command(subcommand)]
        command: Rcb4Commands,
    },

    /// RCB-3 (115200 8N1)
    #[command(subcommand)]
    Rcb3(Rcb3Commands),
}

/// RCB-4 COM baud rate
#[derive(ValueEnum, Debug, Clone, Copy)]
pub enum Baud {
    /// 115200
    #[value(name = "115200")]
    B115200,
    /// 625000
    #[value(name = "625000")]
    B625000,
    /// 1250000
    #[value(name = "1250000")]
    B1250000,
}

/// HeartToHeart4 ROM layout
#[derive(ValueEnum, Debug, Clone, Copy)]
pub enum RomLayout {
    /// HeartToHeart4 2.0 and 2.1
    V21,
    /// HeartToHeart4 2.2 and later
    V22,
}

/// RCB-4 commands
#[derive(Subcommand, Debug)]
pub enum Rcb4Commands {
    /// Version string
    Version,
    /// Communication check
    Ping,
    /// Supply voltage (AD0)
    Voltage,
    /// System register
    System,
    /// Measured and output registers of servos
    Positions {
        /// ICS numbers (0-35)
        #[arg(required = true)]
        ics: Vec<u8>,
    },
    /// Move servos to positions, as ICS=POSITION
    Move {
        /// Targets, e.g. 0=7500 3=8000
        #[arg(required = true)]
        targets: Vec<String>,
        /// Interpolation frames (1-255)
        #[arg(long, default_value_t = 50)]
        frames: u8,
    },
    /// Ask for torque off (an ACK is not proof of it)
    Free {
        /// ICS numbers (0-35)
        #[arg(required = true)]
        ics: Vec<u8>,
        /// Send without identifying the board or reading any reply
        #[arg(long)]
        no_reply: bool,
        /// With --no-reply: stop the ROM program first
        #[arg(long, requires = "no_reply")]
        stop_rom: bool,
    },
    /// Hold each servo at its measured position
    Hold {
        /// ICS numbers (0-35)
        #[arg(required = true)]
        ics: Vec<u8>,
    },
    /// Send the word 0x7FFF, which one source calls HOLD and another FREE
    #[command(name = "send-7fff")]
    Send7fff {
        /// ICS numbers (0-35)
        #[arg(required = true)]
        ics: Vec<u8>,
        /// Accept that the servos may go limp
        #[arg(long)]
        accept_may_free: bool,
    },
    /// Set stretch (needs --allow-persistent-write), as ICS=VALUE
    Stretch {
        /// Values 1-127
        #[arg(required = true)]
        values: Vec<String>,
    },
    /// Set speed (needs --allow-persistent-write), as ICS=VALUE
    Speed {
        /// Values 1-127
        #[arg(required = true)]
        values: Vec<String>,
    },
    /// Stop the ROM program
    Suspend {
        /// Send without identifying the board or reading any reply
        #[arg(long)]
        no_reply: bool,
    },
    /// Run the ROM program again
    Resume,
    /// Play a HeartToHeart4 motion
    Motion {
        /// Motion number, counted from 1
        number: u8,
        /// ROM layout
        #[arg(long, value_enum)]
        layout: RomLayout,
    },
    /// Read RAM
    ReadRam {
        /// Address, decimal or 0x hex
        #[arg(value_parser = address)]
        address: u16,
        /// Bytes (1-128)
        len: u8,
    },
    /// Write RAM (system area needs --allow-persistent-write)
    WriteRam {
        /// Address, decimal or 0x hex
        #[arg(value_parser = address)]
        address: u16,
        /// Bytes in hex, e.g. 0a1b
        hex: String,
    },
}

/// RCB-3 commands
#[derive(Subcommand, Debug)]
pub enum Rcb3Commands {
    /// Version block
    Version,
    /// Converter values
    Analog,
    /// Software switches
    Switches,
    /// Teaching result for teach capable channels
    Taught {
        /// Channels (1-24) whose servos support teaching
        #[arg(required = true)]
        channels: Vec<u8>,
    },
    /// Send one motion parameter to a channel
    Move {
        /// Channel (1-24)
        channel: u8,
        /// Angle parameter (1-32767, 16384 = home)
        angle: u16,
        /// Speed (1-255)
        #[arg(long, default_value_t = 100)]
        speed: u8,
    },
    /// Send FREE to channels (not all servos obey it)
    Free {
        /// Channels (1-24)
        #[arg(required = true)]
        channels: Vec<u8>,
        /// Send without identifying the board or reading any reply
        #[arg(long)]
        no_reply: bool,
    },
    /// Stop moving channels
    ///
    /// With --no-reply a half received command in the board can swallow the whole
    /// stop; `free --no-reply` is long enough to get through.
    Stop {
        /// Channels (1-24)
        #[arg(required = true)]
        channels: Vec<u8>,
        /// Send without identifying the board or reading any reply
        #[arg(long)]
        no_reply: bool,
    },
    /// Play a motion, or with --scenario a scenario
    Play {
        /// Counted from 1, like RCB-4 motions: 1-80 are M1-M80; scenarios 1-5
        number: u8,
        /// NUMBER is a scenario S1-S5
        #[arg(long)]
        scenario: bool,
    },
    /// Set a home position (needs --allow-persistent-write)
    SetHome {
        /// Channel (1-24)
        channel: u8,
        /// Parameter (1-32767)
        angle: u16,
    },
}

fn address(text: &str) -> Result<u16, core::num::ParseIntError> {
    match text.strip_prefix("0x").or_else(|| text.strip_prefix("0X")) {
        Some(hex) => u16::from_str_radix(hex, 16),
        None => text.parse(),
    }
}
