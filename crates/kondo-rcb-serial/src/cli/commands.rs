//! Command implementations: thin layers over one client call.

use crate::cli::args::{Baud, Cli, Commands, Rcb3Commands, Rcb4Commands, RomLayout};
use crate::error::{Error, Result};
use crate::identify::{Board, identify};
use crate::rcb3::Rcb3;
use crate::rcb4::{BaudRate, Rcb4};
use core::time::Duration;
use kondo_rcb::rcb3::{
    Angle, Command as Rcb3Command, MotionNumber, Options, Param, Port, PortSet, Speed,
    TaughtPosition,
};
use kondo_rcb::rcb4::rom::Layout;
use kondo_rcb::rcb4::{
    Command, FrameCount, IcsNumber, Position, ServoMap, ServoParam, ServoTarget, ram,
};
use kondo_rcb::{Hazard, PersistentWrite};

fn confirmation(allowed: bool, hazard: Hazard) -> Result<PersistentWrite> {
    if allowed {
        Ok(PersistentWrite::i_intend_to_change_the_board())
    } else {
        Err(Error::NeedsConfirmation(hazard))
    }
}

fn invalid(what: &'static str) -> Error {
    Error::Protocol(kondo_rcb::Error::Malformed(what))
}

fn pairs(args: &[String]) -> Result<Vec<(IcsNumber, u16)>> {
    args.iter()
        .map(|a| {
            let (n, v) = a
                .split_once('=')
                .ok_or_else(|| invalid("expected ICS=VALUE"))?;
            let n = n.parse().map_err(|_| invalid("bad ICS number"))?;
            let v = v.parse().map_err(|_| invalid("bad value"))?;
            Ok((IcsNumber::new(n)?, v))
        })
        .collect()
}

fn servos(ics: &[u8]) -> Result<Vec<IcsNumber>> {
    ics.iter().map(|n| Ok(IcsNumber::new(*n)?)).collect()
}

fn ports(channels: &[u8]) -> Result<PortSet> {
    channels.iter().map(|c| Ok(Port::channel(*c)?)).collect()
}

fn hex(s: &str) -> Result<Vec<u8>> {
    if !s.len().is_multiple_of(2) || !s.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(invalid("hex needs an even number of digits"));
    }
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).map_err(|_| invalid("bad hex")))
        .collect()
}

/// Refuse what needs the flag before any port is opened.
fn check_flag(cli: &Cli) -> Result<()> {
    let hazard = match &cli.command {
        Commands::Rcb4 {
            command: Rcb4Commands::Stretch { .. } | Rcb4Commands::Speed { .. },
            ..
        } => Some(Hazard::ServoSettings),
        Commands::Rcb4 {
            command: Rcb4Commands::WriteRam { address, hex: h },
            ..
        } => ram::write(*address, &hex(h)?)?.hazard(),
        Commands::Rcb3(Rcb3Commands::SetHome { .. }) => Some(Hazard::HomePosition),
        _ => None,
    };
    match hazard {
        Some(h) => confirmation(cli.allow_persistent_write, h).map(|_| ()),
        None => Ok(()),
    }
}

/// Run one invocation.
pub fn run(cli: &Cli) -> Result<()> {
    check_flag(cli)?;
    let timeout = Duration::from_millis(cli.timeout);
    match &cli.command {
        Commands::Identify => match identify(&cli.port, timeout)? {
            Board::Rcb4(v) => println!("RCB-4: {}", String::from_utf8_lossy(&v)),
            Board::Rcb3(v) => println!("RCB-3: {}", String::from_utf8_lossy(&v)),
        },
        Commands::Rcb4 { baud, command } => {
            let baud = match baud {
                Baud::B115200 => BaudRate::B115200,
                Baud::B625000 => BaudRate::B625000,
                Baud::B1250000 => BaudRate::B1250000,
            };
            let mut board = Rcb4::open(&cli.port, baud, timeout)?;
            rcb4(&mut board, command, cli.allow_persistent_write)?;
        }
        Commands::Rcb3(command) => {
            let mut board = Rcb3::open(&cli.port, timeout)?;
            rcb3(&mut board, command, cli.allow_persistent_write)?;
        }
    }
    Ok(())
}

fn rcb4(board: &mut Rcb4, command: &Rcb4Commands, allowed: bool) -> Result<()> {
    match command {
        Rcb4Commands::Version => println!("{}", String::from_utf8_lossy(&board.version()?)),
        Rcb4Commands::Ping => {
            board.ping()?;
            println!("ACK");
        }
        Rcb4Commands::Voltage => {
            let v = board.supply_voltage()?;
            println!(
                "{} mV (AD0 {}, reference {})",
                v.millivolts(),
                v.value,
                v.reference
            );
        }
        Rcb4Commands::System => {
            let s = board.system_register()?;
            println!("{:#06X}, frame {} ms", s.0, s.cycle_ms());
        }
        Rcb4Commands::Positions { ics } => {
            let wanted = servos(ics)?;
            let table = board.block_table()?;
            let readings = board.read_positions(&table, &wanted)?;
            for n in wanted {
                match readings.get(n) {
                    Some(r) => println!(
                        "ICS {}: measured {} output {}",
                        n.value(),
                        r.measured,
                        r.output
                    ),
                    None => println!("ICS {}: not assigned", n.value()),
                }
            }
        }
        Rcb4Commands::Move { targets, frames } => {
            let mut map = ServoMap::new();
            for (n, v) in pairs(targets)? {
                let _ = map.insert(n, ServoTarget::Position(Position::new(v)?));
            }
            board.set_servos(FrameCount::new(*frames)?, &map)?;
            println!("ACK");
        }
        Rcb4Commands::Free { ics } => {
            board.free(&servos(ics)?)?;
            println!("ACK");
        }
        Rcb4Commands::Hold { ics } => {
            board.hold(&servos(ics)?)?;
            println!("ACK");
        }
        Rcb4Commands::Stretch { values } | Rcb4Commands::Speed { values } => {
            let param = if matches!(command, Rcb4Commands::Stretch { .. }) {
                ServoParam::Stretch
            } else {
                ServoParam::Speed
            };
            let mut map = ServoMap::new();
            for (n, v) in pairs(values)? {
                let v = u8::try_from(v).map_err(|_| invalid("value out of range"))?;
                let _ = map.insert(n, v);
            }
            let token = confirmation(allowed, Hazard::ServoSettings)?;
            board.set_servo_param(param, &map, token)?;
            println!("ACK");
        }
        Rcb4Commands::Suspend => {
            board.suspend_rom_program()?;
            println!("ACK");
        }
        Rcb4Commands::Resume => {
            board.resume_rom_program()?;
            println!("ACK");
        }
        Rcb4Commands::Motion { number, layout } => {
            let layout = match layout {
                RomLayout::V21 => Layout::Hth4V21,
                RomLayout::V22 => Layout::Hth4V22,
            };
            board.play_motion(layout, *number)?;
            println!("ACK");
        }
        Rcb4Commands::ReadRam { address, len } => {
            println!("{:02X?}", board.read_ram(*address, *len)?);
        }
        Rcb4Commands::WriteRam { address, hex: h } => {
            let command: Command = ram::write(*address, &hex(h)?)?;
            match command.hazard() {
                Some(hazard) => {
                    let token = confirmation(allowed, hazard)?;
                    let _ = board.execute_confirmed(&command, token)?;
                }
                None => {
                    let _ = board.execute(&command)?;
                }
            }
            println!("ACK");
        }
    }
    Ok(())
}

fn rcb3(board: &mut Rcb3, command: &Rcb3Commands, allowed: bool) -> Result<()> {
    match command {
        Rcb3Commands::Version => println!("{}", String::from_utf8_lossy(&board.version()?)),
        Rcb3Commands::Analog => println!("{:?}", board.execute(&Rcb3Command::ReadAnalog)?),
        Rcb3Commands::Switches => println!(
            "{:?}",
            board.execute(&Rcb3Command::GetSwitches { opt: Options::ACK })?
        ),
        Rcb3Commands::Taught { channels } => {
            let capable = ports(channels)?;
            let taught = board.taught_positions()?;
            for port in capable.iter() {
                match taught.position(port, capable) {
                    TaughtPosition::Reported(a) => println!("CH{}: {}", port.number(), a.raw()),
                    _ => println!("CH{}: no position", port.number()),
                }
            }
        }
        Rcb3Commands::Move {
            channel,
            angle,
            speed,
        } => {
            let param = Param::Angle(Angle::new(*angle)?);
            board.move_port(Port::channel(*channel)?, Speed::new(*speed)?, param)?;
            println!("ACK");
        }
        Rcb3Commands::Free { channels } => {
            board.free(ports(channels)?, Speed::new(100)?)?;
            println!("ACK");
        }
        Rcb3Commands::Stop { channels } => {
            board.stop(ports(channels)?)?;
            println!("ACK");
        }
        Rcb3Commands::Play { number } => {
            board.play(MotionNumber::new(*number)?)?;
            println!("ACK");
        }
        Rcb3Commands::SetHome { channel, angle } => {
            let command = Rcb3Command::SetPortHome {
                opt: Options::EEPROM,
                port: Port::channel(*channel)?,
                param: Param::Angle(Angle::new(*angle)?),
            };
            let token = confirmation(allowed, Hazard::HomePosition)?;
            let _ = board.execute_confirmed(&command, token)?;
            println!("ACK");
        }
    }
    Ok(())
}
