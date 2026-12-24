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
use kondo_rcb::{Hazard, HoldMayFree, PersistentWrite};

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

/// `ICS=VALUE` arguments, each servo at most once.
fn pairs(args: &[String]) -> Result<ServoMap<u16>> {
    let mut out = ServoMap::new();
    for a in args {
        let (n, v) = a
            .split_once('=')
            .ok_or_else(|| invalid("expected ICS=VALUE"))?;
        let n = n.parse().map_err(|_| invalid("bad ICS number"))?;
        let v = v.parse().map_err(|_| invalid("bad value"))?;
        if out.insert(IcsNumber::new(n)?, v).is_some() {
            return Err(Error::Protocol(kondo_rcb::Error::Duplicate));
        }
    }
    Ok(out)
}

fn positions(args: &[String]) -> Result<ServoMap<ServoTarget>> {
    let mut map = ServoMap::new();
    for (n, v) in pairs(args)?.iter() {
        let _ = map.insert(n, ServoTarget::Position(Position::new(v)?));
    }
    Ok(map)
}

fn params(args: &[String]) -> Result<ServoMap<u8>> {
    let mut map = ServoMap::new();
    for (n, v) in pairs(args)?.iter() {
        if !(1..=127).contains(&v) {
            return Err(invalid("stretch and speed are 1-127"));
        }
        let _ = map.insert(n, u8::try_from(v).map_err(|_| invalid("value"))?);
    }
    Ok(map)
}

fn motion(number: u8, scenario: bool) -> Result<MotionNumber> {
    Ok(if scenario {
        MotionNumber::scenario(number)?
    } else {
        MotionNumber::motion(number)?
    })
}

/// Everything that can be refused without a port.
fn check_arguments(cli: &Cli) -> Result<()> {
    match &cli.command {
        Commands::Identify => {}
        Commands::Rcb4 { command, .. } => match command {
            Rcb4Commands::Move { targets, frames } => {
                let _ = (positions(targets)?, FrameCount::new(*frames)?);
            }
            Rcb4Commands::Stretch { values } | Rcb4Commands::Speed { values } => {
                let _ = params(values)?;
            }
            Rcb4Commands::Positions { ics }
            | Rcb4Commands::Free { ics, .. }
            | Rcb4Commands::Hold { ics }
            | Rcb4Commands::Send7fff { ics, .. } => {
                let _ = servos(ics)?;
            }
            Rcb4Commands::Motion { number, layout } => {
                let _ = rom_layout(*layout).motion_address(*number)?;
            }
            Rcb4Commands::ReadRam { address, len } => {
                let _ = ram::read(*address, *len)?;
            }
            Rcb4Commands::WriteRam { address, hex: h } => {
                let _ = ram::write(*address, &hex(h)?)?;
            }
            _ => {}
        },
        Commands::Rcb3(command) => match command {
            Rcb3Commands::Move {
                channel,
                angle,
                speed,
            } => {
                let _ = (
                    Port::channel(*channel)?,
                    Angle::new(*angle)?,
                    Speed::new(*speed)?,
                );
            }
            Rcb3Commands::Taught { channels }
            | Rcb3Commands::Free { channels, .. }
            | Rcb3Commands::Stop { channels, .. } => {
                let _ = ports(channels)?;
            }
            Rcb3Commands::Play { number, scenario } => {
                let _ = motion(*number, *scenario)?;
            }
            Rcb3Commands::SetHome { channel, angle } => {
                let _ = (Port::channel(*channel)?, Angle::new(*angle)?);
            }
            _ => {}
        },
    }
    Ok(())
}

const fn rom_layout(layout: RomLayout) -> Layout {
    match layout {
        RomLayout::V21 => Layout::Hth4V21,
        RomLayout::V22 => Layout::Hth4V22,
    }
}

const fn baud_rate(baud: Baud) -> BaudRate {
    match baud {
        Baud::B115200 => BaudRate::B115200,
        Baud::B625000 => BaudRate::B625000,
        Baud::B1250000 => BaudRate::B1250000,
    }
}

/// Whether an RCB-3 command moves, frees or writes and waits for the board.
const fn acts_rcb3(command: &Rcb3Commands) -> bool {
    !matches!(
        command,
        Rcb3Commands::Version
            | Rcb3Commands::Analog
            | Rcb3Commands::Switches
            | Rcb3Commands::Taught { .. }
            | Rcb3Commands::Free { no_reply: true, .. }
            | Rcb3Commands::Stop { no_reply: true, .. }
    )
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
        Commands::Rcb4 {
            command:
                Rcb4Commands::Send7fff {
                    accept_may_free: false,
                    ..
                },
            ..
        } => return Err(Error::NeedsConfirmation(Hazard::HoldMayFree)),
        _ => None,
    };
    match hazard {
        Some(h) => confirmation(cli.allow_persistent_write, h).map(|_| ()),
        None => Ok(()),
    }
}

/// Run one invocation.
pub fn run(cli: &Cli) -> Result<()> {
    check_arguments(cli)?;
    check_flag(cli)?;
    let result = run_on_port(cli);
    if let (Err(e), Some(name)) = (&result, waits_for_the_board(&cli.command)) {
        eprintln!("{}", hint(name, e));
    }
    result
}

/// FREE and stop commands that wait for the board, which have a way that does not.
const fn waits_for_the_board(command: &Commands) -> Option<&'static str> {
    match command {
        Commands::Rcb4 {
            command: Rcb4Commands::Free {
                no_reply: false, ..
            },
            ..
        }
        | Commands::Rcb3(Rcb3Commands::Free {
            no_reply: false, ..
        }) => Some("FREE"),
        Commands::Rcb4 {
            command: Rcb4Commands::Suspend { no_reply: false },
            ..
        }
        | Commands::Rcb3(Rcb3Commands::Stop {
            no_reply: false, ..
        }) => Some("stop"),
        _ => None,
    }
}

fn hint(name: &str, error: &Error) -> String {
    // The send-only path does not look at the board: not for a port known to be wrong.
    if matches!(error, Error::WrongBoard) {
        return format!("{name} was NOT sent; check the port (see `identify`)");
    }
    let what = if matches!(error, Error::ResultUnknown(_) | Error::Nak) {
        "was sent but not acknowledged"
    } else {
        "was NOT sent"
    };
    format!(
        "{name} {what}; --no-reply sends it without waiting for the board and without \
         checking which board is there: make sure of the port first"
    )
}

/// What an answered FREE may claim.
const FREE_ACK: &str = "ACK: frame accepted, torque off is not confirmed";

fn run_on_port(cli: &Cli) -> Result<()> {
    let timeout = Duration::from_millis(cli.timeout);
    match &cli.command {
        Commands::Identify => match identify(&cli.port, timeout)? {
            Board::Rcb4(v) => println!("RCB-4: {}", String::from_utf8_lossy(&v)),
            Board::Rcb3(v) => println!("RCB-3: {}", String::from_utf8_lossy(&v)),
        },
        Commands::Rcb4 { baud, command } => {
            let mut board = Rcb4::open(&cli.port, baud_rate(*baud), timeout)?;
            // The client probes with the RCB-4 version request before its first frame,
            // never with the RCB-3 handshake: no RCB-4, nothing sent that acts.
            rcb4(&mut board, command, cli.allow_persistent_write)?;
        }
        Commands::Rcb3(command) => {
            if acts_rcb3(command) && !matches!(identify(&cli.port, timeout)?, Board::Rcb3(_)) {
                return Err(Error::WrongBoard);
            }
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
            board.set_servos(FrameCount::new(*frames)?, &positions(targets)?)?;
            println!("ACK");
        }
        Rcb4Commands::Free {
            ics,
            no_reply: false,
            ..
        } => {
            board.free(&servos(ics)?)?;
            println!("{FREE_ACK}");
        }
        Rcb4Commands::Free { ics, stop_rom, .. } => {
            let ics = servos(ics)?;
            let sent = if *stop_rom {
                board.send_stop_and_free(&ics)?
            } else {
                board.send_free(&ics)?
            };
            println!("sent {} frames, not acknowledged", sent.frames);
        }
        Rcb4Commands::Hold { ics } => {
            for (n, p) in board.hold_measured(&servos(ics)?)?.iter() {
                println!("ICS {}: holding {}", n.value(), p.value());
            }
        }
        Rcb4Commands::Send7fff { ics, .. } => {
            board.send_7fff(
                &servos(ics)?,
                HoldMayFree::i_accept_that_0x7fff_may_free_the_servo(),
            )?;
            println!("ACK");
        }
        Rcb4Commands::Stretch { values } | Rcb4Commands::Speed { values } => {
            let param = if matches!(command, Rcb4Commands::Stretch { .. }) {
                ServoParam::Stretch
            } else {
                ServoParam::Speed
            };
            let map = params(values)?;
            let token = confirmation(allowed, Hazard::ServoSettings)?;
            board.set_servo_param(param, &map, token)?;
            println!("ACK");
        }
        Rcb4Commands::Suspend { no_reply: true } => {
            let sent = board.send_stop_rom_program()?;
            println!("sent {} frames, not acknowledged", sent.frames);
        }
        Rcb4Commands::Suspend { .. } => {
            board.suspend_rom_program()?;
            println!("ACK");
        }
        Rcb4Commands::Resume => {
            board.resume_rom_program()?;
            println!("ACK");
        }
        Rcb4Commands::Motion { number, layout } => {
            board.play_motion(rom_layout(*layout), *number)?;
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
        Rcb3Commands::Free {
            channels,
            no_reply: true,
        } => {
            let sent = board.send_free(ports(channels)?)?;
            println!("sent {} frames, not acknowledged", sent.frames);
        }
        Rcb3Commands::Stop {
            channels,
            no_reply: true,
        } => {
            let sent = board.send_stop(ports(channels)?)?;
            println!("sent {} frames, not acknowledged", sent.frames);
        }
        Rcb3Commands::Free { channels, .. } => {
            board.free(ports(channels)?, Speed::new(100)?)?;
            println!("{FREE_ACK}");
        }
        Rcb3Commands::Stop { channels, .. } => {
            board.stop(ports(channels)?)?;
            println!("ACK");
        }
        Rcb3Commands::Play { number, scenario } => {
            board.play(motion(*number, *scenario)?)?;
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn baud_names_map_to_their_rates() {
        assert_eq!(baud_rate(Baud::B115200).bps(), 115_200);
        assert_eq!(baud_rate(Baud::B625000).bps(), 625_000);
        assert_eq!(baud_rate(Baud::B1250000).bps(), 1_250_000);
    }
}
