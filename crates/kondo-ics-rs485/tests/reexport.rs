//! The former crate name must keep offering the same items as `kondo-ics-serial`.

#![cfg(feature = "testing")]

use kondo_ics::ServoId;
use kondo_ics_rs485::serial::fake::FakePort;
use kondo_ics_rs485::{CliError, IcsSerialPort, IcsTransaction};
use kondo_ics_serial::{
    CliError as NewError, IcsSerialPort as NewPort, IcsTransaction as NewTransaction,
};

/// Takes the port and returns the error under the new name; the caller uses the former one.
fn free_through_new_name(port: &mut NewPort) -> Result<u16, NewError> {
    NewTransaction::new(port).free_raw(ServoId::new(1)?)
}

#[test]
fn both_names_drive_one_port() -> Result<(), CliError> {
    let (fake, _log) = FakePort::repeating(true, vec![vec![0x01, 0x3A, 0x4C]]);
    let mut port = IcsSerialPort::from_port(Box::new(fake));
    let former = IcsTransaction::new(&mut port).free_raw(ServoId::new(1)?)?;
    let new = free_through_new_name(&mut port)?;
    assert_eq!((former, new), (7500, 7500));
    Ok(())
}
