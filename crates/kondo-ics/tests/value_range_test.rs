//! Values the documents allow on a real servo.
#![allow(clippy::expect_used)]

use kondo_ics::*;

#[test]
fn dead_band_reaches_ten() {
    // Software manual v2.9 p.4 gives 0-10, and the KRS manual lists a factory
    // value of 6; the EEPROM table on p.23 says 0-5.
    let mut d = [0u8; 64];
    d[9] = 6;
    assert_eq!(Eeprom::new(d).deadband().map(DeadBand::value), Ok(6));
    assert!(DeadBand::new(10).is_ok());
    assert!(DeadBand::new(11).is_err());
}

#[test]
fn a_temperature_reading_may_be_zero_but_a_limit_may_not() {
    // p.16: readings are 0-127; the table on p.17 and the limit say 1-127.
    let read = decode_read_temperature_response(&[0x21, 0x04, 0]).expect("reading");
    assert_eq!(read.value(), 0);
    assert!(Temperature::new(0).is_err());
    assert_eq!(
        decode_write_temperature_limit_response(&[0x41, 0x04, 0]),
        Err(Error::InvalidTemperature(0))
    );
    let mut buf = [0u8; 3];
    let id = ServoId::new(1).expect("id");
    assert_eq!(
        encode_write_temperature_limit(id, read, &mut buf),
        Err(Error::InvalidTemperature(0))
    );
}

#[test]
fn id_and_user_offset_are_read_from_their_own_bytes() {
    // Manual p.23: user offset BYTE 53-54, ID BYTE 57-58. The neighbours
    // (BYTE 55-56 are factory data) hold different values.
    let mut d = [0u8; 64];
    (d[52], d[53]) = (0xF, 0xF);
    (d[54], d[55]) = (0x0, 0x2);
    (d[56], d[57]) = (0x1, 0x3);
    let eeprom = Eeprom::new(d);
    assert_eq!(eeprom.user_offset().value(), -1);
    assert_eq!(eeprom.id().map(ServoId::value), Ok(19));
}

#[test]
fn the_highest_temperature_reading_is_accepted() {
    let read = decode_read_temperature_response(&[0x21, 0x04, 127]).expect("reading");
    assert_eq!(read.value(), 127);
}
