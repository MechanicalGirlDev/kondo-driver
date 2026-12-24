//! An EEPROM frame is only built from an image with the documented structure
//! (manual v2.9 p.23): 0x5A in bytes 1-2 and one nibble per byte.
#![allow(clippy::expect_used)]

use kondo_ics::*;

fn image() -> [u8; 64] {
    let mut d = [0u8; 64];
    d[0] = 0x5;
    d[1] = 0xA;
    d[28] = 0x5; // temperature limit 80
    d
}

fn encode(d: [u8; 64]) -> Result<usize> {
    let mut buf = [0u8; 66];
    encode_write_eeprom(ServoId::new(1)?, &Eeprom::new(d), &mut buf)
}

#[test]
fn a_well_formed_image_is_encoded() {
    assert_eq!(encode(image()), Ok(66));
}

#[test]
fn an_image_without_the_backup_character_is_refused() {
    for (index, byte) in [(0, 0x0), (0, 0x6), (1, 0x0), (1, 0xB)] {
        let mut d = image();
        d[index] = byte;
        assert_eq!(encode(d), Err(Error::InvalidParameter));
    }
    assert_eq!(encode([0; 64]), Err(Error::InvalidParameter));
}

#[test]
fn every_byte_must_be_a_nibble() {
    for index in 0..64 {
        let mut d = image();
        d[index] |= 0x10;
        assert_eq!(
            encode(d),
            Err(Error::InvalidParameter),
            "byte {}",
            index + 1
        );
    }
}

#[test]
fn a_zero_temperature_limit_is_refused() {
    let mut d = image();
    d[28] = 0;
    assert_eq!(encode(d), Err(Error::InvalidParameter));
}
