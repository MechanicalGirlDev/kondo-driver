//! `Eeprom` setters must touch only the bytes of the parameter they set (manual p.23-25).
#![allow(clippy::expect_used, clippy::indexing_slicing)]

use kondo_ics::*;

/// A 64-byte image in which every byte is distinct and has a non-zero upper
/// half, so a setter that rewrites any byte it does not own is detected.
fn image() -> [u8; 64] {
    let mut d = [0u8; 64];
    for (byte, v) in d.iter_mut().zip(0xA0u8..) {
        *byte = v;
    }
    d
}

/// Zero-based indices of the manual's "do not modify" bytes and the ID bytes:
/// BYTE 1-2, 25-26, 33-50, 55-56 and 57-58.
fn is_protected(i: usize) -> bool {
    matches!(i, 0..=1 | 24..=25 | 32..=49 | 54..=57)
}

/// Asserts that `after` is `image()` with exactly `expected` written at `start`.
fn assert_only(after: Eeprom, start: usize, expected: &[u8]) {
    let before = image();
    let end = start + expected.len();
    for (i, (&old, &new)) in before.iter().zip(after.as_bytes()).enumerate() {
        if (start..end).contains(&i) {
            assert!(!is_protected(i), "BYTE {} is protected", i + 1);
            assert_eq!(new, expected[i - start], "BYTE {}", i + 1);
        } else {
            assert_eq!(new, old, "BYTE {} changed", i + 1);
        }
    }
}

fn base() -> Eeprom {
    Eeprom::new(image())
}

#[test]
fn stretch_setters_store_twice_the_logical_value() {
    let s = Stretch::new(127).expect("stretch");
    let e = base().with_stretch(s);
    assert_only(e, 2, &[0xF, 0xE]);
    assert_eq!(e.stretch(), Ok(s));

    let e = base().with_stretch1(s);
    assert_only(e, 58, &[0xF, 0xE]);
    assert_eq!(e.stretch1(), Ok(s));

    let e = base().with_stretch2(s);
    assert_only(e, 60, &[0xF, 0xE]);
    assert_eq!(e.stretch2(), Ok(s));

    let min = Stretch::new(1).expect("stretch");
    let e = base().with_stretch3(min);
    assert_only(e, 62, &[0x0, 0x2]);
    assert_eq!(e.stretch3(), Ok(min));
}

#[test]
fn single_byte_setters_write_their_nibble_pair() {
    let speed = Speed::new(0x5B).expect("speed");
    let e = base().with_speed(speed);
    assert_only(e, 4, &[0x5, 0xB]);
    assert_eq!(e.speed(), Ok(speed));

    let punch = Punch::new(10).expect("punch");
    let e = base().with_punch(punch);
    assert_only(e, 6, &[0x0, 0xA]);
    assert_eq!(e.punch(), Ok(punch));

    let deadband = DeadBand::new(5).expect("deadband");
    let e = base().with_deadband(deadband);
    assert_only(e, 8, &[0x0, 0x5]);
    assert_eq!(e.deadband(), Ok(deadband));

    let damping = Damping::new(0xC3).expect("damping");
    let e = base().with_damping(damping);
    assert_only(e, 10, &[0xC, 0x3]);
    assert_eq!(e.damping(), Ok(damping));

    let protection = Protection::new(250).expect("protection");
    let e = base().with_protection(protection);
    assert_only(e, 12, &[0xF, 0xA]);
    assert_eq!(e.protection(), Ok(protection));

    let e = base().with_baud_rate(BaudRate::Bps115200);
    assert_only(e, 26, &[0x0, 0xA]);
    assert_eq!(e.baud_rate(), Some(BaudRate::Bps115200));

    let temperature = Temperature::new(80).expect("temperature");
    let e = base().with_temperature_limit(temperature);
    assert_only(e, 28, &[0x5, 0x0]);
    assert_eq!(e.temperature_limit(), Ok(temperature));

    let current = CurrentLimit::new(63).expect("current");
    let e = base().with_current_limit(current);
    assert_only(e, 30, &[0x3, 0xF]);
    assert_eq!(e.current_limit(), Ok(current));

    let response = Response::new(5).expect("response");
    let e = base().with_response(response);
    assert_only(e, 50, &[0x0, 0x5]);
    assert_eq!(e.response(), Ok(response));

    let offset = UserOffset::new(-127).expect("offset");
    let e = base().with_user_offset(offset);
    assert_only(e, 52, &[0x8, 0x1]);
    assert_eq!(e.user_offset(), offset);
}

#[test]
fn limiter_setter_writes_eight_nibbles() {
    let limiter = Limiter::new(11500, 3500).expect("limiter");
    let e = base().with_limiter(limiter).expect("set");
    assert_only(e, 16, &[0x2, 0xC, 0xE, 0xC, 0x0, 0xD, 0xA, 0xC]);
    assert_eq!(e.limiter(), Ok(limiter));
}

#[test]
fn limiter_setter_rejects_a_hand_built_out_of_range_value() {
    let bad = Limiter {
        forward: 0,
        reverse: 0,
    };
    assert_eq!(base().with_limiter(bad), Err(Error::InvalidParameter));
}

/// Image whose flag byte is `flags`.
fn with_flag_byte(flags: u8) -> Eeprom {
    let mut d = image();
    d[14] = flags >> 4;
    d[15] = flags & 0x0F;
    Eeprom::new(d)
}

#[test]
fn flags_setter_changes_only_the_flag_bytes() {
    let flags = Flags::new()
        .with_reverse(true)
        .with_pwminh(true)
        .with_rotation_mode(true)
        .with_slave(true);
    let e = base().with_flags(flags);
    for (i, (&old, &new)) in image().iter().zip(e.as_bytes()).enumerate() {
        if !(14..=15).contains(&i) {
            assert_eq!(new, old, "BYTE {} changed", i + 1);
        }
    }
    assert!(e.flags().is_reverse() && e.flags().is_pwminh());
    assert!(e.flags().is_rotation_mode() && e.flags().is_slave());
}

#[test]
fn flags_setter_forces_the_fixed_bit() {
    let e = with_flag_byte(0).with_flags(Flags::from_u8(0));
    assert_eq!(e.flags().as_u8(), 0b0000_0100);
}

#[test]
fn flags_setter_keeps_the_read_only_and_unused_bits_of_the_image() {
    // FREE (bit1) and the "no data" bits (5, 6) come from the image,
    // whatever the argument says.
    let set = with_flag_byte(0b0110_0110).with_flags(Flags::from_u8(0));
    assert_eq!(set.flags().as_u8(), 0b0110_0110);

    let clear = with_flag_byte(0b0000_0100).with_flags(Flags::from_u8(0xFF));
    assert_eq!(clear.flags().as_u8(), 0b1001_1101);
}

#[test]
fn flags_round_trip_from_a_read_value_is_lossless() {
    let e = with_flag_byte(0b1001_0110);
    let written = e.with_flags(e.flags().with_reverse(true));
    assert_eq!(written.flags().as_u8(), 0b1001_0111);
}

#[test]
fn chained_setters_leave_protected_bytes_and_id_untouched() {
    let stretch = Stretch::new(30).expect("stretch");
    let e = base()
        .with_stretch(stretch)
        .with_speed(Speed::new(127).expect("speed"))
        .with_punch(Punch::new(1).expect("punch"))
        .with_deadband(DeadBand::new(2).expect("deadband"))
        .with_damping(Damping::new(40).expect("damping"))
        .with_protection(Protection::new(250).expect("protection"))
        .with_flags(Flags::new())
        .with_limiter(Limiter::new(8000, 7500).expect("limiter"))
        .expect("set")
        .with_baud_rate(BaudRate::Bps1250000)
        .with_temperature_limit(Temperature::new(80).expect("temperature"))
        .with_current_limit(CurrentLimit::new(63).expect("current"))
        .with_response(Response::new(3).expect("response"))
        .with_user_offset(UserOffset::new(0).expect("offset"))
        .with_stretch1(stretch)
        .with_stretch2(stretch)
        .with_stretch3(stretch);
    for (i, (&old, &new)) in image().iter().zip(e.as_bytes()).enumerate() {
        if is_protected(i) {
            assert_eq!(new, old, "BYTE {} changed", i + 1);
        }
    }
}
