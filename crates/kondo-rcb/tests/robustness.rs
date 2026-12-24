//! Decoders on random, truncated and corrupted input: errors, never panics, and no
//! single corrupted byte is accepted.
#![allow(clippy::unwrap_used, missing_docs)]

use kondo_rcb::rcb3::lowspeed::ReceiverFrame;
use kondo_rcb::rcb3::notify::Notification;
use kondo_rcb::rcb3::{Reply as Reply3, ReplyKind};
use kondo_rcb::rcb4::ram::{BlockTable, JumpVector, SupplyVoltage};
use kondo_rcb::rcb4::*;

/// xorshift64*, so that no dependency is needed and runs repeat.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn bytes(&mut self, max: usize) -> Vec<u8> {
        let len = self.next() as usize % (max + 1);
        (0..len).map(|_| self.next() as u8).collect()
    }
}

const KINDS: [ReplyKind; 24] = {
    use ReplyKind as K;
    [
        K::Ack,
        K::Switches,
        K::MotionTag,
        K::Frame,
        K::Home,
        K::Taught,
        K::ScenarioStep,
        K::Startup,
        K::LowVoltage,
        K::Ports,
        K::Version,
        K::Analog,
        K::AnalogReferences,
        K::Mixing,
        K::AnalogMotion,
        K::Receiver,
        K::ExtAnalogReference,
        K::RedServo,
        K::SerialServo,
        K::PdsServo,
        K::DefaultPosition,
        K::PortName,
        K::Stretch,
        K::Speed,
    ]
};

fn use_all(bytes: &[u8]) {
    let _ = Command::decode(bytes);
    if let Ok(reply) = Reply::decode(bytes) {
        for expect in [
            Expect::Ack,
            Expect::Data(1),
            Expect::Data(32),
            Expect::ResultOrAck(1),
        ] {
            let _ = reply.respond_to(reply.command, expect);
        }
    }
    for kind in KINDS {
        let _ = Reply3::decode(kind, bytes);
    }
    let _ = Notification::decode(bytes);
    if let Ok(frame) = <[u8; 8]>::try_from(bytes) {
        let _ = ReceiverFrame::decode(frame);
        let _ = JumpVector::from_bytes(frame);
    }
    let _ = BlockTable::from_ram(bytes);
    let _ = SupplyVoltage::from_ram(bytes);
}

/// A frame with a correct size byte and checksum, so that the body parsers run.
fn framed(rng: &mut Rng, command: u8) -> Vec<u8> {
    let mut body = rng.bytes(20);
    let mut frame = vec![(body.len() + 3) as u8, command];
    frame.append(&mut body);
    frame.push(kondo_rcb::checksum(&frame));
    frame
}

#[test]
fn random_input_never_panics() {
    let mut rng = Rng(0x1234_5678_9ABC_DEF1);
    for _ in 0..20_000 {
        use_all(&rng.bytes(140));
    }
    let codes = (0x00..=0x12).chain([0xFD, 0xFE]);
    let mut accepted = 0;
    for command in codes {
        for _ in 0..3_000 {
            let frame = framed(&mut rng, command);
            if let Ok(decoded) = Command::decode(&frame) {
                accepted += 1;
                let mut buf = [0u8; MAX_FRAME];
                // Unlisted words and FREE with many frames decode but do not encode.
                if let Ok(encoded) = decoded.encode(&mut buf) {
                    assert_eq!(encoded, frame);
                }
            }
        }
    }
    // Enough of the random bodies parse for the round trip to mean something.
    assert!(accepted > 300, "only {accepted} accepted");
    // Damaged real frames with the size and checksum repaired.
    for original in corpus() {
        for _ in 0..500 {
            let mut frame = original.clone();
            let n = frame.len() - 1;
            let at = 1 + rng.next() as usize % (n - 1);
            frame[at] = rng.next() as u8;
            frame[n] = kondo_rcb::checksum(&frame[..n]);
            if let Ok(decoded) = Command::decode(&frame) {
                let mut buf = [0u8; MAX_FRAME];
                // Unlisted words and FREE with many frames decode but do not encode.
                if let Ok(encoded) = decoded.encode(&mut buf) {
                    assert_eq!(encoded, frame);
                }
            }
        }
    }
    // Correct checksums for every fixed length RCB-3 reply.
    for kind in KINDS {
        for _ in 0..500 {
            let mut data: Vec<u8> = (0..kind.len()).map(|_| rng.next() as u8).collect();
            let n = data.len() - 1;
            data[n] = kondo_rcb::checksum(&data[..n]);
            let ok = Reply3::decode(kind, &data).is_ok();
            assert_eq!(ok, kind != ReplyKind::Ack || data[0] == 6);
        }
    }
}

fn corpus() -> Vec<Vec<u8>> {
    include_str!("data/project_shapes.hex")
        .lines()
        .chain(include_str!("data/rcb4baselib.hex").lines())
        .filter(|l| !l.starts_with('#') && !l.starts_with("ad_"))
        .map(|l| {
            l.rsplit(": ")
                .next()
                .unwrap()
                .split_whitespace()
                .map(|b| u8::from_str_radix(b, 16).unwrap())
                .collect()
        })
        .collect()
}

#[test]
fn truncated_extended_and_corrupted_frames_are_refused() {
    let mut rng = Rng(7);
    for frame in corpus() {
        assert!(Command::decode(&frame).is_ok());
        for n in 0..frame.len() {
            assert!(Command::decode(&frame[..n]).is_err());
            use_all(&frame[..n]);
        }
        let mut longer = frame.clone();
        longer.push(rng.next() as u8);
        assert!(Command::decode(&longer).is_err());
        for at in 0..frame.len() {
            for flip in 1..=255u8 {
                let mut bad = frame.clone();
                bad[at] ^= flip;
                assert!(Command::decode(&bad).is_err(), "{bad:02X?}");
                assert!(Reply::decode(&bad).is_err(), "{bad:02X?}");
            }
        }
    }
}
