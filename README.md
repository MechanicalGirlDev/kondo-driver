# Kondo ICS Driver

Independent Rust crates for the Kondo ICS 3.5/3.6 servo protocol, its serial
transport and command-line tool.

## Crates

- `kondo-ics`: `no_std` protocol types, encoding, and decoding.
- `kondo-ics-serial`: serial transport, reusable transaction API, and `kondo-ics-cli`.
- `kondo-ics-rs485`: former name of `kondo-ics-serial`. It only re-exports that
  crate, so existing users still build; use `kondo-ics-serial` in new code.
- `kondo-rcb`: `no_std` types, encoding, and decoding of the RCB-4 and RCB-3
  control-board protocols.
- `kondo-rcb-serial`: transport for both boards and `kondo-rcb-cli`.

The `testing` feature of `kondo-ics-serial` exposes its in-memory fake port for
downstream integration tests.

## Safety behaviour

- A reply is a value only if it answers the frame that was sent: the echo (when
  the link has one), the reply header, the sub-command and the 7-bit data bytes
  are checked. Anything else is an error. The synchronised calls and each new
  batch discard unread input first; `set_position_fast` does so after an error.
- ICS replies have no sequence number. On a link without echo, a late reply of
  the same servo that arrives after a call (or batch) has started cannot be told
  from the current one. A batch discards a leftover at the next cycle, if it has
  arrived by then. With several servos, a late reply that arrives just after the
  discard is returned as the angle even if the current reply is right behind it.
- A batch is refused as a whole when bytes are left over after all replies. A link
  that adds a byte behind every reply therefore gets no batch reading at all; use
  the single calls there.
- On a link without echo, a noise byte `0x00` in front of the reply of servo 0
  reads as an angle below 128. It is refused if the rest of the reply has
  arrived; a limp servo turned there sends the same bytes.
- Servo 0 at 115200 bps answers a position command with the command byte. With
  `skip_echo` set on a link that echoes, the echo is refused only when the reply
  behind it has already arrived. Set `skip_echo` correctly.
- `get_position` is the ICS3.6 angle read and never releases torque. For ICS3.5,
  `read_position_by_releasing_torque` (CLI: `position get --release-torque`)
  leaves the servo limp.
- A limp servo can report 0..=16383. Typed methods return `InvalidPosition`
  outside the command range; the `_raw` methods return the angle.
- Reading EEPROM returns the RAM copy (manual v2.9 p.16). Power-cycle the servo
  after any parameter write before a read-modify-write. `write_eeprom` requires
  that confirmation, refuses after RAM writes through the same port (also after
  an ID change), protects the reserved bytes, ID and baud rate, and reads the
  image back.
- **The read-back does not show that the EEPROM changed**, because it reads the
  same RAM copy. Power-cycle the servo and read the EEPROM again to verify.
- A failed EEPROM or ID write names its stage (`WriteStage`). If the write may
  have happened, the servo's state is unknown: power-cycle it and read it again.
  The library does not remember the failure and does not refuse a second attempt.
- `scan` asks every ID and returns `ScanIncomplete` if one answered with a
  garbled reply.
- ID commands are for a single connected servo.

## Reiny 0.8 integration

Keep `kondo-ics` dependency-free and usable with `no_std`; keep
`kondo-ics-serial` responsible for transport and transactions. Neither crate
declares Reiny ports, and `kondo-ics-cli` is a standalone bring-up tool.

A consuming adapter owns its `main.yaml`, compiled command/feedback types and
unit conversion. Open its named input/output ports and initialize the serial
bus before `Cloudy::ready()`. On `Cloudy::shutdown()`, complete the application's
safe-output policy before dropping the transport. Namespace identity belongs
to the deployment/module path, not the servo address. Use the transport's
`testing` feature for adapter integration tests without a physical bus.

Use published `reiny = "0.8.0"` and `reiny-build = "0.8.0"` in the adapter,
not these transport/protocol crates. Its runtime definition and schema
catalog use `version: 2`. Declare the executable, build and endpoint policies
in the adapter's own `main.yaml`: input `replay`/`buffer` and output
`qos`/`retention`. Callers reuse it through `source` and wire inputs with
`from`, without repeating child outputs.

## RCB control boards

RCB-4 uses 8E1 (115200, 625000 or 1250000 baud), RCB-3 115200 8N1. An ACK only
says that a board accepted a frame, not that a servo moved or went limp, and the
CLI says so after `free`. ROM,
EEPROM, home position, servo setting and board state writes need an explicit
confirmation in the API and `--allow-persistent-write` in the CLI. When replies
do not come back, `free --no-reply` still sends FREE: sent, not acknowledged. Neither
protocol has been run against a board by these crates; see
[the coverage table](docs/rcb-coverage.md) for what rests on interpretation.

```sh
kondo-rcb-cli --port /dev/ttyUSB0 identify
kondo-rcb-cli --port /dev/ttyUSB0 rcb4 voltage
kondo-rcb-cli --port /dev/ttyUSB1 rcb3 version
kondo-rcb-cli --port /dev/ttyUSB0 rcb4 free --no-reply --stop-rom 0 2
```

## ICS changes released together with the RCB crates

Code written against the earlier ICS drivers has to be checked:

- `get_position` never releases torque any more; it is the ICS3.6 angle read. ICS3.5
  callers use `read_position_by_releasing_torque` (CLI: `position get
  --release-torque`).
- `write_eeprom` takes an `EepromWrite` confirmation (CLI: `--confirm-power-cycled`,
  and `--allow-baud-rate-change` to change the baud rate), and
  `encode_write_eeprom` refuses a malformed image.
- Replies are checked strictly: what used to decode as a value can now be an error.
  A failed EEPROM or ID write names its stage, and `scan` returns `ScanIncomplete`
  after a garbled reply.
- The rotation mode flag is bit 4 of the flag byte.

See "Safety behaviour" above for the limits that remain.

## Build and test

Install Rust 1.97 and the platform serial-port build requirements. On Debian or
Ubuntu, install `pkg-config` and `libudev-dev`. Then run:

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo test --workspace --all-features
cargo check -p kondo-ics --no-default-features
cargo check -p kondo-rcb --no-default-features
```

## License and attribution

Licensed under Apache-2.0. Copyright 2026 nop, MechanicalGirl LLC. See
[LICENSE](LICENSE) and [NOTICE](NOTICE).
