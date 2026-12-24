# RCB-4 / RCB-3 coverage

Nothing here has been run against a board by these crates. "Tested" means against
bytes copied or derived by hand from the documents, a fake port and a PTY.

Documents (Kondo copyright, not in this repository):

| Short | Document |
| --- | --- |
| cmd | RCB-4 command reference, 2025-03-03 |
| fw | RCB-4 firmware reference |
| prog | RCB-4 programming (HeartToHeart4 ROM layout) |
| r3 | RCB-3/RCB-3J command reference Ver1.0, 2006-07-15 (page images; the text layer is garbled) |
| sw | RCB-3 HeartToHeart3 software manual, from kondo-robot.com |

Golden column: **printed** = the document prints these bytes; **derived** = bytes
written out by hand from the field diagram, checksum added by hand. Tests are in
`crates/kondo-rcb/tests` (`g4` = `golden_rcb4.rs`, `g3` = `golden_rcb3.rs`,
`b` = `boundaries.rs`, `v` = `vectors.rs`) and `crates/kondo-rcb-serial/tests`
(`t` = `transaction.rs`, `lim` = `limits.rs`, `beh` = `behaviour.rs`, `send` = `send.rs`, `cli` =
`cli_board.rs`).

## RCB-4 commands

Functions are variants of `rcb4::Command`, sent with `Rcb4::execute` or
`execute_confirmed`; the client method is named where one exists.

| cmd page | Code | Command | Function | Test | Golden | Also checked against |
| --- | --- | --- | --- | --- | --- | --- |
| 2-3 | 00 | MOV, 4 destinations x 4 sources | `Mov`; `ram::read`, `ram::write` | g4 `mov_all_sixteen_combinations`, `printed_frames_of_the_programming_manual` | derived; timer MOV printed (prog p.13) | Rcb4BaseLib (RAM/ICS/literal/COM) |
| 4-5 | 01 | AND | `Logic{And}` | g4 `and_or_xor` | derived | |
| 4-5 | 02 | OR | `Logic{Or}` | g4 `and_or_xor` | derived | |
| 4-5 | 03 | XOR | `Logic{Xor}` | g4 `and_or_xor` | derived | |
| 6-7 | 04 | NOT | `Not` | g4 `not` | derived | |
| 8-9 | 05 | SHIFT | `Shift` | g4 `shift` | derived | |
| 10-12 | 06 | ADD | `Arith{Add}` | g4 `add_mul_div_mod` | derived | |
| 10-12 | 07 | SUB | `Arith{Sub}` | g4 `printed_frames_of_the_programming_manual` | printed (prog p.13) | |
| 10-12 | 08 | MUL | `Arith{Mul}` | g4 `add_mul_div_mod` | derived | |
| 10-12 | 09 | DIV | `Arith{Div}` | g4 `add_mul_div_mod` | derived | |
| 10-12 | 0A | MOD | `Arith{Mod}` | g4 `add_mul_div_mod` | derived | |
| 13 | 0B | JUMP | `Jump` | g4 `jump_call_return`, `jump_conditions_one_flag_at_a_time`, printed frames | printed (prog p.13) and derived | |
| 13 | 0C | CALL | `Call` | g4 `jump_call_return`, v | derived | Rcb4BaseLib |
| 14 | 0D | RETURN | `Return` | g4 `jump_call_return` | derived | project frame |
| 15 | 0E | ICS exchange, **"must not be used"** | `IcsExchangeForbidden` (needs confirmation; no client method) | g4 `ics_exchange`, b | derived | |
| 16 | 0F | Single servo | `SingleServo`; `Rcb4::set_servo` | g4 `single_servo`, v | derived | Rcb4BaseLib |
| 17-19 | 10 | Constant frame servos | `ConstFrameServo`; `set_servos`, `free`, `hold_measured`, `send_free` | g4 `const_frame_servo`, v, t, send | derived | Rcb4BaseLib; synthetic frames (`project_shapes.hex`) only check decoding, they are no outside source |
| 20-22 | 11 | Individual frame servos | `IndividualFrameServo` | g4 `individual_frame_servo` | derived | |
| 23-25 | 12 | Stretch / speed | `SetServoParam`; `set_servo_param` | g4 `stretch_and_speed`, v | derived | Rcb4BaseLib |
| 26 | FD | Version | `Version`; `version` | g4 `version_and_acknowledge`, t | derived | |
| 27 | FE | Acknowledge, 3 and 4 byte forms | `Acknowledge`; `ping` | g4 `version_and_acknowledge`, v | `04 FE 06 08` printed | Rcb4BaseLib |
| 3, 26, 27 | | Replies ACK / NAK / data | `Reply`, `Response` | g4 `replies`, t | derived | |

## RCB-4 registers, ROM and sequences

| Page | Item | Function | Test |
| --- | --- | --- | --- |
| fw 3 | RAM map addresses | `rcb4::ram` constants | b |
| fw 5-6 | System register, COM and ICS baud, frame period | `SystemRegister`; `Rcb4::system_register` | b `system_register_and_motion_call` |
| fw 9 | COM: 8E1, 150 us between bytes, 128 bytes | `Rcb4::open`; frames leave in one write | b `the_128_byte_limit`, pty |
| fw 11 | AD0..AD10 value and reference; supply voltage | `ad_value_address`, `SupplyVoltage`; `supply_voltage` | b `supply_voltage_fw_p11`, g4 `supply_voltage_read`, v |
| fw 10 | PIO | `pio_bits`, PIO constants | b `registers` |
| fw 12 | Timers 0-3 | `Timer` | b `registers` |
| fw 13-15 | Jump vector | `JumpVector` | b `jump_vector_example_of_fw_p15` |
| fw 3-4, 16-19 | ICS assignment table, 20 byte servo block, mixing | `BlockTable`, `ServoBlock`, `Mixing` | b `servo_block_layout_fw_p16`, `position_reads_respect_the_reply_limit` |
| fw 16-17 | Measured and output positions of many servos | `BlockTable::next_read`, `ServoReading`; `block_table`, `read_positions` | t `rcb4_positions_are_read_from_the_assignment_table` |
| prog 7-27 | ROM layout: motions, startup, main loop, servo and A/D images, title | `rom::Layout`, `rom` constants | b |
| prog 28 | Motion call: suspend, reset counter, CALL, resume | `rom::suspend`, `resume`, `Layout::play_motion`; `play_motion` | b, t `rcb4_motion_call_sequence` |
| cmd 4-5, fw 5-6 | Stop the ROM program without reading (`AND` of RAM 0x0000 with `F5`) | `rom::stop_rom_program`; `send_stop_rom_program` | send |

The ROM layout is addresses only: there is no parser or writer of motion data.

## RCB-3 commands

Variants of `rcb3::Command` (table r3 p.6-7), sent with `Rcb3::execute` or
`execute_confirmed`. All goldens are **derived** (r3 prints layouts, not frames)
and in g3. No source outside the documents checks RCB-3 bytes. An older C#
experiment frames #7 and #22 the same way, but is marked unchecked there.

| No. | Code | r3 page | Function | Test (g3) |
| --- | --- | --- | --- | --- |
| 1 | F2 | 14 | `SetSwitches` | `switches_01_02_p14` |
| 2 | F1 | 14 | `GetSwitches` | `switches_01_02_p14` |
| 3 | F6 | 18 | `SetMotionTag` | `motion_tag_03_04_p18` |
| 4 | F5 | 18 | `GetMotionTag` | `motion_tag_03_04_p18` |
| 5 | F4 | 19 | `Play`; `Rcb3::play` | `play_and_stop_05_06_p19` |
| 6 | F3 | 19 | `Stop`; `Rcb3::stop` | `play_and_stop_05_06_p19` |
| 7 | FE | 20 | `MovePort`; `move_port` | `parameters_07_08_09_p20` |
| 8 | FD | 20 | `SetFrame`; `move_ports`, `free` | `parameters_07_08_09_p20` |
| 9 | FC | 20 | `GetFrame` | `parameters_07_08_09_p20` |
| 10 | FB | 21 | `SetPortHome` | `home_10_11_12_p21` |
| 11 | FA | 21 | `SetHome` | `home_10_11_12_p21` |
| 12 | F9 | 21 | `GetHome` | `home_10_11_12_p21` |
| 13 | F0 | 22 | `ReadTaught`; `taught_positions` | `teaching_13_p22` |
| 14 | F8 | 23 | `SetScenarioStep` | `scenario_14_15_p23` |
| 15 | F7 | 23 | `GetScenarioStep` | `scenario_14_15_p23` |
| 16 | EF | 24 | `SetStartup` | `startup_and_low_voltage_16_to_19_p24_p25` |
| 17 | EE | 24 | `GetStartup` | same |
| 18 | EC | 25 | `SetLowVoltage` | same |
| 19 | EB | 25 | `GetLowVoltage` | same |
| 20 | EA | 26 | `SetSerialPorts` | `serial_ports_version_analog_20_to_23_p26_to_p28` |
| 21 | E9 | 26 | `GetSerialPorts` | same |
| 22 | FF | 27 | `Version`; `version` | same |
| 23 | E8 | 28 | `ReadAnalog` | same |
| 24 | E7 | 29 | `SetAnalogReference` | `analog_references_24_25_26_p29` |
| 25 | E6 | 29 | `SetAnalogReferences` | same |
| 26 | E5 | 29 | `GetAnalogReferences` | same |
| 27 | E4 | 30 | `SetMixing` | `mixing_27_28_p30` |
| 28 | E3 | 30 | `GetMixing` | `mixing_27_28_p30` |
| 29 | E2 | 13 | `SetAnalogMotion` | `analog_motion_29_30_p13` |
| 30 | E1 | 13 | `GetAnalogMotion` | `analog_motion_29_30_p13` |
| 31 | ED | 32 | `ReadReceiver` | `receiver_31_50_p32` |
| 32 | E0 | 34 | `SetExtAnalogReference` | `receiver_reference_32_33_p34` |
| 33 | DF | 34 | `GetExtAnalogReference` | same |
| 34 | DD | 35 | `SetIcsPorts` | `ics_ports_34_35_p35` |
| 35 | DC | 35 | `GetIcsPorts` | same |
| 36 | DB | 36 | `SetRedServo` | `red_servo_36_37_p36` |
| 37 | DA | 36 | `GetRedServo` | same |
| 38 | D9 | 37 | `SetSerialServo` | `serial_servo_38_39_p37` |
| 39 | D8 | 37 | `GetSerialServo` | same |
| 40 | D7 | 38 | `SetPdsServo` | `pds_40_to_43_p38_p39` |
| 41 | D6 | 38 | `GetPdsServo` | same |
| 42 | D5 | 39 | `SetPdsPorts` | same |
| 43 | D4 | 39 | `GetPdsPorts` | same |
| 44 | D2 | 40 | `GetDefaultPosition` | `default_position_44_45_p40` |
| 45 | D3 | 40 | `SetDefaultPosition` | same |
| 46 | D0 | 41 | `GetPortName` | `port_name_46_47_p41` |
| 47 | D1 | 41 | `SetPortName` | same |
| 48 | CF | 42 | `GetStretch` | `stretch_speed_48_49_p42` |
| 49 | CE | 42 | `GetSpeed` | same |
| 50 | DE | 32 | `SetReceiver` | `receiver_31_50_p32` |

| r3 page | Item | Function | Test |
| --- | --- | --- | --- |
| 8 | Handshake `0D` | `HANDSHAKE`; the client | t `rcb3_command_is_not_sent_without_the_handshake_answer` |
| 9 | Options byte: ACK, EEPROM, force | `Options` | g3, b `rcb3_hazards_and_ranges` |
| 10-12 | Motion parameters and mixing byte | `Param`, `Mix` | b `rcb3_parameter_values_of_p10_to_p12`, `rcb3_parameter_ranges`, unit test `every_parameter_word_has_one_meaning` |
| 13-42 | Reply layouts | `Reply`, `ReplyKind` | g3 `every_reply_layout` |
| 15-17 | Frames the board sends by itself (FE, FF, FD) | `notify::Notification`; `poll_notifications` | g3 `notifications_p15_p16_p17`, `notification_checksum_has_bit_7_cleared`, t |
| 33 | Low speed serial frame from a receiver | `lowspeed::ReceiverFrame` | g3 `low_speed_serial_p33` |

## Positions and teaching on the RCB-3

r3 p.22 says command #13 returns each port's servo angle and does not say which
servo types can. sw p.41 requires Kondo "Red Version" servos for teaching and says
servos without the function cannot be used; FREE (sw p.12) is likewise described
as working only on Kondo robot servos. A generic PWM servo therefore has no
position to report and may stay powered after FREE. The reply still carries a word
for every port, so `TaughtPositions::position(port, teach_capable)` gives a value
only for ports the caller declares capable (`NotCapable` / `Invalid` otherwise).
The RCB-3 has no HOLD value; `stop` is command #6, not a torque setting.

## RCB-3HV

No RCB-3HV command reference was found (kondo-robot.com product and FAQ pages
searched). The crates follow r3. Not documented for the HV board: whether all 50
commands and reply lengths are the same, the version string, how servo types are
set (Red, serial, PDS commands #34-#43), parameter ranges, FREE and teaching with
PWM servos, the voltage scale of AD0, and behaviour below its rated supply. The
product page rates the HV version 9-12 V: check that the board matches its
supply.

## Identification when the two USB ports may be swapped

`identify` makes four probes within its timeout: `03 FD 00` (RCB-4 version, 8E1
at 115200) with a quarter of it, then `0D` (8N1) with `FF FF` only if `0D` came
back, with half, then `03 FD 00` at 625000 and 1250000 with an eighth each. None
of these writes anything. The CLI runs it before an RCB-3 command that acts; an
RCB-4 command needs the version reply first and never sends `0D`. The following is
reasoning from UART framing, **not** documented by Kondo, and must be measured:

| Sent | Received by | Expected |
| --- | --- | --- |
| `03 FD 00` 8E1 | RCB-3 (8N1) | Same data bits; the parity bit sits where the stop bit is expected, so `03` and `00` (parity 0) are framing errors. No byte is `0D`, so an idle board ignores them. What it does on framing errors is not documented. |
| `0D` 8N1 | RCB-4 (8E1) | `0D` has three ones, so the idle line reads as a correct parity bit: a clean size byte of 13. The rest never comes; the 150 us timeout (fw p.9) should drop it. |
| `03 FD 00` | RCB-3 that already took a `0D` and waits for a command | Not documented. `FD` is command #8 (54 bytes), so power cycle if unsure. |
| `0D`, `FF FF` | RCB-4 set to 625000 or 1250000 | Noise to it, dropped by size, checksum or the 150 us timeout; its own baud rate is probed afterwards. |
| `03 FD 00` at 625000 or 1250000 | RCB-3 | Not documented. These come last, when no RCB-3 answered. |

## Which late replies can be told apart

| Reply | Distinguishable from the next request's reply | Handling |
| --- | --- | --- |
| RCB-4 of another command code | yes (code) | still latched |
| RCB-4 data of the same code, other length | yes (size) | latched |
| RCB-4 same code and length (two reads, two ACKs of one command) | **no** | latched; `recover` waits for silence and probes with another command code |
| RCB-3 ACK | **no**, all ACKs are `06` | latched; `recover` |
| RCB-3 data replies | **no**, no code or length; a length mismatch usually breaks the checksum | latched; `recover` |
| RCB-3 notifications | by their first byte, except before replies that may start `FD`-`FF` | queued |

Every timeout or bad frame latches the client until `recover` succeeds. A NAK does
not. A new client drains and probes before its first exchange, because the latch
of an earlier client on the same port is lost; bytes waiting before a request, or
left after a reply, cause the same or an error. Not detectable:

- a reply that arrives later than one timeout of silence (a quarter of it for the
  probe inside a first call), then reads like the next one of its kind;
- a second copy of a reply that arrives after the next request has gone out and
  before its own reply;
- on the RCB-3, a second ACK in the place of any later ACK in that window.

## Deadlines

`timeout` is the total for one call, however the bytes arrive; calls that exchange
several frames (`read_positions`, `hold_measured`, `play_motion`) share it.
Outside it:

- the probe of a new client, or after input nobody asked for before a call: up to
  two timeouts of its own, so that it cannot shorten the reply time of a command;
- an RCB-3 command that acts whose handshake answer came late: its ACK is waited
  for at least half a timeout.

On the RCB-4, a step of a shared deadline that moves or writes is not sent with
less than half a timeout left (`TooLate`). For a command that moves or writes,
`ResultUnknown` means it went out and its fate is unknown. `recover` takes at most
four timeouts. Writes are not flushed, because a flush waits without bound.

## FREE and stopping when nothing comes back

`send_free`, `send_stop_rom_program`, `send_stop_and_free` (RCB-3: `send_stop`)
read nothing, work in the desynchronised state, and report `Sent`: **sent, not
acknowledged**. Each frame goes out three times; queued output is discarded first.
Every write has its own 100 ms, whatever the timeout is, and all are attempted
before a failure is reported (`SendIncomplete`).

| Board | Half a command from an interrupted write | Evidence |
| --- | --- | --- |
| RCB-4 | A command ends when 150 us pass between bytes (fw p.9, text and flow chart: after the timeout the checksum is tested, then NAK or execution, then reception starts again). A 20 ms pause before each frame covers that and 128 bytes (12 ms at 115200) still in a USB adapter. | send `free_reaches_a_board_that_holds_half_a_command`: a model that frames on a pause; a PTY cannot resolve 150 us |
| RCB-3 | **No timeout is documented** (p.8). The waiting command takes the first bytes; it may then execute with them as its data. A round of FREE is 55 bytes with its handshake (stop and FREE: 62), more than the longest command (54), so a later copy starts clean. **`send_stop` alone is only 3 x 7 = 21 bytes**: a half received long command swallows them all and the stop has no effect. Use `send_stop_and_free` or `send_free`. Zero padding is not used: the documents do not say what the board does with it, and it would complete the unfinished command with zeros. | reasoning only; measure |

FREE needs ICS output on (system register bit 0); neither path changes it. A
running ROM program or motion can overwrite FREE: stop first.

## Contradictions and interpretation

Every row is a choice made here that the documents do not settle. Measure or ask.

| # | Where | Problem | Choice |
| --- | --- | --- | --- |
| 1 | cmd p.3, p.26 | Data replies print size `04h` | size = whole frame (Rcb4BaseLib; an earlier run on a board: 2 data bytes gave 5) |
| 2 | fw p.16 vs fw p.3, prog p.2 | p.16 draws the assignment table at 0x0042 (ICS0) to 0x0088 (ICS35); p.3 puts timer 3 at 0x0042 and the table at 0x0044 | 0x0044 (two sources against one); raw writes from 0x0042 need confirmation. **Decide on the board before any position read or hold**: `rcb4 read-ram 0x42 74` (`read_ram(0x0042, 74)`). If p.16 is right, the first word is a servo block address and every servo read here is off by one |
| 3 | cmd p.15 | 0x0E checksum "up to 16 bytes before the end" | 1 byte, as every other command |
| 4 | cmd p.13 | Carry compare bit reads "1: ON 1: OFF" | 1 on, 0 off |
| 5 | fw p.15 | Example byte `BD` explained as "C=0, Z=0" | follow the bit diagram (zero condition is 1) |
| 6 | cmd p.16 | Frame period example "1.5 ms x 100 = 1500 ms" | frame = 10-25 ms from the system register |
| 7 | cmd p.16 | Position range printed `0000h-FFFFh` next to 3500-11500 | 3500-11500, else an error |
| 8 | fw p.17, Rcb4BaseLib | FREE `8000`; `7FFF` is HOLD in the library, FREE (+32767) in fw | needs `HoldMayFree`; holding is `hold_measured`; `output_is_free` is `8000` only; FREE and `7FFF` only with 1 frame |
| 9 | cmd p.5-11 | Logic/arithmetic replies show result data even for non-COM destinations | accept data or ACK |
| 10 | cmd p.3 | A one byte reply `15` equals NAK | `read_ram` reads two bytes |
| 11 | fw p.11 vs Rcb4BaseLib | Voltage scale 25 or 24.5 | 25 / 1024, reference added back |
| 12 | fw p.18 | Mixing gain bit layout unclear | bit 7 sign |
| 13 | fw p.12 | Timer 3 stop bit numbering | bit 15 |
| 14 | prog p.28 | Versions before 2.0 have no main loop address | `play_motion` is an error for 1.3 |
| 15 | cmd p.26 | Version request and reply | 32 bytes of data |
| 16 | r3 all | Checksum never defined | low byte of the sum, command included, without the `0D` |
| 17 | r3 p.29, p.30 | #28 printed with code `E5`, which is #26 | `E3`; **unverified** |
| 18 | r3 p.6 | Some writes show no RAM/EEPROM choice (servo settings, port names) | treated as stored; need confirmation |
| 19 | r3 p.20 | #8 to RAM moves at once? | yes (`move_ports`, `free`) |
| 20 | r3 | No NAK defined | any other byte is an error |
| 21 | r3 p.10 | Upper angle offset printed +16384 | words 1-32767, offsets -16383 to 16383 |
| 22 | r3 p.15-17 | Notification checksum coverage | all preceding bytes, bit 7 cleared |
| 23 | r3 p.33 | "7 byte" but eight drawn; "6 bit" in 7 bit fields | 8 bytes, 7 bits |
| 24 | r3 p.18 | Motion tag name encoding | raw 32 bytes |
| 25 | r3 p.37 | P1, P2, N1, N2 meaning | raw words |
| 26 | prog p.4-6, fw p.11, p.16 | Which RAM a raw write can use to move something | only PIO and timers 0-2 (0x38-0x41) are free; A/D references, timer 3 (row 2), jump table (0x357-0x456), variables and the rest need confirmation |
| 27 | r3 p.15-17, p.20-42 | Data replies can start with `FD`-`FF` like a notification | by the expected length: a notification is one only if more follows within 20 ms (at most a quarter of the timeout) and its own checksum fits; #23 is the exception: its first byte (supply, high byte) is taken to be below `FD`. If both "reply, then a notification" and "a notification first" fit (#15 answering 254), the call fails (`Stray`) |
| 28 | cmd p.13-14 | JUMP, CALL and RETURN move the program counter | need confirmation; `play_motion` builds its own CALL from a motion number |
| 29 | fw p.16-19 | Holding by sending the measured value | refused with ICS output off (system bit 0; that the value is then not refreshed is assumed) and with a mixing gain other than 0 (the output is shifted by it) |
