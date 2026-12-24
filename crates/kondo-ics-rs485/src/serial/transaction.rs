//! ICS transaction processing

use crate::error::{CliError, Result, WriteStage};
use crate::serial::IcsSerialPort;
use crate::serial::eeprom::{self, EepromWrite};
use core::time::Duration;
use kondo_ics::{
    Current, CurrentLimit, Eeprom, Position, ServoId, Speed, Stretch, SubCommand, Temperature,
    decode_generic_read_response, decode_generic_write_response, decode_position_response_raw,
    decode_read_current_response, decode_read_eeprom_response, decode_read_id_response,
    decode_read_speed_response, decode_read_stretch_response, decode_read_temperature_response,
    decode_read_touch_response_raw, decode_write_current_limit_response,
    decode_write_eeprom_response, decode_write_id_response, decode_write_speed_response,
    decode_write_stretch_response, decode_write_temperature_limit_response, encode_generic_read,
    encode_generic_write, encode_position, encode_read, encode_read_id, encode_write_current_limit,
    encode_write_eeprom, encode_write_id, encode_write_speed, encode_write_stretch,
    encode_write_temperature_limit,
};
use std::thread::sleep;

/// Maximum ICS packet size
///
/// Covers the maximum length of a generic command write: 4 + 2×127 = 258 bytes
/// (also includes the 66-byte EEPROM write).
const MAX_PACKET_SIZE: usize = 260;
/// Least time allowed for an ID reply.
const ID_TIMEOUT: Duration = Duration::from_millis(600);
/// Silence required after the one-byte ID reply.
const ID_QUIET: Duration = Duration::from_millis(10);

/// ICS communication transaction handler
#[derive(Debug)]
pub struct IcsTransaction<'a> {
    port: &'a mut IcsSerialPort,
    /// Whether to skip the echo back
    skip_echo: bool,
    /// Delay after transmission (microseconds)
    post_flush_delay_us: u64,
    /// Verbose logging
    verbose: bool,
}

impl<'a> IcsTransaction<'a> {
    /// Create a new transaction
    pub fn new(port: &'a mut IcsSerialPort) -> Self {
        Self {
            port,
            skip_echo: false,
            post_flush_delay_us: 0,
            verbose: false,
        }
    }

    /// Set whether to skip the echo back
    pub fn set_skip_echo(&mut self, skip: bool) {
        self.skip_echo = skip;
    }

    /// Set the delay after transmission (microseconds)
    pub fn set_post_flush_delay_us(&mut self, delay_us: u64) {
        self.post_flush_delay_us = delay_us;
    }

    /// Configure verbose logging
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }

    /// Get the current timeout
    #[allow(dead_code)]
    pub fn timeout(&self) -> Duration {
        self.port.timeout()
    }

    /// Set the timeout
    #[allow(dead_code)]
    pub fn set_timeout(&mut self, timeout: Duration) -> Result<()> {
        self.port.set_timeout(timeout)
    }

    /// Map `read_exact` timeouts to [`CliError::Timeout`].
    ///
    /// "No response" is itself the branching condition for ping / scan / ICS3.6 detection, so returning the raw
    /// `io::ErrorKind::TimedOut` makes it impossible for the caller to distinguish.
    fn read_or_timeout(&mut self, buf: &mut [u8]) -> Result<()> {
        self.port.read_exact(buf).map_err(|e| {
            if IcsSerialPort::is_timeout_error(&e) {
                CliError::Timeout
            } else {
                e
            }
        })
    }

    /// Send a command and receive a response
    ///
    /// `rx_buf` is filled completely or an error is returned. The reply is
    /// accepted only if it is the reply to this command:
    ///
    /// - the echo (when the link has one) equals the bytes sent,
    /// - the header is the command header with its MSB cleared,
    /// - every following byte is 7-bit,
    /// - the sub-command (and address and count of generic commands) is repeated.
    ///
    /// No bytes are skipped in search of a header: after an error the rest of the
    /// stream is discarded by the next transaction.
    fn execute(&mut self, tx_buf: &[u8], rx_buf: &mut [u8]) -> Result<()> {
        // Clear the buffer (ensure no data from the previous transaction remains)
        self.port.drain_input_buffer()?;

        // Send
        self.port.write(tx_buf)?;
        self.port.flush()?;

        let result = self.receive(tx_buf, rx_buf);
        if result.is_err() {
            self.port.mark_stale();
        }
        result
    }

    /// Read our own frame back and compare it with what was sent.
    fn expect_echo(&mut self, sent: &[u8]) -> Result<()> {
        let mut echo = [0u8; MAX_PACKET_SIZE];
        self.read_or_timeout(&mut echo[..sent.len()])?;
        check_echo(sent, &echo[..sent.len()])
    }

    /// Servo 0 at 115200 bps replies with the command byte itself, so on a link
    /// that echoes although `skip_echo` is set, our own frame would pass as its
    /// reply. A frame identical to ours with more bytes behind it is that echo.
    ///
    /// Only bytes already received are seen; an echo whose following reply has
    /// not arrived yet cannot be told from the servo sitting at the commanded
    /// angle. Set `skip_echo` correctly for servo 0 at 115200 bps.
    fn refuse_unannounced_echo(&mut self, sent: &[u8], reply: &[u8]) -> Result<()> {
        // The header of `reply` may already be normalised, so compare the rest.
        if reply[1..] == sent[1..]
            && self.port.is_legacy_position(sent[0])
            && self.port.has_pending()?
        {
            return Err(CliError::UnexpectedResponse(
                "the link echoes although skip_echo is set".into(),
            ));
        }
        Ok(())
    }

    fn receive(&mut self, tx_buf: &[u8], rx_buf: &mut [u8]) -> Result<()> {
        if !self.skip_echo {
            self.expect_echo(tx_buf)?;
        } else if self.post_flush_delay_us > 0 {
            // When skipping the echo, wait until the full response is buffered
            sleep(Duration::from_micros(self.post_flush_delay_us));
        }

        let mut header = [0u8; 1];
        self.read_or_timeout(&mut header)?;
        // The link echoes although the caller said it would not. A complete,
        // exact copy of our frame cannot be mistaken for anything else, so it is
        // stepped over.
        if self.skip_echo && header[0] == tx_buf[0] && !self.port.is_legacy_position(tx_buf[0]) {
            let mut rest = [0u8; MAX_PACKET_SIZE];
            self.read_or_timeout(&mut rest[..tx_buf.len() - 1])?;
            check_echo(&tx_buf[1..], &rest[..tx_buf.len() - 1])?;
            self.read_or_timeout(&mut header)?;
        }

        let expected = tx_buf[0] & 0x7F;
        header[0] = self.port.position_header(tx_buf[0], header[0]);
        if header[0] != expected {
            return Err(CliError::UnexpectedResponse(format!(
                "reply header {:#04X}, expected {expected:#04X}",
                header[0]
            )));
        }
        rx_buf[0] = header[0];
        self.read_or_timeout(&mut rx_buf[1..])?;
        if self.skip_echo {
            self.refuse_unannounced_echo(tx_buf, rx_buf)?;
        }

        if rx_buf[1..].iter().any(|b| b & 0x80 != 0) {
            return Err(CliError::UnexpectedResponse(format!(
                "reply data byte with the top bit set: {rx_buf:02X?}"
            )));
        }
        // Position frames carry an angle back; the others repeat what was asked.
        let repeated = match tx_buf[0] >> 5 {
            0b100 => 0,
            _ if tx_buf[1] == 0x7F => 3,
            _ => 1,
        };
        if rx_buf[1..=repeated] != tx_buf[1..=repeated] {
            return Err(CliError::UnexpectedResponse(format!(
                "reply to another request: {:02X?}, sent {:02X?}",
                &rx_buf[1..=repeated],
                &tx_buf[1..=repeated]
            )));
        }
        Ok(())
    }

    // Position control

    /// Clear the buffer (call before starting the high-speed control loop)
    pub fn drain_buffer(&mut self) -> Result<()> {
        self.port.drain_input_buffer()
    }

    /// Send a position command (without reading the response)
    ///
    /// For high-speed control loops. Returns immediately without reading the response.
    /// To allow the RS485 bus to clear, the caller must wait for the servo to finish responding.
    ///
    /// The first command after a batch read (or a drain) starts a new batch and
    /// discards all unread input first, so that a reply which came too late for
    /// the last batch is not read as one of this batch. This costs two local
    /// calls on the port and no time on the bus. A caller that never reads the
    /// replies still has to discard them with `drain_buffer()`.
    pub fn send_position_no_response(&mut self, id: ServoId, pos: Position) -> Result<()> {
        let mut tx_buf = [0u8; 3];
        let tx_len = encode_position(id, pos, &mut tx_buf)?;
        if !self.port.batch_open() {
            self.port.drain_input_buffer()?;
        }
        self.port.write(&tx_buf[..tx_len])?;
        self.port.flush()?;
        self.port.note_unanswered(id.value(), tx_buf);
        self.port.set_batch_open(true);
        Ok(())
    }

    /// Quickly set the position and get the current position (for continuous control loops)
    ///
    /// Like `set_position`, reads the response and returns the current position, but applies the following optimizations:
    /// - Skip draining the buffer, unless an earlier reply on this port was refused or missing
    /// - Read directly using a fixed length
    /// - Use only a fixed-size stack buffer (no heap allocation)
    /// - Skip the delay in no-echo mode (`read_exact` waits for data to arrive)
    ///
    /// Call `drain_buffer()` once before making repeated calls.
    ///
    /// The echo (if any) must equal the bytes sent and the reply header must be
    /// this servo's. ICS replies carry no sequence number, so on a link without
    /// echo a complete late reply of the same servo that arrives after this call
    /// has started cannot be told from the current one.
    ///
    /// On the same link a noise byte equal to the servo ID in front of the reply
    /// shifts it by one. For servo 0 the result is below the command range, and
    /// it is refused if the rest of the reply has arrived; a limp servo turned
    /// there sends the same three bytes, so otherwise it cannot be told apart.
    pub fn set_position_fast(&mut self, id: ServoId, pos: Position) -> Result<Position> {
        commanded(self.set_position_fast_raw(id, pos)?)
    }

    /// [`Self::set_position_fast`] returning the reported angle as it is
    /// (0..=16383, manual p.14), including values no command may carry.
    pub fn set_position_fast_raw(&mut self, id: ServoId, pos: Position) -> Result<u16> {
        let mut tx_buf = [0u8; 3];
        let tx_len = encode_position(id, pos, &mut tx_buf)?;

        if self.port.is_stale() {
            self.port.drain_input_buffer()?;
        }

        // Send
        self.port.write(&tx_buf[..tx_len])?;
        self.port.flush()?;

        let result = self
            .receive_position_fast(id, &tx_buf)
            .and_then(|raw| self.refuse_shifted(raw));
        // An angle outside the command range may be shifted bytes of which more
        // is still to come, so the next call drains after that as after an error.
        if !matches!(result, Ok(raw) if commandable(raw)) {
            self.port.mark_stale();
        }
        result
    }

    /// Refuse an angle outside the command range with bytes waiting behind it.
    ///
    /// A noise byte `0x00` in front of the reply of servo 0 reads as an angle
    /// below 128 with the rest of the reply left over. A limp servo really can
    /// report such an angle, so only the leftover tells them apart, and only once
    /// it has arrived. Angles in the command range cost no call on the port.
    fn refuse_shifted(&mut self, raw: u16) -> Result<u16> {
        if !commandable(raw) && self.port.has_pending()? {
            return Err(CliError::UnexpectedResponse(format!(
                "more bytes behind a position reply reading {raw}"
            )));
        }
        Ok(raw)
    }

    fn receive_position_fast(&mut self, id: ServoId, sent: &[u8; 3]) -> Result<u16> {
        let mut rx = [0u8; 3];
        if !self.skip_echo {
            // Read all 6 bytes at once: echo (3) + response (3)
            let mut buf = [0u8; 6];
            self.read_or_timeout(&mut buf)?;
            check_echo(sent, &buf[..3])?;
            rx.copy_from_slice(&buf[3..6]);
        } else {
            // no-echo: read only the response (3 bytes) (`read_exact` waits for data to arrive)
            self.read_or_timeout(&mut rx)?;
            self.refuse_unannounced_echo(sent, &rx)?;
        }
        rx[0] = self.port.position_header(sent[0], rx[0]);

        // Return Err on anything but this servo's reply so the caller can recover
        decode_own_position(id, &rx)
    }

    /// Set the position and get the current position
    pub fn set_position(&mut self, id: ServoId, pos: Position) -> Result<Position> {
        commanded(self.set_position_raw(id, pos)?)
    }

    /// [`Self::set_position`] returning the reported angle as it is
    /// (0..=16383, manual p.14), including values no command may carry.
    pub fn set_position_raw(&mut self, id: ServoId, pos: Position) -> Result<u16> {
        let mut tx_buf = [0u8; 3];
        let tx_len = encode_position(id, pos, &mut tx_buf)?;

        let mut rx_buf = [0u8; 3];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        self.refuse_shifted(decode_own_position(id, &rx_buf)?)
    }

    /// Read the responses to batched position commands together (for `BusMode::Batch`).
    ///
    /// Call once after the caller has sent commands to all servos in `ids` order using [`Self::send_position_no_response`]
    /// The goal is to reduce **USB round trips**, not UART round trips. Since the 3-byte response is
    /// held until the adapter's latency timer expires, reading per servo causes that wait to
    /// add up for every servo. Reading just once per frame avoids this.
    ///
    /// `buf` is a scratch buffer of at least `ids.len() * (skip_echo ? 3 : 6)` bytes. The caller owns it to
    /// avoid heap allocation on every frame (same approach as `set_position_fast`).
    /// `out` has the same length as `ids` and is cleared at the start.
    ///
    /// The return value is the number of responses whose IDs match **consecutively from the start**. If even one response is missing, subsequent
    /// byte boundaries shift completely, causing the adjacent servo's position to be read as our own, so
    /// stop at the first mismatch (`decode_own_position` for the same reason).
    ///
    /// The whole batch is refused (return value 0, `out` cleared) if bytes are
    /// still waiting although every servo seemed to answer, or if the reply of
    /// servo 0 at 115200 bps is identical to its command while bytes are
    /// waiting (an echo with `skip_echo` set): the slices are then not where
    /// they were taken to be.
    ///
    /// What cannot be detected, because ICS replies carry no sequence number:
    ///
    /// - on a link without echo, a late reply of the same servo that arrives
    ///   after the batch's first command was sent stands in for the current one.
    ///   If the current one has not arrived by the time of this read, the angle
    ///   returned is an old one. The next batch discards the leftover, provided
    ///   it has arrived by then; a caller that starts batches faster than
    ///   replies arrive can stay one reply behind.
    /// - for servo 0 at 115200 bps with a wrong `skip_echo`, an echo whose reply
    ///   has not arrived yet is returned as the angle.
    pub fn read_positions_batch(
        &mut self,
        ids: &[ServoId],
        buf: &mut [u8],
        out: &mut [Option<Position>],
    ) -> Result<usize> {
        self.read_batch(ids, buf, out, |raw| Position::new(raw).ok())
    }

    /// [`Self::read_positions_batch`] returning the reported angles as they are
    /// (0..=16383). The typed form stops at an angle outside the command range;
    /// this one stops only at a slice that is not the expected reply.
    pub fn read_positions_batch_raw(
        &mut self,
        ids: &[ServoId],
        buf: &mut [u8],
        out: &mut [Option<u16>],
    ) -> Result<usize> {
        self.read_batch(ids, buf, out, Some)
    }

    fn read_batch<T>(
        &mut self,
        ids: &[ServoId],
        buf: &mut [u8],
        out: &mut [Option<T>],
        convert: impl Fn(u16) -> Option<T>,
    ) -> Result<usize> {
        let stride = reply_stride(self.skip_echo);
        let want = ids.len() * stride;
        if buf.len() < want || out.len() < ids.len() {
            return Err(CliError::InvalidArgument(format!(
                "batch read needs a {want}-byte buffer and {} out slots, got {} / {}",
                ids.len(),
                buf.len(),
                out.len()
            )));
        }

        // Collect until timeout. `read_exact` discards how many bytes arrived if the read is interrupted, so
        // use a `read` loop here to salvage whatever we can from partial responses.
        self.port.set_batch_open(false);
        let mut got = 0;
        while got < want {
            match self.port.read(&mut buf[got..want]) {
                Ok(0) => break,
                Ok(n) => got += n,
                Err(e) if IcsSerialPort::is_timeout_error(&e) => break,
                Err(e) => {
                    self.port.mark_stale();
                    return Err(e);
                }
            }
        }
        let skip_echo = self.skip_echo;
        let port = &*self.port;
        // Undo the servo 0 exception in place so the split sees one header form.
        let stride = reply_stride(skip_echo);
        for (i, id) in ids.iter().enumerate() {
            if let Some(header) = buf[..got].get_mut(i * stride + stride - 3) {
                *header = port.position_header(0x80 | id.value(), *header);
            }
        }
        let matched = split_batch(
            &buf[..got],
            ids,
            skip_echo,
            |id| port.unanswered(id),
            out,
            convert,
        );
        // Bytes behind a complete batch, or behind a slice that could be our own
        // echo (servo 0 at 115200 bps), mean the slices are not the replies.
        let echo_like = skip_echo
            && ids
                .iter()
                .zip(buf[..got].chunks_exact(3))
                .any(|(id, slice)| {
                    port.unanswered(id.value()).is_some_and(|sent| {
                        port.is_legacy_position(sent[0]) && slice[1..] == sent[1..]
                    })
                });
        let matched = if (matched == ids.len() || echo_like) && self.port.has_pending()? {
            out.iter_mut().for_each(|slot| *slot = None);
            0
        } else {
            matched
        };
        if matched < ids.len() {
            self.port.mark_stale();
        }
        Ok(matched)
    }

    /// Get the current position with the ICS3.6 angle-read command.
    ///
    /// Torque is not touched. An error, including [`CliError::Timeout`], is
    /// returned as it is: a lost reply must never release a loaded joint. ICS3.5
    /// servos do not answer this command; see
    /// [`Self::read_position_by_releasing_torque`].
    pub fn get_position(&mut self, id: ServoId) -> Result<Position> {
        self.read_touch(id)
    }

    /// Read the position of a servo without the angle-read command (ICS3.5) by
    /// sending FREE (manual v2.9 p.14).
    ///
    /// **This releases torque and leaves the servo limp**: a loaded joint falls.
    /// Call it only when that is safe. Same wire frame as [`Self::free`].
    pub fn read_position_by_releasing_torque(&mut self, id: ServoId) -> Result<Position> {
        self.free(id)
    }

    /// Set the servo to the FREE state
    pub fn free(&mut self, id: ServoId) -> Result<Position> {
        commanded(self.free_raw(id)?)
    }

    /// [`Self::free`] returning the reported angle as it is (0..=16383).
    /// A limp servo can be turned outside the command range.
    pub fn free_raw(&mut self, id: ServoId) -> Result<u16> {
        let free_pos = Position::new(0)?;
        self.set_position_raw(id, free_pos)
    }

    // Read parameters

    /// Read stretch
    pub fn read_stretch(&mut self, id: ServoId) -> Result<Stretch> {
        let mut tx_buf = [0u8; 2];
        let tx_len = encode_read(id, SubCommand::Stretch, &mut tx_buf)?;

        let mut rx_buf = [0u8; 3];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let stretch = decode_read_stretch_response(&rx_buf)?;
        Ok(stretch)
    }

    /// Read speed
    pub fn read_speed(&mut self, id: ServoId) -> Result<Speed> {
        let mut tx_buf = [0u8; 2];
        let tx_len = encode_read(id, SubCommand::Speed, &mut tx_buf)?;

        let mut rx_buf = [0u8; 3];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let speed = decode_read_speed_response(&rx_buf)?;
        Ok(speed)
    }

    /// Read current value
    pub fn read_current(&mut self, id: ServoId) -> Result<Current> {
        let mut tx_buf = [0u8; 2];
        let tx_len = encode_read(id, SubCommand::Current, &mut tx_buf)?;

        let mut rx_buf = [0u8; 3];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let current = decode_read_current_response(&rx_buf)?;
        Ok(current)
    }

    /// Read temperature value
    pub fn read_temperature(&mut self, id: ServoId) -> Result<Temperature> {
        let mut tx_buf = [0u8; 2];
        let tx_len = encode_read(id, SubCommand::Temperature, &mut tx_buf)?;

        let mut rx_buf = [0u8; 3];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let temp = decode_read_temperature_response(&rx_buf)?;
        Ok(temp)
    }

    /// Read angle (ICS3.6 only)
    pub fn read_touch(&mut self, id: ServoId) -> Result<Position> {
        commanded(self.read_touch_raw(id)?)
    }

    /// [`Self::read_touch`] returning the angle as it is (0..=16383).
    pub fn read_touch_raw(&mut self, id: ServoId) -> Result<u16> {
        let mut tx_buf = [0u8; 2];
        let tx_len = encode_read(id, SubCommand::Touch, &mut tx_buf)?;

        let mut rx_buf = [0u8; 4];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        Ok(decode_read_touch_response_raw(&rx_buf)?)
    }

    /// Read EEPROM
    pub fn read_eeprom(&mut self, id: ServoId) -> Result<Eeprom> {
        let mut tx_buf = [0u8; 2];
        let tx_len = encode_read(id, SubCommand::Eeprom, &mut tx_buf)?;

        let mut rx_buf = [0u8; 66]; // R_CMD + SC + 64bytes
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let eeprom = decode_read_eeprom_response(&rx_buf)?;
        Ok(eeprom)
    }

    // Write parameters

    /// Write stretch
    pub fn write_stretch(&mut self, id: ServoId, stretch: Stretch) -> Result<Stretch> {
        let mut tx_buf = [0u8; 3];
        self.port.note_ram_write(id.value());
        let tx_len = encode_write_stretch(id, stretch, &mut tx_buf)?;

        let mut rx_buf = [0u8; 3];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let written = decode_write_stretch_response(&rx_buf)?;
        Ok(written)
    }

    /// Write speed
    pub fn write_speed(&mut self, id: ServoId, speed: Speed) -> Result<Speed> {
        let mut tx_buf = [0u8; 3];
        self.port.note_ram_write(id.value());
        let tx_len = encode_write_speed(id, speed, &mut tx_buf)?;

        let mut rx_buf = [0u8; 3];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let written = decode_write_speed_response(&rx_buf)?;
        Ok(written)
    }

    /// Write current limit (range 1-63)
    pub fn write_current_limit(
        &mut self,
        id: ServoId,
        limit: CurrentLimit,
    ) -> Result<CurrentLimit> {
        let mut tx_buf = [0u8; 3];
        self.port.note_ram_write(id.value());
        let tx_len = encode_write_current_limit(id, limit, &mut tx_buf)?;

        let mut rx_buf = [0u8; 3];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let written = decode_write_current_limit_response(&rx_buf)?;
        Ok(written)
    }

    /// Write temperature limit
    pub fn write_temperature_limit(
        &mut self,
        id: ServoId,
        limit: Temperature,
    ) -> Result<Temperature> {
        let mut tx_buf = [0u8; 3];
        self.port.note_ram_write(id.value());
        let tx_len = encode_write_temperature_limit(id, limit, &mut tx_buf)?;

        let mut rx_buf = [0u8; 3];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let written = decode_write_temperature_limit_response(&rx_buf)?;
        Ok(written)
    }

    /// Write EEPROM, checked against the servo it goes to.
    ///
    /// The image must come from a read of this servo with only the wanted
    /// parameters changed. In order:
    ///
    /// 1. `confirm` states that the servo was power-cycled since its last
    ///    parameter write, and no such write went through this port (reading
    ///    EEPROM returns RAM, manual p.16);
    /// 2. the image has the documented structure ([`encode_write_eeprom`]);
    /// 3. a fresh read agrees on the reserved calibration bytes and the ID, and
    ///    on the baud rate unless `confirm` allows changing it;
    /// 4. after the write, the EEPROM is read back and compared.
    ///
    /// `Ok` does **not** show that the non-volatile memory was changed. An
    /// EEPROM read returns the servo's RAM copy (manual v2.9 p.16), and so does
    /// the read-back of step 4. Power-cycle the servo and read the EEPROM again
    /// to verify the write.
    ///
    /// Apart from the refusals above, a failure to reach or read the servo is a
    /// [`CliError::WriteFailed`]. Its [`WriteStage`] says whether
    /// the servo may have been changed: after [`WriteStage::Acknowledge`] or
    /// [`WriteStage::ReadBack`] do not assume the old or the new contents;
    /// power-cycle the servo and read it again.
    pub fn write_eeprom(
        &mut self,
        id: ServoId,
        eeprom: &Eeprom,
        confirm: EepromWrite,
    ) -> Result<()> {
        if !confirm.power_cycled_since_parameter_writes {
            return Err(CliError::InvalidArgument(
                "EEPROM write refused: the power cycle since the last parameter write is not \
                 confirmed"
                    .into(),
            ));
        }
        if self.port.ram_written(id.value()) {
            return Err(CliError::InvalidArgument(format!(
                "EEPROM write refused: RAM parameters of servo {} were written through this \
                 port; power-cycle it and reopen the port",
                id.value()
            )));
        }
        let mut tx_buf = [0u8; 66]; // CMD + SC + 64bytes
        let tx_len = encode_write_eeprom(id, eeprom, &mut tx_buf)?;
        let current = self
            .read_eeprom(id)
            .map_err(CliError::write_failed(WriteStage::ReadBeforeWrite))?;
        eeprom::check_change(id, &current, eeprom, confirm)?;

        let mut rx_buf = [0u8; 2]; // R_CMD + SC
        self.execute(&tx_buf[..tx_len], &mut rx_buf)
            .and_then(|()| Ok(decode_write_eeprom_response(&rx_buf)?))
            .map_err(CliError::write_failed(WriteStage::Acknowledge))?;

        self.read_eeprom(id)
            .and_then(|after| {
                if eeprom::matches_written(eeprom, &after) {
                    Ok(())
                } else {
                    Err(CliError::UnexpectedResponse(
                        "EEPROM read back after the write differs from the image written".into(),
                    ))
                }
            })
            .map_err(CliError::write_failed(WriteStage::ReadBack))
    }

    // Generic commands (virtual memory map / non-servo devices)

    /// Read device RAM using a generic command (manual p.27)
    ///
    /// Read `byte_count` bytes starting at `addr`. Each byte is returned split into upper/lower
    /// 4-bit values, so return the original byte sequence after decoding.
    pub fn generic_read(&mut self, id: ServoId, addr: u8, byte_count: u8) -> Result<Vec<u8>> {
        let mut tx_buf = [0u8; 4];
        let tx_len = encode_generic_read(id, addr, byte_count, &mut tx_buf)?;

        // Response: R_CMD + SC + ADDR + BYTE + (DAT_H, DAT_L) × byte_count
        let expected = 4 + (byte_count as usize) * 2;
        let mut rx_buf = vec![0u8; expected];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        let mut out = vec![0u8; byte_count as usize];
        let n = decode_generic_read_response(&rx_buf, &mut out)?;
        out.truncate(n);
        Ok(out)
    }

    /// Write to device RAM using a generic command (manual p.29)
    ///
    /// Write `data` starting at `addr`. Each byte is split into upper/lower 4-bit values before transmission.
    pub fn generic_write(&mut self, id: ServoId, addr: u8, data: &[u8]) -> Result<()> {
        // Transmit: CMD + SC + ADDR + BYTE + (DAT_H, DAT_L) × len
        let mut tx_buf = vec![0u8; 4 + data.len() * 2];
        self.port.note_ram_write(id.value());
        let tx_len = encode_generic_write(id, addr, data, &mut tx_buf)?;

        // Response: R_CMD + SC + ADDR + BYTE
        let mut rx_buf = [0u8; 4];
        self.execute(&tx_buf[..tx_len], &mut rx_buf)?;

        decode_generic_write_response(&rx_buf)?;
        Ok(())
    }

    // ID operations

    /// Send an ID command round trip and return the one-byte response.
    ///
    /// ID commands cannot go through `execute`: the response MSB is **not**
    /// masked (manual p.21), and the response to an ID write is the same byte as
    /// the transmitted CMD (`0xE0 | new_id`).
    ///
    /// They are **for point-to-point connections only** (on a multidrop bus all
    /// units reply at once). The official library waits at least 500 ms for them,
    /// so the port timeout is raised to [`ID_TIMEOUT`] for the exchange.
    fn id_transaction(&mut self, tx_buf: &[u8]) -> Result<u8> {
        let previous = self.port.timeout();
        self.port.set_timeout(previous.max(ID_TIMEOUT))?;
        let result = self.id_exchange(tx_buf);
        if result.is_err() {
            self.port.mark_stale();
        }
        self.port.set_timeout(previous)?;
        result
    }

    fn id_exchange(&mut self, tx_buf: &[u8]) -> Result<u8> {
        self.port.drain_input_buffer()?;
        self.port.write(tx_buf)?;
        self.port.flush()?;

        if !self.skip_echo {
            self.expect_echo(tx_buf)?;
        } else if self.post_flush_delay_us > 0 {
            sleep(Duration::from_micros(self.post_flush_delay_us));
        }

        let mut rx = [0u8; 1];
        self.read_or_timeout(&mut rx)?;
        // Exactly one byte answers. More means the first one was not the answer:
        // typically an unannounced echo, whose `0xFF` reads as ID 31 and whose
        // first byte makes an ID write look acknowledged with no servo there.
        sleep(ID_QUIET);
        if self.port.has_pending()? {
            return Err(CliError::UnexpectedResponse(
                "more bytes after the ID reply (does the link echo while skip_echo is set?)".into(),
            ));
        }
        Ok(rx[0])
    }

    /// Read the ID (1:1 connection only)
    pub fn read_id(&mut self) -> Result<ServoId> {
        let mut tx_buf = [0u8; 4];
        let tx_len = encode_read_id(&mut tx_buf)?;

        let r_cmd = self.id_transaction(&tx_buf[..tx_len])?;
        let id = decode_read_id_response(&[r_cmd])?;
        Ok(id)
    }

    /// Write the ID (1:1 connection only)
    ///
    /// A failure after the frame went out is [`CliError::WriteFailed`] with
    /// [`WriteStage::IdAcknowledge`]: the ID may have been changed.
    pub fn write_id(&mut self, new_id: ServoId) -> Result<ServoId> {
        let mut tx_buf = [0u8; 4];
        let tx_len = encode_write_id(new_id, &mut tx_buf)?;
        // Whichever servo takes the new ID may be one whose RAM was written.
        // Noted before sending: the reply can be lost after the servo changed.
        if self.port.any_ram_written() {
            self.port.note_ram_write(new_id.value());
        }

        self.id_transaction(&tx_buf[..tx_len])
            .and_then(|r_cmd| {
                let written_id = decode_write_id_response(&[r_cmd])?;
                if written_id != new_id {
                    return Err(CliError::UnexpectedResponse(format!(
                        "wrote ID {} but the reply says {}",
                        new_id.value(),
                        written_id.value()
                    )));
                }
                Ok(written_id)
            })
            .map_err(CliError::write_failed(WriteStage::IdAcknowledge))
    }

    // Utilities

    /// Check whether the servo responds
    pub fn ping(&mut self, id: ServoId) -> Result<bool> {
        match self.read_stretch(id) {
            Ok(_) => Ok(true),
            Err(CliError::Timeout) => Ok(false),
            Err(e) => Err(e),
        }
    }

    /// Scan the specified ID range to find responding servos
    ///
    /// An ID that answers with something invalid does not end the scan, but the
    /// result is then [`CliError::ScanIncomplete`], which names it and the IDs
    /// that answered. A failure of the port itself is returned at once.
    pub fn scan(&mut self, start_id: u8, end_id: u8) -> Result<Vec<ServoId>> {
        let mut found = Vec::new();
        let mut garbled = Vec::new();

        for id_val in start_id..=end_id {
            let id = match ServoId::new(id_val) {
                Ok(id) => id,
                Err(_) => continue,
            };

            match self.ping(id) {
                Ok(true) => found.push(id),
                Ok(false) => {}
                Err(e @ (CliError::UnexpectedResponse(_) | CliError::Ics(_))) => {
                    garbled.push((id, e));
                }
                Err(e) => return Err(e),
            }
        }

        if garbled.is_empty() {
            Ok(found)
        } else {
            Err(CliError::ScanIncomplete { found, garbled })
        }
    }
}

/// One servo's slice of a batch reply: the echo of our own 3 bytes (unless the link
/// swallows it) followed by the servo's 3-byte answer.
fn reply_stride(skip_echo: bool) -> usize {
    if skip_echo { 3 } else { 6 }
}

/// Split a batch reply buffer into per-servo positions, stopping at the first slice that
/// is not the reply of the servo we expect there.
///
/// A missing or late reply shifts every later slice by 3 bytes, which would hand each servo
/// its neighbour's position — the exact failure `decode_own_position` exists to catch. The
/// ids make that detectable, so the tail is dropped instead: those joints keep their previous
/// measurement (the commands went out regardless). On a link with echo, each slice must also
/// start with the frame that was sent to that servo (`sent`).
fn split_batch<T>(
    buf: &[u8],
    ids: &[ServoId],
    skip_echo: bool,
    sent: impl Fn(u8) -> Option<[u8; 3]>,
    out: &mut [Option<T>],
    convert: impl Fn(u16) -> Option<T>,
) -> usize {
    for slot in out.iter_mut().take(ids.len()) {
        *slot = None;
    }
    let stride = reply_stride(skip_echo);
    let mut matched = 0;
    for (i, id) in ids.iter().enumerate() {
        let Some(chunk) = buf.get(i * stride..(i + 1) * stride) else {
            break;
        };
        let (echo, reply) = chunk.split_at(stride - 3);
        if !skip_echo && sent(id.value()).is_none_or(|frame| echo != frame) {
            break;
        }
        let Some(pos) = decode_own_position(*id, reply).ok().and_then(&convert) else {
            break;
        };
        out[i] = Some(pos);
        matched += 1;
    }
    matched
}

fn check_echo(sent: &[u8], echo: &[u8]) -> Result<()> {
    if echo == sent {
        return Ok(());
    }
    Err(CliError::UnexpectedResponse(format!(
        "echo differs from the frame sent: {echo:02X?}, sent {sent:02X?}"
    )))
}

/// Decode a position reply and reject anything but this servo's.
///
/// The reply header carries the responding servo's ID. After a timeout on servo N its
/// late reply can still be sitting in the receive buffer and would otherwise be read as
/// servo N+1's present position — on the real robot this showed up as a joint jumping
/// to -2.27 rad for one control tick (bag `20260828-195512.mcap`). Returning `Err`
/// makes the caller drain and resync, exactly like a decode failure.
fn decode_own_position(id: ServoId, rx: &[u8]) -> Result<u16> {
    // Position reply header: 0b000iiiii (manual v2.9 p.13).
    let header = rx.first().copied().unwrap_or_default();
    if header != id.value() {
        return Err(CliError::UnexpectedResponse(format!(
            "position reply header {header:#04X} while talking to servo {}",
            id.value()
        )));
    }
    let (_, pos) = decode_position_response_raw(rx)?;
    Ok(pos)
}

/// Whether a reported angle is one a command may carry.
fn commandable(raw: u16) -> bool {
    (Position::MIN..=Position::MAX).contains(&raw)
}

/// The typed view of a reported angle. Outside the command range it is an
/// error, never clamped; use the `_raw` methods to see it.
fn commanded(raw: u16) -> Result<Position> {
    Ok(Position::new(raw)?)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;

    /// 7500 = 0x1D4C -> 7-bit halves 0x3A / 0x4C; reply header = id (no MSB).
    fn reply(id: u8) -> [u8; 3] {
        [id, 0x3A, 0x4C]
    }

    fn split_batch_replies(
        buf: &[u8],
        ids: &[ServoId],
        skip_echo: bool,
        sent: impl Fn(u8) -> Option<[u8; 3]>,
        out: &mut [Option<Position>],
    ) -> usize {
        split_batch(buf, ids, skip_echo, sent, out, |raw| {
            Position::new(raw).ok()
        })
    }

    /// The frame `reply`'s command would have been.
    fn sent(id: u8) -> Option<[u8; 3]> {
        Some([0x80 | id, 0x3A, 0x4C])
    }

    #[test]
    fn batch_split_takes_every_reply_in_order() {
        let ids: Vec<ServoId> = (1..=3).map(|i| ServoId::new(i).unwrap()).collect();
        let mut buf = Vec::new();
        for i in 1..=3 {
            buf.extend_from_slice(&reply(i));
        }
        let mut out = vec![None; 3];
        assert_eq!(split_batch_replies(&buf, &ids, true, sent, &mut out), 3);
        assert!(out.iter().all(|p| p.map(Position::value) == Some(7500)));
    }

    #[test]
    fn batch_split_stops_where_the_ids_desync() {
        // Servo 2's reply never arrived, so servo 3's sits in its slot. Taking it would give
        // joint 2 servo 3's angle; the id check has to stop the frame there instead.
        let ids: Vec<ServoId> = (1..=3).map(|i| ServoId::new(i).unwrap()).collect();
        let mut buf = Vec::new();
        buf.extend_from_slice(&reply(1));
        buf.extend_from_slice(&reply(3));
        buf.extend_from_slice(&reply(3));
        let mut out = vec![None; 3];
        assert_eq!(split_batch_replies(&buf, &ids, true, sent, &mut out), 1);
        assert!(out[0].is_some());
        assert_eq!(out[1], None, "the desynced tail is dropped, not taken");
        assert_eq!(out[2], None);
    }

    #[test]
    fn batch_split_keeps_what_arrived_before_a_timeout() {
        let ids: Vec<ServoId> = (1..=3).map(|i| ServoId::new(i).unwrap()).collect();
        let mut buf = Vec::new();
        buf.extend_from_slice(&reply(1));
        buf.extend_from_slice(&reply(2));
        // Third reply timed out: only 6 of the 9 bytes are here.
        let mut out = vec![None; 3];
        assert_eq!(split_batch_replies(&buf, &ids, true, sent, &mut out), 2);
        assert_eq!(out[2], None);
    }

    #[test]
    fn batch_split_skips_the_echo_when_the_link_has_one() {
        let ids: Vec<ServoId> = (1..=2).map(|i| ServoId::new(i).unwrap()).collect();
        let mut buf = Vec::new();
        for i in 1..=2u8 {
            buf.extend_from_slice(&[0x80 | i, 0x3A, 0x4C]); // our own command, echoed back
            buf.extend_from_slice(&reply(i));
        }
        let mut out = vec![None; 2];
        assert_eq!(split_batch_replies(&buf, &ids, false, sent, &mut out), 2);
        assert!(out.iter().all(|p| p.map(Position::value) == Some(7500)));
    }

    #[test]
    fn position_reply_from_another_servo_is_rejected() {
        let me = ServoId::new(3).unwrap();
        // Position 7500 = 0x1D4C -> 7-bit halves 0x3A, 0x4C; reply header = 0x00 | id.
        assert_eq!(decode_own_position(me, &[0x03, 0x3A, 0x4C]).unwrap(), 7500);
        let err = decode_own_position(me, &[0x04, 0x3A, 0x4C]).unwrap_err();
        assert!(matches!(err, CliError::UnexpectedResponse(_)), "{err}");
    }

    // -----------------------------------------------------------------------
    // Wire-level tests driven by the in-memory bus (`serial::fake`).
    //
    // Header conventions (manual p.13-22): the servo answers with the command's MSB
    // masked off — position #100→#000, read #101→#001, write #110→#010 — except the
    // ID command, which answers unmasked.
    // -----------------------------------------------------------------------

    use crate::serial::fake::{BusLog, FakePort};
    use alloc::sync::Arc;
    use kondo_ics::Eeprom;
    use std::sync::Mutex;

    const ID1: u8 = 1;

    /// Build a port that speaks `replies` (one per write) and, when `echo`, mirrors our
    /// own bytes back the way a half-duplex RS-485 pair does.
    fn bus(echo: bool, replies: Vec<Vec<u8>>) -> (IcsSerialPort, Arc<Mutex<BusLog>>) {
        let (fake, log) = FakePort::new(echo, replies);
        (IcsSerialPort::from_port(Box::new(fake)), log)
    }

    fn written(log: &Arc<Mutex<BusLog>>) -> Vec<u8> {
        log.lock()
            .unwrap_or_else(|e| e.into_inner())
            .written
            .clone()
    }

    fn sid(v: u8) -> ServoId {
        ServoId::new(v).unwrap()
    }

    /// 7500 → POS_H 0x3A / POS_L 0x4C (manual p.14).
    const P7500_H: u8 = 0x3A;
    const P7500_L: u8 = 0x4C;

    #[test]
    fn set_position_sends_the_manual_frame_and_returns_the_reply() {
        let (mut port, log) = bus(true, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        let pos = tx
            .set_position(sid(ID1), Position::new(7500).unwrap())
            .unwrap();
        assert_eq!(written(&log), vec![0x81, P7500_H, P7500_L]);
        assert_eq!(pos.value(), 7500);
    }

    #[test]
    fn a_no_echo_link_is_read_without_the_echo_step() {
        let (mut port, log) = bus(false, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        let pos = tx
            .set_position(sid(ID1), Position::new(7500).unwrap())
            .unwrap();
        assert_eq!(written(&log), vec![0x81, P7500_H, P7500_L]);
        assert_eq!(pos.value(), 7500);
    }

    #[test]
    fn leftover_bytes_from_a_previous_transaction_are_drained_before_sending() {
        // A late reply still sitting in the buffer would otherwise be read as this
        // command's answer.
        let (fake, log) = FakePort::new(true, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut fake = fake;
        fake.preload(&[0x01, 0x00, 0x00, 0xFF]);
        let mut port = IcsSerialPort::from_port(Box::new(fake));
        let mut tx = IcsTransaction::new(&mut port);
        let pos = tx
            .set_position(sid(ID1), Position::new(7500).unwrap())
            .unwrap();
        assert_eq!(pos.value(), 7500);
        assert_eq!(written(&log), vec![0x81, P7500_H, P7500_L]);
    }

    #[test]
    fn an_exact_echo_the_caller_said_would_not_be_there_is_stepped_over() {
        let (mut port, _log) = bus(true, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        let pos = tx
            .set_position(sid(ID1), Position::new(7500).unwrap())
            .unwrap();
        assert_eq!(pos.value(), 7500);
    }

    #[test]
    fn unrecognised_bytes_are_refused_at_once() {
        // Neither our own header (0x81) nor the expected reply header (0x01).
        let (mut port, _log) = bus(false, vec![vec![0x55; 20]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        let err = tx
            .set_position(sid(ID1), Position::new(7500).unwrap())
            .unwrap_err();
        assert!(matches!(err, CliError::UnexpectedResponse(_)), "{err}");
    }

    #[test]
    fn silence_on_the_bus_is_reported_as_a_timeout_not_as_a_decode_error() {
        let (mut port, _log) = bus(false, vec![vec![]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        let err = tx
            .set_position(sid(ID1), Position::new(7500).unwrap())
            .unwrap_err();
        assert!(matches!(err, CliError::Timeout), "{err}");
    }

    #[test]
    fn a_position_reply_carrying_another_servos_id_is_refused() {
        // Servo 2 answering while we talk to servo 1 — the -2.27 rad glitch this guards.
        // The header 0x02 is neither 0x81 nor 0x01.
        let (mut port, _log) = bus(false, vec![vec![0x02, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert!(
            tx.set_position(sid(ID1), Position::new(7500).unwrap())
                .is_err()
        );
    }

    #[test]
    fn set_position_fast_reads_six_bytes_on_an_echoing_link() {
        // The fast path skips the drain and the resync and reads a fixed echo+reply block.
        let (mut port, log) = bus(true, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        let pos = tx
            .set_position_fast(sid(ID1), Position::new(7500).unwrap())
            .unwrap();
        assert_eq!(pos.value(), 7500);
        assert_eq!(written(&log), vec![0x81, P7500_H, P7500_L]);
    }

    #[test]
    fn set_position_fast_reads_three_bytes_when_the_link_has_no_echo() {
        let (mut port, _log) = bus(false, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        let pos = tx
            .set_position_fast(sid(ID1), Position::new(7500).unwrap())
            .unwrap();
        assert_eq!(pos.value(), 7500);
    }

    #[test]
    fn set_position_fast_rejects_a_reply_from_the_wrong_servo() {
        // No resync here, so the id check in `decode_own_position` is the only guard.
        let (mut port, _log) = bus(false, vec![vec![0x02, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        let err = tx
            .set_position_fast(sid(ID1), Position::new(7500).unwrap())
            .unwrap_err();
        assert!(matches!(err, CliError::UnexpectedResponse(_)), "{err}");
    }

    #[test]
    fn send_position_no_response_writes_and_leaves_the_reply_in_the_buffer() {
        let (mut port, log) = bus(false, vec![vec![0x01, P7500_H, P7500_L]]);
        {
            let mut tx = IcsTransaction::new(&mut port);
            tx.send_position_no_response(sid(ID1), Position::new(7500).unwrap())
                .unwrap();
        }
        assert_eq!(written(&log), vec![0x81, P7500_H, P7500_L]);
        // Nothing was read, so a later `drain_buffer` is what clears it.
        let mut tx = IcsTransaction::new(&mut port);
        tx.drain_buffer().unwrap();
    }

    #[test]
    fn batch_read_collects_one_reply_per_servo() {
        let ids: Vec<ServoId> = (1..=3).map(sid).collect();
        let replies: Vec<Vec<u8>> = (1..=3).map(|i| vec![i, P7500_H, P7500_L]).collect();
        let (mut port, _log) = bus(false, replies);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        for id in &ids {
            tx.send_position_no_response(*id, Position::new(7500).unwrap())
                .unwrap();
        }
        let mut buf = [0u8; 9];
        let mut out = vec![None; 3];
        assert_eq!(
            tx.read_positions_batch(&ids, &mut buf, &mut out).unwrap(),
            3
        );
        assert!(out.iter().all(|p| p.map(Position::value) == Some(7500)));
    }

    #[test]
    fn batch_read_keeps_the_replies_that_arrived_before_the_bus_went_quiet() {
        let ids: Vec<ServoId> = (1..=3).map(sid).collect();
        // Servo 3 says nothing.
        let replies = vec![vec![1, P7500_H, P7500_L], vec![2, P7500_H, P7500_L], vec![]];
        let (mut port, _log) = bus(false, replies);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        for id in &ids {
            tx.send_position_no_response(*id, Position::new(7500).unwrap())
                .unwrap();
        }
        let mut buf = [0u8; 9];
        let mut out = vec![None; 3];
        assert_eq!(
            tx.read_positions_batch(&ids, &mut buf, &mut out).unwrap(),
            2
        );
        assert_eq!(out[2], None);
    }

    #[test]
    fn batch_read_refuses_a_scratch_buffer_that_cannot_hold_the_frame() {
        let ids: Vec<ServoId> = (1..=3).map(sid).collect();
        let (mut port, _log) = bus(false, vec![]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        let mut small = [0u8; 8]; // needs 3 × 3
        let mut out = vec![None; 3];
        assert!(matches!(
            tx.read_positions_batch(&ids, &mut small, &mut out),
            Err(CliError::InvalidArgument(_))
        ));
        // …and an `out` slice shorter than `ids`.
        let mut buf = [0u8; 9];
        let mut short_out = vec![None; 2];
        assert!(matches!(
            tx.read_positions_batch(&ids, &mut buf, &mut short_out),
            Err(CliError::InvalidArgument(_))
        ));
    }

    #[test]
    fn batch_read_needs_six_bytes_per_servo_when_the_link_echoes() {
        let ids: Vec<ServoId> = (1..=2).map(sid).collect();
        let (mut port, _log) = bus(
            true,
            vec![vec![1, P7500_H, P7500_L], vec![2, P7500_H, P7500_L]],
        );
        let mut tx = IcsTransaction::new(&mut port);
        for id in &ids {
            tx.send_position_no_response(*id, Position::new(7500).unwrap())
                .unwrap();
        }
        let mut buf = [0u8; 12];
        let mut out = vec![None; 2];
        assert_eq!(
            tx.read_positions_batch(&ids, &mut buf, &mut out).unwrap(),
            2
        );
        assert!(out.iter().all(|p| p.map(Position::value) == Some(7500)));
    }

    #[test]
    fn every_parameter_read_sends_its_sub_command_and_decodes_its_reply() {
        // TX [0b101_00001][SC] → RX [0b001_00001][SC][VAL]
        for (sc, val) in [(0x01u8, 30u8), (0x02, 100), (0x03, 63), (0x04, 60)] {
            let (mut port, log) = bus(true, vec![vec![0x21, sc, val]]);
            let mut tx = IcsTransaction::new(&mut port);
            let got: u8 = match sc {
                0x01 => tx.read_stretch(sid(ID1)).unwrap().value(),
                0x02 => tx.read_speed(sid(ID1)).unwrap().value(),
                0x03 => tx.read_current(sid(ID1)).unwrap().value(),
                _ => tx.read_temperature(sid(ID1)).unwrap().value(),
            };
            assert_eq!(got, val, "sub-command {sc:#04X}");
            assert_eq!(written(&log), vec![0xA1, sc]);
        }
    }

    #[test]
    fn read_touch_is_a_four_byte_reply_carrying_the_angle() {
        let (mut port, log) = bus(true, vec![vec![0x21, 0x05, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert_eq!(tx.read_touch(sid(ID1)).unwrap().value(), 7500);
        assert_eq!(written(&log), vec![0xA1, 0x05]);
    }

    #[test]
    fn read_eeprom_pulls_the_whole_sixty_six_byte_reply() {
        let mut reply = vec![0x21, 0x00];
        let mut image = [0u8; 64];
        image[0] = 0x05; // backup character 0x5A stored as nibbles
        image[1] = 0x0A;
        reply.extend_from_slice(&image);
        let (mut port, log) = bus(true, vec![reply]);
        let mut tx = IcsTransaction::new(&mut port);
        let e = tx.read_eeprom(sid(ID1)).unwrap();
        assert!(e.validate_backup_character());
        assert_eq!(written(&log), vec![0xA1, 0x00]);
    }

    #[test]
    fn every_parameter_write_echoes_the_value_back() {
        // TX [0b110_00001][SC][VAL] → RX [0b010_00001][SC][VAL]
        for (sc, val) in [(0x01u8, 30u8), (0x02, 100), (0x03, 63), (0x04, 75)] {
            let (mut port, log) = bus(true, vec![vec![0x41, sc, val]]);
            let mut tx = IcsTransaction::new(&mut port);
            let got: u8 = match sc {
                0x01 => tx
                    .write_stretch(sid(ID1), Stretch::new(val).unwrap())
                    .unwrap()
                    .value(),
                0x02 => tx
                    .write_speed(sid(ID1), Speed::new(val).unwrap())
                    .unwrap()
                    .value(),
                0x03 => tx
                    .write_current_limit(sid(ID1), CurrentLimit::new(val).unwrap())
                    .unwrap()
                    .value(),
                _ => tx
                    .write_temperature_limit(sid(ID1), Temperature::new(val).unwrap())
                    .unwrap()
                    .value(),
            };
            assert_eq!(got, val, "sub-command {sc:#04X}");
            assert_eq!(written(&log), vec![0xC1, sc, val]);
        }
    }

    #[test]
    fn generic_read_merges_the_nibble_pairs_the_device_sends_back() {
        // Manual p.28 example shape: TX A1 7F 00 02, RX 21 7F 00 02 + 2 nibble pairs.
        let (mut port, log) = bus(
            true,
            vec![vec![0x21, 0x7F, 0x00, 0x02, 0x0A, 0x0B, 0x03, 0x0C]],
        );
        let mut tx = IcsTransaction::new(&mut port);
        assert_eq!(
            tx.generic_read(sid(ID1), 0x00, 2).unwrap(),
            vec![0xAB, 0x3C]
        );
        assert_eq!(written(&log), vec![0xA1, 0x7F, 0x00, 0x02]);
    }

    #[test]
    fn generic_write_splits_the_payload_and_takes_a_four_byte_ack() {
        let (mut port, log) = bus(true, vec![vec![0x41, 0x7F, 0x00, 0x01]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.generic_write(sid(ID1), 0x00, &[0xAB]).unwrap();
        assert_eq!(written(&log), vec![0xC1, 0x7F, 0x00, 0x01, 0x0A, 0x0B]);
    }

    #[test]
    fn read_id_takes_the_unmasked_one_byte_reply() {
        // Manual p.22: TX FF 00 00 00 → RX 0xF4 for a servo whose ID is 20. This is the
        // one command whose reply keeps its MSB, so it cannot go through the resync scan.
        let (mut port, log) = bus(true, vec![vec![0xF4]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert_eq!(tx.read_id().unwrap().value(), 20);
        assert_eq!(written(&log), vec![0xFF, 0x00, 0x00, 0x00]);
    }

    #[test]
    fn write_id_takes_the_unmasked_one_byte_reply() {
        // Manual p.22: TX F4 01 01 01 → RX 0xF4. The reply equals the command byte, which
        // is why the echo-skipping branch of the resync scan must not see it.
        let (mut port, log) = bus(true, vec![vec![0xF4]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert_eq!(tx.write_id(sid(20)).unwrap().value(), 20);
        assert_eq!(written(&log), vec![0xF4, 0x01, 0x01, 0x01]);
    }

    #[test]
    fn id_commands_report_a_silent_bus_as_a_timeout() {
        let (mut port, _log) = bus(true, vec![vec![]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert!(matches!(tx.read_id(), Err(CliError::Timeout)));
    }

    #[test]
    fn ping_is_true_when_the_servo_answers_and_false_when_it_does_not() {
        let (mut port, _log) = bus(true, vec![vec![0x21, 0x01, 0x1E]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert!(tx.ping(sid(ID1)).unwrap());

        let (mut port, _log) = bus(true, vec![vec![]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert!(!tx.ping(sid(ID1)).unwrap());
    }

    #[test]
    fn scan_returns_only_the_ids_that_answered() {
        // ids 1 and 3 answer; id 2 stays quiet.
        let (mut port, _log) = bus(
            true,
            vec![vec![0x21, 0x01, 0x1E], vec![], vec![0x23, 0x01, 0x1E]],
        );
        let mut tx = IcsTransaction::new(&mut port);
        let found = tx.scan(1, 3).unwrap();
        assert_eq!(
            found.iter().map(|i| i.value()).collect::<Vec<_>>(),
            vec![1, 3]
        );
    }

    #[test]
    fn scan_skips_ids_the_five_bit_bus_cannot_address() {
        // 32 is out of range, so it must not be probed at all.
        let (mut port, log) = bus(true, vec![vec![0x3F, 0x01, 0x1E]]);
        let mut tx = IcsTransaction::new(&mut port);
        let found = tx.scan(31, 32).unwrap();
        assert_eq!(
            found.iter().map(|i| i.value()).collect::<Vec<_>>(),
            vec![31]
        );
        assert_eq!(written(&log).len(), 2, "only servo 31 was addressed");
    }

    #[test]
    fn get_position_never_releases_torque() {
        let (mut port, log) = bus(true, vec![vec![0x21, 0x05, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert_eq!(tx.get_position(sid(ID1)).unwrap().value(), 7500);
        assert_eq!(written(&log), vec![0xA1, 0x05]);

        // One lost reply (or an ICS3.5 servo): the timeout comes back and nothing
        // else goes on the wire.
        let (mut port, log) = bus(true, vec![vec![], vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert!(matches!(tx.get_position(sid(ID1)), Err(CliError::Timeout)));
        assert_eq!(written(&log), vec![0xA1, 0x05]);
    }

    #[test]
    fn reading_by_releasing_torque_is_its_own_call() {
        let (mut port, log) = bus(true, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        let pos = tx.read_position_by_releasing_torque(sid(ID1)).unwrap();
        assert_eq!(pos.value(), 7500);
        assert_eq!(written(&log), vec![0x81, 0x00, 0x00]);
    }

    #[test]
    fn free_sends_position_zero() {
        let (mut port, log) = bus(true, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert_eq!(tx.free(sid(ID1)).unwrap().value(), 7500);
        assert_eq!(written(&log), vec![0x81, 0x00, 0x00]);
    }

    #[test]
    fn the_timeout_setting_round_trips_through_the_port() {
        let (mut port, _log) = bus(false, vec![]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_timeout(Duration::from_millis(123)).unwrap();
        assert_eq!(tx.timeout(), Duration::from_millis(123));
    }

    #[test]
    fn the_post_flush_delay_only_applies_on_a_no_echo_link() {
        // The delay exists because a no-echo link has nothing to block on before the reply
        // lands. It must not change what goes on the wire.
        let (mut port, log) = bus(false, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        tx.set_post_flush_delay_us(50);
        tx.set_verbose(true);
        assert_eq!(
            tx.set_position(sid(ID1), Position::new(7500).unwrap())
                .unwrap()
                .value(),
            7500
        );
        assert_eq!(written(&log), vec![0x81, P7500_H, P7500_L]);
    }

    // --- the reply must be this command's reply ---------------------------------

    fn p7500() -> Position {
        Position::new(7500).unwrap()
    }

    fn assert_unexpected<T: core::fmt::Debug>(r: Result<T>) {
        assert!(matches!(r, Err(CliError::UnexpectedResponse(_))), "{r:?}");
    }

    /// The write failed at `stage` because of a reply that was refused.
    fn assert_failed_at<T: core::fmt::Debug>(r: Result<T>, stage: WriteStage) {
        assert!(
            matches!(&r, Err(CliError::WriteFailed { stage: at, source })
                if *at == stage && matches!(**source, CliError::UnexpectedResponse(_))),
            "{r:?}"
        );
    }

    /// Port with leftovers of an earlier transaction already in the receive buffer.
    fn bus_with_leftover(echo: bool, leftover: &[u8], replies: Vec<Vec<u8>>) -> IcsSerialPort {
        let (mut fake, _log) = FakePort::new(echo, replies);
        fake.preload(leftover);
        IcsSerialPort::from_port(Box::new(fake))
    }

    #[test]
    fn fast_path_refuses_an_echo_that_is_not_what_was_sent() {
        // A late 3-byte reply shifts the 6-byte window so that our own command sits
        // where the reply belongs; it used to come back as the measured position.
        let actual = vec![0x01, 0x3B, 0x30];
        let mut port = bus_with_leftover(true, &[0x01, P7500_H, P7500_L], vec![actual; 3]);
        let mut tx = IcsTransaction::new(&mut port);
        assert_unexpected(tx.set_position_fast(sid(ID1), Position::new(9000).unwrap()));
        // The next call recovers by itself: the rest of the frame is discarded.
        let pos = tx
            .set_position_fast(sid(ID1), Position::new(9100).unwrap())
            .unwrap();
        assert_eq!(pos.value(), 7600);
    }

    #[test]
    fn fast_path_refuses_a_command_where_the_reply_header_belongs() {
        // no_echo on a link that does echo: the command must not look like a measurement.
        let mut port = bus_with_leftover(true, &[], vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_unexpected(tx.set_position_fast(sid(ID1), Position::new(9000).unwrap()));
    }

    #[test]
    fn fast_path_drains_the_rest_of_a_broken_stream_before_the_next_command() {
        for (echo, broken) in [
            (false, vec![0x02, P7500_H, P7500_L, 0x01, 0x00, 0x00]),
            (false, vec![0x01, 0x00]),
        ] {
            let (mut port, _log) = bus(echo, vec![broken, vec![0x01, P7500_H, P7500_L]]);
            let mut tx = IcsTransaction::new(&mut port);
            tx.set_skip_echo(true);
            assert!(tx.set_position_fast(sid(ID1), p7500()).is_err());
            assert_eq!(
                tx.set_position_fast(sid(ID1), p7500()).unwrap().value(),
                7500
            );
        }
    }

    #[test]
    fn leftovers_are_drained_on_a_no_echo_link_too() {
        let mut port = bus_with_leftover(
            false,
            &[0x01, 0x00, 0x01],
            vec![vec![0x01, P7500_H, P7500_L]],
        );
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(tx.set_position(sid(ID1), p7500()).unwrap().value(), 7500);
    }

    #[test]
    fn a_wrong_echo_is_refused_by_the_synchronised_path() {
        // The line returns something else than what was sent (a collision).
        let (mut port, _log) = bus(false, vec![vec![0x81, 0x3A, 0x00, 0x01, 0x3A, 0x4C]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert_unexpected(tx.set_position(sid(ID1), p7500()));
    }

    #[test]
    fn a_wrong_header_is_an_error_and_is_not_skipped_over() {
        // 0x21 is a read reply: the old scan walked past it to later bytes.
        let (mut port, _log) = bus(false, vec![vec![0x21, 0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_unexpected(tx.set_position(sid(ID1), p7500()));
    }

    #[test]
    fn parameter_replies_must_match_servo_sub_command_and_msb() {
        for reply in [
            vec![0x22, 0x04, 30], // another servo
            vec![0x41, 0x04, 30], // a write reply
            vec![0x21, 0x01, 30], // the stretch reply
            vec![0x21, 0x04, 0x9E],
        ] {
            let (mut port, _log) = bus(false, vec![reply]);
            let mut tx = IcsTransaction::new(&mut port);
            tx.set_skip_echo(true);
            assert_unexpected(tx.read_temperature(sid(ID1)));
        }
        let (mut port, _log) = bus(false, vec![vec![0x41, 0x02, 5]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_unexpected(tx.write_stretch(sid(ID1), Stretch::new(60).unwrap()));
    }

    #[test]
    fn generic_replies_must_repeat_address_and_count() {
        let (mut port, _log) = bus(false, vec![vec![0x21, 0x7F, 0x02, 0x01, 0x0A, 0x0B]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_unexpected(tx.generic_read(sid(ID1), 0x00, 1));
        let (mut port, _log) = bus(false, vec![vec![0x41, 0x7F, 0x00, 0x02]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_unexpected(tx.generic_write(sid(ID1), 0x00, &[0xAB]));
    }

    #[test]
    fn a_missing_echo_is_a_timeout() {
        let (mut port, _log) = bus(false, vec![vec![]]);
        let mut tx = IcsTransaction::new(&mut port);
        assert!(matches!(
            tx.set_position(sid(ID1), p7500()),
            Err(CliError::Timeout)
        ));
        assert!(!tx.ping(sid(ID1)).unwrap());
    }

    #[test]
    fn batch_read_checks_the_echo_against_what_was_sent() {
        // Where the echo belongs sits the frame of an earlier command.
        let (mut port, _log) = bus(
            false,
            vec![[0x81, P7500_H, P7500_L, 0x01, 0x3B, 0x30].into()],
        );
        let mut tx = IcsTransaction::new(&mut port);
        let ids = [sid(ID1)];
        tx.send_position_no_response(ids[0], Position::new(9000).unwrap())
            .unwrap();
        let mut buf = [0u8; 6];
        let mut out = [None; 1];
        assert_eq!(
            tx.read_positions_batch(&ids, &mut buf, &mut out).unwrap(),
            0
        );
        assert_eq!(out[0], None);
    }

    // --- angles outside the command range ------------------------------------

    #[test]
    fn raw_reads_return_any_angle_the_frame_can_carry() {
        // 3499 = 0x1B 0x2B; a limp servo may report 0..=16383 (manual p.14).
        let (mut port, _log) = bus(
            false,
            vec![
                vec![0x01, 0x1B, 0x2B],
                vec![0x01, 0x7F, 0x7F],
                vec![0x01, 0x00, 0x01],
                vec![0x21, 0x05, 0x59, 0x6D],
            ],
        );
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(tx.free_raw(sid(ID1)).unwrap(), 3499);
        assert_eq!(tx.set_position_raw(sid(ID1), p7500()).unwrap(), 16383);
        assert_eq!(tx.set_position_fast_raw(sid(ID1), p7500()).unwrap(), 1);
        assert_eq!(tx.read_touch_raw(sid(ID1)).unwrap(), 11501);
    }

    #[test]
    fn an_out_of_range_angle_is_typed_as_one() {
        let (mut port, _log) = bus(false, vec![vec![0x01, 0x1B, 0x2B]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert!(matches!(
            tx.set_position_fast(sid(ID1), p7500()),
            Err(CliError::Ics(kondo_ics::Error::InvalidPosition(3499)))
        ));
    }

    #[test]
    fn the_ends_of_the_command_range_need_no_drain() {
        for (angle, stale) in [
            (Position::MIN - 1, true),
            (Position::MIN, false),
            (Position::MAX, false),
            (Position::MAX + 1, true),
        ] {
            let reply = vec![0x01, (angle >> 7) as u8, (angle & 0x7F) as u8];
            let (mut port, _log) = bus(false, vec![reply]);
            let mut tx = IcsTransaction::new(&mut port);
            tx.set_skip_echo(true);
            assert_eq!(tx.set_position_fast_raw(sid(ID1), p7500()).unwrap(), angle);
            assert_eq!(port.is_stale(), stale, "{angle}");
        }
    }

    #[test]
    fn a_raw_batch_read_carries_on_past_an_out_of_range_angle() {
        let ids: Vec<ServoId> = (1..=2).map(sid).collect();
        let replies = vec![vec![1, 0x1B, 0x2B], vec![2, P7500_H, P7500_L]];
        let (mut port, _log) = bus(false, replies);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        for id in &ids {
            tx.send_position_no_response(*id, p7500()).unwrap();
        }
        let mut buf = [0u8; 6];
        let mut out = [None; 2];
        assert_eq!(
            tx.read_positions_batch_raw(&ids, &mut buf, &mut out)
                .unwrap(),
            2
        );
        assert_eq!(out, [Some(3499), Some(7500)]);
    }

    // --- servo 0 at 115200 bps (manual p.13, p.15) ---------------------------

    fn slow_bus(echo: bool, replies: Vec<Vec<u8>>) -> IcsSerialPort {
        let (mut fake, _log) = FakePort::new(echo, replies);
        serialport::SerialPort::set_baud_rate(&mut fake, 115_200).unwrap();
        IcsSerialPort::from_port(Box::new(fake))
    }

    #[test]
    fn servo_0_at_115200_answers_position_commands_with_0x80() {
        for echo in [true, false] {
            let reply = vec![0x80, P7500_H, P7500_L];
            let mut port = slow_bus(echo, vec![reply.clone(), reply.clone(), reply]);
            let mut tx = IcsTransaction::new(&mut port);
            tx.set_skip_echo(!echo);
            let other = Position::new(9000).unwrap();
            assert_eq!(tx.set_position(sid(0), other).unwrap().value(), 7500);
            assert_eq!(tx.set_position_fast(sid(0), other).unwrap().value(), 7500);
            tx.send_position_no_response(sid(0), other).unwrap();
            let mut buf = [0u8; 6];
            let mut out = [None; 1];
            assert_eq!(
                tx.read_positions_batch(&[sid(0)], &mut buf, &mut out)
                    .unwrap(),
                1
            );
        }
    }

    #[test]
    fn the_0x80_header_is_accepted_for_nothing_else() {
        // Faster links mask the MSB for servo 0 too.
        let (mut port, _log) = bus(false, vec![vec![0x80, P7500_H, P7500_L]; 2]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_unexpected(tx.set_position(sid(0), Position::new(9000).unwrap()));
        assert_unexpected(tx.set_position_fast(sid(0), p7500()));
        // Other servos and other commands keep the masked header.
        let mut port = slow_bus(false, vec![vec![0x81, P7500_H, P7500_L], vec![0xA0, 4, 30]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_unexpected(tx.set_position_fast(sid(ID1), p7500()));
        assert_unexpected(tx.read_temperature(sid(0)));
    }

    #[test]
    fn servo_0_at_115200_on_a_wrongly_declared_echoing_link_is_not_read_as_measured() {
        let mut port = slow_bus(true, vec![vec![0x80, P7500_H, P7500_L]; 2]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        let other = Position::new(9000).unwrap();
        assert_unexpected(tx.set_position(sid(0), other));
        assert_unexpected(tx.set_position_fast(sid(0), other));
    }

    // --- EEPROM writes ----------------------------------------------------------

    fn eeprom_image() -> [u8; 64] {
        let mut d = [0u8; 64];
        for (i, b) in d.iter_mut().enumerate() {
            *b = (i % 7) as u8;
        }
        (d[0], d[1]) = (0x5, 0xA);
        (d[14], d[15]) = (0x0, 0x4); // flags: only the fixed bit
        (d[26], d[27]) = (0x0, 0xA); // 115200 bps
        (d[28], d[29]) = (0x5, 0x0); // temperature limit 80
        (d[56], d[57]) = (0x0, ID1);
        d
    }

    fn eeprom_reply(image: [u8; 64]) -> Vec<u8> {
        let mut reply = vec![0x21, 0x00];
        reply.extend_from_slice(&image);
        reply
    }

    const CONFIRMED: EepromWrite = EepromWrite {
        power_cycled_since_parameter_writes: true,
        change_baud_rate: false,
    };

    fn with(mut d: [u8; 64], index: usize, byte: u8) -> [u8; 64] {
        d[index] = byte;
        d
    }

    /// Number of bytes a fresh read puts on the wire.
    const READ_ONLY: usize = 2;

    /// Run a write of `new` against a servo holding `old` that reads back `after`.
    fn write_over(
        old: [u8; 64],
        new: [u8; 64],
        after: [u8; 64],
        confirm: EepromWrite,
    ) -> (Result<()>, usize) {
        let (mut port, log) = bus(
            true,
            vec![eeprom_reply(old), vec![0x41, 0x00], eeprom_reply(after)],
        );
        let result =
            IcsTransaction::new(&mut port).write_eeprom(sid(ID1), &Eeprom::new(new), confirm);
        (result, written(&log).len())
    }

    #[test]
    fn a_checked_eeprom_write_reads_writes_and_reads_back() {
        let new = with(eeprom_image(), 4, 0x3); // speed
        let (result, sent) = write_over(eeprom_image(), new, new, CONFIRMED);
        result.unwrap();
        assert_eq!(sent, 2 + 66 + 2);
    }

    #[test]
    fn eeprom_write_needs_the_power_cycle_confirmation() {
        let image = eeprom_image();
        let (result, sent) = write_over(image, image, image, EepromWrite::default());
        assert!(
            matches!(result, Err(CliError::InvalidArgument(_))),
            "{result:?}"
        );
        assert_eq!(sent, 0);
    }

    #[test]
    fn eeprom_write_refuses_to_change_what_it_must_not() {
        let old = eeprom_image();
        // Reserved calibration bytes 25-26, 33-50, 55-56, the ID and the baud rate.
        let protected = [24, 25, 32, 49, 54, 55, 56, 57, 26, 27];
        for index in protected {
            let new = with(old, index, old[index] ^ 0x1);
            let (result, sent) = write_over(old, new, new, CONFIRMED);
            assert!(result.is_err(), "byte {}", index + 1);
            assert_eq!(sent, READ_ONLY, "byte {} reached the servo", index + 1);
        }
        // The fixed flag bit must stay 1.
        let (result, sent) = write_over(old, with(old, 15, 0), old, CONFIRMED);
        assert!(result.is_err());
        assert_eq!(sent, READ_ONLY);
    }

    #[test]
    fn eeprom_write_refuses_when_the_fresh_read_is_not_this_servos_image() {
        let new = eeprom_image();
        for old in [with(new, 0, 0), with(with(new, 56, 0), 57, 2)] {
            let (result, sent) = write_over(old, new, new, CONFIRMED);
            assert!(result.is_err());
            assert_eq!(sent, READ_ONLY);
        }
    }

    #[test]
    fn the_baud_rate_changes_only_when_asked_and_only_to_a_documented_code() {
        let old = eeprom_image();
        let change = EepromWrite {
            change_baud_rate: true,
            ..CONFIRMED
        };
        let new = with(old, 27, 0x0); // 1.25 Mbps
        write_over(old, new, new, change).0.unwrap();
        let (result, sent) = write_over(old, with(old, 27, 0x5), old, change);
        assert!(result.is_err());
        assert_eq!(sent, READ_ONLY);
    }

    #[test]
    fn eeprom_write_compares_the_read_back() {
        let old = eeprom_image();
        let new = with(old, 4, 0x3);
        let (result, _) = write_over(old, new, old, CONFIRMED);
        assert_failed_at(result, WriteStage::ReadBack);
        // The FREE flag is read-only and follows the servo's state (p.25).
        write_over(old, new, with(new, 15, 0x6), CONFIRMED)
            .0
            .unwrap();
    }

    #[test]
    fn eeprom_write_is_refused_after_a_ram_write_through_this_port() {
        // Reading EEPROM returns RAM (manual p.16): writing that image back would
        // make the temporary value permanent.
        type RamWrite = fn(&mut IcsTransaction<'_>);
        let writes: [RamWrite; 5] = [
            |tx| drop(tx.write_stretch(sid(ID1), Stretch::new(9).unwrap())),
            |tx| drop(tx.write_speed(sid(ID1), Speed::new(9).unwrap())),
            |tx| drop(tx.write_current_limit(sid(ID1), CurrentLimit::new(9).unwrap())),
            |tx| drop(tx.write_temperature_limit(sid(ID1), Temperature::new(9).unwrap())),
            |tx| drop(tx.generic_write(sid(ID1), 0, &[1])),
        ];
        for write in writes {
            let (mut port, log) = bus(true, vec![vec![]]);
            write(&mut IcsTransaction::new(&mut port));
            let before = written(&log).len();
            // A new transaction on the same port still knows.
            let mut tx = IcsTransaction::new(&mut port);
            let result = tx.write_eeprom(sid(ID1), &Eeprom::new(eeprom_image()), CONFIRMED);
            assert!(
                matches!(result, Err(CliError::InvalidArgument(_))),
                "{result:?}"
            );
            assert_eq!(written(&log).len(), before);
        }
    }

    // --- ID commands (manual p.21-22) --------------------------------------------

    #[test]
    fn a_missing_servo_on_a_wrongly_declared_echoing_link_is_not_id_31() {
        let (mut port, _log) = bus(true, vec![vec![]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_unexpected(tx.read_id());
        let (mut port, _log) = bus(true, vec![vec![]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_failed_at(tx.write_id(sid(5)), WriteStage::IdAcknowledge);
    }

    #[test]
    fn id_replies_are_checked() {
        for reply in [vec![0x14], vec![0x74], vec![0xF4, 0x00]] {
            let (mut port, _log) = bus(true, vec![reply]);
            assert!(IcsTransaction::new(&mut port).read_id().is_err());
        }
        // The servo answers with another ID than the one written.
        let (mut port, _log) = bus(true, vec![vec![0xE3]]);
        assert_failed_at(
            IcsTransaction::new(&mut port).write_id(sid(20)),
            WriteStage::IdAcknowledge,
        );
        // Something else than our frame comes back as the echo.
        let (mut port, _log) = bus(false, vec![vec![0xFF, 0x00, 0x00, 0x01, 0xF4]]);
        assert_unexpected(IcsTransaction::new(&mut port).read_id());
    }

    #[test]
    fn id_commands_wait_at_least_500_ms_and_restore_the_timeout() {
        let (mut port, log) = bus(true, vec![vec![0xF4]]);
        let mut tx = IcsTransaction::new(&mut port);
        let _ = tx.read_id().unwrap();
        assert_eq!(tx.timeout(), Duration::from_millis(10));
        let waited = log.lock().unwrap().longest_read_timeout;
        assert!(waited >= Duration::from_millis(500), "{waited:?}");
        // Also restored when the servo stays silent.
        assert!(tx.write_id(sid(20)).is_err());
        assert_eq!(tx.timeout(), Duration::from_millis(10));
    }

    #[test]
    fn a_damaged_echo_is_refused_even_before_a_good_reply() {
        let damaged = vec![0x81, 0x3A, 0x00, 0x01, P7500_H, P7500_L];
        let (mut port, _log) = bus(false, vec![damaged]);
        let mut tx = IcsTransaction::new(&mut port);
        assert_unexpected(tx.set_position_fast(sid(ID1), p7500()));
    }

    #[test]
    fn other_servos_at_115200_still_step_over_an_unannounced_echo() {
        let mut port = slow_bus(true, vec![vec![0x01, P7500_H, P7500_L]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(tx.set_position(sid(ID1), p7500()).unwrap().value(), 7500);
    }

    #[test]
    fn a_fresh_read_with_another_id_is_refused_even_if_the_image_agrees() {
        let other = with(eeprom_image(), 57, 2);
        let (result, sent) = write_over(other, other, other, CONFIRMED);
        assert!(result.is_err());
        assert_eq!(sent, READ_ONLY);
    }

    #[test]
    fn a_valid_new_baud_rate_still_needs_to_be_asked_for() {
        let old = eeprom_image();
        let new = with(old, 27, 0x0); // 1.25 Mbps
        let (result, sent) = write_over(old, new, new, CONFIRMED);
        assert!(result.is_err());
        assert_eq!(sent, READ_ONLY);
    }

    // --- a batch must not hand out an earlier cycle's angle ----------------------

    fn late_bus(replies: Vec<Vec<u8>>) -> (IcsSerialPort, crate::serial::fake::Late) {
        let (fake, _log) = FakePort::new(false, replies);
        let late = fake.late();
        (IcsSerialPort::from_port(Box::new(fake)), late)
    }

    fn arrives(late: &crate::serial::fake::Late, after: Duration, bytes: &[u8]) {
        let at = std::time::Instant::now() + after;
        late.lock().unwrap().push((at, bytes.to_vec()));
    }

    /// One batch cycle: send to every servo, then read.
    fn cycle(tx: &mut IcsTransaction<'_>, ids: &[u8]) -> (usize, Vec<Option<u16>>) {
        let ids: Vec<ServoId> = ids.iter().copied().map(sid).collect();
        for id in &ids {
            tx.send_position_no_response(*id, Position::new(9000).unwrap())
                .unwrap();
        }
        let mut buf = vec![0u8; ids.len() * 6];
        let mut out = vec![None; ids.len()];
        let n = tx
            .read_positions_batch_raw(&ids, &mut buf, &mut out)
            .unwrap();
        (n, out)
    }

    const R7500: [u8; 3] = [0x01, 0x3A, 0x4C];
    const R7600: [u8; 3] = [0x01, 0x3B, 0x30];
    const R7700: [u8; 3] = [0x01, 0x3C, 0x14];

    #[test]
    fn a_reply_that_arrives_between_batches_is_not_read_as_the_next_one() {
        let (mut port, late) = late_bus(vec![vec![], R7600.to_vec()]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(cycle(&mut tx, &[ID1]).0, 0);
        arrives(&late, Duration::ZERO, &R7500);
        assert_eq!(cycle(&mut tx, &[ID1]), (1, vec![Some(7600)]));
    }

    #[test]
    fn a_batch_shifted_by_a_late_reply_recovers_at_the_next_one() {
        // The first cycle cannot know that its reply is a late one; the reply it
        // should have read lands afterwards and must not become the next angle.
        let (mut port, late) = late_bus(vec![R7500.to_vec(), R7700.to_vec()]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(cycle(&mut tx, &[ID1]), (1, vec![Some(7500)]));
        arrives(&late, Duration::ZERO, &R7600);
        assert_eq!(cycle(&mut tx, &[ID1]), (1, vec![Some(7700)]));
    }

    #[test]
    fn a_batch_with_bytes_left_over_is_refused_whole() {
        let both = [R7500, R7600].concat();
        let (mut port, _late) = late_bus(vec![both, R7700.to_vec()]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(cycle(&mut tx, &[ID1]), (0, vec![None]));
        assert_eq!(cycle(&mut tx, &[ID1]), (1, vec![Some(7700)]));
    }

    #[test]
    fn a_batch_does_not_take_the_echo_of_servo_0_for_its_angle() {
        for ids in [&[0u8][..], &[0, 1][..]] {
            let mut port = slow_bus(true, vec![vec![0x80, P7500_H, P7500_L], R7600.to_vec()]);
            let mut tx = IcsTransaction::new(&mut port);
            tx.set_skip_echo(true);
            assert_eq!(cycle(&mut tx, ids), (0, vec![None; ids.len()]), "{ids:?}");
        }
    }

    #[test]
    fn servo_0_resting_at_the_commanded_angle_is_accepted() {
        // Its reply is byte for byte the command; with nothing behind it, it is
        // the reply.
        let at_target = vec![0x80, P7500_H, P7500_L];
        let mut port = slow_bus(false, vec![at_target; 3]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(tx.set_position(sid(0), p7500()).unwrap().value(), 7500);
        assert_eq!(tx.set_position_fast(sid(0), p7500()).unwrap().value(), 7500);
        tx.send_position_no_response(sid(0), p7500()).unwrap();
        let mut buf = [0u8; 3];
        let mut out = [None; 1];
        assert_eq!(
            tx.read_positions_batch(&[sid(0)], &mut buf, &mut out)
                .unwrap(),
            1
        );
    }

    // --- an angle outside the command range may be shifted bytes -----------------

    #[test]
    fn noise_before_the_reply_of_servo_0_is_not_returned_as_an_angle() {
        // 0x00 followed by 00 3A 4C reads as "servo 0 is at 58".
        type Call = fn(&mut IcsTransaction<'_>) -> Result<u16>;
        let calls: [Call; 2] = [
            |tx| tx.set_position_fast_raw(sid(0), p7500()),
            |tx| tx.set_position_raw(sid(0), p7500()),
        ];
        for call in calls {
            let noisy = vec![0x00, 0x00, P7500_H, P7500_L];
            let (mut port, _log) = bus(false, vec![noisy, vec![0x00, P7500_H, P7500_L]]);
            let mut tx = IcsTransaction::new(&mut port);
            tx.set_skip_echo(true);
            assert_unexpected(call(&mut tx));
            assert_eq!(call(&mut tx).unwrap(), 7500);
        }
    }

    #[test]
    fn three_bytes_alone_cannot_be_told_from_a_limp_servo_at_58() {
        // The same three bytes are the genuine reply of servo 0 turned to 58, so
        // while the fourth has not arrived there is nothing to refuse.
        let (mut port, _log) = bus(false, vec![vec![0x00, 0x00, 0x3A]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(tx.set_position_fast_raw(sid(0), p7500()).unwrap(), 58);
    }

    #[test]
    fn bytes_that_follow_an_out_of_range_angle_do_not_reach_the_next_call() {
        for (angle, typed) in [([0x1B, 0x2B], true), ([0x00, 0x3A], false)] {
            let first = vec![0x00, angle[0], angle[1]];
            let (mut port, late) = late_bus(vec![first, vec![0x00, P7500_H, P7500_L]]);
            let mut tx = IcsTransaction::new(&mut port);
            tx.set_skip_echo(true);
            if typed {
                assert!(tx.set_position_fast(sid(0), p7500()).is_err());
            } else {
                assert_eq!(tx.set_position_fast_raw(sid(0), p7500()).unwrap(), 58);
            }
            // The rest of a shifted reply, arriving after the call returned.
            arrives(&late, Duration::ZERO, &[0x4C]);
            assert_eq!(
                tx.set_position_fast_raw(sid(0), p7500()).unwrap(),
                7500,
                "typed: {typed}"
            );
        }
    }

    // --- a failed persistent write says where it failed --------------------------

    /// Run an EEPROM write of a changed speed against a servo answering `replies`.
    fn failed_write(replies: Vec<Vec<u8>>) -> String {
        let (mut port, _log) = bus(true, replies);
        let new = with(eeprom_image(), 4, 0x3);
        IcsTransaction::new(&mut port)
            .write_eeprom(sid(ID1), &Eeprom::new(new), CONFIRMED)
            .unwrap_err()
            .to_string()
    }

    const UNKNOWN: &str = "the servo's state is unknown: power-cycle it and read it again";

    #[test]
    fn a_failed_read_before_the_write_says_that_nothing_was_written() {
        let text = failed_write(vec![vec![]]);
        assert!(text.contains("reading before the write"), "{text}");
        assert!(text.contains("nothing was written"), "{text}");
        assert!(text.contains("Timeout"), "{text}");
        assert!(!text.contains("unknown"), "{text}");
    }

    #[test]
    fn a_lost_or_damaged_acknowledge_leaves_the_state_unknown() {
        for ack in [vec![], vec![0x41, 0x01], vec![0x42, 0x00]] {
            let text = failed_write(vec![eeprom_reply(eeprom_image()), ack]);
            assert!(text.contains("no valid acknowledge"), "{text}");
            assert!(text.contains("may have been written"), "{text}");
            assert!(text.contains(UNKNOWN), "{text}");
        }
    }

    #[test]
    fn a_failed_or_different_read_back_leaves_the_state_unknown() {
        for after in [vec![], eeprom_reply(eeprom_image())] {
            let text = failed_write(vec![eeprom_reply(eeprom_image()), vec![0x41, 0x00], after]);
            assert!(text.contains("read-back after the write"), "{text}");
            assert!(text.contains(UNKNOWN), "{text}");
        }
    }

    #[test]
    fn a_lost_acknowledge_of_an_id_write_leaves_the_id_unknown() {
        for reply in [vec![], vec![0xE3], vec![0x74]] {
            let (mut port, _log) = bus(true, vec![reply]);
            let text = IcsTransaction::new(&mut port)
                .write_id(sid(20))
                .unwrap_err()
                .to_string();
            assert!(text.contains("ID write: no valid acknowledge"), "{text}");
            assert!(text.contains(UNKNOWN), "{text}");
        }
    }

    // --- the RAM-write guard follows the servo to its new ID ---------------------

    #[test]
    fn an_id_change_does_not_evade_the_ram_write_guard() {
        // Acknowledged or not: the servo that was written may now be ID 5.
        for id_reply in [vec![0xE5], vec![]] {
            let (mut port, log) = bus(true, vec![vec![0x43, 0x02, 9], id_reply]);
            let mut tx = IcsTransaction::new(&mut port);
            let _ = tx.write_speed(sid(3), Speed::new(9).unwrap()).unwrap();
            let _ = tx.write_id(sid(5));
            let before = written(&log).len();
            let image = with(eeprom_image(), 57, 5);
            let result = tx.write_eeprom(sid(5), &Eeprom::new(image), CONFIRMED);
            assert!(
                matches!(result, Err(CliError::InvalidArgument(_))),
                "{result:?}"
            );
            assert_eq!(written(&log).len(), before);
        }
    }

    #[test]
    fn an_id_change_without_a_ram_write_leaves_eeprom_writes_allowed() {
        let image = with(eeprom_image(), 57, 5);
        let (mut port, _log) = bus(
            true,
            vec![
                vec![0xE5],
                [&[0x25, 0x00][..], &image].concat(),
                vec![0x45, 0x00],
                [&[0x25, 0x00][..], &image].concat(),
            ],
        );
        let mut tx = IcsTransaction::new(&mut port);
        let _ = tx.write_id(sid(5)).unwrap();
        tx.write_eeprom(sid(5), &Eeprom::new(image), CONFIRMED)
            .unwrap();
    }

    // --- scan reports a garbled reply and goes on --------------------------------

    #[test]
    fn scan_goes_on_past_a_garbled_reply_and_reports_it() {
        // 1 answers, 2 garbled, 3 answers, 4 reports a stretch of 0, 5 is silent.
        let (mut port, log) = bus(
            true,
            vec![
                vec![0x21, 0x01, 0x1E],
                vec![0x55, 0x01, 0x1E],
                vec![0x23, 0x01, 0x1E],
                vec![0x24, 0x01, 0x00],
            ],
        );
        let mut tx = IcsTransaction::new(&mut port);
        let text = tx.scan(1, 5).unwrap_err().to_string();
        assert!(text.contains("garbled reply from ID 2, 4"), "{text}");
        assert!(text.contains("answered: 1, 3"), "{text}");
        assert_eq!(written(&log).len(), 10, "all five were asked");
    }

    // --- checks that no earlier test would miss ----------------------------------

    #[test]
    fn only_servo_0_at_115200_can_be_mistaken_for_its_echo() {
        // Another servo resting at the commanded angle, with a byte behind it.
        let reply = vec![0x01, P7500_H, P7500_L, 0x00];
        let mut port = slow_bus(false, vec![reply.clone(), reply]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(tx.set_position(sid(ID1), p7500()).unwrap().value(), 7500);
        tx.drain_buffer().unwrap();
        assert_eq!(
            tx.set_position_fast(sid(ID1), p7500()).unwrap().value(),
            7500
        );
    }

    #[test]
    fn the_post_flush_delay_is_waited_out_before_reading() {
        let delay = Duration::from_millis(30);
        let (mut port, _log) = bus(false, vec![vec![0x01, P7500_H, P7500_L], vec![0xF4]]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        tx.set_post_flush_delay_us(30_000);
        let start = std::time::Instant::now();
        let _ = tx.set_position(sid(ID1), p7500()).unwrap();
        assert!(start.elapsed() >= delay, "{:?}", start.elapsed());
        let start = std::time::Instant::now();
        let _ = tx.read_id().unwrap();
        assert!(start.elapsed() >= delay + ID_QUIET, "{:?}", start.elapsed());
    }

    #[test]
    fn a_second_byte_shortly_after_the_id_reply_is_still_seen() {
        let (mut port, late) = late_bus(vec![vec![0xFF, 0x00, 0x00, 0x00, 0xF4]]);
        // Echo and first byte are there at once, the next byte 5 ms later.
        arrives(&late, Duration::from_millis(5), &[0x00]);
        assert_unexpected(IcsTransaction::new(&mut port).read_id());
    }

    #[test]
    fn a_failed_batch_makes_the_fast_path_drain() {
        let (mut port, late) = late_bus(vec![vec![0x02, P7500_H, P7500_L], R7700.to_vec()]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert_eq!(cycle(&mut tx, &[ID1]).0, 0);
        arrives(&late, Duration::ZERO, &R7500);
        assert_eq!(tx.set_position_fast_raw(sid(ID1), p7500()).unwrap(), 7700);
    }

    #[test]
    fn a_failed_id_command_makes_the_fast_path_drain() {
        let (mut port, late) = late_bus(vec![vec![], R7700.to_vec()]);
        let mut tx = IcsTransaction::new(&mut port);
        // No echo and no reply.
        tx.set_skip_echo(true);
        assert!(tx.read_id().is_err());
        arrives(&late, Duration::ZERO, &R7500);
        assert_eq!(tx.set_position_fast_raw(sid(ID1), p7500()).unwrap(), 7700);
    }

    #[test]
    fn a_drain_ends_the_stale_state() {
        let (mut port, _log) = bus(false, vec![vec![], R7700.to_vec()]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        assert!(tx.set_position_fast(sid(ID1), p7500()).is_err());
        let _ = tx.set_position_fast(sid(ID1), p7500()).unwrap();
        assert!(!port.is_stale());
    }

    #[test]
    fn the_free_flag_of_the_written_image_is_not_compared_either() {
        let image = with(eeprom_image(), 4, 0x3);
        // The image was read while the servo was free; it no longer is.
        write_over(eeprom_image(), with(image, 15, 0x6), image, CONFIRMED)
            .0
            .unwrap();
    }

    #[test]
    fn a_good_prefix_survives_noise_later_in_the_batch() {
        // Bytes wait behind the batch, but nothing says the slices before the
        // noise are not replies: not on a fast bus, not for servo 0 reporting
        // another angle than commanded, not on an echoing link.
        let noisy = vec![0x00, 0x02, P7500_H, P7500_L];
        // The angle each case's first servo reports; `cycle` commands 9000.
        for (first, slow, echo, angle) in [
            (1u8, false, false, 9000u16),
            (0, true, false, 7500),
            (0, true, true, 9000),
        ] {
            let header = if first == 0 && slow { 0x80 } else { first };
            let reply = vec![header, (angle >> 7) as u8, (angle & 0x7F) as u8];
            let replies = vec![reply, noisy.clone()];
            let mut port = if slow {
                slow_bus(echo, replies)
            } else {
                bus(echo, replies).0
            };
            let mut tx = IcsTransaction::new(&mut port);
            tx.set_skip_echo(!echo);
            assert_eq!(
                cycle(&mut tx, &[first, 2]),
                (1, vec![Some(angle), None]),
                "first {first}, slow {slow}, echo {echo}"
            );
        }
    }

    #[test]
    fn a_drain_by_the_caller_lets_the_next_batch_drain_again() {
        let (mut port, late) = late_bus(vec![vec![], R7700.to_vec()]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        // Sent and never read.
        tx.send_position_no_response(sid(ID1), p7500()).unwrap();
        tx.drain_buffer().unwrap();
        arrives(&late, Duration::ZERO, &R7500);
        assert_eq!(cycle(&mut tx, &[ID1]), (1, vec![Some(7700)]));
    }

    #[test]
    fn a_batch_read_that_fails_on_the_port_makes_the_fast_path_drain() {
        let (mut port, late) = late_bus(vec![vec![], R7700.to_vec()]);
        let mut tx = IcsTransaction::new(&mut port);
        tx.set_skip_echo(true);
        tx.send_position_no_response(sid(ID1), p7500()).unwrap();
        // An empty late entry makes the next read fail.
        arrives(&late, Duration::ZERO, &[]);
        let mut buf = [0u8; 3];
        let mut out = [None; 1];
        assert!(matches!(
            tx.read_positions_batch_raw(&[sid(ID1)], &mut buf, &mut out),
            Err(CliError::Io(_))
        ));
        arrives(&late, Duration::ZERO, &R7500);
        assert_eq!(tx.set_position_fast_raw(sid(ID1), p7500()).unwrap(), 7700);
    }
}
