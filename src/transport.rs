//! Async transport abstraction and Modbus frame exchange.
//!
//! The transport is generic ([`AsyncTransport`]): TCP, RS-485 or any other
//! link implementing frame writes and chunk reads. All frames go through
//! fixed-size buffers, with no allocation.

use core::fmt;
use core::future::Future;

use modbus_kit::MAX_ADU;
use modbus_kit::client::{Client, Received};
use modbus_kit::pdu::{Exception, FunctionCode, InvalidRequest, Problem, Request, Response};

use crate::error::EbyteError;

/// Maximum size of a Modbus ADU frame.
pub(crate) const MAX_FRAME: usize = MAX_ADU;

/// Possible errors of a raw transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TransportError {
    /// I/O error of the underlying link.
    Io,
    /// A previous transaction is still outstanding: the last exchange was
    /// cancelled before completing and its state could not be repaired.
    Busy,
    /// The connection is closed (read returned 0 bytes).
    Closed,
    /// The frame does not fit in the provided buffer.
    BufferOverflow,
    /// The received frame is invalid.
    Invalid,
    /// Received bytes discarded (out of transaction, noise...).
    Discarded,
    /// The frame is irreparably broken (no frame boundary can be found).
    ///
    /// The connection is re-established before this error is returned: on a
    /// stream transport the frame boundaries are undeterminable, so the link
    /// must be closed, otherwise residual bytes would be parsed as the next
    /// reply.
    Broken,
}

impl fmt::Display for TransportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            TransportError::Io => f.write_str("I/O error"),
            TransportError::Busy => f.write_str("previous transaction still outstanding"),
            TransportError::Closed => f.write_str("connection closed"),
            TransportError::BufferOverflow => f.write_str("buffer overflow"),
            TransportError::Invalid => f.write_str("invalid frame"),
            TransportError::Discarded => f.write_str("frame discarded"),
            TransportError::Broken => f.write_str("broken frame"),
        }
    }
}

impl core::error::Error for TransportError {}

/// Abstraction of an async frame transport.
///
/// A frame is written in one block ([`AsyncTransport::write_frame`]) then read
/// in chunks ([`AsyncTransport::read_chunk`]) until the reply is complete.
///
/// Communication timeout handling is the responsibility of the implementation:
/// each method must ensure it does not block indefinitely.
pub trait AsyncTransport {
    /// Error type of the underlying link.
    type Error: fmt::Debug;

    /// Writes a complete frame to the link.
    fn write_frame<'a>(
        &'a mut self,
        frame: &'a [u8],
    ) -> impl Future<Output = Result<(), Self::Error>> + 'a;

    /// Reads a chunk of received bytes into `buf`; returns how many bytes were
    /// read (`0` = connection closed).
    fn read_chunk<'a>(
        &'a mut self,
        buf: &'a mut [u8],
    ) -> impl Future<Output = Result<usize, Self::Error>> + 'a;

    /// Tries to re-establish the connection after an error.
    fn reconnect<'a>(&'a mut self) -> impl Future<Output = Result<(), Self::Error>> + 'a {
        async { Ok(()) }
    }

    /// Discards any bytes pending in the receive path of the link.
    ///
    /// Called before every request so that residual bytes from a previous
    /// cancelled or failed transaction cannot be parsed as the reply to the
    /// next one. The default implementation is a no-op; implementations on
    /// buffered links (serial, TCP) should drain their receive queue here.
    fn purge<'a>(&'a mut self) -> impl Future<Output = Result<(), Self::Error>> + 'a {
        async { Ok(()) }
    }
}

/// Static linear buffer accumulating the bytes received for one frame.
///
/// Reads fill [`FrameBuffer::free_slice_mut`]; [`FrameBuffer::commit_read`]
/// validates the written bytes and [`FrameBuffer::consume`] drops the bytes
/// already processed.
#[derive(Debug, Clone, Copy)]
pub(crate) struct FrameBuffer<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> FrameBuffer<N> {
    /// Creates an empty buffer.
    pub const fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }

    /// Number of bytes currently accumulated.
    ///
    /// Used by the defmt logging and the unit tests: unused in a default
    /// build, where the log macros are no-ops.
    #[allow(dead_code)]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Space still available for writing.
    pub const fn free(&self) -> usize {
        N - self.len
    }

    /// Slice still free, to be filled by a read.
    pub fn free_slice_mut(&mut self) -> &mut [u8] {
        &mut self.buf[self.len..]
    }

    /// Validates `n` bytes written into the free slice.
    pub fn commit_read(&mut self, n: usize) -> Result<(), TransportError> {
        if n > self.free() {
            return Err(TransportError::BufferOverflow);
        }
        self.len += n;
        Ok(())
    }

    /// Slice of received and validated bytes.
    pub fn filled_slice(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    /// Drops the first `n` processed bytes (clamped to the useful length).
    pub fn consume(&mut self, n: usize) {
        let step = n.min(self.len);
        self.buf.copy_within(step..self.len, 0);
        self.len -= step;
    }

    /// Empties the buffer.
    pub fn clear(&mut self) {
        self.len = 0;
    }
}

impl<const N: usize> Default for FrameBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Grouped access to a device's exchange organs.
///
/// A single `&mut self` call returns disjoint mutable borrows of the Modbus
/// state, the transport and the buffers: the default methods of
/// [`crate::EbyteDevice`] can thus pass them together to
/// `send_and_receive`.
///
/// This type is crate-internal: it appears in the signature of the sealed
/// trait [`crate::EbyteDevice`] but cannot be named outside the crate.
pub struct DeviceIo<'a, T: AsyncTransport> {
    /// Modbus client state (current transaction).
    pub(crate) client: &'a mut Client,
    /// Raw transport link.
    pub(crate) transport: &'a mut T,
    /// Frame transmission buffer.
    pub(crate) tx_buf: &'a mut [u8],
    /// Frame reception buffer.
    pub(crate) rx_buf: &'a mut FrameBuffer<MAX_ADU>,
    /// Set to `true` while a transport I/O is in flight. If the exchange
    /// future is cancelled mid-await, the flag stays `true` and the next
    /// `send_and_receive` call reconnects and purges the link before
    /// sending, so a stale reply from the cancelled transaction cannot be
    /// accepted as the reply to the next request (no transaction identifier
    /// exists in RTU to tell them apart).
    pub(crate) cancelled: &'a mut bool,
}

/// Repairs the exchange state when [`send_and_receive`] is cancelled.
///
/// `Client` keeps the outstanding transaction until the reply arrives or the
/// transaction is explicitly abandoned. If the future is dropped while
/// awaiting `write_frame` or `read_chunk`, no cleanup code runs and
/// `Client.waiting` would stay set: every later call would then fail with
/// `SendError::Busy`. On drop, this guard abandons the transaction and clears
/// the reception buffer. On every normal exit path this is a no-op: the
/// transaction is already resolved (`Received::Reply`/`Invalid` clear it, the
/// error paths abandon it) and the buffer is already cleared.
struct ExchangeGuard<'a> {
    client: &'a mut Client,
    rx_buf: &'a mut FrameBuffer<MAX_ADU>,
}

impl Drop for ExchangeGuard<'_> {
    /// Abandons the outstanding transaction and clears the reception buffer.
    fn drop(&mut self) {
        self.client.abandon();
        self.rx_buf.clear();
    }
}

/// Checks that the padding bits of a FC 0x01/0x02 reply are zero.
///
/// Modbus packs bits LSB-first and the unused high bits of the last data byte
/// must be zero (Modbus Application Protocol §6.1). modbus-kit decodes the
/// bits but does not inspect the padding, so a non-conformant frame would
/// otherwise be accepted silently. The check runs on the raw frame, the only
/// place where the received bytes are still available: `consumed` gives the
/// frame length, which identifies the framing — a TCP frame is 7 + PDU bytes
/// (MBAP header), an RTU frame 3 + PDU bytes (unit byte + trailing CRC), and
/// the two layouts cannot collide. Any other reply (exception, other function)
/// is left to modbus-kit's own validation.
fn check_bits_padding(
    frame: &[u8],
    consumed: usize,
    result: &Result<Response<'_>, Exception>,
) -> Result<(), TransportError> {
    let (function, bits) = match result {
        Ok(Response::ReadCoils(bits)) => (FunctionCode::READ_COILS, bits),
        Ok(Response::ReadDiscreteInputs(bits)) => (FunctionCode::READ_DISCRETE_INPUTS, bits),
        _ => return Ok(()),
    };
    let count = bits.len();
    let used = count % 8;
    if used == 0 {
        // Whole bytes: there is no padding.
        return Ok(());
    }
    let pdu_len = 2 + count.div_ceil(8);
    // Locate the PDU in the frame from its total length (see above).
    let offset = if consumed == 7 + pdu_len {
        7
    } else if consumed == 3 + pdu_len {
        1
    } else {
        return Err(TransportError::Invalid);
    };
    let Some(pdu) = frame.get(offset..offset + pdu_len) else {
        return Err(TransportError::Invalid);
    };
    // Defensive: the window must be the bits-read reply modbus-kit decoded.
    if pdu[0] != function.0 || pdu[1] != (pdu_len - 2) as u8 {
        return Err(TransportError::Invalid);
    }
    let padding = !((1u8 << used) - 1);
    if pdu[pdu_len - 1] & padding != 0 {
        return Err(TransportError::Invalid);
    }
    Ok(())
}

/// Encodes `request` for `unit_id`, sends it on the transport and reads the
/// reply into the reception buffer.
///
/// Read-only requests are retried at most `max_retries` times after a closed
/// connection. Writes are never replayed because their first execution may
/// already have reached the device. Whenever [`TransportError::Closed`] is
/// returned, the connection has been re-established first
/// ([`AsyncTransport::reconnect`]), so the next transaction does not run on
/// a closed transport. Unit IDs outside 1–247 are rejected
/// before any I/O on every framing (TCP, RTU, RTU-over-TCP), consistently
/// with the device contract that restricts unit IDs to 1–247.
///
/// `on_reply` receives the raw result from the module (response or exception)
/// and extracts the useful data into caller-provided buffers: no allocation.
/// The reception buffer is cleared after every terminal reply, including
/// errors, so trailing RTU bytes cannot be replayed. Buffered bytes are parsed
/// again before any new read, so a complete reply following a discarded frame
/// is never ignored.
///
/// A broken frame header makes the frame boundaries undeterminable on the
/// stream: the connection is re-established ([`AsyncTransport::reconnect`])
/// before [`TransportError::Broken`] is returned, so the next transaction
/// starts on a fresh stream instead of parsing residual bytes as its reply.
///
/// The exchange is cancellation-safe: if the returned future is dropped while
/// awaiting the transport, an [`ExchangeGuard`] abandons the outstanding
/// transaction and clears the reception buffer, so the next call starts from
/// a clean state instead of failing with `SendError::Busy` forever.
///
/// Before every request, [`AsyncTransport::purge`] discards residual bytes
/// left in the link by a previous cancelled or failed transaction, so a stale
/// reply cannot be accepted for the next request (stale value or false write
/// success). The purge is deferred to the next transaction because the
/// cancellation path (guard `Drop`) cannot run async cleanup.
pub(crate) async fn send_and_receive<T, R>(
    io: &mut DeviceIo<'_, T>,
    unit_id: u8,
    request: &Request<'_>,
    max_retries: u8,
    on_reply: impl FnOnce(Result<Response<'_>, Exception>) -> Result<R, EbyteError>,
) -> Result<R, EbyteError>
where
    T: AsyncTransport,
{
    log_info!(
        "Modbus request: unit={=u8}, max_retries={=u8}",
        unit_id,
        max_retries
    );

    // Custom function codes are rejected: their reply length is only known
    // when the line falls silent (RTU 3.5-character pause), which this
    // function never waits for. Only the typed requests built by the
    // `EbyteDevice` default methods are supported.
    if let Request::Custom { function, .. } = request {
        log_error!(
            "Modbus custom function rejected: unit={=u8}, function=0x{=u8:#04X}",
            unit_id,
            *function
        );
        return Err(EbyteError::InvalidRequest(InvalidRequest {
            function: FunctionCode(*function),
            problem: Problem::CustomFunction(*function),
        }));
    }
    // The device contract restricts unit IDs to 1–247 on every framing, but
    // modbus-kit only rejects part of the invalid range: on TCP, unit 0 and
    // the reserved IDs 248–255 are ordinary units that would be written to
    // the link, and on RTU a read to unit 0 (broadcast) fails inside `send`
    // as an invalid function rather than an out-of-range ID. Validate here,
    // before the guard is created, so no transaction state or I/O is touched.
    if !(1..=247).contains(&unit_id) {
        log_error!("Modbus unit ID rejected: unit={=u8}", unit_id);
        return Err(EbyteError::OutOfRange(1, 247));
    }
    // The guard holds the reborrows of the Modbus state and the reception
    // buffer for the whole exchange, so its Drop impl runs even when the
    // future is cancelled mid-transaction. `transport`, `tx_buf` and
    // `cancelled` stay borrowed directly from `io` (disjoint fields).
    let guard = ExchangeGuard {
        client: &mut *io.client,
        rx_buf: &mut *io.rx_buf,
    };
    let mut failures = 0u8;
    // `on_reply` is only consumed when a reply arrives (which ends the
    // function); the Option keeps the borrow checker happy across retries.
    let mut on_reply = Some(on_reply);
    'request: loop {
        // Reborrows are explicit: `&mut` is not `Copy`, the fields are not moved.
        // `client` and `rx_buf` are reborrowed through the guard, which holds
        // their borrow for the whole function.
        let client = &mut *guard.client;
        let transport = &mut *io.transport;
        let tx_buf = &mut *io.tx_buf;
        let rx_buf = &mut *guard.rx_buf;
        let cancelled = &mut *io.cancelled;

        // If the previous transaction was cancelled mid-I/O, a stale reply
        // may still be in flight on the link. RTU has no transaction
        // identifier to tell it apart from this request's reply, so the link
        // must be re-established and purged before sending. The flag stays
        // set during the cleanup: if this call is itself cancelled here, the
        // next one will retry the cleanup.
        if *cancelled {
            log_warn!("Modbus recovery after cancellation: unit={=u8}", unit_id);
            if transport.reconnect().await.is_err() {
                log_error!(
                    "Modbus reconnect failed after cancellation: unit={=u8}",
                    unit_id
                );
                return Err(EbyteError::Transport(TransportError::Io));
            }
            if transport.purge().await.is_err() {
                log_error!(
                    "Modbus purge failed after cancellation: unit={=u8}",
                    unit_id
                );
                return Err(EbyteError::Transport(TransportError::Io));
            }
            *cancelled = false;
        }

        // Drop residual bytes from a previous cancelled or failed transaction
        // before sending, so they cannot be parsed as this request's reply.
        if transport.purge().await.is_err() {
            log_error!("Modbus pre-transmit purge failed: unit={=u8}", unit_id);
            client.abandon();
            rx_buf.clear();
            return Err(EbyteError::Transport(TransportError::Io));
        }

        // Encode the request into the transmission buffer (never more than MAX_ADU).
        let frame_len = match client.send(unit_id, request, tx_buf) {
            Ok(frame_len) => frame_len,
            Err(err) => {
                let err = EbyteError::from(err);
                log_error!(
                    "Modbus request encoding failed: unit={=u8}, error={:?}",
                    unit_id,
                    err
                );
                return Err(err);
            }
        };
        // Only an RTU broadcast leaves no transaction outstanding. Reject it
        // before writing because this API requires a reply and excludes unit 0.
        if !client.is_waiting() {
            log_error!("Modbus request expects no reply: unit={=u8}", unit_id);
            return Err(EbyteError::OutOfRange(1, 247));
        }
        let frame = match tx_buf.get(..frame_len) {
            Some(frame) => frame,
            None => {
                log_error!(
                    "Modbus TX buffer overflow: unit={=u8}, frame_len={=usize}",
                    unit_id,
                    frame_len
                );
                client.abandon();
                rx_buf.clear();
                return Err(EbyteError::Transport(TransportError::BufferOverflow));
            }
        };
        log_debug!(
            "Modbus TX: unit={=u8}, len={=usize}, frame={=[u8]}",
            unit_id,
            frame_len,
            frame
        );

        // Mark the I/O as in-flight: if the future is dropped while awaiting
        // the write, the flag stays set and the next call will reconnect and
        // purge before sending, so the stale reply cannot be accepted.
        *cancelled = true;
        let write_result = transport.write_frame(frame).await;
        *cancelled = false;
        // A failed write leaves a transaction outstanding in modbus-kit; clear
        // all per-request state so a later call can start cleanly.
        if write_result.is_err() {
            log_error!("Modbus TX failed: unit={=u8}", unit_id);
            client.abandon();
            rx_buf.clear();
            return Err(EbyteError::Transport(TransportError::Io));
        }
        log_debug!("Modbus TX complete: unit={=u8}", unit_id);

        // Purge again after the write: a stale reply from a previously
        // cancelled transaction may have arrived while this frame was being
        // written. Without this second purge it would be parsed as this
        // request's reply (false write success or stale read value).
        if transport.purge().await.is_err() {
            log_error!("Modbus post-transmit purge failed: unit={=u8}", unit_id);
            client.abandon();
            rx_buf.clear();
            return Err(EbyteError::Transport(TransportError::Io));
        }

        // Parse before every read, then consume discarded bytes and parse again.
        // This preserves complete replies that share a chunk with noise.
        loop {
            // Bring the verdict back into an owned enum: the reply borrows the
            // reception buffer, so it can only be cleared after `on_reply` has
            // extracted the result.
            enum Action<R> {
                NeedMore,
                Reply(Result<R, EbyteError>),
                Invalid(EbyteError),
                Discarded(usize),
                Broken,
            }
            let action = match client.receive(rx_buf.filled_slice()) {
                Received::NeedMore => {
                    log_debug!(
                        "Modbus RX incomplete: unit={=u8}, buffered={=usize}",
                        unit_id,
                        rx_buf.len()
                    );
                    Action::NeedMore
                }
                Received::Reply { reply, consumed } => {
                    log_debug!(
                        "Modbus RX: unit={=u8}, consumed={=usize}, buffer={=[u8]}",
                        unit_id,
                        consumed,
                        rx_buf.filled_slice()
                    );
                    let result = match on_reply.take() {
                        Some(handler) => {
                            let decoded = reply.result();
                            // modbus-kit decodes the bits of a FC 0x01/0x02 reply
                            // without inspecting the padding bits: check them on
                            // the raw frame before handing the reply over.
                            match check_bits_padding(rx_buf.filled_slice(), consumed, &decoded) {
                                Ok(()) => handler(decoded),
                                Err(err) => Err(EbyteError::Transport(err)),
                            }
                        }
                        None => Err(EbyteError::Transport(TransportError::Invalid)),
                    };
                    Action::Reply(result)
                }
                Received::Invalid { error, .. } => Action::Invalid(EbyteError::from(error)),
                Received::Discarded { consumed, .. } => Action::Discarded(consumed),
                Received::Broken { .. } => Action::Broken,
            };
            match action {
                Action::NeedMore => {}
                Action::Reply(result) => {
                    match &result {
                        Ok(_) => log_info!("Modbus response OK: unit={=u8}", unit_id),
                        Err(_err) => log_error!(
                            "Modbus response error: unit={=u8}, error={:?}",
                            unit_id,
                            _err
                        ),
                    }
                    // Only one transaction is outstanding: trailing bytes cannot
                    // belong to a future request and must not be replayed in RTU.
                    rx_buf.clear();
                    return result;
                }
                Action::Invalid(err) => {
                    log_error!("Modbus RX invalid: unit={=u8}, error={:?}", unit_id, err);
                    rx_buf.clear();
                    return Err(err);
                }
                Action::Discarded(consumed) => {
                    log_warn!(
                        "Modbus RX discarded: unit={=u8}, consumed={=usize}, buffered={=usize}",
                        unit_id,
                        consumed,
                        rx_buf.len()
                    );
                    rx_buf.consume(consumed);
                    continue;
                }
                Action::Broken => {
                    log_error!(
                        "Modbus RX broken: unit={=u8}, buffered={=usize}",
                        unit_id,
                        rx_buf.len()
                    );
                    client.abandon();
                    rx_buf.clear();
                    // A broken header makes the frame boundaries
                    // undeterminable on the stream: modbus-kit requires the
                    // connection to be closed, otherwise residual bytes would
                    // be parsed as the next reply. Reconnect before returning
                    // so the next transaction starts on a fresh stream.
                    if transport.reconnect().await.is_err() {
                        log_error!(
                            "Modbus reconnect after broken frame failed: unit={=u8}",
                            unit_id
                        );
                        return Err(EbyteError::Transport(TransportError::Io));
                    }
                    return Err(EbyteError::Transport(TransportError::Broken));
                }
            }

            // More bytes are needed: fill the remaining fixed-capacity buffer.
            let chunk = rx_buf.free_slice_mut();
            if chunk.is_empty() {
                log_error!("Modbus RX buffer overflow: unit={=u8}", unit_id);
                client.abandon();
                rx_buf.clear();
                return Err(EbyteError::Transport(TransportError::BufferOverflow));
            }
            // Same cancellation tracking as for the write above.
            *cancelled = true;
            let read_result = transport.read_chunk(chunk).await;
            *cancelled = false;
            let n = match read_result {
                Ok(n) => n,
                Err(_) => {
                    log_error!("Modbus RX failed: unit={=u8}", unit_id);
                    client.abandon();
                    rx_buf.clear();
                    return Err(EbyteError::Transport(TransportError::Io));
                }
            };
            if n == 0 {
                client.abandon();
                rx_buf.clear();
                // Replaying a write could execute it twice: writes are never
                // retried. Reads are retried up to `max_retries`, checking the
                // limit before incrementing so u8::MAX cannot overflow. In
                // every case the link is re-established before returning, so
                // the next transaction does not run on a closed transport.
                let retry = request.is_read_only() && failures < max_retries;
                if retry {
                    failures += 1;
                }
                log_warn!(
                    "Modbus connection closed: unit={=u8}, retry={=bool}, failure={=u8}, max_retries={=u8}",
                    unit_id,
                    retry,
                    failures,
                    max_retries
                );
                if transport.reconnect().await.is_err() {
                    log_error!("Modbus reconnect after close failed: unit={=u8}", unit_id);
                    return Err(EbyteError::Transport(TransportError::Io));
                }
                if !retry {
                    return Err(EbyteError::Transport(TransportError::Closed));
                }
                continue 'request;
            }
            if let Err(err) = rx_buf.commit_read(n) {
                log_error!(
                    "Modbus RX invalid chunk length: unit={=u8}, len={=usize}, error={:?}",
                    unit_id,
                    n,
                    err
                );
                client.abandon();
                rx_buf.clear();
                return Err(err.into());
            }
            log_debug!(
                "Modbus RX chunk: unit={=u8}, len={=usize}, buffer={=[u8]}",
                unit_id,
                n,
                rx_buf.filled_slice()
            );
        }
    }
}

/// Converts an invalid-request error into a device error.
///
/// Used by the default methods of [`crate::EbyteDevice`] when building
/// Modbus requests. The reason given by `modbus-kit` (invalid count, address
/// overflow...) is preserved as-is in [`EbyteError::InvalidRequest`].
pub(crate) fn invalid_request(err: modbus_kit::pdu::InvalidRequest) -> EbyteError {
    EbyteError::InvalidRequest(err)
}

#[cfg(test)]
mod tests {
    use super::{FrameBuffer, TransportError};

    /// Checks the buffer bounds: committing beyond capacity fails and leaves
    /// the buffer unchanged, consuming is clamped to the useful length.
    #[test]
    fn frame_buffer_bounds() {
        let mut buf = FrameBuffer::<8>::new();
        assert_eq!(buf.len(), 0);
        assert_eq!(buf.free(), 8);

        buf.free_slice_mut()[..3].copy_from_slice(&[1, 2, 3]);
        assert!(buf.commit_read(3).is_ok());
        assert_eq!(buf.len(), 3);
        assert_eq!(buf.filled_slice(), &[1, 2, 3]);
        assert_eq!(buf.free(), 5);

        // Commit beyond capacity: error, buffer unchanged.
        assert_eq!(buf.commit_read(6), Err(TransportError::BufferOverflow));
        assert_eq!(buf.len(), 3);

        // Consume more than the length: clamped to the useful length.
        buf.consume(10);
        assert_eq!(buf.len(), 0);

        buf.free_slice_mut()[..5].copy_from_slice(&[9, 8, 7, 6, 5]);
        assert!(buf.commit_read(5).is_ok());
        buf.consume(2);
        assert_eq!(buf.filled_slice(), &[7, 6, 5]);
        buf.clear();
        assert_eq!(buf.len(), 0);
    }
}
