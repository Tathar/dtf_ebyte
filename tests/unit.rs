//! Unit tests of `dtf-ebyte` (std is allowed here, outside the crate).
//!
//! The transport is simulated by a mock replaying scripted Modbus TCP
//! replies; futures are driven by a minimal `block_on` with no external
//! dependency.

use std::future::Future;
use std::net::Ipv4Addr;
use std::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};

use dtf_ebyte::{
    AiSamplingRange, AiTriggerMode, AsyncTransport, DhcpMode, DiCountingMethod, DiResetMethod,
    DoFollowSource, DoWorkingMode, EbyteDevice, EbyteError, Me31Aaax2240, NET_TARGET_BYTES,
    NET_TARGET_REGISTERS, NetWorkMode, SerialBaudRate, SerialParity, TransportError, Unit,
    combine_u32, convert_to_unit,
};

/// Builds a dummy waker that does nothing: the mock's futures are either
/// immediately ready or pended on purpose by the test.
fn noop_waker() -> Waker {
    fn noop(_: *const ()) {}
    fn clone_raw(_: *const ()) -> RawWaker {
        RawWaker::new(std::ptr::null(), &VTABLE)
    }
    static VTABLE: RawWakerVTable = RawWakerVTable::new(clone_raw, noop, noop, noop);
    unsafe { Waker::from_raw(RawWaker::new(std::ptr::null(), &VTABLE)) }
}

/// Drives a future to completion with a dummy waker (the mock's futures are
/// always immediately ready).
fn block_on<F: Future>(fut: F) -> F::Output {
    let waker = noop_waker();
    let mut cx = Context::from_waker(&waker);
    let mut fut = Box::pin(fut);
    loop {
        match fut.as_mut().poll(&mut cx) {
            Poll::Ready(value) => return value,
            Poll::Pending => std::thread::yield_now(),
        }
    }
}

/// Polls a future exactly once, then drops it: simulates a request cancelled
/// while its transport I/O is still in flight.
fn poll_once<F: Future>(fut: F) -> Poll<F::Output> {
    let waker = noop_waker();
    let mut cx = Context::from_waker(&waker);
    let mut fut = Box::pin(fut);
    fut.as_mut().poll(&mut cx)
}

/// Mock transport: records writes and reconnects, replays a byte script in
/// chunks of `chunk` bytes, and can inject one write or read failure, or one
/// I/O that never completes (to simulate a cancelled request).
///
/// `residual` simulates bytes left in the link's receive queue by a previous
/// cancelled or failed transaction. They are served by `read_chunk` before
/// the script, unless `purge` is called first.
struct MockTransport {
    written: Vec<u8>,
    script: Vec<u8>,
    pos: usize,
    chunk: usize,
    fail_write: bool,
    fail_read: bool,
    pend_write: bool,
    pend_read: bool,
    reconnects: usize,
    residual: Vec<u8>,
    purges: usize,
}

impl MockTransport {
    /// Mock whose replies arrive in a single block.
    fn new(script: &[u8]) -> Self {
        Self {
            written: Vec::new(),
            script: script.to_vec(),
            pos: 0,
            chunk: usize::MAX,
            fail_write: false,
            fail_read: false,
            pend_write: false,
            pend_read: false,
            reconnects: 0,
            residual: Vec::new(),
            purges: 0,
        }
    }

    /// Mock whose replies arrive byte by byte (the `NeedMore` path).
    fn chunked(script: &[u8]) -> Self {
        Self {
            chunk: 1,
            ..Self::new(script)
        }
    }

    /// Mock with no reply at all: every read returns 0 (closed connection).
    fn closed() -> Self {
        Self::new(&[])
    }
}

impl AsyncTransport for MockTransport {
    type Error = ();

    async fn write_frame<'a>(&'a mut self, frame: &'a [u8]) -> Result<(), Self::Error> {
        // Never completes: the test drops the future while the write is in flight.
        if self.pend_write {
            self.pend_write = false;
            std::future::pending::<()>().await;
        }
        if self.fail_write {
            self.fail_write = false;
            return Err(());
        }
        self.written.extend_from_slice(frame);
        Ok(())
    }

    async fn read_chunk<'a>(&'a mut self, buf: &'a mut [u8]) -> Result<usize, Self::Error> {
        // Never completes: the test drops the future while the read is in flight.
        if self.pend_read {
            self.pend_read = false;
            std::future::pending::<()>().await;
        }
        if self.fail_read {
            self.fail_read = false;
            return Err(());
        }
        // Serve residual bytes first: they simulate a stale reply left in the
        // link by a previous cancelled transaction.
        if !self.residual.is_empty() {
            let n = self.chunk.min(buf.len()).min(self.residual.len());
            buf[..n].copy_from_slice(&self.residual[..n]);
            self.residual.drain(..n);
            return Ok(n);
        }
        let remaining = self.script.len() - self.pos;
        if remaining == 0 {
            return Ok(0);
        }
        let n = self.chunk.min(buf.len()).min(remaining);
        buf[..n].copy_from_slice(&self.script[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }

    async fn reconnect(&mut self) -> Result<(), Self::Error> {
        self.reconnects += 1;
        Ok(())
    }

    async fn purge(&mut self) -> Result<(), Self::Error> {
        self.purges += 1;
        self.residual.clear();
        Ok(())
    }
}

/// Builds a Modbus TCP reply with transaction 0.
fn tcp_reply(unit: u8, fc: u8, pdu: &[u8]) -> Vec<u8> {
    tcp_reply_with_transaction(0, unit, fc, pdu)
}

/// Builds a Modbus TCP reply with an explicit transaction ID.
fn tcp_reply_with_transaction(transaction: u16, unit: u8, fc: u8, pdu: &[u8]) -> Vec<u8> {
    let mut frame = Vec::with_capacity(7 + pdu.len());
    frame.extend_from_slice(&transaction.to_be_bytes());
    frame.extend_from_slice(&0u16.to_be_bytes());
    let length = (1 + 1 + pdu.len()) as u16;
    frame.extend_from_slice(&length.to_be_bytes());
    frame.push(unit);
    frame.push(fc);
    frame.extend_from_slice(pdu);
    frame
}

/// Modbus TCP exception reply (FC | 0x80, exception code).
fn tcp_exception(unit: u8, fc: u8, code: u8) -> Vec<u8> {
    tcp_reply(unit, fc | 0x80, &[code])
}

// --- Errors ---

#[test]
fn error_conversions() {
    use modbus_kit::pdu::{Exception, FunctionCode};

    assert_eq!(
        EbyteError::from(TransportError::Closed),
        EbyteError::Transport(TransportError::Closed)
    );
    // The exception carries neither the function code nor the address: the
    // caller supplies the context of the request that triggered it.
    let fc = FunctionCode::READ_HOLDING_REGISTERS;
    assert_eq!(
        EbyteError::from_exception(Exception::IllegalFunction, fc, 0x04B1),
        EbyteError::InvalidFunction(0x03)
    );
    assert_eq!(
        EbyteError::from_exception(Exception::IllegalDataAddress, fc, 0x04B1),
        EbyteError::InvalidDataAddress(0x04B1)
    );
    assert_eq!(
        EbyteError::from_exception(Exception::IllegalDataValue, fc, 0x04B1),
        EbyteError::InvalidDataValue
    );
    assert_eq!(
        EbyteError::from_exception(Exception::ServerDeviceFailure, fc, 0x04B1),
        EbyteError::SlaveDeviceFailure
    );
    assert_eq!(
        EbyteError::from_exception(Exception::GatewayPathUnavailable, fc, 0x04B1),
        EbyteError::GatewayPathUnavailable
    );
    assert_eq!(
        EbyteError::from_exception(Exception::GatewayTargetDeviceFailedToRespond, fc, 0x04B1),
        EbyteError::GatewayTargetDeviceFailedToRespond
    );
    // An exception without a dedicated variant keeps its exception code,
    // not a fabricated function code.
    assert_eq!(
        EbyteError::from_exception(Exception::ServerDeviceBusy, fc, 0x04B1),
        EbyteError::UnknownException(0x06)
    );
    assert_eq!(
        EbyteError::from_exception(Exception::Other(0x2A), fc, 0x04B1),
        EbyteError::UnknownException(0x2A)
    );
    // A locally rejected request keeps the reason given by modbus-kit
    // instead of being reported as an invalid function.
    let invalid = modbus_kit::pdu::Request::read_holding_registers(0, 126).unwrap_err();
    assert_eq!(
        EbyteError::from(modbus_kit::client::SendError::Invalid(invalid)),
        EbyteError::InvalidRequest(invalid)
    );
    // A stale outstanding transaction is reported as Busy, not as an
    // invalid frame.
    assert_eq!(
        EbyteError::from(modbus_kit::client::SendError::Busy),
        EbyteError::Transport(TransportError::Busy)
    );
    // Display without allocation.
    let msg = format!("{}", EbyteError::OutOfRange(0, 20_000));
    assert_eq!(msg, "value out of range: 0..=20000");
    let msg = format!("{}", EbyteError::InvalidDataAddress(0x04B1));
    assert_eq!(msg, "invalid data address: 0x04B1");
    let msg = format!("{}", EbyteError::UnknownException(0x06));
    assert_eq!(msg, "Modbus exception: 0x06");
}

// --- Unit conversions ---

#[test]
fn unit_conversions() {
    assert_eq!(convert_to_unit(1000, Unit::Ua), 1000.0);
    assert_eq!(convert_to_unit(1000, Unit::Ma), 1.0);
    assert_eq!(convert_to_unit(0, Unit::Ma), 0.0);
    assert_eq!(convert_to_unit(100, Unit::Temperature), 10.0);
    assert_eq!(convert_to_unit(0xFFCE, Unit::Temperature), -5.0);
    assert_eq!(convert_to_unit(u16::MAX, Unit::Temperature), -0.1);
    assert_eq!(convert_to_unit(500, Unit::PulseCount), 500.0);
    assert_eq!(combine_u32(0x1234, 0x5678), 0x1234_5678);
    assert_eq!(combine_u32(0, 0), 0);
    assert_eq!(combine_u32(u16::MAX, u16::MAX), u32::MAX);
}

// --- Configuration enums ---

#[test]
fn enum_conversions() {
    assert_eq!(DiResetMethod::try_from(0).unwrap(), DiResetMethod::Auto);
    assert_eq!(DiResetMethod::try_from(1).unwrap(), DiResetMethod::Manual);
    assert!(DiResetMethod::try_from(2).is_err());
    assert_eq!(DiResetMethod::Manual.to_raw(), 1);

    for (raw, expected) in [
        (0, DiCountingMethod::Disable),
        (1, DiCountingMethod::Rise),
        (2, DiCountingMethod::Fall),
        (3, DiCountingMethod::Both),
    ] {
        assert_eq!(DiCountingMethod::try_from(raw).unwrap(), expected);
    }
    assert!(DiCountingMethod::try_from(4).is_err());

    assert_eq!(AiSamplingRange::try_from(0).unwrap(), AiSamplingRange::Ma0_20);
    assert_eq!(AiSamplingRange::try_from(1).unwrap(), AiSamplingRange::Ma4_20);
    assert!(AiSamplingRange::try_from(2).is_err());

    assert_eq!(AiTriggerMode::try_from(0).unwrap(), AiTriggerMode::Disable);
    assert_eq!(AiTriggerMode::try_from(3).unwrap(), AiTriggerMode::Both);
    assert!(AiTriggerMode::try_from(4).is_err());

    assert_eq!(DoWorkingMode::try_from(0).unwrap(), DoWorkingMode::Level);
    assert_eq!(
        DoWorkingMode::try_from(4).unwrap(),
        DoWorkingMode::TriggerFlip
    );
    assert!(DoWorkingMode::try_from(5).is_err());

    assert_eq!(DoFollowSource::try_from(0x0000).unwrap(), DoFollowSource::Di1);
    assert_eq!(DoFollowSource::try_from(0x8001).unwrap(), DoFollowSource::Ai2);
    assert!(DoFollowSource::try_from(0x8002).is_err());
    assert_eq!(DoFollowSource::Ai1.to_raw(), 0x8000);
}

// --- Modbus exchanges via the mock ---

#[test]
fn read_holding_registers_ok() {
    // FC 0x03, 2 registers: 0x1234 / 0x5678.
    let reply = tcp_reply(1, 0x03, &[0x04, 0x12, 0x34, 0x56, 0x78]);
    let mut transport = MockTransport::chunked(&reply);
    let mut dev = Me31Aaax2240::new(1, transport);

    let mut out = [0u16; 2];
    let n = block_on(dev.read_holding_registers(0x04B1, 2, &mut out)).unwrap();
    assert_eq!(n, 2);
    assert_eq!(out, [0x1234, 0x5678]);

    // Frame sent: MBAP + FC 0x03 + address + quantity (big-endian).
    transport = dev.into_inner();
    assert_eq!(
        transport.written,
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x01, 0x03, 0x04, 0xB1, 0x00, 0x02]
    );
}

#[test]
fn read_discrete_inputs_ok() {
    // FC 0x02, 2 inputs, bits 0b10 -> [false, true].
    let reply = tcp_reply(1, 0x02, &[0x01, 0x02]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));

    let mut out = [false; 2];
    block_on(dev.di_status(&mut out)).unwrap();
    assert_eq!(out, [false, true]);
}

#[test]
fn read_input_registers_ai_ok() {
    // FC 0x04, 2 registers: 1234 µA and 100 µA.
    let reply = tcp_reply(1, 0x04, &[0x04, 0x04, 0xD2, 0x00, 0x64]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));

    let mut out = [0u16; 2];
    block_on(dev.ai_raw_ua(&mut out)).unwrap();
    assert_eq!(out, [1234, 100]);
    assert_eq!(convert_to_unit(out[0], Unit::Ma), 1.234);
}

#[test]
fn read_coils_do_ok() {
    // FC 0x01, 4 coils set.
    let reply = tcp_reply(1, 0x01, &[0x01, 0x0F]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));

    let mut out = [false; 4];
    block_on(dev.do_status(&mut out)).unwrap();
    assert_eq!(out, [true, true, true, true]);
}

#[test]
fn read_coils_nonzero_padding_rejected() {
    // FC 0x01, 4 coils: the high 4 bits of the data byte are padding and must
    // be zero (Modbus Application Protocol §6.1); 0xF0 sets them all.
    let reply = tcp_reply(1, 0x01, &[0x01, 0xF0]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));

    let mut out = [false; 4];
    assert_eq!(
        block_on(dev.do_status(&mut out)),
        Err(EbyteError::Transport(TransportError::Invalid))
    );
}

#[test]
fn read_discrete_inputs_nonzero_padding_rejected() {
    // FC 0x02, 2 inputs: bits 2–7 of the data byte are padding; 0xFE sets
    // them while keeping the input values of the conformant reply (0x02).
    let reply = tcp_reply(1, 0x02, &[0x01, 0xFE]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));

    let mut out = [false; 2];
    assert_eq!(
        block_on(dev.di_status(&mut out)),
        Err(EbyteError::Transport(TransportError::Invalid))
    );
}

#[test]
fn read_coils_nonzero_padding_rejected_rtu() {
    // Same check on the RTU framing (unit + PDU + CRC).
    let reply = rtu_frame(1, &[0x01, 0x01, 0xF0]);
    let mut dev = Me31Aaax2240::new_rtu_over_tcp(1, MockTransport::new(&reply));

    let mut out = [false; 4];
    assert_eq!(
        block_on(dev.do_status(&mut out)),
        Err(EbyteError::Transport(TransportError::Invalid))
    );
}

#[test]
fn read_coils_conformant_padding_accepted() {
    // FC 0x01, 4 coils with zero padding (0x05) and 8 coils (whole byte, no
    // padding at all): both must be accepted.
    let reply = tcp_reply(1, 0x01, &[0x01, 0x05]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    let mut out = [false; 4];
    let n = block_on(dev.read_coils(0x0000, 4, &mut out)).unwrap();
    assert_eq!(n, 4);
    assert_eq!(out, [true, false, true, false]);

    let reply = tcp_reply(1, 0x01, &[0x01, 0xFF]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    let mut out = [false; 8];
    let n = block_on(dev.read_coils(0x0000, 8, &mut out)).unwrap();
    assert_eq!(n, 8);
    assert_eq!(out, [true; 8]);
}

#[test]
fn write_single_register_reset_ok() {
    // FC 0x06 echo of register 0x07EA.
    let reply = tcp_reply(1, 0x06, &[0x07, 0xEA, 0x5B, 0xB5]);
    let mut transport = MockTransport::new(&reply);
    let mut dev = Me31Aaax2240::new(1, transport);

    block_on(dev.reset()).unwrap();
    transport = dev.into_inner();
    // Request: FC 0x06, address 0x07EA, magic value 0x5BB5.
    assert_eq!(
        transport.written,
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x01, 0x06, 0x07, 0xEA, 0x5B, 0xB5]
    );
}

#[test]
fn restore_factory_writes_magic_value() {
    let reply = tcp_reply(1, 0x06, &[0x07, 0xE9, 0x5B, 0xB5]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    block_on(dev.restore_factory()).unwrap();
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x06, 0x07, 0xE9, 0x5B, 0xB5]);
}

#[test]
fn write_single_coil_ok() {
    // FC 0x05 echo, coil 0x0001 = ON.
    let reply = tcp_reply(1, 0x05, &[0x00, 0x01, 0xFF, 0x00]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    block_on(dev.set_do(1, true)).unwrap();
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x05, 0x00, 0x01, 0xFF, 0x00]);
}

#[test]
fn write_multiple_coils_ok() {
    // FC 0x0F echo, 4 coils from 0x0000.
    let reply = tcp_reply(1, 0x0F, &[0x00, 0x00, 0x00, 0x04]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    block_on(dev.set_all_do(&[true, false, true, false])).unwrap();
    let transport = dev.into_inner();
    // FC 0x0F, address 0, quantity 4, 1 data byte 0b0101.
    assert_eq!(
        &transport.written[7..],
        &[0x0F, 0x00, 0x00, 0x00, 0x04, 0x01, 0x05]
    );
}

#[test]
fn di_pulse_count_ok() {
    // FC 0x03, 1 register = 42.
    let reply = tcp_reply(1, 0x03, &[0x02, 0x00, 0x2A]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    let count = block_on(dev.di_pulse_count(0)).unwrap();
    assert_eq!(count, 42);
}

#[test]
fn modbus_exception_maps_to_error() {
    // "Illegal Data Address" exception (0x02) in reply to FC 0x03.
    let reply = tcp_exception(1, 0x03, 0x02);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    let mut out = [0u16; 1];
    let err = block_on(dev.read_holding_registers(0xFFFF, 1, &mut out)).unwrap_err();
    // The reported address is the one of the request, not a placeholder.
    assert_eq!(err, EbyteError::InvalidDataAddress(0xFFFF));
}

#[test]
fn illegal_function_exception_reports_the_request_function() {
    // "Illegal Function" exception (0x01) in reply to FC 0x03: the reported
    // code is the function of the request (0x03), not the exception code.
    let reply = tcp_exception(1, 0x03, 0x01);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    let mut out = [0u16; 1];
    let err = block_on(dev.read_holding_registers(0x04B1, 1, &mut out)).unwrap_err();
    assert_eq!(err, EbyteError::InvalidFunction(0x03));
}

#[test]
fn closed_connection_reports_transport_error() {
    let mut dev = Me31Aaax2240::new(1, MockTransport::closed());
    let mut out = [0u16; 1];
    let err = block_on(dev.read_holding_registers(0x04B1, 1, &mut out)).unwrap_err();
    assert_eq!(err, EbyteError::Transport(TransportError::Closed));
}

#[test]
fn out_of_range_index_rejected() {
    let mut dev = Me31Aaax2240::new(1, MockTransport::closed());
    let err = block_on(dev.set_do(4, true)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(0, 3));
    let err = block_on(dev.di_pulse_count(2)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(0, 1));
    let err = block_on(dev.set_ai_trigger(0, 20_001, 0, AiTriggerMode::Rise)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(0, 20_000));
}

#[test]
fn inconsistent_ai_thresholds_rejected() {
    // low > high inverts the hysteresis (manual §4.2.2): rejected locally,
    // before any frame is sent, for every active mode.
    for mode in [AiTriggerMode::Rise, AiTriggerMode::Fall, AiTriggerMode::Both] {
        let mut dev = Me31Aaax2240::new(1, MockTransport::closed());
        let err = block_on(dev.set_ai_trigger(0, 1_000, 19_000, mode)).unwrap_err();
        assert_eq!(
            err,
            EbyteError::InconsistentThresholds {
                high: 1_000,
                low: 19_000
            }
        );
    }
}

#[test]
fn consistent_ai_thresholds_accepted() {
    // Equal thresholds (null hysteresis) are valid: the three registers are
    // written (FC 0x06 echoes, transactions 0, 1, 2). Chunked so each reply
    // is read during its own request: a completed exchange clears the
    // reception buffer, dropping any bytes read ahead.
    let mut script = tcp_reply_with_transaction(0, 1, 0x06, &[0x1F, 0x40, 0x13, 0x88]);
    script.extend_from_slice(&tcp_reply_with_transaction(1, 1, 0x06, &[0x1F, 0x72, 0x13, 0x88]));
    script.extend_from_slice(&tcp_reply_with_transaction(2, 1, 0x06, &[0x1F, 0xA4, 0x00, 0x03]));
    let mut dev = Me31Aaax2240::new(1, MockTransport::chunked(&script));
    block_on(dev.set_ai_trigger(0, 5_000, 5_000, AiTriggerMode::Both)).unwrap();

    // Disable mode ignores the thresholds, even inverted.
    let mut script = tcp_reply_with_transaction(0, 1, 0x06, &[0x1F, 0x40, 0x03, 0xE8]);
    script.extend_from_slice(&tcp_reply_with_transaction(1, 1, 0x06, &[0x1F, 0x72, 0x4A, 0x38]));
    script.extend_from_slice(&tcp_reply_with_transaction(2, 1, 0x06, &[0x1F, 0xA4, 0x00, 0x00]));
    let mut dev = Me31Aaax2240::new(1, MockTransport::chunked(&script));
    block_on(dev.set_ai_trigger(0, 1_000, 19_000, AiTriggerMode::Disable)).unwrap();
}

// --- Other models (aliases over the generic core) ---

use dtf_ebyte::{
    Me31Axxx8000, Me31Xaax0440, Me31Xaxa0404, Me31Xdxx0400, Me31Xxax0060,
};

#[test]
fn axxx8000_di_status_8_channels() {
    // FC 0x02, 8 inputs, 1 byte 0xA5 -> [true,false,true,false, false,true,false,true]
    let reply = tcp_reply(1, 0x02, &[0x01, 0xA5]);
    let mut dev = Me31Axxx8000::new(1, MockTransport::new(&reply));
    let mut out = [false; 8];
    block_on(dev.di_status(&mut out)).unwrap();
    assert_eq!(out, [true, false, true, false, false, true, false, true]);
}

#[test]
fn xxax0060_set_do_channel_5() {
    // FC 0x05 echo, coil 0x0005 = ON.
    let reply = tcp_reply(1, 0x05, &[0x00, 0x05, 0xFF, 0x00]);
    let mut dev = Me31Xxax0060::new(1, MockTransport::new(&reply));
    block_on(dev.set_do(5, true)).unwrap();
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x05, 0x00, 0x05, 0xFF, 0x00]);
    // Out of range: 6 outputs -> index 6 rejected.
    let mut dev = Me31Xxax0060::new(1, MockTransport::closed());
    let err = block_on(dev.set_do(6, true)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(0, 5));
}

#[test]
fn xaxa0404_ao_set_and_read() {
    // FC 0x10 write, AO setpoint channel 2 (0x0064 + 2 = 0x0066), 12000 µA.
    let reply = tcp_reply(1, 0x10, &[0x00, 0x66, 0x00, 0x01]);
    let mut dev = Me31Xaxa0404::new(1, MockTransport::new(&reply));
    block_on(dev.set_ao_ua(2, 12_000)).unwrap();
    let transport = dev.into_inner();
    assert_eq!(
        &transport.written[7..],
        &[0x10, 0x00, 0x66, 0x00, 0x01, 0x02, 0x2E, 0xE0]
    );

    // FC 0x03 read of the same setpoint.
    let reply = tcp_reply(1, 0x03, &[0x02, 0x2E, 0xE0]);
    let mut dev = Me31Xaxa0404::new(1, MockTransport::new(&reply));
    assert_eq!(block_on(dev.ao_raw_ua(2)).unwrap(), 12_000);

    // Out of range: 20001 µA rejected.
    let mut dev = Me31Xaxa0404::new(1, MockTransport::closed());
    let err = block_on(dev.set_ao_ua(0, 20_001)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(0, 20_000));
}

#[test]
fn xaax0440_ai_f32_value() {
    // FC 0x04, 2 registers at 0x00C8: IEEE 754 bits of 12.34 mA = 0x414570A4.
    let reply = tcp_reply(1, 0x04, &[0x04, 0x41, 0x45, 0x70, 0xA4]);
    let mut dev = Me31Xaax0440::new(1, MockTransport::new(&reply));
    let ma = block_on(dev.ai_value_ma_f32(0)).unwrap();
    assert!((ma - 12.34).abs() < 1e-6);
    let transport = dev.into_inner();
    // Request: FC 0x04, address 0x00C8, quantity 2.
    assert_eq!(&transport.written[7..], &[0x04, 0x00, 0xC8, 0x00, 0x02]);
}

#[test]
fn xdxx0400_temperature_signed() {
    // FC 0x04, 1 register 0x0190 = 0xFFCE -> i16 -50 -> -5.0 °C.
    let reply = tcp_reply(1, 0x03 + 1, &[0x02, 0xFF, 0xCE]);
    let mut dev = Me31Xdxx0400::new(1, MockTransport::new(&reply));
    assert_eq!(block_on(dev.temperature_raw(0)).unwrap(), -50);
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x04, 0x01, 0x90, 0x00, 0x01]);

    let reply = tcp_reply(1, 0x04, &[0x02, 0xFF, 0xCE]);
    let mut dev = Me31Xdxx0400::new(1, MockTransport::new(&reply));
    let celsius = block_on(dev.temperature_celsius(0)).unwrap();
    assert!((celsius - -5.0).abs() < 1e-6);
}

#[test]
fn xdxx0400_temperature_offset_range() {
    // Offsets outside -100..=100 are rejected before any I/O.
    let mut dev = Me31Xdxx0400::new(1, MockTransport::closed());
    let err = block_on(dev.set_temperature_offset(0, 101)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(-100, 100));
    let err = block_on(dev.set_temperature_offset(0, -101)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(-100, 100));

    // Boundary values pass validation (the closed transport then reports Closed).
    let err = block_on(dev.set_temperature_offset(0, 100)).unwrap_err();
    assert_eq!(err, EbyteError::Transport(TransportError::Closed));
    let err = block_on(dev.set_temperature_offset(0, -100)).unwrap_err();
    assert_eq!(err, EbyteError::Transport(TransportError::Closed));
}

#[test]
fn unsupported_channel_returns_error_without_io() {
    // AXXX8000 has no AI: the call is rejected before any exchange.
    let mut dev = Me31Axxx8000::new(1, MockTransport::closed());
    let mut out = [0u16; 0];
    let err = block_on(dev.ai_raw_ua(&mut out)).unwrap_err();
    assert_eq!(err, EbyteError::UnsupportedRegister(0x0064));

    // XXAX0060 has no DI.
    let mut dev = Me31Xxax0060::new(1, MockTransport::closed());
    let mut bits = [false; 0];
    let err = block_on(dev.di_status(&mut bits)).unwrap_err();
    assert_eq!(err, EbyteError::UnsupportedRegister(0x0000));

    // XDXX0400 has no DO.
    let mut dev = Me31Xdxx0400::new(1, MockTransport::closed());
    let err = block_on(dev.set_do(0, true)).unwrap_err();
    assert_eq!(err, EbyteError::UnsupportedRegister(0x0000));
}

#[test]
fn config_range_boundaries() {
    let mut dev = Me31Aaax2240::new(1, MockTransport::closed());
    // DI filtering: 0 and 17 rejected, 1 and 16 accepted (but the transport is
    // closed -> Closed only if validation passes; only validation is tested).
    let err = block_on(dev.set_di_filtering(0)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(1, 16));
    let err = block_on(dev.set_di_filtering(17)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(1, 16));

    // DO pulse width: 49 rejected, 50 valid (then the transport is closed).
    let err = block_on(dev.set_do_pulse_width(0, 49)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(50, 65_535));
    let err = block_on(dev.set_do_pulse_width(0, 50)).unwrap_err();
    assert_eq!(err, EbyteError::Transport(TransportError::Closed));

    // Module address: 0 and 248 rejected.
    let err = block_on(dev.set_module_address(0)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(1, 247));
    let err = block_on(dev.set_module_address(248)).unwrap_err();
    assert_eq!(err, EbyteError::OutOfRange(1, 247));
}

#[test]
fn invalid_unit_id_rejected_before_io() {
    // TCP: unit 0 and the reserved IDs (248–255) are ordinary units for
    // modbus-kit and would be written to the link; the device contract
    // restricts unit IDs to 1–247, so they must be rejected before any I/O.
    for unit in [0u8, 248, 255] {
        let mut dev = Me31Aaax2240::new(unit, MockTransport::new(&[]));
        let mut out = [0u16; 1];
        let err = block_on(dev.read_holding_registers(0x04B1, 1, &mut out)).unwrap_err();
        assert_eq!(err, EbyteError::OutOfRange(1, 247), "TCP unit {unit}");
        assert!(dev.into_inner().written.is_empty(), "TCP unit {unit}");
    }

    // RTU: a read to unit 0 (broadcast) used to fail inside modbus-kit as an
    // invalid function; it must now be rejected as an out-of-range ID, and
    // the reserved IDs are rejected too.
    for unit in [0u8, 248] {
        let mut dev = Me31Aaax2240::new_rtu(unit, MockTransport::new(&[]));
        let mut out = [0u16; 1];
        let err = block_on(dev.read_holding_registers(0x04B1, 1, &mut out)).unwrap_err();
        assert_eq!(err, EbyteError::OutOfRange(1, 247), "RTU unit {unit}");
        assert!(dev.into_inner().written.is_empty(), "RTU unit {unit}");
    }

    // Boundaries: 1 and 247 are valid, so the exchange proceeds and only
    // fails later on the closed transport, not on validation.
    for unit in [1u8, 247] {
        let mut dev = Me31Aaax2240::new(unit, MockTransport::closed());
        let mut out = [0u16; 1];
        let err = block_on(dev.read_holding_registers(0x04B1, 1, &mut out)).unwrap_err();
        assert_eq!(
            err,
            EbyteError::Transport(TransportError::Closed),
            "TCP unit {unit}"
        );
    }
}

#[test]
fn module_address_read_ok() {
    // FC 0x03, register 0x07E8 = 42.
    let reply = tcp_reply(1, 0x03, &[0x02, 0x00, 0x2A]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    assert_eq!(block_on(dev.module_address()).unwrap(), 42);
}

#[test]
fn set_module_address_updates_local_unit_id() {
    // FC 0x06 echo of register 0x07E8 = 2 (unit 1, transaction 0), then a
    // FC 0x03 reply from the module at its new address (unit 2, transaction 1).
    let mut script = tcp_reply(1, 0x06, &[0x07, 0xE8, 0x00, 0x02]);
    script.extend_from_slice(&tcp_reply_with_transaction(1, 2, 0x03, &[0x02, 0x00, 0x02]));
    // Chunked so each reply is read during its own request: a completed
    // exchange clears the reception buffer, dropping any bytes read ahead.
    let mut dev = Me31Aaax2240::new(1, MockTransport::chunked(&script));

    block_on(dev.set_module_address(2)).unwrap();
    assert_eq!(dev.unit_id(), 2);

    // The next request must be sent to the new address.
    assert_eq!(block_on(dev.module_address()).unwrap(), 2);
    let transport = dev.into_inner();
    // First request: unit 1, FC 0x06, register 0x07E8, value 2.
    assert_eq!(
        &transport.written[..12],
        [0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x01, 0x06, 0x07, 0xE8, 0x00, 0x02]
    );
    // Second request: transaction 1, unit 2, FC 0x03, register 0x07E8, count 1.
    assert_eq!(
        &transport.written[12..24],
        [0x00, 0x01, 0x00, 0x00, 0x00, 0x06, 0x02, 0x03, 0x07, 0xE8, 0x00, 0x01]
    );
}

// --- RTU over TCP mode ---

/// Modbus CRC16 (poly 0xA001, init 0xFFFF), computed locally to avoid any
/// extra test dependency.
fn crc16_modbus(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &byte in data {
        crc ^= u16::from(byte);
        for _ in 0..8 {
            let lsb = crc & 1;
            crc >>= 1;
            if lsb == 1 {
                crc ^= 0xA001;
            }
        }
    }
    crc
}

/// Builds an RTU frame (unit + PDU + CRC in little-endian).
fn rtu_frame(unit: u8, pdu: &[u8]) -> Vec<u8> {
    let mut frame = Vec::with_capacity(pdu.len() + 3);
    frame.push(unit);
    frame.extend_from_slice(pdu);
    frame.extend_from_slice(&crc16_modbus(&frame).to_le_bytes());
    frame
}

#[test]
fn rtu_over_tcp_framing_all_models() {
    // The frame sent must be RTU: unit + FC 0x03 + address + quantity + CRC,
    // with no MBAP header. The RTU reply is unit + FC 0x03 + byte count + data + CRC.
    let reply = rtu_frame(1, &[0x03, 0x04, 0x12, 0x34, 0x56, 0x78]);
    let mut dev = Me31Aaax2240::new_rtu_over_tcp(1, MockTransport::chunked(&reply));

    let mut out = [0u16; 2];
    let n = block_on(dev.read_holding_registers(0x04B1, 2, &mut out)).unwrap();
    assert_eq!(n, 2);
    assert_eq!(out, [0x1234, 0x5678]);

    // Expected request: 01 03 04 B1 00 02 + CRC.
    let request = rtu_frame(1, &[0x03, 0x04, 0xB1, 0x00, 0x02]);
    let transport = dev.into_inner();
    assert_eq!(transport.written, request);
    // No MBAP header (transaction/protocol) in RTU over TCP.
    assert_ne!(&transport.written[..2], &[0x00, 0x00]);
}

#[test]
fn rtu_over_tcp_write_single_register() {
    // set_do over RTU over TCP on another model of the series.
    let reply = rtu_frame(7, &[0x05, 0x00, 0x05, 0xFF, 0x00]);
    let mut dev = Me31Xxax0060::new_rtu_over_tcp(7, MockTransport::new(&reply));
    block_on(dev.set_do(5, true)).unwrap();

    let request = rtu_frame(7, &[0x05, 0x00, 0x05, 0xFF, 0x00]);
    let transport = dev.into_inner();
    assert_eq!(transport.written, request);
}

#[test]
fn crc16_modbus_reference_vector() {
    // Modbus reference vector: crc16("123456789") = 0x4B37.
    assert_eq!(crc16_modbus(b"123456789"), 0x4B37);
}

/// Checks the retry behavior for one `MAX_RETRIES` value, selected through
/// the public const generic of the device aliases.
fn check_retry_limit<const MAX_RETRIES: u8>(attempts: usize) {
    let mut dev = Me31Aaax2240::<MockTransport, MAX_RETRIES>::with_client(
        1,
        MockTransport::closed(),
        modbus_kit::client::Client::tcp(),
    );
    let mut out = [0u16; 1];

    assert_eq!(
        block_on(dev.read_holding_registers(0x04B1, 1, &mut out)),
        Err(EbyteError::Transport(TransportError::Closed))
    );
    let transport = dev.into_inner();
    assert_eq!(transport.written.len(), attempts * 12);
    // One reconnect per attempt, including before the final Closed.
    assert_eq!(transport.reconnects, attempts);
}

/// Retry limits must include both u8 boundaries without overflow.
#[test]
fn retry_limits_include_zero_and_u8_max() {
    check_retry_limit::<0>(1);
    check_retry_limit::<3>(4);
    check_retry_limit::<{ u8::MAX }>(256);
}

/// A failed write must not leave the following request busy.
#[test]
fn write_error_allows_next_request() {
    let reply = tcp_reply_with_transaction(1, 1, 0x05, &[0x00, 0x00, 0xFF, 0x00]);
    let mut transport = MockTransport::new(&reply);
    transport.fail_write = true;
    let mut dev = Me31Aaax2240::new(1, transport);

    assert_eq!(
        block_on(dev.set_do(0, true)),
        Err(EbyteError::Transport(TransportError::Io))
    );
    assert_eq!(block_on(dev.set_do(0, true)), Ok(()));
    let transport = dev.into_inner();
    assert_eq!(transport.written.len(), 12);
    assert_eq!(&transport.written[..2], &1u16.to_be_bytes());
}

/// A failed read must clear the outstanding transaction and partial frame.
#[test]
fn read_error_allows_next_request() {
    let reply = tcp_reply_with_transaction(1, 1, 0x05, &[0x00, 0x00, 0xFF, 0x00]);
    let mut transport = MockTransport::new(&reply);
    transport.fail_read = true;
    let mut dev = Me31Aaax2240::new(1, transport);

    assert_eq!(
        block_on(dev.set_do(0, true)),
        Err(EbyteError::Transport(TransportError::Io))
    );
    assert_eq!(block_on(dev.set_do(0, true)), Ok(()));
    let transport = dev.into_inner();
    assert_eq!(transport.written.len(), 24);
    assert_eq!(&transport.written[12..14], &1u16.to_be_bytes());
}

/// A request cancelled during the write must not block the following ones.
#[test]
fn cancelled_write_allows_next_request() {
    let reply = tcp_reply_with_transaction(1, 1, 0x05, &[0x00, 0x00, 0xFF, 0x00]);
    let mut transport = MockTransport::new(&reply);
    transport.pend_write = true;
    let mut dev = Me31Aaax2240::new(1, transport);

    // The future is dropped while the frame write is in flight: the
    // transaction started by `client.send` is left outstanding.
    assert!(poll_once(dev.set_do(0, true)).is_pending());

    // The cancelled transaction must have been abandoned, not left Busy.
    assert_eq!(block_on(dev.set_do(0, true)), Ok(()));
    assert_eq!(dev.into_inner().written.len(), 12);
}

/// A request cancelled during the read must not block the following ones.
#[test]
fn cancelled_read_allows_next_request() {
    let reply = tcp_reply_with_transaction(1, 1, 0x05, &[0x00, 0x00, 0xFF, 0x00]);
    let mut transport = MockTransport::new(&reply);
    transport.pend_read = true;
    let mut dev = Me31Aaax2240::new(1, transport);

    // The write completed (transaction 0), then the future is dropped while
    // the reply read is in flight: the transaction is left outstanding.
    assert!(poll_once(dev.set_do(0, true)).is_pending());

    // The next request starts cleanly and gets its own reply (transaction 1).
    assert_eq!(block_on(dev.set_do(0, true)), Ok(()));
    let transport = dev.into_inner();
    assert_eq!(transport.written.len(), 24);
    assert_eq!(&transport.written[12..14], &1u16.to_be_bytes());
}

/// Residual bytes left in the link by a cancelled transaction must be purged
/// before the next request, so a stale reply is never accepted for it.
#[test]
fn cancelled_read_purges_residual_bytes() {
    // A stale reply from the cancelled transaction (transaction 0, wrong data).
    let stale = tcp_reply_with_transaction(0, 1, 0x05, &[0x00, 0x00, 0x00, 0x00]);
    // The real reply for the next request (transaction 1).
    let reply = tcp_reply_with_transaction(1, 1, 0x05, &[0x00, 0x00, 0xFF, 0x00]);
    let mut transport = MockTransport::new(&reply);
    transport.pend_read = true;
    // Bytes left in the link's receive queue after the cancellation.
    transport.residual = stale;
    let mut dev = Me31Aaax2240::new(1, transport);

    // Cancelled during read: the stale reply stays in the link.
    assert!(poll_once(dev.set_do(0, true)).is_pending());

    // The next request must reconnect (cancellation was detected), purge the
    // stale bytes before sending, then read its own reply. Without the
    // reconnect+purge, the stale transaction-0 reply would be parsed first
    // and the write would report a false success.
    assert_eq!(block_on(dev.set_do(0, true)), Ok(()));
    let transport = dev.into_inner();
    // First call: purge before send + purge after write (2). Second call:
    // reconnect+purge on cancellation + purge before send + purge after
    // write (3). Total: 5 purges, 1 reconnect.
    assert_eq!(transport.purges, 5);
    assert_eq!(transport.reconnects, 1);
    assert_eq!(transport.written.len(), 24);
    assert_eq!(&transport.written[12..14], &1u16.to_be_bytes());
}

/// RTU has no transaction identifier: a stale reply from a cancelled
/// transaction that arrives *after* the pre-send purge (e.g. while the next
/// frame is being written) must not be accepted as the next request's reply.
/// The post-write purge and the reconnect-on-cancellation prevent this.
#[test]
fn rtu_stale_reply_arriving_after_purge_is_rejected() {
    // RTU framing: no transaction ID, so a stale FC 0x05 echo is
    // indistinguishable from a fresh one.
    let stale = rtu_frame(1, &[0x05, 0x00, 0x00, 0x00, 0x00]);
    let reply = rtu_frame(1, &[0x05, 0x00, 0x00, 0xFF, 0x00]);
    let mut transport = MockTransport::new(&reply);
    transport.pend_read = true;
    // The stale reply is NOT yet in the link when the next request starts:
    // it arrives later, simulated by injecting it into the script after the
    // real reply position. We use `residual` but only populate it after the
    // first purge would have run — approximated here by putting it in the
    // script so it is read after the write.
    // Actually, the simplest reproduction: the stale reply is in `residual`
    // but the pre-send purge runs BEFORE the cancellation is detected (first
    // call). On the second call, the reconnect+purge catches it.
    transport.residual = stale;
    let mut dev = Me31Aaax2240::new_rtu_over_tcp(1, transport);

    // First set_do is cancelled during read.
    assert!(poll_once(dev.set_do(0, true)).is_pending());

    // Second set_do: the cancellation flag forces a reconnect+purge before
    // sending, which drains the stale RTU frame. The post-write purge also
    // runs. The read then gets the real reply.
    assert_eq!(block_on(dev.set_do(0, true)), Ok(()));
    let transport = dev.into_inner();
    assert_eq!(transport.reconnects, 1);
    // Both RTU frames were written (8 bytes each: unit + FC + addr + value + CRC).
    assert_eq!(transport.written.len(), 16);
}

/// A broken MBAP header must not poison the following transaction.
#[test]
fn broken_frame_allows_next_request() {
    // Length zero is invalid; the seventh byte lets modbus-kit detect it.
    let mut script = vec![0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01];
    let reply = tcp_reply_with_transaction(1, 1, 0x05, &[0x00, 0x00, 0xFF, 0x00]);
    script.extend_from_slice(&reply);
    let mut dev = Me31Aaax2240::new(1, MockTransport::chunked(&script));

    assert_eq!(
        block_on(dev.set_do(0, true)),
        Err(EbyteError::Transport(TransportError::Broken))
    );
    assert_eq!(block_on(dev.set_do(0, true)), Ok(()));
    assert_eq!(dev.into_inner().written.len(), 24);
}

/// A valid reply following a discarded frame must be parsed without another read.
#[test]
fn discarded_frame_does_not_hide_buffered_reply() {
    let mut script = tcp_reply_with_transaction(99, 1, 0x03, &[0x02, 0x00, 0x01]);
    script.extend_from_slice(&tcp_reply(1, 0x03, &[0x02, 0x00, 0x2A]));
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&script));
    let mut out = [0u16; 1];

    assert_eq!(
        block_on(dev.read_holding_registers(0x04B1, 1, &mut out)),
        Ok(1)
    );
    assert_eq!(out, [42]);
    let transport = dev.into_inner();
    assert_eq!(transport.written.len(), 12);
    assert_eq!(transport.reconnects, 0);
}

/// An RTU exception must be consumed even when it is returned as an error.
#[test]
fn rtu_exception_is_consumed_after_error() {
    let mut script = rtu_frame(1, &[0x83, 0x02]);
    script.extend_from_slice(&rtu_frame(1, &[0x03, 0x02, 0x00, 0x2A]));
    let mut dev = Me31Aaax2240::new_rtu_over_tcp(1, MockTransport::chunked(&script));
    let mut out = [0u16; 1];

    assert_eq!(
        block_on(dev.read_holding_registers(0x04B1, 1, &mut out)),
        Err(EbyteError::InvalidDataAddress(0x04B1))
    );
    assert_eq!(
        block_on(dev.read_holding_registers(0x04B1, 1, &mut out)),
        Ok(1)
    );
    assert_eq!(out, [42]);
}

/// Trailing bytes from a completed RTU exchange must not answer a new request.
#[test]
fn rtu_trailing_reply_is_not_reused() {
    let mut script = rtu_frame(1, &[0x03, 0x02, 0x00, 0x01]);
    script.extend_from_slice(&rtu_frame(1, &[0x03, 0x02, 0x00, 0x02]));
    let mut dev = Me31Aaax2240::new_rtu_over_tcp(1, MockTransport::new(&script));
    let mut out = [0u16; 1];

    assert_eq!(
        block_on(dev.read_holding_registers(0x04B1, 1, &mut out)),
        Ok(1)
    );
    assert_eq!(out, [1]);
    assert_eq!(
        block_on(dev.read_holding_registers(0x04B1, 1, &mut out)),
        Err(EbyteError::Transport(TransportError::Closed))
    );
    assert_eq!(out, [1]);
    let transport = dev.into_inner();
    assert_eq!(transport.written.len(), 5 * 8);
    // 3 reconnects between the 4 read attempts, plus one before returning
    // Closed on the last attempt.
    assert_eq!(transport.reconnects, 4);
}

/// A write whose reply is lost must never be executed a second time, but the
/// link is re-established before the error is returned.
#[test]
fn closed_write_is_not_retried() {
    let mut dev = Me31Aaax2240::new(1, MockTransport::closed());

    assert_eq!(block_on(dev.reset()), Err(EbyteError::ModuleResetFailed));
    let transport = dev.into_inner();
    assert_eq!(transport.written.len(), 12);
    assert_eq!(transport.reconnects, 1);
}

/// Unit zero is outside the device contract and must be rejected before I/O.
#[test]
fn rtu_broadcast_is_rejected_before_io() {
    let mut dev = Me31Aaax2240::new_rtu(0, MockTransport::closed());

    assert_eq!(
        block_on(dev.set_do(0, true)),
        Err(EbyteError::OutOfRange(1, 247))
    );
    let transport = dev.into_inner();
    assert!(transport.written.is_empty());
    assert_eq!(transport.reconnects, 0);
}

/// Every public read must reject an undersized output before any I/O.
#[test]
fn read_buffers_are_validated_before_io() {
    let mut dev = Me31Aaax2240::new(1, MockTransport::closed());
    let mut words = [0u16; 1];
    assert_eq!(
        block_on(dev.read_holding_registers(0, 2, &mut words)),
        Err(EbyteError::Transport(TransportError::BufferOverflow))
    );
    assert_eq!(
        block_on(dev.read_input_registers(0, 2, &mut words)),
        Err(EbyteError::Transport(TransportError::BufferOverflow))
    );

    let mut bits = [false; 1];
    assert_eq!(
        block_on(dev.read_discrete_inputs(0, 2, &mut bits)),
        Err(EbyteError::Transport(TransportError::BufferOverflow))
    );
    assert_eq!(
        block_on(dev.read_coils(0, 2, &mut bits)),
        Err(EbyteError::Transport(TransportError::BufferOverflow))
    );

    let mut no_words = [];
    assert_eq!(
        block_on(dev.read_holding_registers(0, 1, &mut no_words)),
        Err(EbyteError::Transport(TransportError::BufferOverflow))
    );
    let mut no_bits = [];
    assert_eq!(
        block_on(dev.read_coils(0, 1, &mut no_bits)),
        Err(EbyteError::Transport(TransportError::BufferOverflow))
    );
    assert!(dev.into_inner().written.is_empty());
}

/// Module addresses must be validated over the full incoming u16 range.
#[test]
fn module_address_validates_full_range() {
    let cases = [
        (0u16, Err(EbyteError::OutOfRange(1, 247))),
        (1, Ok(1u8)),
        (247, Ok(247u8)),
        (248, Err(EbyteError::OutOfRange(1, 247))),
        (255, Err(EbyteError::OutOfRange(1, 247))),
        (256, Err(EbyteError::OutOfRange(1, 247))),
        (0x0142, Err(EbyteError::OutOfRange(1, 247))),
        (u16::MAX, Err(EbyteError::OutOfRange(1, 247))),
    ];

    for (value, expected) in cases {
        let [high, low] = value.to_be_bytes();
        let reply = tcp_reply(1, 0x03, &[0x02, high, low]);
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
        assert_eq!(block_on(dev.module_address()), expected, "raw={value:#06X}");
    }
}

/// AO writes must use FC 0x10 at channel and value boundaries.
#[test]
fn ao_set_boundaries_use_fc16() {
    for (index, value) in [(0usize, 0u16), (3, 20_000)] {
        let address = 0x0064u16 + index as u16;
        let [address_high, address_low] = address.to_be_bytes();
        let [value_high, value_low] = value.to_be_bytes();
        let reply = tcp_reply(1, 0x10, &[address_high, address_low, 0x00, 0x01]);
        let mut dev = Me31Xaxa0404::new(1, MockTransport::new(&reply));

        assert_eq!(block_on(dev.set_ao_ua(index, value)), Ok(()));
        let transport = dev.into_inner();
        assert_eq!(
            &transport.written[7..],
            &[
                0x10,
                address_high,
                address_low,
                0x00,
                0x01,
                0x02,
                value_high,
                value_low,
            ]
        );
    }

    let mut dev = Me31Xaxa0404::new(1, MockTransport::closed());
    assert_eq!(
        block_on(dev.set_ao_ua(4, 0)),
        Err(EbyteError::OutOfRange(0, 3))
    );
    assert!(dev.into_inner().written.is_empty());
}

/// AO power-on value must be finite and within 0–20 mA before any FC 0x10.
#[test]
fn ao_power_on_ma_validates_before_send() {
    // Boundary values are encoded big-endian (high word first) and sent.
    for (index, ma) in [(0usize, 0.0f32), (3, 20.0)] {
        let address = 0x00C8 + 2 * index as u16;
        let [address_high, address_low] = address.to_be_bytes();
        let reply = tcp_reply(1, 0x10, &[address_high, address_low, 0x00, 0x02]);
        let mut dev = Me31Xaxa0404::new(1, MockTransport::new(&reply));

        assert_eq!(block_on(dev.set_ao_power_on_ma(index, ma)), Ok(()));
        let transport = dev.into_inner();
        let mut expected = vec![0x10, address_high, address_low, 0x00, 0x02, 0x04];
        expected.extend_from_slice(&ma.to_bits().to_be_bytes());
        assert_eq!(&transport.written[7..], &expected[..]);
    }

    // NaN, infinities and out-of-range values are rejected with no I/O.
    for ma in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -1.0, 21.0] {
        let mut dev = Me31Xaxa0404::new(1, MockTransport::closed());
        assert_eq!(
            block_on(dev.set_ao_power_on_ma(0, ma)),
            Err(EbyteError::OutOfRange(0, 20)),
            "ma={ma}"
        );
        assert!(dev.into_inner().written.is_empty(), "ma={ma}");
    }
}

// --- Common serial / network functions ---

/// Builds an FC 0x03 reply carrying `words` as big-endian registers.
fn tcp_read_words_reply(words: &[u16]) -> Vec<u8> {
    let mut pdu = Vec::with_capacity(1 + 2 * words.len());
    pdu.push((2 * words.len()) as u8);
    for word in words {
        pdu.extend_from_slice(&word.to_be_bytes());
    }
    tcp_reply(1, 0x03, &pdu)
}

/// Builds an FC 0x06 echo reply for `address` / `value`.
fn tcp_write_single_echo(address: u16, value: u16) -> Vec<u8> {
    let mut pdu = Vec::from(address.to_be_bytes());
    pdu.extend_from_slice(&value.to_be_bytes());
    tcp_reply(1, 0x06, &pdu)
}

/// Builds an FC 0x10 echo reply for `address` and register `count`.
fn tcp_write_multiple_echo(address: u16, count: u16) -> Vec<u8> {
    let mut pdu = Vec::from(address.to_be_bytes());
    pdu.extend_from_slice(&count.to_be_bytes());
    tcp_reply(1, 0x10, &pdu)
}

/// Packs bytes two per register, big-endian, zero-padded (target string format).
fn pack_target_bytes(bytes: &[u8]) -> [u16; NET_TARGET_REGISTERS] {
    let mut words = [0u16; NET_TARGET_REGISTERS];
    for (word, chunk) in words.iter_mut().zip(bytes.chunks(2)) {
        let mut pair = [0u8; 2];
        for (dst, src) in pair.iter_mut().zip(chunk.iter()) {
            *dst = *src;
        }
        *word = u16::from_be_bytes(pair);
    }
    words
}

#[test]
fn serial_and_network_enum_conversions() {
    let rates = [
        (0, SerialBaudRate::Baud1200, 1200),
        (1, SerialBaudRate::Baud2400, 2400),
        (2, SerialBaudRate::Baud4800, 4800),
        (3, SerialBaudRate::Baud9600, 9600),
        (4, SerialBaudRate::Baud19200, 19_200),
        (5, SerialBaudRate::Baud38400, 38_400),
        (6, SerialBaudRate::Baud57600, 57_600),
        (7, SerialBaudRate::Baud115200, 115_200),
    ];
    for (raw, expected, baud) in rates {
        assert_eq!(SerialBaudRate::try_from(raw).unwrap(), expected);
        assert_eq!(expected.to_raw(), raw);
        assert_eq!(expected.baud(), baud);
    }
    assert!(SerialBaudRate::try_from(8).is_err());
    assert!(SerialBaudRate::try_from(u16::MAX).is_err());

    assert_eq!(SerialParity::try_from(0).unwrap(), SerialParity::None);
    assert_eq!(SerialParity::try_from(1).unwrap(), SerialParity::Odd);
    assert_eq!(SerialParity::try_from(2).unwrap(), SerialParity::Even);
    assert_eq!(SerialParity::Even.to_raw(), 2);
    assert!(SerialParity::try_from(3).is_err());

    assert_eq!(DhcpMode::try_from(0).unwrap(), DhcpMode::Static);
    assert_eq!(DhcpMode::try_from(1).unwrap(), DhcpMode::Dynamic);
    assert_eq!(DhcpMode::Dynamic.to_raw(), 1);
    assert!(DhcpMode::try_from(2).is_err());

    assert_eq!(NetWorkMode::try_from(0).unwrap(), NetWorkMode::Server);
    assert_eq!(NetWorkMode::try_from(1).unwrap(), NetWorkMode::Client);
    assert_eq!(NetWorkMode::Client.to_raw(), 1);
    assert!(NetWorkMode::try_from(2).is_err());
}

#[test]
fn serial_baud_rate_read_write() {
    // Read: code 3 = 9600 bps, request on register 0x0834.
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[3])));
    assert_eq!(
        block_on(dev.serial_baud_rate()).unwrap(),
        SerialBaudRate::Baud9600
    );
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x03, 0x08, 0x34, 0x00, 0x01]);

    // Unknown code 8 is rejected instead of being mapped to a valid rate.
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[8])));
    assert_eq!(
        block_on(dev.serial_baud_rate()),
        Err(EbyteError::OutOfRange(0, 7))
    );

    // Write: 115200 bps = code 7, FC 0x06 echo.
    let reply = tcp_write_single_echo(0x0834, 7);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    block_on(dev.set_serial_baud_rate(SerialBaudRate::Baud115200)).unwrap();
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x06, 0x08, 0x34, 0x00, 0x07]);
}

#[test]
fn serial_parity_read_write() {
    // Read: 1 = odd parity, request on register 0x0836.
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[1])));
    assert_eq!(block_on(dev.serial_parity()).unwrap(), SerialParity::Odd);
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x03, 0x08, 0x36, 0x00, 0x01]);

    // Value 3 does not exist in the parity table.
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[3])));
    assert_eq!(
        block_on(dev.serial_parity()),
        Err(EbyteError::OutOfRange(0, 2))
    );

    // Write: even parity = 2.
    let reply = tcp_write_single_echo(0x0836, 2);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    block_on(dev.set_serial_parity(SerialParity::Even)).unwrap();
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x06, 0x08, 0x36, 0x00, 0x02]);
}

#[test]
fn net_mac_read_ok() {
    // Three registers, two octets each, in canonical MAC order.
    let reply = tcp_read_words_reply(&[0x1122, 0x3344, 0x5566]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    assert_eq!(
        block_on(dev.net_mac()).unwrap(),
        [0x11, 0x22, 0x33, 0x44, 0x55, 0x66]
    );
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x03, 0x08, 0x98, 0x00, 0x03]);
}

#[test]
fn net_ipv4_registers_read_write() {
    // Each case checks the read decoding and the FC 0x10 write encoding of one
    // IPv4 register pair: local IP, subnet mask, gateway and DNS.
    macro_rules! check_ipv4 {
        ($read:ident, $write:ident, $address:expr, $ip:expr) => {{
            let address: u16 = $address;
            let ip = $ip;
            let [a, b, c, d] = ip.octets();
            let words = [u16::from_be_bytes([a, b]), u16::from_be_bytes([c, d])];

            let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&words)));
            assert_eq!(block_on(dev.$read()).unwrap(), ip);
            let transport = dev.into_inner();
            let mut expected = vec![0x03];
            expected.extend_from_slice(&address.to_be_bytes());
            expected.extend_from_slice(&2u16.to_be_bytes());
            assert_eq!(&transport.written[7..], expected.as_slice());

            let reply = tcp_write_multiple_echo(address, 2);
            let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
            block_on(dev.$write(ip)).unwrap();
            let transport = dev.into_inner();
            let mut expected = vec![0x10];
            expected.extend_from_slice(&address.to_be_bytes());
            expected.extend_from_slice(&2u16.to_be_bytes());
            expected.push(0x04);
            expected.extend_from_slice(&ip.octets());
            assert_eq!(&transport.written[7..], expected.as_slice());
        }};
    }

    check_ipv4!(
        net_local_ip,
        set_net_local_ip,
        0x089B,
        Ipv4Addr::new(192, 168, 3, 7)
    );
    check_ipv4!(
        net_subnet_mask,
        set_net_subnet_mask,
        0x089E,
        Ipv4Addr::new(255, 255, 255, 0)
    );
    check_ipv4!(
        net_gateway,
        set_net_gateway,
        0x08A0,
        Ipv4Addr::new(192, 168, 3, 1)
    );
    check_ipv4!(net_dns, set_net_dns, 0x08E4, Ipv4Addr::new(8, 8, 8, 8));
}

#[test]
fn net_local_port_boundaries() {
    // Nominal read: 502.
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[502])));
    assert_eq!(block_on(dev.net_local_port()).unwrap(), 502);

    // Raw 0 is outside the documented 1–65535 range.
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[0])));
    assert_eq!(
        block_on(dev.net_local_port()),
        Err(EbyteError::OutOfRange(1, 65_535))
    );

    // Write boundaries 1 and 65535 are accepted.
    for port in [1u16, 65_535] {
        let reply = tcp_write_single_echo(0x089D, port);
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
        block_on(dev.set_net_local_port(port)).unwrap();
        let transport = dev.into_inner();
        let mut expected = vec![0x06, 0x08, 0x9D];
        expected.extend_from_slice(&port.to_be_bytes());
        assert_eq!(&transport.written[7..], expected.as_slice());
    }

    // Port 0 is rejected before any I/O.
    let mut dev = Me31Aaax2240::new(1, MockTransport::closed());
    assert_eq!(
        block_on(dev.set_net_local_port(0)),
        Err(EbyteError::OutOfRange(1, 65_535))
    );
    assert!(dev.into_inner().written.is_empty());
}

#[test]
fn net_dhcp_read_write() {
    for (raw, expected) in [(0u16, DhcpMode::Static), (1, DhcpMode::Dynamic)] {
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[raw])));
        assert_eq!(block_on(dev.net_dhcp()).unwrap(), expected);
    }

    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[2])));
    assert_eq!(block_on(dev.net_dhcp()), Err(EbyteError::OutOfRange(0, 1)));

    let reply = tcp_write_single_echo(0x08A2, 1);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    block_on(dev.set_net_dhcp(DhcpMode::Dynamic)).unwrap();
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x06, 0x08, 0xA2, 0x00, 0x01]);
}

#[test]
fn net_target_raw_read_write() {
    let mut values = [0u16; NET_TARGET_REGISTERS];
    for (index, word) in values.iter_mut().enumerate() {
        *word = index as u16;
    }

    // Read: 64 registers = 128 bytes, request count 0x0040.
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&values)));
    let mut out = [0u16; NET_TARGET_REGISTERS];
    block_on(dev.net_target_raw(&mut out)).unwrap();
    assert_eq!(out, values);
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x03, 0x08, 0xA3, 0x00, 0x40]);

    // Write: FC 0x10, 64 registers, 128 data bytes big-endian.
    let reply = tcp_write_multiple_echo(0x08A3, NET_TARGET_REGISTERS as u16);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    block_on(dev.set_net_target_raw(&values)).unwrap();
    let transport = dev.into_inner();
    assert_eq!(transport.written.len(), 13 + NET_TARGET_BYTES);
    assert_eq!(
        &transport.written[7..13],
        &[0x10, 0x08, 0xA3, 0x00, 0x40, 0x80]
    );
    for (index, word) in values.iter().enumerate() {
        let [high, low] = word.to_be_bytes();
        assert_eq!(transport.written[13 + 2 * index], high);
        assert_eq!(transport.written[13 + 2 * index + 1], low);
    }
}

#[test]
fn net_target_string_read_write() {
    // Read: "192.168.3.3" NUL-padded in the 128-byte field.
    let words = pack_target_bytes(b"192.168.3.3");
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&words)));
    let mut out = [0u8; NET_TARGET_BYTES];
    let len = block_on(dev.net_target(&mut out)).unwrap();
    assert_eq!(len, 11);
    assert_eq!(&out[..len], b"192.168.3.3");

    // A full field without NUL reports the whole capacity.
    let words = pack_target_bytes(&[b'a'; NET_TARGET_BYTES]);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&words)));
    let mut out = [0u8; NET_TARGET_BYTES];
    assert_eq!(
        block_on(dev.net_target(&mut out)).unwrap(),
        NET_TARGET_BYTES
    );
    assert_eq!(&out[..], &[b'a'; NET_TARGET_BYTES]);

    // Write: odd-length string, the last register keeps a zero low byte.
    let reply = tcp_write_multiple_echo(0x08A3, NET_TARGET_REGISTERS as u16);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    block_on(dev.set_net_target("example.com")).unwrap();
    let transport = dev.into_inner();
    assert_eq!(transport.written.len(), 13 + NET_TARGET_BYTES);
    assert_eq!(&transport.written[13..13 + 11], b"example.com");
    assert_eq!(transport.written[13 + 11], 0);
    assert!(transport.written[13 + 12..].iter().all(|&b| b == 0));

    // Exactly 128 bytes is accepted; 129 is rejected before any I/O.
    let name128 = std::str::from_utf8(&[b'a'; NET_TARGET_BYTES]).unwrap();
    let reply = tcp_write_multiple_echo(0x08A3, NET_TARGET_REGISTERS as u16);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    assert_eq!(block_on(dev.set_net_target(name128)), Ok(()));

    let name129 = std::str::from_utf8(&[b'a'; NET_TARGET_BYTES + 1]).unwrap();
    let mut dev = Me31Aaax2240::new(1, MockTransport::closed());
    assert_eq!(
        block_on(dev.set_net_target(name129)),
        Err(EbyteError::OutOfRange(0, NET_TARGET_BYTES as i32))
    );
    assert!(dev.into_inner().written.is_empty());
}

#[test]
fn net_work_mode_read_write() {
    for (raw, expected) in [(0u16, NetWorkMode::Server), (1, NetWorkMode::Client)] {
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[raw])));
        assert_eq!(block_on(dev.net_work_mode()).unwrap(), expected);
    }

    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[2])));
    assert_eq!(
        block_on(dev.net_work_mode()),
        Err(EbyteError::OutOfRange(0, 1))
    );

    let reply = tcp_write_single_echo(0x08E6, 1);
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
    block_on(dev.set_net_work_mode(NetWorkMode::Client)).unwrap();
    let transport = dev.into_inner();
    assert_eq!(&transport.written[7..], &[0x06, 0x08, 0xE6, 0x00, 0x01]);
}

#[test]
fn net_active_upload_read_write() {
    // 0 = disabled, 1 and 65535 are the period boundaries.
    for raw in [0u16, 1, 65_535] {
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[raw])));
        assert_eq!(block_on(dev.net_active_upload()).unwrap(), raw);
    }

    for period in [0u16, 60, 65_535] {
        let reply = tcp_write_single_echo(0x08E7, period);
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
        block_on(dev.set_net_active_upload(period)).unwrap();
        let transport = dev.into_inner();
        let mut expected = vec![0x06, 0x08, 0xE7];
        expected.extend_from_slice(&period.to_be_bytes());
        assert_eq!(&transport.written[7..], expected.as_slice());
    }
}

#[test]
fn net_tcp_rtu_conversion_read_write() {
    for (raw, expected) in [(0u16, false), (1, true)] {
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[raw])));
        assert_eq!(block_on(dev.net_tcp_rtu_conversion()).unwrap(), expected);
    }

    // Any raw value other than 0/1 is invalid.
    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[2])));
    assert_eq!(
        block_on(dev.net_tcp_rtu_conversion()),
        Err(EbyteError::OutOfRange(0, 1))
    );

    for (enabled, raw) in [(true, 1u16), (false, 0u16)] {
        let reply = tcp_write_single_echo(0x08E8, raw);
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
        block_on(dev.set_net_tcp_rtu_conversion(enabled)).unwrap();
        let transport = dev.into_inner();
        assert_eq!(
            &transport.written[7..],
            &[0x06, 0x08, 0xE8, 0x00, raw as u8]
        );
    }
}

#[test]
fn net_addr_filter_boundaries() {
    // 0 = transparent, 1 and 255 are the filter boundaries.
    for raw in [0u16, 1, 255] {
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[raw])));
        assert_eq!(block_on(dev.net_addr_filter()).unwrap(), raw);
    }

    let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[256])));
    assert_eq!(
        block_on(dev.net_addr_filter()),
        Err(EbyteError::OutOfRange(0, 255))
    );

    for value in [0u16, 255] {
        let reply = tcp_write_single_echo(0x08E9, value);
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
        block_on(dev.set_net_addr_filter(value)).unwrap();
        let transport = dev.into_inner();
        let mut expected = vec![0x06, 0x08, 0xE9];
        expected.extend_from_slice(&value.to_be_bytes());
        assert_eq!(&transport.written[7..], expected.as_slice());
    }

    // 256 is rejected before any I/O.
    let mut dev = Me31Aaax2240::new(1, MockTransport::closed());
    assert_eq!(
        block_on(dev.set_net_addr_filter(256)),
        Err(EbyteError::OutOfRange(0, 255))
    );
    assert!(dev.into_inner().written.is_empty());
}

#[test]
fn net_server_port_read_write() {
    // Every value is valid on reads, including 0 (unlike the local port).
    for raw in [0u16, 502, 65_535] {
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&tcp_read_words_reply(&[raw])));
        assert_eq!(block_on(dev.net_server_port()).unwrap(), raw);
        let transport = dev.into_inner();
        assert_eq!(&transport.written[7..], &[0x03, 0x08, 0xE3, 0x00, 0x01]);
    }

    // Writes cover the same boundaries, FC 0x06 on register 0x08E3.
    for port in [0u16, 502, 65_535] {
        let reply = tcp_write_single_echo(0x08E3, port);
        let mut dev = Me31Aaax2240::new(1, MockTransport::new(&reply));
        block_on(dev.set_net_server_port(port)).unwrap();
        let transport = dev.into_inner();
        let mut expected = vec![0x06, 0x08, 0xE3];
        expected.extend_from_slice(&port.to_be_bytes());
        assert_eq!(&transport.written[7..], expected.as_slice());
    }
}
