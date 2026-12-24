//! Generic [`EbyteDevice`] trait and operations shared by all Ebyte modules.
//!
//! All shared operations (register and coil reads/writes, reboot, factory
//! restore, unit conversions) are default methods of this trait: a device only
//! implements its Modbus identity and access to its buffers, never the exchange
//! logic.

use modbus_kit::Request;
use modbus_kit::pdu::{Exception, FunctionCode, Response};

use crate::error::EbyteError;
use crate::transport::{
    AsyncTransport, DeviceIo, TransportError, invalid_request, send_and_receive,
};

/// Seals [`EbyteDevice`]: only the devices defined in this crate implement
/// it, so the exchange organs exposed by [`EbyteDevice::io`] stay
/// crate-internal.
pub mod sealed {
    /// Supertrait sealing [`super::EbyteDevice`].
    pub trait Sealed {}
}

/// Address of the module reboot register (write `0x5BB5`).
pub(crate) const REG_MODULE_RESTART: u16 = 0x07EA;
/// Address of the factory-restore register (write `0x5BB5`).
pub(crate) const REG_FACTORY_RESTORE: u16 = 0x07E9;
/// Magic value to write to trigger reboot / factory restore.
pub(crate) const MAGIC_RESET_VALUE: u16 = 0x5BB5;

/// Physical unit of a read value or a value to convert.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    /// Microamps (raw integer value in µA).
    Ua,
    /// Milliamps (raw integer value in µA, converted to mA).
    Ma,
    /// Temperature in tenths of a degree Celsius.
    Temperature,
    /// Raw pulse count.
    PulseCount,
}

/// Converts a raw 16-bit value into the requested unit.
///
/// - `Ua` / `PulseCount`: value as-is;
/// - `Ma`: µA → mA conversion (division by 1000);
/// - `Temperature`: tenths of °C → °C (division by 10, raw value interpreted
///   as signed 16-bit, so negative temperatures convert correctly).
pub fn convert_to_unit(raw: u16, unit: Unit) -> f32 {
    match unit {
        Unit::Ua | Unit::PulseCount => f32::from(raw),
        Unit::Ma => f32::from(raw) / 1000.0,
        Unit::Temperature => convert_temperature_celsius(raw as i16),
    }
}

/// Combines two 16-bit registers (big-endian Modbus) into a 32-bit value.
pub const fn combine_u32(high: u16, low: u16) -> u32 {
    ((high as u32) << 16) | (low as u32)
}

/// Converts a signed raw temperature (tenths of °C, signed 16-bit register)
/// into degrees Celsius.
pub const fn convert_temperature_celsius(raw: i16) -> f32 {
    raw as f32 / 10.0
}

/// Generic trait of an Ebyte device (ME31 series).
///
/// The default methods cover all function codes used by ME31 modules
/// (`0x01`, `0x02`, `0x03`, `0x04`, `0x05`, `0x06`, `0x0F`, `0x10`) as well as
/// reboot and factory restore.
///
/// This trait is sealed: only the `Me31` devices of this crate implement it,
/// so the exchange logic is never duplicated outside.
pub trait EbyteDevice: sealed::Sealed {
    /// Type of the raw transport used by this device.
    type Transport: AsyncTransport;

    /// Modbus address (unit id) of the device, 1–247.
    fn unit_id(&self) -> u8;

    /// Grouped access to the Modbus state, the transport and the buffers.
    ///
    /// Crate-internal: the returned [`DeviceIo`] cannot be named outside the
    /// crate, which is what seals this trait to the devices defined here.
    #[doc(hidden)]
    fn io(&mut self) -> DeviceIo<'_, Self::Transport>;

    /// Maximum number of retries for read-only requests after a closed connection.
    /// Writes are never retried because their first execution may have succeeded.
    fn max_retries(&self) -> u8 {
        3
    }

    /// Reads `count` holding registers (FC 0x03) from `address`.
    ///
    /// Values are copied into `out`; returns how many registers were read.
    /// Returns `BufferOverflow` before I/O if `out` cannot hold `count` values.
    async fn read_holding_registers(
        &mut self,
        address: u16,
        count: u16,
        out: &mut [u16],
    ) -> Result<usize, EbyteError> {
        let request = Request::read_holding_registers(address, count).map_err(invalid_request)?;
        if out.len() < usize::from(count) {
            return Err(EbyteError::Transport(TransportError::BufferOverflow));
        }
        let unit_id = self.unit_id();
        let max_retries = self.max_retries();
        let mut io = self.io();
        send_and_receive(
            &mut io,
            unit_id,
            &request,
            max_retries,
            |result| {
                extract_words(result, out, FunctionCode::READ_HOLDING_REGISTERS, address)
            },
        )
        .await
    }

    /// Reads `count` input registers (FC 0x04) from `address`.
    ///
    /// Values are copied into `out`; returns how many registers were read.
    /// Returns `BufferOverflow` before I/O if `out` cannot hold `count` values.
    async fn read_input_registers(
        &mut self,
        address: u16,
        count: u16,
        out: &mut [u16],
    ) -> Result<usize, EbyteError> {
        let request = Request::read_input_registers(address, count).map_err(invalid_request)?;
        if out.len() < usize::from(count) {
            return Err(EbyteError::Transport(TransportError::BufferOverflow));
        }
        let unit_id = self.unit_id();
        let max_retries = self.max_retries();
        let mut io = self.io();
        send_and_receive(
            &mut io,
            unit_id,
            &request,
            max_retries,
            |result| extract_words(result, out, FunctionCode::READ_INPUT_REGISTERS, address),
        )
        .await
    }

    /// Reads `count` discrete inputs (FC 0x02) from `address`.
    ///
    /// States are copied into `out`; returns how many bits were read.
    /// Returns `BufferOverflow` before I/O if `out` cannot hold `count` values.
    async fn read_discrete_inputs(
        &mut self,
        address: u16,
        count: u16,
        out: &mut [bool],
    ) -> Result<usize, EbyteError> {
        let request = Request::read_discrete_inputs(address, count).map_err(invalid_request)?;
        if out.len() < usize::from(count) {
            return Err(EbyteError::Transport(TransportError::BufferOverflow));
        }
        let unit_id = self.unit_id();
        let max_retries = self.max_retries();
        let mut io = self.io();
        send_and_receive(
            &mut io,
            unit_id,
            &request,
            max_retries,
            |result| extract_bits(result, out, FunctionCode::READ_DISCRETE_INPUTS, address),
        )
        .await
    }

    /// Reads `count` coils (FC 0x01) from `address`.
    ///
    /// States are copied into `out`; returns how many bits were read.
    /// Returns `BufferOverflow` before I/O if `out` cannot hold `count` values.
    async fn read_coils(
        &mut self,
        address: u16,
        count: u16,
        out: &mut [bool],
    ) -> Result<usize, EbyteError> {
        let request = Request::read_coils(address, count).map_err(invalid_request)?;
        if out.len() < usize::from(count) {
            return Err(EbyteError::Transport(TransportError::BufferOverflow));
        }
        let unit_id = self.unit_id();
        let max_retries = self.max_retries();
        let mut io = self.io();
        send_and_receive(
            &mut io,
            unit_id,
            &request,
            max_retries,
            |result| extract_bits(result, out, FunctionCode::READ_COILS, address),
        )
        .await
    }

    /// Writes a holding register (FC 0x06).
    async fn write_single_register(
        &mut self,
        address: u16,
        value: u16,
    ) -> Result<(), EbyteError> {
        let request = Request::write_single_register(address, value);
        let unit_id = self.unit_id();
        let max_retries = self.max_retries();
        let mut io = self.io();
        send_and_receive(
            &mut io,
            unit_id,
            &request,
            max_retries,
            |result| expect_write_single_register(result, FunctionCode::WRITE_SINGLE_REGISTER, address),
        )
        .await
    }

    /// Writes a coil (FC 0x05, value `0xFF00`/`0x0000`).
    async fn write_single_coil(
        &mut self,
        address: u16,
        on: bool,
    ) -> Result<(), EbyteError> {
        let request = Request::write_single_coil(address, on);
        let unit_id = self.unit_id();
        let max_retries = self.max_retries();
        let mut io = self.io();
        send_and_receive(
            &mut io,
            unit_id,
            &request,
            max_retries,
            |result| expect_write_single_coil(result, FunctionCode::WRITE_SINGLE_COIL, address),
        )
        .await
    }

    /// Writes several holding registers (FC 0x10).
    async fn write_multiple_registers(
        &mut self,
        address: u16,
        values: &[u16],
    ) -> Result<(), EbyteError> {
        let request =
            Request::write_multiple_registers(address, values).map_err(invalid_request)?;
        let unit_id = self.unit_id();
        let max_retries = self.max_retries();
        let mut io = self.io();
        send_and_receive(
            &mut io,
            unit_id,
            &request,
            max_retries,
            |result| {
                expect_write_multiple_registers(result, FunctionCode::WRITE_MULTIPLE_REGISTERS, address)
            },
        )
        .await
    }

    /// Writes several coils (FC 0x0F).
    async fn write_multiple_coils(
        &mut self,
        address: u16,
        values: &[bool],
    ) -> Result<(), EbyteError> {
        let request =
            Request::write_multiple_coils(address, values).map_err(invalid_request)?;
        let unit_id = self.unit_id();
        let max_retries = self.max_retries();
        let mut io = self.io();
        send_and_receive(
            &mut io,
            unit_id,
            &request,
            max_retries,
            |result| {
                expect_write_multiple_coils(result, FunctionCode::WRITE_MULTIPLE_COILS, address)
            },
        )
        .await
    }

    /// Reboots the module: writes `0x5BB5` to register `0x07EA` (FC 0x06).
    async fn reset(&mut self) -> Result<(), EbyteError> {
        self.write_single_register(REG_MODULE_RESTART, MAGIC_RESET_VALUE)
            .await
            .map_err(|_| EbyteError::ModuleResetFailed)
    }

    /// Restores factory settings: writes `0x5BB5` to `0x07E9` (FC 0x06).
    async fn restore_factory(&mut self) -> Result<(), EbyteError> {
        self.write_single_register(REG_FACTORY_RESTORE, MAGIC_RESET_VALUE)
            .await
            .map_err(|_| EbyteError::FactoryResetFailed)
    }
}

/// Extracts the registers from a read response (FC 0x03/0x04) into `out`.
///
/// `function` and `address` describe the request that was sent: an exception
/// carries neither, so they are passed through to [`EbyteError::from_exception`]
/// to report real values.
fn extract_words(
    result: Result<Response<'_>, Exception>,
    out: &mut [u16],
    function: FunctionCode,
    address: u16,
) -> Result<usize, EbyteError> {
    let words = match result.map_err(|exc| EbyteError::from_exception(exc, function, address))? {
        Response::ReadHoldingRegisters(words) | Response::ReadInputRegisters(words) => words,
        _ => return Err(EbyteError::Transport(TransportError::Invalid)),
    };
    Ok(words.copy_to(out))
}

/// Extracts the bits from a read response (FC 0x01/0x02) into `out`.
///
/// `function` and `address` describe the request that was sent: an exception
/// carries neither, so they are passed through to [`EbyteError::from_exception`]
/// to report real values.
fn extract_bits(
    result: Result<Response<'_>, Exception>,
    out: &mut [bool],
    function: FunctionCode,
    address: u16,
) -> Result<usize, EbyteError> {
    let bits = match result.map_err(|exc| EbyteError::from_exception(exc, function, address))? {
        Response::ReadCoils(bits) | Response::ReadDiscreteInputs(bits) => bits,
        _ => return Err(EbyteError::Transport(TransportError::Invalid)),
    };
    let mut n = 0;
    for (slot, value) in out.iter_mut().zip(bits.iter()) {
        *slot = value;
        n += 1;
    }
    Ok(n)
}

/// Checks that a single-register write reply is the expected echo.
///
/// `function` and `address` describe the request that was sent: an exception
/// carries neither, so they are passed through to [`EbyteError::from_exception`]
/// to report real values.
fn expect_write_single_register(
    result: Result<Response<'_>, Exception>,
    function: FunctionCode,
    address: u16,
) -> Result<(), EbyteError> {
    match result.map_err(|exc| EbyteError::from_exception(exc, function, address))? {
        Response::WriteSingleRegister { .. } => Ok(()),
        _ => Err(EbyteError::Transport(TransportError::Invalid)),
    }
}

/// Checks that a single-coil write reply is the expected echo.
///
/// `function` and `address` describe the request that was sent: an exception
/// carries neither, so they are passed through to [`EbyteError::from_exception`]
/// to report real values.
fn expect_write_single_coil(
    result: Result<Response<'_>, Exception>,
    function: FunctionCode,
    address: u16,
) -> Result<(), EbyteError> {
    match result.map_err(|exc| EbyteError::from_exception(exc, function, address))? {
        Response::WriteSingleCoil { .. } => Ok(()),
        _ => Err(EbyteError::Transport(TransportError::Invalid)),
    }
}

/// Checks that an FC 0x10 reply is correct.
///
/// `function` and `address` describe the request that was sent: an exception
/// carries neither, so they are passed through to [`EbyteError::from_exception`]
/// to report real values.
fn expect_write_multiple_registers(
    result: Result<Response<'_>, Exception>,
    function: FunctionCode,
    address: u16,
) -> Result<(), EbyteError> {
    match result.map_err(|exc| EbyteError::from_exception(exc, function, address))? {
        Response::WriteMultipleRegisters { .. } => Ok(()),
        _ => Err(EbyteError::Transport(TransportError::Invalid)),
    }
}

/// Checks that an FC 0x0F reply is correct.
///
/// `function` and `address` describe the request that was sent: an exception
/// carries neither, so they are passed through to [`EbyteError::from_exception`]
/// to report real values.
fn expect_write_multiple_coils(
    result: Result<Response<'_>, Exception>,
    function: FunctionCode,
    address: u16,
) -> Result<(), EbyteError> {
    match result.map_err(|exc| EbyteError::from_exception(exc, function, address))? {
        Response::WriteMultipleCoils { .. } => Ok(()),
        _ => Err(EbyteError::Transport(TransportError::Invalid)),
    }
}
