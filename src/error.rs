//! Error types of the `dtf-ebyte` crate.
//!
//! All errors fit in a compact `Copy` enum with no allocation: messages are
//! built on the fly by [`core::fmt::Display`].

use core::fmt;

use modbus_kit::client::SendError;
use modbus_kit::pdu::{Exception, FunctionCode, InvalidRequest, ProtocolError};

use crate::transport::TransportError;

/// Errors specific to the `dtf-ebyte` crate.
///
/// Each variant is either a Modbus exception returned by the module, a local
/// transport error, or a conversion error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EbyteError {
    /// The module answered with an "Illegal Function" exception (0x01).
    ///
    /// Carries the function code of the rejected request: an exception does
    /// not repeat it, so the caller supplies it (see [`EbyteError::from_exception`]).
    InvalidFunction(u8),
    /// The module answered with an "Illegal Data Address" exception (0x02).
    ///
    /// Carries the address of the rejected request, supplied by the caller
    /// (see [`EbyteError::from_exception`]): an exception does not repeat it.
    InvalidDataAddress(u16),
    /// The module answered with an "Illegal Data Value" exception (0x03).
    InvalidDataValue,
    /// The module answered with a "Server Device Failure" exception (0x04).
    SlaveDeviceFailure,
    /// The module answered with a "Gateway Path Unavailable" exception (0x0A):
    /// the module cannot reach the target, typically a misconfigured route.
    GatewayPathUnavailable,
    /// The module answered with a "Gateway Target Device Failed to Respond"
    /// exception (0x0B): the target did not answer the module.
    GatewayTargetDeviceFailedToRespond,
    /// The module answered with an exception that has no dedicated variant
    /// (e.g. 0x05 "Acknowledge", 0x06 "Server Device Busy"); carries the
    /// exception code, not a function code.
    UnknownException(u8),
    /// A request rejected locally before being sent (invalid count, address
    /// overflow, reserved unit...); carries the reason given by `modbus-kit`.
    InvalidRequest(InvalidRequest),
    /// Register address not supported by this device.
    UnsupportedRegister(u16),
    /// Value out of range for the target register (`min`, `max` expected).
    OutOfRange(i32, i32),
    /// AI trigger thresholds are inconsistent: `low` is greater than `high`,
    /// which inverts the hysteresis (manual §4.2.2).
    InconsistentThresholds {
        /// High threshold (µA).
        high: u16,
        /// Low threshold (µA).
        low: u16,
    },
    /// The received frame does not comply with the Modbus protocol.
    Protocol(ProtocolError),
    /// Transport error (I/O, invalid frame, closed connection...).
    Transport(TransportError),
    /// The read value cannot be converted to the requested unit.
    UnitConversion,
    /// Writing the reboot register failed.
    ModuleResetFailed,
    /// Writing the factory-restore register failed.
    FactoryResetFailed,
}

impl fmt::Display for EbyteError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            EbyteError::InvalidFunction(code) => {
                write!(f, "invalid Modbus function: 0x{code:02X}")
            }
            EbyteError::InvalidDataAddress(addr) => {
                write!(f, "invalid data address: 0x{addr:04X}")
            }
            EbyteError::InvalidDataValue => write!(f, "invalid data value"),
            EbyteError::SlaveDeviceFailure => write!(f, "slave device failure"),
            EbyteError::GatewayPathUnavailable => write!(f, "gateway path unavailable"),
            EbyteError::GatewayTargetDeviceFailedToRespond => {
                write!(f, "gateway target device failed to respond")
            }
            EbyteError::UnknownException(code) => {
                write!(f, "Modbus exception: 0x{code:02X}")
            }
            EbyteError::InvalidRequest(req) => write!(f, "invalid request: {req}"),
            EbyteError::UnsupportedRegister(addr) => {
                write!(f, "unsupported register: 0x{addr:04X}")
            }
            EbyteError::OutOfRange(min, max) => {
                write!(f, "value out of range: {min}..={max}")
            }
            EbyteError::InconsistentThresholds { high, low } => {
                write!(f, "inconsistent AI thresholds: low ({low}) > high ({high})")
            }
            EbyteError::Protocol(err) => write!(f, "protocol error: {err}"),
            EbyteError::Transport(err) => write!(f, "transport error: {err}"),
            EbyteError::UnitConversion => write!(f, "unit conversion error"),
            EbyteError::ModuleResetFailed => write!(f, "module reset failed"),
            EbyteError::FactoryResetFailed => write!(f, "factory reset failed"),
        }
    }
}

impl core::error::Error for EbyteError {}

#[cfg(feature = "defmt")]
impl defmt::Format for EbyteError {
    fn format(&self, f: defmt::Formatter) {
        match self {
            EbyteError::InvalidFunction(code) => {
                defmt::write!(f, "invalid Modbus function: 0x{=u8:#04X}", code)
            }
            EbyteError::InvalidDataAddress(addr) => {
                defmt::write!(f, "invalid data address: 0x{=u16:#06X}", addr)
            }
            EbyteError::InvalidDataValue => defmt::write!(f, "invalid data value"),
            EbyteError::SlaveDeviceFailure => defmt::write!(f, "slave device failure"),
            EbyteError::GatewayPathUnavailable => defmt::write!(f, "gateway path unavailable"),
            EbyteError::GatewayTargetDeviceFailedToRespond => {
                defmt::write!(f, "gateway target device failed to respond")
            }
            EbyteError::UnknownException(code) => {
                defmt::write!(f, "Modbus exception: 0x{=u8:#04X}", code)
            }
            // `InvalidRequest` has no `defmt::Format` impl: report the
            // function code, which is the most useful field for debugging.
            EbyteError::InvalidRequest(req) => {
                defmt::write!(f, "invalid request (function 0x{=u8:#04X})", req.function.0)
            }
            EbyteError::UnsupportedRegister(addr) => {
                defmt::write!(f, "unsupported register: 0x{=u16:#06X}", addr)
            }
            EbyteError::OutOfRange(min, max) => {
                defmt::write!(f, "value out of range: {=i32}..={=i32}", min, max)
            }
            EbyteError::InconsistentThresholds { high, low } => {
                defmt::write!(f, "inconsistent AI thresholds: low ({=u16}) > high ({=u16})", low, high)
            }
            EbyteError::Protocol(_) => defmt::write!(f, "protocol error"),
            EbyteError::Transport(err) => defmt::write!(f, "transport error: {:?}", err),
            EbyteError::UnitConversion => defmt::write!(f, "unit conversion error"),
            EbyteError::ModuleResetFailed => defmt::write!(f, "module reset failed"),
            EbyteError::FactoryResetFailed => defmt::write!(f, "factory reset failed"),
        }
    }
}

impl From<TransportError> for EbyteError {
    /// Converts a transport error into a device error.
    fn from(err: TransportError) -> Self {
        EbyteError::Transport(err)
    }
}

impl From<ProtocolError> for EbyteError {
    /// Converts a Modbus protocol error into a device error.
    fn from(err: ProtocolError) -> Self {
        EbyteError::Protocol(err)
    }
}

impl From<SendError> for EbyteError {
    /// Converts a request-encoding error into a device error.
    fn from(err: SendError) -> Self {
        match err {
            SendError::Busy => EbyteError::Transport(TransportError::Busy),
            SendError::BufferTooSmall { .. } => {
                EbyteError::Transport(TransportError::BufferOverflow)
            }
            SendError::Invalid(req) => EbyteError::InvalidRequest(req),
            // `SendError` is `#[non_exhaustive]`: any future variant falls back
            // to a generic transport error.
            _ => EbyteError::Transport(TransportError::Invalid),
        }
    }
}

impl EbyteError {
    /// Converts a Modbus exception received from the module into a device error.
    ///
    /// An exception only carries its own code: neither the function code nor
    /// the address of the rejected request. `function` and `address` must
    /// therefore describe the request that triggered the exception, so that
    /// [`EbyteError::InvalidFunction`] and [`EbyteError::InvalidDataAddress`]
    /// report real values instead of placeholders.
    pub fn from_exception(exc: Exception, function: FunctionCode, address: u16) -> Self {
        match exc {
            Exception::IllegalFunction => Self::InvalidFunction(function.0),
            Exception::IllegalDataAddress => Self::InvalidDataAddress(address),
            Exception::IllegalDataValue => Self::InvalidDataValue,
            Exception::ServerDeviceFailure => Self::SlaveDeviceFailure,
            Exception::GatewayPathUnavailable => Self::GatewayPathUnavailable,
            Exception::GatewayTargetDeviceFailedToRespond => {
                Self::GatewayTargetDeviceFailedToRespond
            }
            // Acknowledge, ServerDeviceBusy, NegativeAcknowledge,
            // MemoryParityError and unknown codes keep their exception code:
            // presenting it as a function code would be misleading.
            other => Self::UnknownException(other.code()),
        }
    }
}
