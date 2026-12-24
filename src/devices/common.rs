//! Generic core shared by all **Ebyte ME31** modules.
//!
//! The register map is identical across the whole series; only the channel
//! counts differ (the digits of the model name: DI, AI, DO, AO, temperature).
//! Each concrete device is therefore just a type alias over [`Me31`]: no
//! duplicated code, no fat pointers, no allocation.
//!
//! Addresses come from the `technical/ME31-*_modbus_registers.csv` tables and
//! `technical/common_peripheral_functions.csv` (4-xxxx reference = address + 1).

use core::net::Ipv4Addr;

use modbus_kit::client::Client;

use crate::error::EbyteError;
use crate::traits::sealed::Sealed;
use crate::traits::{EbyteDevice, combine_u32, convert_temperature_celsius};
use crate::transport::{AsyncTransport, DeviceIo, FrameBuffer, MAX_FRAME, TransportError};

// --- Status registers (read-only) ---

/// Digital input states (discrete inputs, FC 0x02).
pub const REG_DI_STATUS: u16 = 0x0000;
/// Integer value of the analog inputs, in µA (input registers, FC 0x04).
pub const REG_AI_VALUE_UA: u16 = 0x0064;
/// Floating-point value of the analog inputs, in mA (2 registers/channel, FC 0x04).
pub const REG_AI_VALUE_MA_F32: u16 = 0x00C8;
/// Digital output states (coils, FC 0x01 / 0x05 / 0x0F).
pub const REG_DO_STATUS: u16 = 0x0000;
/// Floating-point value of the analog outputs, in mA (2 registers/channel, FC 0x10).
pub const REG_AO_VALUE_MA_F32: u16 = 0x0000;
/// Integer value of the analog outputs, in µA (1 register/channel, FC 0x10).
pub const REG_AO_VALUE_UA: u16 = 0x0064;
/// Integer value of the temperature probes, signed 16-bit (FC 0x04).
pub const REG_TEMP_VALUE_I16: u16 = 0x0190;
/// Floating-point value of the temperature probes (2 registers/channel, FC 0x04).
pub const REG_TEMP_VALUE_F32: u16 = 0x01C2;

// --- DI configuration registers (holding registers) ---

/// DI filtering parameter, shared by all channels (1–16, default 6).
pub const REG_DI_FILTERING: u16 = 0x04B1;
/// DI pulse counter, 1 register per channel.
pub const REG_DI_PULSE_COUNT: u16 = 0x09DF;
/// DI counter reset method (0 auto, 1 manual), 1 register per channel.
pub const REG_DI_RESET_METHOD: u16 = 0x0A43;
/// Manual reset signal (write 1), 1 register per channel.
pub const REG_DI_MANUAL_RESET: u16 = 0x0AA7;
/// DI counting method (0 off, 1 rising, 2 falling, 3 both), 1 register per channel.
pub const REG_DI_COUNTING_METHOD: u16 = 0x0B0C;

// --- AI configuration registers (holding registers) ---

/// AI filtering parameter, shared by all channels (1–16, default 6).
pub const REG_AI_FILTERING: u16 = 0x04B0;
/// AI sampling range (0 = 0–20 mA, 1 = 4–20 mA), 1 register per channel.
pub const REG_AI_SAMPLING_RANGE: u16 = 0x04B2;
/// AI trigger high threshold, in µA (0–20000), 1 register per channel.
pub const REG_AI_TRIGGER_HIGH: u16 = 0x1F40;
/// AI trigger low threshold, in µA (0–20000), 1 register per channel.
pub const REG_AI_TRIGGER_LOW: u16 = 0x1F72;
/// AI trigger mode (0 off, 1 rising, 2 falling, 3 both), 1 register per channel.
pub const REG_AI_TRIGGER_MODE: u16 = 0x1FA4;

// --- DO configuration registers (holding registers) ---

/// Coil states at power-on, 1 register per channel.
pub const REG_DO_POWER_ON_STATE: u16 = 0x0064;
/// DO working mode (level, pulse, follow...), 1 register per channel.
pub const REG_DO_WORKING_MODE: u16 = 0x0578;
/// DO pulse width in ms (50–65535), 1 register per channel.
pub const REG_DO_PULSE_WIDTH: u16 = 0x05DC;

// --- AO configuration registers (holding registers) ---

/// AO output range (0 = 0–20 mA, 1 = 4–20 mA), 1 register per channel.
pub const REG_AO_OUTPUT_MODE: u16 = 0x0514;
/// AO power-on initial output value, in mA (2 registers per channel).
pub const REG_AO_POWER_ON_MA_F32: u16 = 0x00C8;

// --- Temperature configuration registers (holding registers) ---

/// Temperature probe offset, signed 16-bit, 1 register per channel.
pub const REG_TEMP_OFFSET_I16: u16 = 0x2328;

// --- Shared Module / Network registers (common_peripheral_functions.csv) ---

/// Modbus address of the module (1–247).
pub const REG_MODULE_ADDRESS: u16 = 0x07E8;
/// Module model (12 registers, read raw).
#[allow(dead_code)]
pub const REG_MODULE_MODEL: u16 = 0x07D0;
/// Firmware version.
pub const REG_MODULE_FIRMWARE: u16 = 0x07DC;
/// Module name (10 registers, read raw).
#[allow(dead_code)]
pub const REG_MODULE_NAME: u16 = 0x07DE;
/// Module reboot (write `0x5BB5`, FC 0x06) — see also `REG_MODULE_RESTART`.
#[allow(dead_code)]
pub const REG_MODULE_RESTART: u16 = 0x07EA;
/// Factory restore (write `0x5BB5`, FC 0x06) — see also `REG_FACTORY_RESTORE`.
#[allow(dead_code)]
pub const REG_FACTORY_RESTORE: u16 = 0x07E9;
/// Serial baud rate (code, default 9600 = 0x0003).
pub const REG_SERIAL_BAUD: u16 = 0x0834;
/// Serial parity (0 none, 1 odd, 2 even).
pub const REG_SERIAL_PARITY: u16 = 0x0836;
/// MAC address (3 registers).
pub const REG_NET_MAC: u16 = 0x0898;
/// Local IP address (2 registers).
pub const REG_NET_LOCAL_IP: u16 = 0x089B;
/// Local port (default 502).
pub const REG_NET_LOCAL_PORT: u16 = 0x089D;
/// Subnet mask (2 registers).
pub const REG_NET_MASK: u16 = 0x089E;
/// Gateway (2 registers).
pub const REG_NET_GATEWAY: u16 = 0x08A0;
/// DHCP mode (0 static IP, 1 automatic).
pub const REG_NET_DHCP: u16 = 0x08A2;
/// Target IP/domain (64 registers).
pub const REG_NET_TARGET: u16 = 0x08A3;
/// Server port (default 502).
pub const REG_NET_SERVER_PORT: u16 = 0x08E3;
/// DNS server (2 registers).
pub const REG_NET_DNS: u16 = 0x08E4;
/// Work mode (0 server, 1 client).
pub const REG_NET_WORK_MODE: u16 = 0x08E6;
/// Active periodic upload (0 off, otherwise period in seconds).
pub const REG_NET_ACTIVE_UPLOAD: u16 = 0x08E7;
/// MODBUS TCP/RTU conversion (0 off, 1 on).
pub const REG_NET_TCP_RTU_CONV: u16 = 0x08E8;
/// MODBUS address filtering (0 transparent, otherwise 1–255).
pub const REG_NET_ADDR_FILTER: u16 = 0x08E9;
/// Number of holding registers of the target IP/domain name (2 bytes each).
pub const NET_TARGET_REGISTERS: usize = 64;
/// Size in bytes of the target IP/domain name field.
pub const NET_TARGET_BYTES: usize = NET_TARGET_REGISTERS * 2;

/// Valid range of the DI/AI filtering parameters.
pub const FILTER_RANGE: core::ops::RangeInclusive<u16> = 1..=16;
/// Valid range of the AI trigger thresholds, in µA.
pub const AI_TRIGGER_UA_RANGE: core::ops::RangeInclusive<u16> = 0..=20_000;
/// Valid range of the DO pulse width, in ms.
pub const DO_PULSE_WIDTH_MS_RANGE: core::ops::RangeInclusive<u16> = 50..=65_535;
/// Valid range of an AO setpoint, in µA.
pub const AO_UA_RANGE: core::ops::RangeInclusive<u16> = 0..=20_000;
/// Valid range of an AO value in mA: union of the documented 0–20 mA and
/// 4–20 mA output modes. Non-finite values (NaN, infinities) are always
/// rejected, whatever the mode.
pub const AO_MA_RANGE: core::ops::RangeInclusive<f32> = 0.0..=20.0;
/// Valid range of a temperature probe offset.
pub const TEMP_OFFSET_RANGE: core::ops::RangeInclusive<i16> = -100..=100;
/// Valid range of the MODBUS address filter (0 = transparent, 1–255 = filter).
pub const NET_ADDR_FILTER_RANGE: core::ops::RangeInclusive<u16> = 0..=255;

/// DI counter reset method.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiResetMethod {
    /// Automatic reset.
    Auto = 0,
    /// Manual reset (write 1 to `0x0AA7`).
    Manual = 1,
}

impl DiResetMethod {
    /// Raw Modbus register value.
    pub const fn to_raw(self) -> u16 {
        self as u16
    }
}

impl TryFrom<u16> for DiResetMethod {
    type Error = u16;

    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Auto),
            1 => Ok(Self::Manual),
            other => Err(other),
        }
    }
}

/// Edge counting method of the digital inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiCountingMethod {
    /// Counting disabled.
    Disable = 0,
    /// Rising edge.
    Rise = 1,
    /// Falling edge.
    Fall = 2,
    /// Both edges.
    Both = 3,
}

impl DiCountingMethod {
    /// Raw Modbus register value.
    pub const fn to_raw(self) -> u16 {
        self as u16
    }
}

impl TryFrom<u16> for DiCountingMethod {
    type Error = u16;

    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Disable),
            1 => Ok(Self::Rise),
            2 => Ok(Self::Fall),
            3 => Ok(Self::Both),
            other => Err(other),
        }
    }
}

/// Measurement range of an analog input (AI) or output (AO) channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AiSamplingRange {
    /// 0–20 mA.
    Ma0_20 = 0,
    /// 4–20 mA.
    Ma4_20 = 1,
}

impl AiSamplingRange {
    /// Raw Modbus register value.
    pub const fn to_raw(self) -> u16 {
        self as u16
    }
}

impl TryFrom<u16> for AiSamplingRange {
    type Error = u16;

    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Ma0_20),
            1 => Ok(Self::Ma4_20),
            other => Err(other),
        }
    }
}

/// Trigger mode of an analog input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AiTriggerMode {
    /// No trigger.
    Disable = 0,
    /// Rising edge.
    Rise = 1,
    /// Falling edge.
    Fall = 2,
    /// Both edges.
    Both = 3,
}

impl AiTriggerMode {
    /// Raw Modbus register value.
    pub const fn to_raw(self) -> u16 {
        self as u16
    }
}

impl TryFrom<u16> for AiTriggerMode {
    type Error = u16;

    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Disable),
            1 => Ok(Self::Rise),
            2 => Ok(Self::Fall),
            3 => Ok(Self::Both),
            other => Err(other),
        }
    }
}

/// Working mode of a digital output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DoWorkingMode {
    /// Level (no follow).
    Level = 0,
    /// Pulse (no follow).
    Pulse = 1,
    /// Follows the source.
    Follow = 2,
    /// Follows the inverse of the source.
    ReverseFollow = 3,
    /// Toggles on each trigger.
    TriggerFlip = 4,
}

impl DoWorkingMode {
    /// Raw Modbus register value.
    pub const fn to_raw(self) -> u16 {
        self as u16
    }
}

impl TryFrom<u16> for DoWorkingMode {
    type Error = u16;

    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Level),
            1 => Ok(Self::Pulse),
            2 => Ok(Self::Follow),
            3 => Ok(Self::ReverseFollow),
            4 => Ok(Self::TriggerFlip),
            other => Err(other),
        }
    }
}

/// Source followed by a digital output in follow mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DoFollowSource {
    /// Follows DI1.
    Di1 = 0x0000,
    /// Follows DI2.
    Di2 = 0x0001,
    /// Follows AI1.
    Ai1 = 0x8000,
    /// Follows AI2.
    Ai2 = 0x8001,
}

impl DoFollowSource {
    /// Raw Modbus register value.
    pub const fn to_raw(self) -> u16 {
        self as u16
    }
}

impl TryFrom<u16> for DoFollowSource {
    type Error = u16;

    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0x0000 => Ok(Self::Di1),
            0x0001 => Ok(Self::Di2),
            0x8000 => Ok(Self::Ai1),
            0x8001 => Ok(Self::Ai2),
            other => Err(other),
        }
    }
}

/// Serial baud rate of the module (register `0x0834`, code table of the manual).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SerialBaudRate {
    /// 1200 bps (code 0x0000).
    Baud1200 = 0,
    /// 2400 bps (code 0x0001).
    Baud2400 = 1,
    /// 4800 bps (code 0x0002).
    Baud4800 = 2,
    /// 9600 bps (code 0x0003, factory default).
    Baud9600 = 3,
    /// 19200 bps (code 0x0004).
    Baud19200 = 4,
    /// 38400 bps (code 0x0005).
    Baud38400 = 5,
    /// 57600 bps (code 0x0006).
    Baud57600 = 6,
    /// 115200 bps (code 0x0007).
    Baud115200 = 7,
}

impl SerialBaudRate {
    /// Raw Modbus register value (code 0–7).
    pub const fn to_raw(self) -> u16 {
        self as u16
    }

    /// Actual baud rate in bits per second.
    pub const fn baud(self) -> u32 {
        match self {
            Self::Baud1200 => 1200,
            Self::Baud2400 => 2400,
            Self::Baud4800 => 4800,
            Self::Baud9600 => 9600,
            Self::Baud19200 => 19_200,
            Self::Baud38400 => 38_400,
            Self::Baud57600 => 57_600,
            Self::Baud115200 => 115_200,
        }
    }
}

impl TryFrom<u16> for SerialBaudRate {
    type Error = u16;

    /// Converts a raw register code; returns `Err(code)` for codes above 7.
    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Baud1200),
            1 => Ok(Self::Baud2400),
            2 => Ok(Self::Baud4800),
            3 => Ok(Self::Baud9600),
            4 => Ok(Self::Baud19200),
            5 => Ok(Self::Baud38400),
            6 => Ok(Self::Baud57600),
            7 => Ok(Self::Baud115200),
            other => Err(other),
        }
    }
}

/// Serial parity ("check digit") of the module (register `0x0836`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SerialParity {
    /// No parity (0x0000, factory default).
    None = 0,
    /// Odd parity (0x0001).
    Odd = 1,
    /// Even parity (0x0002).
    Even = 2,
}

impl SerialParity {
    /// Raw Modbus register value.
    pub const fn to_raw(self) -> u16 {
        self as u16
    }
}

impl TryFrom<u16> for SerialParity {
    type Error = u16;

    /// Converts a raw register value; returns `Err(value)` for values above 2.
    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::None),
            1 => Ok(Self::Odd),
            2 => Ok(Self::Even),
            other => Err(other),
        }
    }
}

/// DHCP mode of the module (register `0x08A2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DhcpMode {
    /// Static IP (0x0000, factory default).
    Static = 0,
    /// IP obtained automatically via DHCP (0x0001).
    Dynamic = 1,
}

impl DhcpMode {
    /// Raw Modbus register value.
    pub const fn to_raw(self) -> u16 {
        self as u16
    }
}

impl TryFrom<u16> for DhcpMode {
    type Error = u16;

    /// Converts a raw register value; returns `Err(value)` for values above 1.
    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Static),
            1 => Ok(Self::Dynamic),
            other => Err(other),
        }
    }
}

/// Network work mode of the module (register `0x08E6`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NetWorkMode {
    /// TCP server: the module waits for client connections (0x0000).
    Server = 0,
    /// TCP client: the module connects to the configured target (0x0001).
    Client = 1,
}

impl NetWorkMode {
    /// Raw Modbus register value.
    pub const fn to_raw(self) -> u16 {
        self as u16
    }
}

impl TryFrom<u16> for NetWorkMode {
    type Error = u16;

    /// Converts a raw register value; returns `Err(value)` for values above 1.
    fn try_from(value: u16) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Server),
            1 => Ok(Self::Client),
            other => Err(other),
        }
    }
}

/// Validates a channel index: returns its `u16` value or the range error.
///
/// `count` must be non-zero (methods check for an absent channel beforehand).
fn channel_index(index: usize, count: usize) -> Result<u16, EbyteError> {
    u16::try_from(index)
        .ok()
        .filter(|i| (*i as usize) < count)
        .ok_or(EbyteError::OutOfRange(0, count as i32 - 1))
}

/// Generic **Ebyte ME31** device, parameterized by its channel counts.
///
/// `DI`/`AI`/`DO`/`AO`/`TEMP` are the model's channel counts (the digits of its
/// reference). `MAX_RETRIES` is the maximum number of retries for read-only
/// requests after a closed connection (writes are never retried).
/// The struct only holds the Modbus identity, the link and the
/// fixed-size frame buffers.
#[derive(Debug)]
pub struct Me31<T: AsyncTransport, const DI: usize, const AI: usize, const DO: usize, const AO: usize, const TEMP: usize, const MAX_RETRIES: u8 = 3> {
    unit_id: u8,
    transport: T,
    client: Client,
    tx_buf: [u8; MAX_FRAME],
    rx_buf: FrameBuffer<MAX_FRAME>,
    /// Set while a transport I/O is in flight; stays `true` if the exchange
    /// is cancelled mid-await, forcing a reconnect+purge on the next call.
    cancelled: bool,
}

// `new`/`new_rtu`/`new_rtu_over_tcp` are only defined on the default
// instantiation (MAX_RETRIES = 3): const generic defaults are not inferred in
// expression position, so defining them on the generic impl would make
// `Me31X::new(..)` ambiguous. Method resolution on this impl constrains
// MAX_RETRIES to 3, keeping the common call unannotated. To choose another
// retry count, use `with_client` with an explicit parameter, e.g.
// `Me31Aaax2240::<_, 5>::with_client(unit_id, transport, Client::tcp())`.
impl<T: AsyncTransport, const DI: usize, const AI: usize, const DO: usize, const AO: usize, const TEMP: usize>
    Me31<T, DI, AI, DO, AO, TEMP, 3>
{
    /// Creates the device with **Modbus TCP** framing (the most common on ME31).
    pub fn new(unit_id: u8, transport: T) -> Self {
        Self::with_client(unit_id, transport, Client::tcp())
    }

    /// Creates the device with **Modbus RTU** framing (RS-485 serial line).
    pub fn new_rtu(unit_id: u8, transport: T) -> Self {
        Self::with_client(unit_id, transport, Client::rtu())
    }

    /// Creates the device with **RTU over TCP** framing (transparent serial
    /// gateway: RTU frames with CRC encapsulated in the TCP connection).
    pub fn new_rtu_over_tcp(unit_id: u8, transport: T) -> Self {
        Self::with_client(unit_id, transport, Client::rtu_over_tcp())
    }
}

impl<T: AsyncTransport, const DI: usize, const AI: usize, const DO: usize, const AO: usize, const TEMP: usize, const MAX_RETRIES: u8>
    Me31<T, DI, AI, DO, AO, TEMP, MAX_RETRIES>
{
    /// Number of digital inputs of the model.
    pub const DI_COUNT: usize = DI;
    /// Number of analog input channels of the model.
    pub const AI_COUNT: usize = AI;
    /// Number of digital outputs of the model.
    pub const DO_COUNT: usize = DO;
    /// Number of analog output channels of the model.
    pub const AO_COUNT: usize = AO;
    /// Number of temperature probes of the model.
    pub const TEMP_COUNT: usize = TEMP;

    /// Creates the device with an already-configured Modbus client state.
    ///
    /// This is the constructor that selects a `MAX_RETRIES` different from
    /// the default 3: specify it explicitly, e.g.
    /// `Me31Aaax2240::<_, 5>::with_client(unit_id, transport, Client::tcp())`.
    pub fn with_client(unit_id: u8, transport: T, client: Client) -> Self {
        Self {
            unit_id,
            transport,
            client,
            tx_buf: [0u8; MAX_FRAME],
            rx_buf: FrameBuffer::new(),
            cancelled: false,
        }
    }

    /// Returns the underlying transport (consumes the device).
    pub fn into_inner(self) -> T {
        self.transport
    }

    // --- Digital inputs ---

    /// Reads the states of the `DI` digital inputs (FC 0x02, registers `0x0000..`).
    pub async fn di_status(&mut self, out: &mut [bool; DI]) -> Result<(), EbyteError> {
        if DI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DI_STATUS));
        }
        let n = self
            .read_discrete_inputs(REG_DI_STATUS, DI as u16, out)
            .await?;
        if n != DI {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(())
    }

    /// Reads the DI filtering parameter (shared by all channels, 1–16).
    pub async fn di_filtering(&mut self) -> Result<u16, EbyteError> {
        if DI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DI_FILTERING));
        }
        let mut raw = [0u16; 1];
        let n = self
            .read_holding_registers(REG_DI_FILTERING, 1, &mut raw)
            .await?;
        if n != 1 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(raw[0])
    }

    /// Sets the DI filtering parameter (shared by all channels, 1–16).
    pub async fn set_di_filtering(&mut self, value: u16) -> Result<(), EbyteError> {
        if DI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DI_FILTERING));
        }
        if !FILTER_RANGE.contains(&value) {
            return Err(EbyteError::OutOfRange(
                i32::from(*FILTER_RANGE.start()),
                i32::from(*FILTER_RANGE.end()),
            ));
        }
        self.write_single_register(REG_DI_FILTERING, value).await
    }

    /// Reads the pulse counter of a digital input (`0x09DF + index`).
    pub async fn di_pulse_count(&mut self, index: usize) -> Result<u16, EbyteError> {
        if DI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DI_PULSE_COUNT));
        }
        let index = channel_index(index, DI)?;
        let mut raw = [0u16; 1];
        let n = self
            .read_holding_registers(REG_DI_PULSE_COUNT + index, 1, &mut raw)
            .await?;
        if n != 1 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(raw[0])
    }

    /// Manually clears the counter of a digital input (writes 1 to `0x0AA7 + index`).
    pub async fn di_clear_count(&mut self, index: usize) -> Result<(), EbyteError> {
        if DI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DI_MANUAL_RESET));
        }
        let index = channel_index(index, DI)?;
        self.write_single_register(REG_DI_MANUAL_RESET + index, 1)
            .await
    }

    /// Sets the counter reset method of a digital input.
    pub async fn set_di_reset_method(
        &mut self,
        index: usize,
        method: DiResetMethod,
    ) -> Result<(), EbyteError> {
        if DI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DI_RESET_METHOD));
        }
        let index = channel_index(index, DI)?;
        self.write_single_register(REG_DI_RESET_METHOD + index, method.to_raw())
            .await
    }

    /// Sets the counting method of a digital input.
    pub async fn set_di_counting_method(
        &mut self,
        index: usize,
        method: DiCountingMethod,
    ) -> Result<(), EbyteError> {
        if DI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DI_COUNTING_METHOD));
        }
        let index = channel_index(index, DI)?;
        self.write_single_register(REG_DI_COUNTING_METHOD + index, method.to_raw())
            .await
    }

    // --- Analog inputs ---

    /// Reads the integer values of the `AI` analog inputs, in µA (FC 0x04, `0x0064`).
    pub async fn ai_raw_ua(&mut self, out: &mut [u16; AI]) -> Result<(), EbyteError> {
        if AI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AI_VALUE_UA));
        }
        let n = self
            .read_input_registers(REG_AI_VALUE_UA, AI as u16, out)
            .await?;
        if n != AI {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(())
    }

    /// Reads the floating-point value of an AI channel, in mA (2 registers `0x00C8 + 2*index`).
    pub async fn ai_value_ma_f32(&mut self, index: usize) -> Result<f32, EbyteError> {
        if AI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AI_VALUE_MA_F32));
        }
        let index = channel_index(index, AI)?;
        let mut raw = [0u16; 2];
        let n = self
            .read_input_registers(REG_AI_VALUE_MA_F32 + 2 * index, 2, &mut raw)
            .await?;
        if n != 2 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        // Big-endian registers: high word first, then `f32::from_bits`.
        Ok(f32::from_bits(combine_u32(raw[0], raw[1])))
    }

    /// Reads the AI filtering parameter (shared by all channels, 1–16).
    pub async fn ai_filtering(&mut self) -> Result<u16, EbyteError> {
        if AI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AI_FILTERING));
        }
        let mut raw = [0u16; 1];
        let n = self
            .read_holding_registers(REG_AI_FILTERING, 1, &mut raw)
            .await?;
        if n != 1 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(raw[0])
    }

    /// Sets the AI filtering parameter (shared by all channels, 1–16).
    pub async fn set_ai_filtering(&mut self, value: u16) -> Result<(), EbyteError> {
        if AI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AI_FILTERING));
        }
        if !FILTER_RANGE.contains(&value) {
            return Err(EbyteError::OutOfRange(
                i32::from(*FILTER_RANGE.start()),
                i32::from(*FILTER_RANGE.end()),
            ));
        }
        self.write_single_register(REG_AI_FILTERING, value).await
    }

    /// Sets the sampling range of an analog channel.
    pub async fn set_ai_sampling_range(
        &mut self,
        index: usize,
        range: AiSamplingRange,
    ) -> Result<(), EbyteError> {
        if AI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AI_SAMPLING_RANGE));
        }
        let index = channel_index(index, AI)?;
        self.write_single_register(REG_AI_SAMPLING_RANGE + index, range.to_raw())
            .await
    }

    /// Sets the trigger thresholds of an analog channel (µA, 0–20000) and its mode.
    ///
    /// Unless `mode` is [`AiTriggerMode::Disable`], `low` must not exceed `high`:
    /// the hysteresis of the manual §4.2.2 requires the falling threshold to stay
    /// below the rising one. Otherwise [`EbyteError::InconsistentThresholds`] is
    /// returned before any frame is sent.
    pub async fn set_ai_trigger(
        &mut self,
        index: usize,
        high: u16,
        low: u16,
        mode: AiTriggerMode,
    ) -> Result<(), EbyteError> {
        if AI == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AI_TRIGGER_HIGH));
        }
        let index = channel_index(index, AI)?;
        if !AI_TRIGGER_UA_RANGE.contains(&high) || !AI_TRIGGER_UA_RANGE.contains(&low) {
            return Err(EbyteError::OutOfRange(
                i32::from(*AI_TRIGGER_UA_RANGE.start()),
                i32::from(*AI_TRIGGER_UA_RANGE.end()),
            ));
        }
        if mode != AiTriggerMode::Disable && low > high {
            return Err(EbyteError::InconsistentThresholds { high, low });
        }
        // One register per field and per channel: high, low and mode.
        self.write_single_register(REG_AI_TRIGGER_HIGH + index, high)
            .await?;
        self.write_single_register(REG_AI_TRIGGER_LOW + index, low)
            .await?;
        self.write_single_register(REG_AI_TRIGGER_MODE + index, mode.to_raw())
            .await
    }

    // --- Digital outputs ---

    /// Reads the states of the `DO` digital outputs (FC 0x01, coils `0x0000..`).
    pub async fn do_status(&mut self, out: &mut [bool; DO]) -> Result<(), EbyteError> {
        if DO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DO_STATUS));
        }
        let n = self
            .read_coils(REG_DO_STATUS, DO as u16, out)
            .await?;
        if n != DO {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(())
    }

    /// Writes the state of one digital output (FC 0x05).
    ///
    /// `index` is bounded to `0..DO`; out of range returns [`EbyteError::OutOfRange`].
    pub async fn set_do(&mut self, index: usize, on: bool) -> Result<(), EbyteError> {
        if DO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DO_STATUS));
        }
        let index = channel_index(index, DO)?;
        self.write_single_coil(REG_DO_STATUS + index, on).await
    }

    /// Writes the states of all digital outputs at once (FC 0x0F).
    pub async fn set_all_do(&mut self, states: &[bool; DO]) -> Result<(), EbyteError> {
        if DO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DO_STATUS));
        }
        self.write_multiple_coils(REG_DO_STATUS, states).await
    }

    /// Sets the power-on state of a digital output (FC 0x05, coil `0x0064 + index`).
    // TODO: The Ebyte manual labels this register as "Holding register" (4-0101)
    // but specifies coil function codes (R:0x01, W:0x0F/0x05). The function codes
    // are assumed correct; the type label appears to be a documentation error.
    // A test on real hardware is necessary to validate this functionality.
    pub async fn set_do_power_on_state(&mut self, index: usize, on: bool) -> Result<(), EbyteError> {
        if DO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DO_POWER_ON_STATE));
        }
        let index = channel_index(index, DO)?;
        let result = self.write_single_coil(REG_DO_POWER_ON_STATE + index, on).await;
        // Hardware validation for the TODO above: if FC 0x05 is accepted by the
        // device, the coil interpretation is correct. If it returns an exception
        // (IllegalFunction/IllegalDataAddress), the register is likely a holding
        // register and FC 0x06 should be used instead.
        match &result {
            Ok(()) => log_info!(
                "DO power-on FC 0x05 accepted (idx={=u16}, on={=bool}): coil interpretation validated (see TODO)",
                index, on
            ),
            Err(EbyteError::InvalidFunction(_)) | Err(EbyteError::InvalidDataAddress(_)) => log_warn!(
                "DO power-on FC 0x05 rejected (idx={=u16}): coil interpretation likely WRONG, try FC 0x06 (see TODO)",
                index
            ),
            Err(_) => {},
        }
        result
    }

    /// Sets the working mode of a digital output.
    pub async fn set_do_working_mode(
        &mut self,
        index: usize,
        mode: DoWorkingMode,
    ) -> Result<(), EbyteError> {
        if DO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DO_WORKING_MODE));
        }
        let index = channel_index(index, DO)?;
        self.write_single_register(REG_DO_WORKING_MODE + index, mode.to_raw())
            .await
    }

    /// Sets the pulse width of a digital output, in ms (50–65535).
    pub async fn set_do_pulse_width(&mut self, index: usize, ms: u16) -> Result<(), EbyteError> {
        if DO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_DO_PULSE_WIDTH));
        }
        let index = channel_index(index, DO)?;
        if !DO_PULSE_WIDTH_MS_RANGE.contains(&ms) {
            return Err(EbyteError::OutOfRange(
                i32::from(*DO_PULSE_WIDTH_MS_RANGE.start()),
                i32::from(*DO_PULSE_WIDTH_MS_RANGE.end()),
            ));
        }
        self.write_single_register(REG_DO_PULSE_WIDTH + index, ms)
            .await
    }

    // --- Analog outputs ---

    /// Reads the integer setpoint of an AO channel, in µA (`0x0064 + index`).
    pub async fn ao_raw_ua(&mut self, index: usize) -> Result<u16, EbyteError> {
        if AO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AO_VALUE_UA));
        }
        let index = channel_index(index, AO)?;
        let mut raw = [0u16; 1];
        let n = self
            .read_holding_registers(REG_AO_VALUE_UA + index, 1, &mut raw)
            .await?;
        if n != 1 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(raw[0])
    }

    /// Reads the floating-point value of an AO channel, in mA (2 registers `0x0000 + 2*index`).
    pub async fn ao_value_ma_f32(&mut self, index: usize) -> Result<f32, EbyteError> {
        if AO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AO_VALUE_MA_F32));
        }
        let index = channel_index(index, AO)?;
        let mut raw = [0u16; 2];
        let n = self
            .read_holding_registers(REG_AO_VALUE_MA_F32 + 2 * index, 2, &mut raw)
            .await?;
        if n != 2 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(f32::from_bits(combine_u32(raw[0], raw[1])))
    }

    /// Writes the integer setpoint of an AO channel, in µA (0–20000, `0x0064 + index`, FC 0x10).
    pub async fn set_ao_ua(&mut self, index: usize, value: u16) -> Result<(), EbyteError> {
        if AO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AO_VALUE_UA));
        }
        let index = channel_index(index, AO)?;
        if !AO_UA_RANGE.contains(&value) {
            return Err(EbyteError::OutOfRange(
                i32::from(*AO_UA_RANGE.start()),
                i32::from(*AO_UA_RANGE.end()),
            ));
        }
        // The AO integer map documents FC 0x10 only, even for one register.
        let values = [value];
        self.write_multiple_registers(REG_AO_VALUE_UA + index, &values)
            .await
    }

    /// Sets the output range of an AO channel (0–20 mA or 4–20 mA).
    pub async fn set_ao_output_mode(
        &mut self,
        index: usize,
        range: AiSamplingRange,
    ) -> Result<(), EbyteError> {
        if AO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AO_OUTPUT_MODE));
        }
        let index = channel_index(index, AO)?;
        self.write_single_register(REG_AO_OUTPUT_MODE + index, range.to_raw())
            .await
    }

    /// Sets the AO power-on initial output value, in mA
    /// (2 floating-point registers `0x00C8 + 2*index`, FC 0x10).
    ///
    /// `ma` must be finite and within `AO_MA_RANGE` (0–20 mA, the union of
    /// the documented 0–20 mA and 4–20 mA output modes); anything else,
    /// including NaN and infinities, is rejected with
    /// [`EbyteError::OutOfRange`] before any frame is sent. The lower bound
    /// of a channel configured in 4–20 mA mode is not enforced here.
    pub async fn set_ao_power_on_ma(&mut self, index: usize, ma: f32) -> Result<(), EbyteError> {
        if AO == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_AO_POWER_ON_MA_F32));
        }
        let index = channel_index(index, AO)?;
        if !ma.is_finite() || !AO_MA_RANGE.contains(&ma) {
            return Err(EbyteError::OutOfRange(
                *AO_MA_RANGE.start() as i32,
                *AO_MA_RANGE.end() as i32,
            ));
        }
        let bits = ma.to_bits();
        let words = [(bits >> 16) as u16, bits as u16];
        self.write_multiple_registers(REG_AO_POWER_ON_MA_F32 + 2 * index, &words)
            .await
    }

    // --- Temperature ---

    /// Reads the signed integer value of a temperature probe (`0x0190 + index`).
    pub async fn temperature_raw(&mut self, index: usize) -> Result<i16, EbyteError> {
        if TEMP == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_TEMP_VALUE_I16));
        }
        let index = channel_index(index, TEMP)?;
        let mut raw = [0u16; 1];
        let n = self
            .read_input_registers(REG_TEMP_VALUE_I16 + index, 1, &mut raw)
            .await?;
        if n != 1 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(raw[0] as i16)
    }

    /// Reads the temperature of a probe in degrees Celsius (integer value / 10).
    pub async fn temperature_celsius(&mut self, index: usize) -> Result<f32, EbyteError> {
        let raw = self.temperature_raw(index).await?;
        Ok(convert_temperature_celsius(raw))
    }

    /// Reads the floating-point value of a temperature probe (2 registers `0x01C2 + 2*index`).
    pub async fn temperature_f32(&mut self, index: usize) -> Result<f32, EbyteError> {
        if TEMP == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_TEMP_VALUE_F32));
        }
        let index = channel_index(index, TEMP)?;
        let mut raw = [0u16; 2];
        let n = self
            .read_input_registers(REG_TEMP_VALUE_F32 + 2 * index, 2, &mut raw)
            .await?;
        if n != 2 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(f32::from_bits(combine_u32(raw[0], raw[1])))
    }

    /// Sets the offset of a temperature probe, signed 16-bit (-100..=100).
    pub async fn set_temperature_offset(
        &mut self,
        index: usize,
        offset: i16,
    ) -> Result<(), EbyteError> {
        if TEMP == 0 {
            return Err(EbyteError::UnsupportedRegister(REG_TEMP_OFFSET_I16));
        }
        let index = channel_index(index, TEMP)?;
        if !TEMP_OFFSET_RANGE.contains(&offset) {
            return Err(EbyteError::OutOfRange(
                i32::from(*TEMP_OFFSET_RANGE.start()),
                i32::from(*TEMP_OFFSET_RANGE.end()),
            ));
        }
        self.write_single_register(REG_TEMP_OFFSET_I16 + index, offset as u16)
            .await
    }

    // --- Module ---

    /// Reads the current Modbus address of the module (1–247).
    ///
    /// Returns `OutOfRange(1, 247)` if the module reports an invalid address.
    pub async fn module_address(&mut self) -> Result<u8, EbyteError> {
        let mut raw = [0u16; 1];
        let n = self
            .read_holding_registers(REG_MODULE_ADDRESS, 1, &mut raw)
            .await?;
        if n != 1 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        // Validate before converting so values above u8::MAX cannot truncate.
        let [value] = raw;
        let address = u8::try_from(value).map_err(|_| EbyteError::OutOfRange(1, 247))?;
        if !(1..=247).contains(&address) {
            return Err(EbyteError::OutOfRange(1, 247));
        }
        Ok(address)
    }

    /// Sets the Modbus address of the module (1–247).
    ///
    /// On success, the local `unit_id` is updated so that subsequent requests
    /// use the new address.
    pub async fn set_module_address(&mut self, address: u8) -> Result<(), EbyteError> {
        if !(1..=247).contains(&address) {
            return Err(EbyteError::OutOfRange(1, 247));
        }
        self.write_single_register(REG_MODULE_ADDRESS, u16::from(address))
            .await?;
        self.unit_id = address;
        Ok(())
    }

    /// Reads the firmware version of the module.
    pub async fn firmware_version(&mut self) -> Result<u16, EbyteError> {
        let mut raw = [0u16; 1];
        let n = self
            .read_holding_registers(REG_MODULE_FIRMWARE, 1, &mut raw)
            .await?;
        if n != 1 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(raw[0])
    }

    // --- Serial port (common to all models) ---

    /// Reads the serial baud rate (`0x0834`).
    ///
    /// Returns the typed rate; fails with `OutOfRange(0, 7)` if the module
    /// reports an unknown code, or with the transport/Modbus error of the read.
    pub async fn serial_baud_rate(&mut self) -> Result<SerialBaudRate, EbyteError> {
        let raw = self.read_register(REG_SERIAL_BAUD).await?;
        // Reject unknown codes instead of silently mapping them to a valid rate.
        SerialBaudRate::try_from(raw).map_err(|_| EbyteError::OutOfRange(0, 7))
    }

    /// Sets the serial baud rate (`0x0834`, FC 0x06).
    ///
    /// `baud` is the typed rate to write; the change typically applies after
    /// a reboot. Returns the transport/Modbus error of the write, if any.
    pub async fn set_serial_baud_rate(&mut self, baud: SerialBaudRate) -> Result<(), EbyteError> {
        self.write_single_register(REG_SERIAL_BAUD, baud.to_raw())
            .await
    }

    /// Reads the serial parity (`0x0836`).
    ///
    /// Returns the typed parity; fails with `OutOfRange(0, 2)` on an unknown
    /// value, or with the transport/Modbus error of the read.
    pub async fn serial_parity(&mut self) -> Result<SerialParity, EbyteError> {
        let raw = self.read_register(REG_SERIAL_PARITY).await?;
        SerialParity::try_from(raw).map_err(|_| EbyteError::OutOfRange(0, 2))
    }

    /// Sets the serial parity (`0x0836`, FC 0x06).
    ///
    /// `parity` is the typed parity to write. Returns the transport/Modbus
    /// error of the write, if any.
    pub async fn set_serial_parity(&mut self, parity: SerialParity) -> Result<(), EbyteError> {
        self.write_single_register(REG_SERIAL_PARITY, parity.to_raw())
            .await
    }

    // --- Network (common to all models) ---

    /// Reads the module MAC address (`0x0898`, 3 registers, read-only).
    ///
    /// Returns the 6 octets in canonical order; fails with the transport/Modbus
    /// error of the read, or `Transport(Invalid)` on a short answer.
    pub async fn net_mac(&mut self) -> Result<[u8; 6], EbyteError> {
        let mut raw = [0u16; 3];
        let n = self
            .read_holding_registers(REG_NET_MAC, 3, &mut raw)
            .await?;
        if n != 3 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        // Each register carries two octets big-endian, in canonical MAC order.
        let [r0, r1, r2] = raw;
        let [a, b] = r0.to_be_bytes();
        let [c, d] = r1.to_be_bytes();
        let [e, f] = r2.to_be_bytes();
        Ok([a, b, c, d, e, f])
    }

    /// Reads the local IP address (`0x089B`, 2 registers).
    ///
    /// Returns the address as an [`Ipv4Addr`]; fails with the transport/Modbus
    /// error of the read, or `Transport(Invalid)` on a short answer.
    pub async fn net_local_ip(&mut self) -> Result<Ipv4Addr, EbyteError> {
        self.read_ipv4(REG_NET_LOCAL_IP).await
    }

    /// Sets the local IP address (`0x089B`, FC 0x10, 2 registers).
    ///
    /// `ip` is the new address; ineffective while DHCP is enabled. Returns the
    /// transport/Modbus error of the write, if any.
    pub async fn set_net_local_ip(&mut self, ip: Ipv4Addr) -> Result<(), EbyteError> {
        self.write_ipv4(REG_NET_LOCAL_IP, ip).await
    }

    /// Reads the local Modbus TCP port (`0x089D`).
    ///
    /// Returns the port (1–65535); fails with `OutOfRange(1, 65535)` if the
    /// module reports 0, or with the transport/Modbus error of the read.
    pub async fn net_local_port(&mut self) -> Result<u16, EbyteError> {
        let raw = self.read_register(REG_NET_LOCAL_PORT).await?;
        // Port 0 is outside the documented range: report it like a bad write.
        if raw == 0 {
            return Err(EbyteError::OutOfRange(1, 65_535));
        }
        Ok(raw)
    }

    /// Sets the local Modbus TCP port (`0x089D`, FC 0x06).
    ///
    /// `port` must be in 1–65535, otherwise `OutOfRange(1, 65535)` is returned
    /// before any I/O; other errors come from the write itself.
    pub async fn set_net_local_port(&mut self, port: u16) -> Result<(), EbyteError> {
        if port == 0 {
            return Err(EbyteError::OutOfRange(1, 65_535));
        }
        self.write_single_register(REG_NET_LOCAL_PORT, port).await
    }

    /// Reads the server (destination) port (`0x08E3`).
    ///
    /// Returns the port (0–65535, default 502): every raw value is valid here,
    /// unlike the local port. Fails only with the transport/Modbus error of the
    /// read, or `Transport(Invalid)` on a short answer.
    pub async fn net_server_port(&mut self) -> Result<u16, EbyteError> {
        self.read_register(REG_NET_SERVER_PORT).await
    }

    /// Sets the server (destination) port (`0x08E3`, FC 0x06).
    ///
    /// `port` is the destination port used in client mode; the documented range
    /// is 0–65535, so every `u16` value is accepted. Returns the transport/Modbus
    /// error of the write, if any.
    pub async fn set_net_server_port(&mut self, port: u16) -> Result<(), EbyteError> {
        self.write_single_register(REG_NET_SERVER_PORT, port).await
    }

    /// Reads the subnet mask (`0x089E`, 2 registers) as an [`Ipv4Addr`].
    ///
    /// Fails with the transport/Modbus error of the read, or
    /// `Transport(Invalid)` on a short answer.
    pub async fn net_subnet_mask(&mut self) -> Result<Ipv4Addr, EbyteError> {
        self.read_ipv4(REG_NET_MASK).await
    }

    /// Sets the subnet mask (`0x089E`, FC 0x10, 2 registers).
    ///
    /// `mask` is the new mask; ineffective while DHCP is enabled. Returns the
    /// transport/Modbus error of the write, if any.
    pub async fn set_net_subnet_mask(&mut self, mask: Ipv4Addr) -> Result<(), EbyteError> {
        self.write_ipv4(REG_NET_MASK, mask).await
    }

    /// Reads the gateway address (`0x08A0`, 2 registers) as an [`Ipv4Addr`].
    ///
    /// Fails with the transport/Modbus error of the read, or
    /// `Transport(Invalid)` on a short answer.
    pub async fn net_gateway(&mut self) -> Result<Ipv4Addr, EbyteError> {
        self.read_ipv4(REG_NET_GATEWAY).await
    }

    /// Sets the gateway address (`0x08A0`, FC 0x10, 2 registers).
    ///
    /// `gateway` is the new gateway; ineffective while DHCP is enabled.
    /// Returns the transport/Modbus error of the write, if any.
    pub async fn set_net_gateway(&mut self, gateway: Ipv4Addr) -> Result<(), EbyteError> {
        self.write_ipv4(REG_NET_GATEWAY, gateway).await
    }

    /// Reads the DHCP mode (`0x08A2`).
    ///
    /// Returns the typed mode; fails with `OutOfRange(0, 1)` on an unknown
    /// value, or with the transport/Modbus error of the read.
    pub async fn net_dhcp(&mut self) -> Result<DhcpMode, EbyteError> {
        let raw = self.read_register(REG_NET_DHCP).await?;
        DhcpMode::try_from(raw).map_err(|_| EbyteError::OutOfRange(0, 1))
    }

    /// Sets the DHCP mode (`0x08A2`, FC 0x06).
    ///
    /// `mode` selects static or dynamic IP. Returns the transport/Modbus error
    /// of the write, if any.
    pub async fn set_net_dhcp(&mut self, mode: DhcpMode) -> Result<(), EbyteError> {
        self.write_single_register(REG_NET_DHCP, mode.to_raw())
            .await
    }

    /// Reads the raw target IP/domain registers (`0x08A3`, 64 registers).
    ///
    /// Fills `out` with the 64 raw registers (128 bytes, string format); fails
    /// with the transport/Modbus error of the read, or `Transport(Invalid)` on
    /// a short answer. Use [`Me31::net_target`] for the byte string view.
    pub async fn net_target_raw(
        &mut self,
        out: &mut [u16; NET_TARGET_REGISTERS],
    ) -> Result<(), EbyteError> {
        let n = self
            .read_holding_registers(REG_NET_TARGET, NET_TARGET_REGISTERS as u16, out)
            .await?;
        if n != NET_TARGET_REGISTERS {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        Ok(())
    }

    /// Writes the raw target IP/domain registers (`0x08A3`, FC 0x10, 64 registers).
    ///
    /// `values` holds the 64 registers to write. Returns the transport/Modbus
    /// error of the write, if any. Use [`Me31::set_net_target`] to write a string.
    pub async fn set_net_target_raw(
        &mut self,
        values: &[u16; NET_TARGET_REGISTERS],
    ) -> Result<(), EbyteError> {
        self.write_multiple_registers(REG_NET_TARGET, values).await
    }

    /// Reads the target IP/domain name (`0x08A3`) as a byte string.
    ///
    /// Fills `out` with the 128 field bytes (two per register, big-endian) and
    /// returns the string length, i.e. the position of the first NUL byte or
    /// [`NET_TARGET_BYTES`] if the field is full. The useful string is
    /// `&out[..len]`. Fails with the transport/Modbus error of the read.
    pub async fn net_target(
        &mut self,
        out: &mut [u8; NET_TARGET_BYTES],
    ) -> Result<usize, EbyteError> {
        let mut raw = [0u16; NET_TARGET_REGISTERS];
        self.net_target_raw(&mut raw).await?;
        // Unpack each register big-endian; zip bounds the copy to the buffer.
        let bytes = raw.iter().flat_map(|word| word.to_be_bytes());
        for (dst, src) in out.iter_mut().zip(bytes) {
            *dst = src;
        }
        // The string stops at the first NUL; a full field has no terminator.
        Ok(out.iter().position(|&b| b == 0).unwrap_or(NET_TARGET_BYTES))
    }

    /// Sets the target IP/domain name (`0x08A3`, FC 0x10) from a string.
    ///
    /// `name` is encoded as two bytes per register big-endian, the rest of the
    /// field being zero-padded; the module expects an ASCII IP or domain name.
    /// Returns `OutOfRange(0, 128)` before any I/O if `name` exceeds
    /// [`NET_TARGET_BYTES`], or the transport/Modbus error of the write.
    pub async fn set_net_target(&mut self, name: &str) -> Result<(), EbyteError> {
        if name.len() > NET_TARGET_BYTES {
            return Err(EbyteError::OutOfRange(0, NET_TARGET_BYTES as i32));
        }
        let mut words = [0u16; NET_TARGET_REGISTERS];
        // Pack two bytes per register; a trailing odd byte keeps a zero low byte.
        for (word, chunk) in words.iter_mut().zip(name.as_bytes().chunks(2)) {
            let mut pair = [0u8; 2];
            for (dst, src) in pair.iter_mut().zip(chunk.iter()) {
                *dst = *src;
            }
            *word = u16::from_be_bytes(pair);
        }
        self.set_net_target_raw(&words).await
    }

    /// Reads the DNS server address (`0x08E4`, 2 registers) as an [`Ipv4Addr`].
    ///
    /// Fails with the transport/Modbus error of the read, or
    /// `Transport(Invalid)` on a short answer.
    pub async fn net_dns(&mut self) -> Result<Ipv4Addr, EbyteError> {
        self.read_ipv4(REG_NET_DNS).await
    }

    /// Sets the DNS server address (`0x08E4`, FC 0x10, 2 registers).
    ///
    /// `dns` is the new DNS server. Returns the transport/Modbus error of the
    /// write, if any.
    pub async fn set_net_dns(&mut self, dns: Ipv4Addr) -> Result<(), EbyteError> {
        self.write_ipv4(REG_NET_DNS, dns).await
    }

    /// Reads the module work mode (`0x08E6`).
    ///
    /// Returns the typed mode; fails with `OutOfRange(0, 1)` on an unknown
    /// value, or with the transport/Modbus error of the read.
    pub async fn net_work_mode(&mut self) -> Result<NetWorkMode, EbyteError> {
        let raw = self.read_register(REG_NET_WORK_MODE).await?;
        NetWorkMode::try_from(raw).map_err(|_| EbyteError::OutOfRange(0, 1))
    }

    /// Sets the module work mode (`0x08E6`, FC 0x06).
    ///
    /// `mode` selects server or client operation. Returns the transport/Modbus
    /// error of the write, if any.
    pub async fn set_net_work_mode(&mut self, mode: NetWorkMode) -> Result<(), EbyteError> {
        self.write_single_register(REG_NET_WORK_MODE, mode.to_raw())
            .await
    }

    /// Reads the active upload period (`0x08E7`), in seconds.
    ///
    /// Returns 0 when upload is disabled, otherwise the period in seconds
    /// (1–65535). Fails with the transport/Modbus error of the read.
    pub async fn net_active_upload(&mut self) -> Result<u16, EbyteError> {
        self.read_register(REG_NET_ACTIVE_UPLOAD).await
    }

    /// Sets the active upload period (`0x08E7`, FC 0x06), in seconds.
    ///
    /// `period_secs` = 0 disables the upload, any other value sets the period;
    /// every `u16` value is valid. Returns the transport/Modbus error of the write.
    pub async fn set_net_active_upload(&mut self, period_secs: u16) -> Result<(), EbyteError> {
        self.write_single_register(REG_NET_ACTIVE_UPLOAD, period_secs)
            .await
    }

    /// Reads the MODBUS TCP/RTU conversion enable (`0x08E8`).
    ///
    /// Returns `true` when protocol conversion is open; fails with
    /// `OutOfRange(0, 1)` on any other raw value than 0/1, or with the
    /// transport/Modbus error of the read.
    pub async fn net_tcp_rtu_conversion(&mut self) -> Result<bool, EbyteError> {
        let raw = self.read_register(REG_NET_TCP_RTU_CONV).await?;
        match raw {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(EbyteError::OutOfRange(0, 1)),
        }
    }

    /// Sets the MODBUS TCP/RTU conversion enable (`0x08E8`, FC 0x06).
    ///
    /// `enabled` opens (1) or closes (0) the protocol conversion. Returns the
    /// transport/Modbus error of the write, if any.
    pub async fn set_net_tcp_rtu_conversion(&mut self, enabled: bool) -> Result<(), EbyteError> {
        self.write_single_register(REG_NET_TCP_RTU_CONV, u16::from(enabled))
            .await
    }

    /// Reads the MODBUS address filter (`0x08E9`).
    ///
    /// Returns 0 for transparent transmission, otherwise the slave address
    /// (1–255) checked on non-local commands. Fails with `OutOfRange(0, 255)`
    /// on an invalid raw value, or with the transport/Modbus error of the read.
    pub async fn net_addr_filter(&mut self) -> Result<u16, EbyteError> {
        let raw = self.read_register(REG_NET_ADDR_FILTER).await?;
        if !NET_ADDR_FILTER_RANGE.contains(&raw) {
            return Err(EbyteError::OutOfRange(0, 255));
        }
        Ok(raw)
    }

    /// Sets the MODBUS address filter (`0x08E9`, FC 0x06).
    ///
    /// `value` = 0 selects transparent transmission, 1–255 filters on that
    /// slave address; other values return `OutOfRange(0, 255)` before any I/O.
    pub async fn set_net_addr_filter(&mut self, value: u16) -> Result<(), EbyteError> {
        if !NET_ADDR_FILTER_RANGE.contains(&value) {
            return Err(EbyteError::OutOfRange(0, 255));
        }
        self.write_single_register(REG_NET_ADDR_FILTER, value).await
    }

    // --- Private helpers shared by the methods above ---

    /// Reads one holding register and returns its raw value.
    ///
    /// `address` is the register address. Returns the raw value, or
    /// `Transport(Invalid)` on a short answer, or the transport/Modbus error
    /// of the read.
    async fn read_register(&mut self, address: u16) -> Result<u16, EbyteError> {
        let mut raw = [0u16; 1];
        let n = self.read_holding_registers(address, 1, &mut raw).await?;
        if n != 1 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        // Destructuring reads the single value without any indexing.
        let [value] = raw;
        Ok(value)
    }

    /// Reads two holding registers as an IPv4 address (two octets per register).
    ///
    /// `address` is the first register. Returns the address, or
    /// `Transport(Invalid)` on a short answer, or the transport/Modbus error.
    async fn read_ipv4(&mut self, address: u16) -> Result<Ipv4Addr, EbyteError> {
        let mut raw = [0u16; 2];
        let n = self.read_holding_registers(address, 2, &mut raw).await?;
        if n != 2 {
            return Err(EbyteError::Transport(TransportError::Invalid));
        }
        // Big-endian registers: the first register holds the first two octets.
        let [high, low] = raw;
        let [a, b] = high.to_be_bytes();
        let [c, d] = low.to_be_bytes();
        Ok(Ipv4Addr::new(a, b, c, d))
    }

    /// Writes an IPv4 address as two holding registers (FC 0x10).
    ///
    /// `address` is the first register and `ip` the address to write. Returns
    /// the transport/Modbus error of the write, if any.
    async fn write_ipv4(&mut self, address: u16, ip: Ipv4Addr) -> Result<(), EbyteError> {
        // Two octets per register big-endian; FC 0x10 writes both at once.
        let [a, b, c, d] = ip.octets();
        let words = [u16::from_be_bytes([a, b]), u16::from_be_bytes([c, d])];
        self.write_multiple_registers(address, &words).await
    }
}

impl<T: AsyncTransport, const DI: usize, const AI: usize, const DO: usize, const AO: usize, const TEMP: usize, const MAX_RETRIES: u8>
    Sealed for Me31<T, DI, AI, DO, AO, TEMP, MAX_RETRIES>
{
}

impl<T: AsyncTransport, const DI: usize, const AI: usize, const DO: usize, const AO: usize, const TEMP: usize, const MAX_RETRIES: u8>
    EbyteDevice for Me31<T, DI, AI, DO, AO, TEMP, MAX_RETRIES>
{
    type Transport = T;

    fn unit_id(&self) -> u8 {
        self.unit_id
    }

    fn max_retries(&self) -> u8 {
        MAX_RETRIES
    }

    fn io(&mut self) -> DeviceIo<'_, T> {
        DeviceIo {
            client: &mut self.client,
            transport: &mut self.transport,
            tx_buf: &mut self.tx_buf,
            rx_buf: &mut self.rx_buf,
            cancelled: &mut self.cancelled,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{REG_AI_VALUE_MA_F32, REG_AI_VALUE_UA, REG_AO_VALUE_UA, REG_TEMP_VALUE_I16};

    /// Checks that the documented register constants match the CSV tables.
    #[test]
    fn ai_f32_register_constant_consistency() {
        assert_eq!(REG_AI_VALUE_UA, 0x0064);
        assert_eq!(REG_AI_VALUE_MA_F32, 0x00C8);
        assert_eq!(REG_TEMP_VALUE_I16, 0x0190);
        assert_eq!(REG_AO_VALUE_UA, 0x0064);
    }
}
