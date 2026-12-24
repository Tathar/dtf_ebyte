# dtf-ebyte

Async, generic driver for **Ebyte ME31** industrial I/O modules over Modbus
TCP / RTU / RTU-over-TCP. `#![no_std]`, zero dynamic allocation, fixed-size
buffers only.

All models share one register map; each device is a thin type alias over a
generic `Me31<T, DI, AI, DO, AO, TEMP>` core, so there is no duplicated code
and no fat pointers:

| Model | DI | AI | DO | AO | Temp |
|---|---|---|---|---|---|
| `ME31-AAAX2240` | 2 | 2 | 4 | 0 | 0 |
| `ME31-AXAX4040` | 4 | 0 | 4 | 0 | 0 |
| `ME31-XAAX0440` | 0 | 4 | 4 | 0 | 0 |
| `ME31-XAXA0404` | 0 | 4 | 0 | 4 | 0 |
| `ME31-AAAX4220` | 4 | 2 | 2 | 0 | 0 |
| `ME31-AXXX8000` | 8 | 0 | 0 | 0 | 0 |
| `ME31-XXAX0060` | 0 | 0 | 6 | 0 | 0 |
| `ME31-XAXX0600` | 0 | 6 | 0 | 0 | 0 |
| `ME31-XDXX0400` | 0 | 0 | 0 | 0 | 4 |
| `ME31-XEXX0600` | 0 | 0 | 0 | 0 | 6 |

## Usage

Embassy example: `embassy-net`, `embassy-time`, and
`embedded-io-async` must be declared in your firmware, not in `dtf-ebyte`.

```rust,ignore
use dtf_ebyte::{AsyncTransport, EbyteDevice, Me31Aaax2240};
use embassy_net::tcp::TcpSocket;
use embassy_time::{Duration, with_timeout};
use embedded_io_async::{Read as _, Write as _};

/// TCP link or timeout error.
#[derive(Debug)]
enum LinkError {
    /// Embassy socket error.
    Tcp(embassy_net::tcp::Error),
    /// Deadline exceeded during a read or write.
    Timeout,
}

/// Adapter between an Embassy socket and the driver.
struct TcpStream {
    socket: TcpSocket<'static>,
}

// For efficient operation, apply a timeout to reads and writes
// (read_chunk and write_frame) in the AsyncTransport implementation.
impl AsyncTransport for TcpStream {
    type Error = LinkError;

    /// Writes a frame with a one-second timeout.
    async fn write_frame<'a>(&'a mut self, frame: &'a [u8]) -> Result<(), Self::Error> {
        with_timeout(Duration::from_secs(1), self.socket.write_all(frame))
            .await
            .map_err(|_| LinkError::Timeout)?
            .map_err(LinkError::Tcp)
    }

    /// Reads a chunk with a one-second timeout.
    async fn read_chunk<'a>(&'a mut self, buf: &'a mut [u8]) -> Result<usize, Self::Error> {
        with_timeout(Duration::from_secs(1), self.socket.read(buf))
            .await
            .map_err(|_| LinkError::Timeout)?
            .map_err(LinkError::Tcp)
    }
}

/// Uses the transport with a socket provided by the firmware.
async fn control(socket: TcpSocket<'static>) -> Result<(), dtf_ebyte::EbyteError> {
    let mut dev = Me31Aaax2240::new(1, TcpStream { socket });

    let mut di = [false; 2];
    dev.di_status(&mut di).await?;
    dev.set_do(0, true).await?;
    dev.reset().await?;
    Ok(())
}
```

Implement [`AsyncTransport`] for your link (TCP socket, RS-485 UART...) and
pick the framing with `new` (Modbus TCP), `new_rtu` (serial) or
`new_rtu_over_tcp` (transparent serial gateway). Common operations
(register/coil reads and writes, reboot, factory restore, unit conversions)
are default methods of the [`EbyteDevice`] trait.

## License

MIT or Apache-2.0, at your option.
