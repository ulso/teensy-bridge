//! Bridges the host-side CDC-ACM device to a TCP port.
//!
//! Anything a client writes to TCP 7000 goes out the device's bulk OUT
//! endpoint, and anything the device sends on bulk IN comes back over TCP.
//!
//! # Why this is not a `select` over two reads
//!
//! The obvious shape is `select(tcp.read(), bulk.read())`, but dropping a
//! half-finished bulk read leaves the transfer descriptor Active and the
//! controller still writing into its buffer. The next read would then
//! re-prepare a descriptor that is still in use.
//!
//! Instead this selects over `wait_read_ready`, which buffers nothing and is
//! therefore safe to drop, and polls the USB side with a bounded read that
//! cancels itself properly on timeout.

use embassy_net::tcp::TcpSocket;
use embassy_net::Stack;
use embassy_time::{Duration, Timer};
use embassy_futures::select::{select, Either};
use imxrt_usbh::BulkPipe;

/// TCP port for the bridged serial device. Matches the sibling pico-io boards.
pub const SERIAL_PORT: u16 = 7000;

/// How long to wait for USB data before checking the TCP side again.
///
/// Short enough that typing feels immediate, long enough that an idle device
/// does not spend all its time cancelling transfers.
const USB_POLL: Duration = Duration::from_millis(20);

/// Runs the bridge until the device is unplugged.
///
/// `is_attached` lets the caller stop the bridge when the device disappears;
/// without it a disconnect would leave this looping on a dead endpoint.
pub async fn run(
    stack: Stack<'static>,
    bulk: &mut BulkPipe<2>,
    is_attached: impl Fn() -> bool,
) {
    let mut rx = [0u8; 1024];
    let mut tx = [0u8; 1024];

    // One socket, reused. Constructing a TcpSocket inside the accept loop
    // takes a fresh handle from the stack's socket set on every retry, which
    // exhausts StackResources and takes every other TCP service down with it.
    let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
    // No timeout: a serial session may legitimately sit idle for hours.
    socket.set_timeout(None);

    defmt::info!("serial bridge: listening on port {=u16}", SERIAL_PORT);

    while is_attached() {
        match socket.accept(SERIAL_PORT).await {
            Ok(()) => {
                defmt::info!("serial bridge: client connected");
                pump(&mut socket, bulk, &is_attached).await;
                defmt::info!("serial bridge: client disconnected");

                // Abort only a socket that actually held a connection.
                // Aborting one still sitting in Listen leaves it unable to
                // accept again, which spins this loop and, because every
                // socket shares one set, takes the other services with it.
                socket.abort();
                // Let the peer see the reset before the socket is reused.
                Timer::after(Duration::from_millis(50)).await;
            }
            Err(e) => {
                defmt::warn!("serial bridge: accept failed: {}", defmt::Debug2Format(&e));
                Timer::after(Duration::from_millis(500)).await;
            }
        }
    }
}

/// Moves bytes in both directions until either end goes away.
async fn pump(
    socket: &mut TcpSocket<'_>,
    bulk: &mut BulkPipe<2>,
    is_attached: &impl Fn() -> bool,
) {
    let mut from_usb = [0u8; 64];
    let mut from_tcp = [0u8; 64];

    loop {
        if !is_attached() {
            return;
        }

        // Detect the peer closing.
        //
        // `wait_read_ready` fires on data arriving, not on a close, so a peer
        // that sends FIN without data never wakes that arm: the select always
        // takes the timer, `read` is never called, and the session is held
        // open forever. The symptom is one working client followed by a bridge
        // that never accepts another.
        if !socket.may_recv() {
            return;
        }

        // Wait for either TCP data or the poll interval. `wait_read_ready`
        // consumes nothing, so dropping it loses no data.
        let ready = select(socket.wait_read_ready(), Timer::after(USB_POLL)).await;

        if let Either::First(()) = ready {
            match socket.read(&mut from_tcp).await {
                // Zero means the peer closed its side.
                Ok(0) => return,
                Ok(n) => {
                    if let Err(e) = bulk.write(&from_tcp[..n]).await {
                        defmt::warn!("serial bridge: USB write failed: {}", e);
                        return;
                    }
                }
                Err(_) => return,
            }
        }

        // Always drain the USB side, whichever arm woke us.
        match bulk.poll_read(&mut from_usb, USB_POLL).await {
            Ok(0) => {}
            Ok(n) => {
                use embedded_io_async::Write;
                if socket.write_all(&from_usb[..n]).await.is_err() {
                    return;
                }
            }
            Err(e) => {
                defmt::warn!("serial bridge: USB read failed: {}", e);
                return;
            }
        }
    }
}
