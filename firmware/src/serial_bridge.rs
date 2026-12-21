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

/// How long to keep draining the device after the peer half-closes, expressed
/// in `USB_POLL` intervals. Long enough for a slow device to finish a reply,
/// short enough that a client which never fully closes cannot hold the
/// bridge's single session forever.
const HALF_CLOSE_DRAIN_POLLS: u32 = 100; // ~2 s

/// Runs the bridge until the device is unplugged.
///
/// `is_attached` lets the caller stop the bridge when the device disappears;
/// without it a disconnect would leave this looping on a dead endpoint.
pub async fn run(
    stack: Stack<'static>,
    bulk: &mut BulkPipe<2>,
    stream: &mut crate::usb_host::BulkStream,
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
        // Raced against the device going away. `accept` waits for a TCP client
        // and does not return on its own, so without this the bridge sits here
        // holding a device that has already been unplugged -- which is exactly
        // what happened when the dongle was swapped with no client connected.
        //
        // Dropping a pending `accept` is safe: it carries no data, and the
        // socket is simply left listening.
        let accepted = select(socket.accept(SERIAL_PORT), wait_detached(&is_attached)).await;
        let accepted = match accepted {
            Either::First(result) => result,
            Either::Second(()) => {
                defmt::info!("serial bridge: device removed, stopping");
                return;
            }
        };

        match accepted {
            Ok(()) => {
                defmt::info!("serial bridge: client connected");
                pump(&mut socket, bulk, stream, &is_attached).await;
                defmt::info!("serial bridge: client disconnected");

                // Only force a reset if the connection is still open. When
                // the peer closed first -- the common case -- the socket is
                // already finished and aborting just adds latency before the
                // next accept, during which an incoming SYN meets no listener
                // and is dropped.
                //
                // A residual race remains: with a single socket there is
                // always a brief window between one client leaving and accept
                // being reached, so a client reconnecting within a few tens of
                // milliseconds may be refused and have to retry. Closing that
                // properly needs either alternating sockets or a real accept
                // backlog, which is not worth it for a serial console.
                if socket.may_send() || socket.may_recv() {
                    socket.abort();
                    Timer::after(Duration::from_millis(20)).await;
                }
            }
            Err(e) => {
                defmt::warn!("serial bridge: accept failed: {}", defmt::Debug2Format(&e));
                Timer::after(Duration::from_millis(500)).await;
            }
        }
    }
}

/// Resolves once the downstream device is gone.
///
/// Polled rather than event-driven: the host controller reports port changes
/// by interrupt, but routing that through to here would couple the bridge to
/// the controller for a check that costs one register read every 100 ms.
async fn wait_detached(is_attached: &impl Fn() -> bool) {
    while is_attached() {
        Timer::after(Duration::from_millis(100)).await;
    }
}

/// Moves bytes in both directions until either end goes away.
async fn pump(
    socket: &mut TcpSocket<'_>,
    bulk: &mut BulkPipe<2>,
    stream: &mut crate::usb_host::BulkStream,
    is_attached: &impl Fn() -> bool,
) {
    let mut from_usb = [0u8; 512];
    let mut from_tcp = [0u8; 64];
    // Polls spent draining after the peer stopped sending; reset whenever the
    // device actually produces something.
    let mut idle_after_half_close = 0u32;

    loop {
        if !is_attached() {
            return;
        }

        // End the session only when we can no longer send to the peer.
        //
        // NOT on `!may_recv()`: that means the peer has finished sending, not
        // that it has gone away. A client doing `printf 'AT' | nc host port`
        // half-closes the moment the command is written, then waits for the
        // reply -- which is exactly how a serial client behaves. Treating that
        // as a disconnect tore the session down before the device answered,
        // and the amount of data returned tracked how long the client happened
        // to hold stdin open rather than anything about the device.
        if !socket.may_send() {
            return;
        }

        let peer_still_sending = socket.may_recv();

        if peer_still_sending {
            // `wait_read_ready` consumes nothing, so dropping it loses no data.
            let ready = select(socket.wait_read_ready(), Timer::after(USB_POLL)).await;

            if let Either::First(()) = ready {
                match socket.read(&mut from_tcp).await {
                    // The peer closed its sending half. Keep draining the
                    // device to it; do not end the session here.
                    Ok(0) => {}
                    Ok(n) => {
                        if let Err(e) = bulk.write(&from_tcp[..n]).await {
                            defmt::warn!("serial bridge: USB write failed: {}", e);
                            return;
                        }
                    }
                    Err(_) => return,
                }
            }
        } else {
            // Half-closed: nothing more will arrive from the peer, so just
            // pace the USB polling below.
            Timer::after(USB_POLL).await;

            // Bound the drain so a peer that half-closes and never finishes
            // cannot hold the bridge's single session open indefinitely.
            idle_after_half_close += 1;
            if idle_after_half_close > HALF_CLOSE_DRAIN_POLLS {
                return;
            }
        }

        // Always drain the USB side, whichever arm woke us.
        match stream.read(&mut from_usb, USB_POLL).await {
            Ok(0) => {}
            Ok(n) => {
                use embedded_io_async::Write;
                if socket.write_all(&from_usb[..n]).await.is_err() {
                    return;
                }
                // The device is still answering, so keep draining.
                idle_after_half_close = 0;
            }
            Err(e) => {
                defmt::warn!("serial bridge: USB read failed: {}", e);
                return;
            }
        }
    }
}
