//! A plain-text status endpoint over TCP.
//!
//! The board has no debug probe attached, so defmt is silent and the LED can
//! only carry a small integer. That was tolerable for boot bring-up but not
//! for enumeration, descriptors, and transfer state.
//!
//! Since the bridge link already works, this exposes the same information over
//! TCP instead: `nc 192.168.7.1 9999` prints a snapshot and disconnects.
//!
//! Deliberately not advertised over mDNS and deliberately not HTTP — it is a
//! development aid, not a product surface. A real status API belongs in the
//! HTTP server if one lands.

use embassy_net::tcp::TcpSocket;
use embassy_net::Stack;
use embassy_time::{Duration, Timer};

use crate::usb_host;

/// Port for the debug snapshot.
pub const DEBUG_PORT: u16 = 9999;

#[embassy_executor::task]
pub async fn run(stack: Stack<'static>) -> ! {
    let mut rx = [0u8; 512];
    let mut tx = [0u8; 1024];

    // Nothing can be accepted before the interface has an address, and
    // spinning on a socket that cannot accept yet would starve the executor.
    stack.wait_config_up().await;

    // One socket, reused: see the note in serial_bridge. Allocating a fresh
    // socket per accept exhausts the stack's socket set.
    let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
    socket.set_timeout(Some(Duration::from_secs(10)));

    loop {
        if socket.accept(DEBUG_PORT).await.is_err() {
            // This retry MUST await something. `continue` on its own is a
            // tight loop with no yield point, and on a cooperative
            // single-threaded executor that starves every other task --
            // including the NCM runner, which silently takes the network link
            // down. That bug cost a debugging round; do not remove this.
            Timer::after(Duration::from_millis(100)).await;
            continue;
        }

        let mut out = heapless::String::<896>::new();
        write_status(&mut out).await;

        let _ = embedded_io_async::Write::write_all(&mut socket, out.as_bytes()).await;
        let _ = embedded_io_async::Write::flush(&mut socket).await;
        socket.close();

        // Let the peer see the FIN before the socket is reused.
        Timer::after(Duration::from_millis(50)).await;
        socket.abort();
    }
}

/// Builds the snapshot. Kept separate so it stays easy to extend as the host
/// stack grows.
async fn write_status(out: &mut heapless::String<896>) {
    use core::fmt::Write;

    let _ = writeln!(out, "teensy-bridge status");
    let _ = writeln!(out, "uptime_ms={}", embassy_time::Instant::now().as_millis());

    // --- Device side (USB1) ---
    let dev = embassy_usb_imxrt::diagnostics::<1>();
    let _ = writeln!(out, "\n[usb device / USB1]");
    let _ = writeln!(out, "  enables={}", dev.enables);
    let _ = writeln!(out, "  bus_resets={}", dev.resets);
    let _ = writeln!(out, "  setup_packets={}", dev.setups);
    let _ = writeln!(out, "  run_stop={}", dev.run_stop);
    let _ = writeln!(out, "  connected={}", dev.connected);
    let _ = writeln!(
        out,
        "  speed={}",
        match dev.speed {
            0 => "full",
            1 => "low",
            _ => "high",
        }
    );

    // --- Host side (USB2) ---
    let _ = writeln!(out, "\n[usb host / USB2]");
    let _ = writeln!(out, "  port={}", usb_host::status_name());
    let _ = writeln!(out, "  enum_failures={}", usb_host::enumeration_failures());

    match usb_host::attached_device().await {
        Some(info) => {
            let _ = writeln!(out, "  vid={:04x} pid={:04x}", info.vendor_id, info.product_id);
            let _ = writeln!(
                out,
                "  class={:02x}/{:02x}/{:02x}",
                info.class, info.subclass, info.protocol
            );
            let _ = writeln!(out, "  ep0_max_packet={}", info.max_packet_size);
            let _ = writeln!(out, "  configurations={}", info.num_configurations);
            let _ = writeln!(out, "  address={}", info.address);
        }
        None => {
            let _ = writeln!(out, "  device=(none enumerated)");
        }
    }
}
