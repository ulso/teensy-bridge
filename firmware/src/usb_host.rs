//! The USB host side of the bridge, on USB2 (the Teensy 4.1 host header).
//!
//! Currently the bring-up milestone: power the port, detect a device, reset it
//! and report the negotiated speed. Enumeration and transfers come next.

use core::sync::atomic::{AtomicU8, Ordering};

use imxrt_ral as ral;
use imxrt_usbh::{HostController, PortSpeed, PortState};

/// Host port state, published for the LED heartbeat to blink out.
///
/// defmt is invisible without a debug probe, and this board has none attached,
/// so the heartbeat blip count is the only channel this milestone has.
static STATUS: AtomicU8 = AtomicU8::new(status::IDLE);

pub mod status {
    /// Port powered, nothing attached.
    pub const IDLE: u8 = 1;
    /// Something attached but it could not be reset.
    pub const RESET_FAILED: u8 = 2;
    pub const LOW_SPEED: u8 = 3;
    pub const FULL_SPEED: u8 = 4;
    pub const HIGH_SPEED: u8 = 5;
    /// The controller itself failed to come up.
    pub const CONTROLLER_ERROR: u8 = 6;
}

/// How many times the heartbeat should blip, encoding host port state.
pub fn blip_count() -> u8 {
    STATUS.load(Ordering::Relaxed)
}

/// Human-readable host port state, for the debug endpoint.
pub fn status_name() -> &'static str {
    match STATUS.load(Ordering::Relaxed) {
        status::IDLE => "idle (powered, nothing attached)",
        status::RESET_FAILED => "attached, reset failed",
        status::LOW_SPEED => "enabled, low speed",
        status::FULL_SPEED => "enabled, full speed",
        status::HIGH_SPEED => "enabled, high speed",
        status::CONTROLLER_ERROR => "controller init failed",
        _ => "unknown",
    }
}

/// USB2 is the host-capable port, broken out on the Teensy 4.1's five-pin
/// header. USB1 is the device-side micro-USB socket.
type Host = HostController<2>;

/// Watches the host port and reports what is attached.
///
/// Takes `ccm_analog` because PLL7 has to be started here: `teensy4-bsp` only
/// restarts PLL3 for USB1, so without this the USB2 PHY has no clock.
#[embassy_executor::task]
pub async fn run(mut ccm_analog: ral::ccm_analog::CCM_ANALOG) -> ! {
    // SAFETY: nothing else in this firmware touches USB2 or USBPHY2. The BSP
    // drops those instances during board setup rather than handing them out,
    // so there is no token to take.
    let mut host = match unsafe { Host::new(&mut ccm_analog).await } {
        Ok(host) => host,
        Err(e) => {
            defmt::error!("USB host init failed: {}", e);
            STATUS.store(status::CONTROLLER_ERROR, Ordering::Relaxed);
            core::future::pending::<()>().await;
            unreachable!()
        }
    };

    // Without this there is no 5 V on the header and nothing can even signal a
    // connect.
    host.enable_vbus();

    if let Err(e) = host.run().await {
        defmt::error!("USB host controller did not start: {}", e);
        STATUS.store(status::CONTROLLER_ERROR, Ordering::Relaxed);
        core::future::pending::<()>().await;
    }

    defmt::info!("USB host port powered, waiting for a device");

    loop {
        host.wait_for_connect().await;
        defmt::info!("device connected on host port");

        match host.reset_port().await {
            Ok(speed) => {
                report_speed(speed);
                STATUS.store(
                    match speed {
                        PortSpeed::Low => status::LOW_SPEED,
                        PortSpeed::Full => status::FULL_SPEED,
                        PortSpeed::High => status::HIGH_SPEED,
                    },
                    Ordering::Relaxed,
                );
                wait_for_disconnect(&mut host).await;
                STATUS.store(status::IDLE, Ordering::Relaxed);
                defmt::info!("device disconnected");
            }
            Err(e) => {
                defmt::warn!("port reset failed: {}", e);
                STATUS.store(status::RESET_FAILED, Ordering::Relaxed);
                // Wait for the device to go away before trying again, so a
                // device we cannot reset does not spin this loop.
                wait_for_disconnect(&mut host).await;
                STATUS.store(status::IDLE, Ordering::Relaxed);
            }
        }
    }
}

fn report_speed(speed: PortSpeed) {
    match speed {
        PortSpeed::High => defmt::info!("port enabled at high speed (480 Mbit/s)"),
        PortSpeed::Full => defmt::info!("port enabled at full speed (12 Mbit/s)"),
        PortSpeed::Low => defmt::info!("port enabled at low speed (1.5 Mbit/s)"),
    }
}

async fn wait_for_disconnect(host: &mut Host) {
    while host.is_connected() {
        embassy_time::Timer::after(embassy_time::Duration::from_millis(50)).await;
    }
    // Consume the change bit so the next connect is seen cleanly.
    host.take_connect_change();
}

/// Current port state, for the status reporting that will hang off this later.
#[allow(dead_code)]
pub fn describe(state: PortState) -> &'static str {
    match state {
        PortState::Disconnected => "disconnected",
        PortState::Connected => "connected, not reset",
        PortState::Enabled(PortSpeed::High) => "high speed",
        PortState::Enabled(PortSpeed::Full) => "full speed",
        PortState::Enabled(PortSpeed::Low) => "low speed",
    }
}
