//! Interrupt-driven transfer completion.
//!
//! Polling was fine for enumeration but cannot sustain streaming: a poll
//! interval is dead time on the bus, and an RTL-SDR at 2.048 Msps needs
//! roughly 4 MB/s with no gaps at all.
//!
//! # Why this is coarser than the device side
//!
//! The device controller reports completion per endpoint in `ENDPTCOMPLETE`,
//! so its handler can wake exactly the right task. EHCI has no such register:
//! `USBSTS.UI` means only "some descriptor with Interrupt-On-Complete
//! finished". The handler therefore bumps a generation counter and wakes every
//! waiter, and each waiter re-checks its own descriptors. With a handful of
//! pipes that is cheaper than it sounds, and it is the only thing the hardware
//! actually tells us.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::waitqueue::AtomicWaker;

use crate::regs::{self, usbsts};

pub struct Shared {
    /// Bumped on every completion interrupt. Waiters compare against a value
    /// read *before* they inspect their descriptors, so a completion that
    /// lands in that gap cannot be missed.
    pub generation: AtomicU32,
    pub waker: AtomicWaker,
    /// Transfer errors seen by the handler, for diagnostics.
    pub errors: AtomicU32,
    /// Port changes, so a disconnect can interrupt a blocked transfer.
    pub port_changes: AtomicU32,
    /// Host system errors: the controller refused a memory access of its own.
    pub system_errors: AtomicU32,
}

impl Shared {
    pub const fn new() -> Self {
        Self {
            generation: AtomicU32::new(0),
            waker: AtomicWaker::new(),
            errors: AtomicU32::new(0),
            port_changes: AtomicU32::new(0),
            system_errors: AtomicU32::new(0),
        }
    }
}

/// Per-core state. Index with `core_index`.
pub static SHARED: [Shared; 2] = [Shared::new(), Shared::new()];

pub const fn core_index(n: u8) -> usize {
    (n - 1) as usize
}

/// Enables completion and error interrupts for core `N`.
///
/// # Safety
///
/// The caller owns core `N` and has routed its vector to [`on_interrupt`].
pub unsafe fn enable<const N: u8>() {
    let usb = unsafe { &*regs::usb(N) };

    // Acknowledge anything already latched, then enable the sources we act on.
    usb.USBSTS.write(usb.USBSTS.read());
    usb.USBINTR
        // SEI included deliberately: without it a controller that is being
        // refused its own memory accesses reports nothing at all, and the
        // failure surfaces only as transfers that quietly stop.
        .write(usbsts::UI | usbsts::UEI | usbsts::PCI | usbsts::SEI);

    // SAFETY: unmasking this core's interrupt; the handler only touches this
    // core's registers and its own shared state.
    unsafe {
        cortex_m::peripheral::NVIC::unmask(match N {
            1 => imxrt_ral::Interrupt::USB_OTG1,
            _ => imxrt_ral::Interrupt::USB_OTG2,
        });
    }
}

/// Interrupt handler for host controller `N`.
///
/// Route the vector to this:
///
/// ```ignore
/// #[unsafe(no_mangle)]
/// extern "C" fn USB_OTG2() {
///     imxrt_usbh::on_interrupt::<2>();
/// }
/// ```
pub fn on_interrupt<const N: u8>() {
    // SAFETY: reads, and write-1-to-clear writes, against this core's status
    // registers. Nothing here is a read-modify-write that a task could race.
    let usb = unsafe { &*regs::usb(N) };
    let shared = &SHARED[core_index(N)];

    let status = usb.USBSTS.read() & usb.USBINTR.read();
    if status == 0 {
        return;
    }
    usb.USBSTS.write(status);

    if status & usbsts::UEI != 0 {
        shared.errors.fetch_add(1, Ordering::Relaxed);
    }
    if status & usbsts::SEI != 0 {
        // The controller could not complete one of its own memory accesses.
        // Distinct from a transfer error: this is the host controller being
        // refused by the bus, which is what happens when a descriptor or
        // buffer sits somewhere the controller cannot reach.
        shared.system_errors.fetch_add(1, Ordering::Relaxed);
    }
    if status & usbsts::PCI != 0 {
        shared.port_changes.fetch_add(1, Ordering::Relaxed);
    }

    // Bump before waking, so a waiter that samples the generation after being
    // woken sees the new value.
    shared.generation.fetch_add(1, Ordering::AcqRel);
    shared.waker.wake();
}

/// How many times the controller reported a host system error.
///
/// Non-zero means the controller was refused a memory access, not that a
/// device misbehaved.
pub fn system_errors<const N: u8>() -> u32 {
    SHARED[core_index(N)].system_errors.load(Ordering::Relaxed)
}

/// Reads the completion generation.
///
/// Sample this *before* inspecting descriptors. If the descriptors are not
/// finished, wait for the generation to move on; a completion arriving between
/// the two is then still observed rather than lost.
pub fn generation<const N: u8>() -> u32 {
    SHARED[core_index(N)].generation.load(Ordering::Acquire)
}

/// Waits until the completion generation differs from `seen`.
pub async fn wait_for_completion<const N: u8>(seen: u32) {
    use core::future::poll_fn;
    use core::task::Poll;

    let shared = &SHARED[core_index(N)];
    poll_fn(|cx| {
        shared.waker.register(cx.waker());
        if shared.generation.load(Ordering::Acquire) != seen {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
    .await
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generation_changes_are_observable() {
        let shared = Shared::new();
        let before = shared.generation.load(Ordering::Acquire);
        shared.generation.fetch_add(1, Ordering::AcqRel);
        assert_ne!(shared.generation.load(Ordering::Acquire), before);
    }

    #[test]
    fn generation_wraps_without_aliasing_the_sampled_value() {
        // The counter is compared for inequality, not ordering, so wrapping is
        // harmless as long as a single step never returns to the sampled
        // value. Stepping by one from u32::MAX gives 0, which differs.
        let shared = Shared::new();
        shared.generation.store(u32::MAX, Ordering::Release);
        let seen = u32::MAX;
        shared.generation.fetch_add(1, Ordering::AcqRel);
        assert_ne!(shared.generation.load(Ordering::Acquire), seen);
    }
}
