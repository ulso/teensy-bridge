//! Endpoint hardware operations, and the `EndpointIn`/`EndpointOut` impls.

use core::future::poll_fn;
use core::task::Poll;

use embassy_usb_driver::{
    Endpoint as EndpointTrait, EndpointError, EndpointIn as EndpointInTrait, EndpointInfo,
    EndpointOut as EndpointOutTrait, EndpointType,
};

use crate::descriptor::{status, Qh, Td};
use crate::regs::{self, endptctrl};
use crate::shared::{core_index, slot, Shared, SHARED};
use crate::{dcache, Buffer};

/// One endpoint's hardware resources.
///
/// Owns its queue head, transfer descriptor, and data buffer for the lifetime
/// of the driver, so scheduling a transfer needs no allocation and no locking.
pub(crate) struct Ep<'d, const N: u8> {
    pub(crate) info: EndpointInfo,
    pub(crate) qh: &'d mut Qh,
    pub(crate) td: &'d mut Td,
    pub(crate) buf: Buffer,
}

impl<'d, const N: u8> Ep<'d, N> {
    pub(crate) fn usb(&self) -> &'static regs::Usb {
        // SAFETY: `regs::usb(N)` points at this core's static MMIO block. Each
        // endpoint only touches its own bits in the shared registers, and the
        // ones it does touch (ENDPTPRIME, ENDPTFLUSH, ENDPTCOMPLETE) are
        // write-1-to-act, so there is no read-modify-write to race on.
        unsafe { &*regs::usb(N) }
    }

    pub(crate) fn shared(&self) -> &'static Shared {
        &SHARED[core_index(N)]
    }

    pub(crate) fn index(&self) -> usize {
        self.info.addr.index()
    }

    pub(crate) fn is_in(&self) -> bool {
        self.info.addr.is_in()
    }

    /// This endpoint's bit in `ENDPTPRIME` and friends.
    pub(crate) fn bit(&self) -> u32 {
        regs::ep_bit(self.index(), self.is_in())
    }

    pub(crate) fn waker_slot(&self) -> usize {
        slot(self.index(), self.is_in())
    }

    pub(crate) fn max_packet_size(&self) -> usize {
        self.info.max_packet_size as usize
    }

    /// The `ENDPTCTRL` register for this endpoint number.
    pub(crate) fn endptctrl(&self) -> &'static imxrt_ral::RWRegister<u32> {
        let usb = self.usb();
        if self.index() == 0 {
            &usb.ENDPTCTRL0
        } else {
            &usb.ENDPTCTRL[self.index() - 1]
        }
    }

    /// Prepares the queue head. Called once, at allocation.
    pub(crate) fn init_qh(&mut self, is_control: bool) {
        self.qh.set_max_packet_len(self.max_packet_size());
        // The class layer decides when to send a terminating zero-length
        // packet, so leave hardware ZLT off.
        self.qh.set_zero_length_termination(false);
        // Only a control OUT endpoint latches SETUP packets.
        self.qh
            .set_interrupt_on_setup(is_control && !self.is_in());
        self.qh.clean_invalidate();

        self.td.set_terminate();
        self.td.clear_status();
        self.td.clean_invalidate();
    }

    /// Whether the controller currently has a descriptor queued for this
    /// endpoint.
    ///
    /// `Bus::endpoint_set_enabled` cannot prime an OUT endpoint — the queue
    /// head and descriptor live with the endpoint object, which belongs to the
    /// class task. So receives are primed lazily instead, and this is how
    /// `read` tells whether it still needs to.
    pub(crate) fn is_primed(&self) -> bool {
        self.usb().ENDPTSTAT.read() & self.bit() != 0
    }

    /// Whether a completion for this endpoint is latched but not yet consumed.
    pub(crate) fn has_pending_completion(&self) -> bool {
        self.shared().ep_complete.load(core::sync::atomic::Ordering::Acquire) & self.bit() != 0
    }

    /// Cancels any transfer the controller has queued for this endpoint.
    pub(crate) fn flush(&mut self) {
        let usb = self.usb();
        let bit = self.bit();
        usb.ENDPTFLUSH.write(bit);
        if !regs::spin_until_clear(&usb.ENDPTFLUSH, bit) {
            #[cfg(feature = "defmt")]
            defmt::warn!("endpoint {=u8:#04x}: flush never completed", u8::from(self.info.addr));
        }
        self.shared().take_complete(bit);
    }

    /// Hands a transfer of `size` bytes to the controller.
    ///
    /// Only ever called with the endpoint idle: every transfer path awaits
    /// completion before returning, so the ChipIdea "add dTD while primed"
    /// tripwire (`USBCMD.ATDTW`) is not needed.
    pub(crate) fn prime(&mut self, size: usize) {
        let ptr = self.buf.ptr;

        self.td.set_terminate();
        self.td.clear_status();
        self.td.set_buffer(ptr, size);
        self.td.set_interrupt_on_complete(true);
        self.td.set_active();
        self.td.clean_invalidate();

        let td: *const Td = self.td;
        let overlay = self.qh.overlay_mut();
        overlay.set_next(td);
        overlay.clear_status();
        self.qh.clean_invalidate();

        let usb = self.usb();
        let bit = self.bit();
        usb.ENDPTPRIME.write(bit);
        if !regs::spin_until_clear(&usb.ENDPTPRIME, bit) {
            // The transfer is simply not queued. The endpoint stalls until the
            // class layer gives up on it, which beats hanging the executor.
            #[cfg(feature = "defmt")]
            defmt::warn!("endpoint {=u8:#04x}: prime never taken", u8::from(self.info.addr));
        }
    }

    /// Waits for the controller to finish the primed transfer.
    ///
    /// Gives up if the endpoint is disabled while waiting, because a disabled
    /// endpoint never produces a completion. The host can take an interface's
    /// endpoints away whenever it likes -- selecting alternate setting 0 does
    /// exactly that, and hosts do it routinely between enumerating a device
    /// and deciding to use it. A transfer parked here through that would wait
    /// for a completion that can no longer arrive.
    ///
    /// The error matters more than the wakeup: the class layer treats it as
    /// the link going away, drops back to waiting for the endpoint to be
    /// enabled, and re-announces itself when it is. Without it, a CDC-NCM
    /// device that is deactivated once stays silent for good, and the host is
    /// left holding an interface that enumerated and then never came up.
    pub(crate) async fn wait_complete(&mut self) -> Result<(), EndpointError> {
        let bit = self.bit();
        let shared = self.shared();
        let waker_slot = self.waker_slot();
        // Endpoint zero is exempt: `Bus::endpoint_set_enabled` ignores it, so
        // its bit in the enabled mask is never set and treating that as
        // "disabled" would fail every control transfer immediately.
        let can_be_disabled = self.info.ep_type != EndpointType::Control;

        let completed = poll_fn(|cx| {
            shared.ep_waker[waker_slot].register(cx.waker());
            if shared.take_complete(bit) {
                Poll::Ready(true)
            } else if can_be_disabled && !shared.is_enabled(bit) {
                Poll::Ready(false)
            } else {
                Poll::Pending
            }
        })
        .await;

        if !completed {
            return Err(EndpointError::Disabled);
        }

        self.td.invalidate();
        Ok(())
    }

    /// Translates the descriptor's status bits into a driver error.
    pub(crate) fn check_errors(&self) -> Result<(), EndpointError> {
        if self.td.status() & status::ANY_ERROR != 0 {
            // `EndpointError` cannot express a transaction error, and the
            // recovery is the same as for a disabled endpoint: the class layer
            // gives up on this transfer.
            return Err(EndpointError::Disabled);
        }
        Ok(())
    }

    pub(crate) fn is_enabled(&self) -> bool {
        self.shared().is_enabled(self.bit())
    }

    /// Copies `data` into the endpoint buffer and flushes it to memory for the
    /// controller to read.
    pub(crate) fn write_buffer(&mut self, data: &[u8]) -> usize {
        let size = data.len().min(self.buf.len);
        // SAFETY: `buf` describes `len` bytes of endpoint memory owned solely
        // by this endpoint, and `size` is clamped to it.
        unsafe {
            core::ptr::copy_nonoverlapping(data.as_ptr(), self.buf.ptr, size);
        }
        dcache::clean(self.buf.ptr as usize, self.buf.len);
        size
    }

    /// Drops the endpoint buffer from the cache and copies `size` bytes out.
    pub(crate) fn read_buffer(&mut self, out: &mut [u8], size: usize) -> usize {
        dcache::invalidate(self.buf.ptr as usize, self.buf.len);
        let size = size.min(out.len()).min(self.buf.len);
        // SAFETY: as above; the buffer is cache-line aligned and padded, so the
        // invalidate above cannot have discarded anyone else's data.
        unsafe {
            core::ptr::copy_nonoverlapping(self.buf.ptr, out.as_mut_ptr(), size);
        }
        size
    }

    pub(crate) fn set_stalled(&mut self, stalled: bool) {
        let ctrl = self.endptctrl();
        let mut value = ctrl.read();
        let bit = if self.is_in() {
            endptctrl::TXS
        } else {
            endptctrl::RXS
        };
        if stalled {
            value |= bit;
        } else {
            value &= !bit;
            // Resetting the toggle matches what the host expects after
            // CLEAR_FEATURE(ENDPOINT_HALT). Endpoint 0 has no toggle to reset.
            if self.index() != 0 {
                value |= if self.is_in() {
                    endptctrl::TXR
                } else {
                    endptctrl::RXR
                };
            }
        }
        ctrl.write(value);

        // Un-stalling leaves an OUT endpoint with no descriptor queued. `read`
        // primes lazily, so there is nothing to do here.
    }

    async fn wait_enabled_inner(&mut self) {
        let bit = self.bit();
        let shared = self.shared();
        let waker_slot = self.waker_slot();

        poll_fn(|cx| {
            shared.ep_waker[waker_slot].register(cx.waker());
            if shared.is_enabled(bit) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await
    }
}

/// An IN (device-to-host) endpoint.
pub struct EndpointIn<'d, const N: u8>(pub(crate) Ep<'d, N>);

/// An OUT (host-to-device) endpoint.
pub struct EndpointOut<'d, const N: u8>(pub(crate) Ep<'d, N>);

impl<const N: u8> EndpointTrait for EndpointIn<'_, N> {
    fn info(&self) -> &EndpointInfo {
        &self.0.info
    }

    async fn wait_enabled(&mut self) {
        self.0.wait_enabled_inner().await
    }
}

impl<const N: u8> EndpointTrait for EndpointOut<'_, N> {
    fn info(&self) -> &EndpointInfo {
        &self.0.info
    }

    async fn wait_enabled(&mut self) {
        self.0.wait_enabled_inner().await
    }
}

impl<const N: u8> EndpointInTrait for EndpointIn<'_, N> {
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        if !self.0.is_enabled() {
            return Err(EndpointError::Disabled);
        }
        if buf.len() > self.0.max_packet_size() {
            return Err(EndpointError::BufferOverflow);
        }

        let size = self.0.write_buffer(buf);
        self.0.prime(size);
        self.0.wait_complete().await?;
        self.0.check_errors()
    }
}

impl<const N: u8> EndpointOutTrait for EndpointOut<'_, N> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        if !self.0.is_enabled() {
            return Err(EndpointError::Disabled);
        }

        let max_packet_size = self.0.max_packet_size();

        // Nothing primes this endpoint on our behalf, so do it here if the
        // controller has no descriptor queued and no completion is waiting to
        // be consumed. That covers the first read after the endpoint is
        // enabled, and any read after a stall or a bus reset.
        if !self.0.is_primed() && !self.0.has_pending_completion() {
            self.0.prime(max_packet_size);
        }

        self.0.wait_complete().await?;
        self.0.check_errors()?;

        let received = self.0.td.bytes_transferred();

        if received > buf.len() {
            // Re-arm before bailing out, so the endpoint keeps working.
            self.0.prime(max_packet_size);
            return Err(EndpointError::BufferOverflow);
        }

        let read = self.0.read_buffer(buf, received);
        self.0.prime(max_packet_size);
        Ok(read)
    }
}
