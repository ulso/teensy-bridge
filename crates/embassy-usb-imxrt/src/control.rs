//! The endpoint 0 control pipe.

use core::future::poll_fn;
use core::sync::atomic::Ordering;
use core::task::Poll;

use embassy_usb_driver::{ControlPipe as ControlPipeTrait, EndpointError};

use crate::ep::Ep;
use crate::regs::{deviceaddr, usbcmd};
use crate::shared::slot;

/// The control pipe for endpoint 0.
pub struct ControlPipe<'d, const N: u8> {
    pub(crate) max_packet_size: u16,
    pub(crate) ep_out: Ep<'d, N>,
    pub(crate) ep_in: Ep<'d, N>,
}

impl<const N: u8> ControlPipe<'_, N> {
    /// Reads the SETUP packet the controller latched into the queue head.
    ///
    /// The controller can overwrite the SETUP buffer while we read it, so the
    /// reference manual's tripwire protocol is used: set `USBCMD.SUTW`, read
    /// the buffer, and re-read the tripwire. If the controller took a new
    /// SETUP packet in between it clears the tripwire, and we read again.
    fn read_setup(&mut self) -> u64 {
        let usb = self.ep_out.usb();

        // Acknowledge first, per "Control Endpoint Operational Model". The
        // tripwire below is what protects the data.
        usb.ENDPTSETUPSTAT.write(1);

        loop {
            usb.USBCMD.write(usb.USBCMD.read() | usbcmd::SUTW);
            self.ep_out.qh.invalidate();
            let setup = self.ep_out.qh.setup();
            if usb.USBCMD.read() & usbcmd::SUTW != 0 {
                usb.USBCMD.write(usb.USBCMD.read() & !usbcmd::SUTW);
                return setup;
            }
        }
    }

    /// Sends a zero-length IN packet: the status stage of a control write.
    async fn status_in(&mut self) {
        self.ep_in.prime(0);
        // Endpoint zero is never disabled, so this cannot fail.
        let _ = self.ep_in.wait_complete().await;
    }

    /// Receives a zero-length OUT packet: the status stage of a control read.
    async fn status_out(&mut self) {
        self.ep_out.prime(0);
        // Endpoint zero is never disabled, so this cannot fail.
        let _ = self.ep_out.wait_complete().await;
    }
}

impl<const N: u8> ControlPipeTrait for ControlPipe<'_, N> {
    fn max_packet_size(&self) -> usize {
        self.max_packet_size as usize
    }

    async fn setup(&mut self) -> [u8; 8] {
        let shared = self.ep_out.shared();
        let waker_slot = slot(0, false);

        poll_fn(|cx| {
            shared.ep_waker[waker_slot].register(cx.waker());
            if shared.setup_pending.swap(false, Ordering::AcqRel) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;

        let setup = self.read_setup();

        // A new SETUP packet cancels whatever was outstanding on endpoint 0.
        // Without this, a descriptor primed for an abandoned transfer can
        // complete later and be mistaken for this request's data stage.
        self.ep_out.flush();
        self.ep_in.flush();

        setup.to_le_bytes()
    }

    async fn data_out(
        &mut self,
        buf: &mut [u8],
        _first: bool,
        _last: bool,
    ) -> Result<usize, EndpointError> {
        let max_packet_size = self.ep_out.max_packet_size();
        self.ep_out.prime(max_packet_size);
        // Endpoint zero is never disabled, so this cannot fail.
        let _ = self.ep_out.wait_complete().await;
        self.ep_out.check_errors()?;

        let received = self.ep_out.td.bytes_transferred();
        if received > buf.len() {
            return Err(EndpointError::BufferOverflow);
        }

        Ok(self.ep_out.read_buffer(buf, received))
    }

    async fn data_in(&mut self, data: &[u8], _first: bool, last: bool) -> Result<(), EndpointError> {
        if data.len() > self.ep_in.max_packet_size() {
            return Err(EndpointError::BufferOverflow);
        }

        let size = self.ep_in.write_buffer(data);
        self.ep_in.prime(size);
        // Endpoint zero is never disabled, so this cannot fail.
        let _ = self.ep_in.wait_complete().await;
        self.ep_in.check_errors()?;

        if last {
            // The host now sends the status stage; acknowledging it here is
            // what the trait's `last` flag asks for.
            self.status_out().await;
        }

        Ok(())
    }

    async fn accept(&mut self) {
        self.status_in().await;
    }

    async fn reject(&mut self) {
        // A protocol stall covers both directions and is cleared by hardware
        // when the next SETUP packet arrives.
        self.ep_in.set_stalled(true);
        self.ep_out.set_stalled(true);
    }

    async fn accept_set_address(&mut self, addr: u8) {
        // ChipIdea can latch the address itself once the status stage
        // completes: USBADRA means "advance on status", which avoids the race
        // of changing the address before the host has seen the acknowledgement.
        let usb = self.ep_in.usb();
        usb.DEVICEADDR
            .write(((addr as u32) << deviceaddr::USBADR_SHIFT) | deviceaddr::USBADRA);

        self.status_in().await;
    }
}
