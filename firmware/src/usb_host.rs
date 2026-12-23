//! The USB host side of the bridge, on USB2 (the Teensy 4.1 host header).
//!
//! Currently the bring-up milestone: power the port, detect a device, reset it
//! and report the negotiated speed. Enumeration and transfers come next.

use core::sync::atomic::{AtomicU8, Ordering};

use core::sync::atomic::AtomicU32;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use imxrt_ral as ral;
use imxrt_usbh::{
    class, init_schedule, parse_configuration, BulkPipe, ControlPipe, DeviceInfo, Endpoint,
    HostController, HostMemory, PortSpeed, PortState,
};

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

/// USB2 is the host-capable port, broken out on the Teensy 4.1's five-pin
/// header. USB1 is the device-side micro-USB socket.
type Host = HostController<2>;

/// Address assigned to the single supported downstream device.
const DEVICE_ADDRESS: u8 = 1;

/// Isolation switch for the TCP serial bridge.
///
/// Kept as a switch because it earned its keep: disabling it proved the bridge
/// was NOT the cause of the network failures, which had been blamed on it
/// twice.
const BRIDGE_ENABLED: bool = true;

/// Run the throughput sweep when an RTL-SDR attaches.
///
/// A measurement harness rather than a feature. It has served its purpose --
/// the numbers are in STATUS -- and cost fifteen seconds at every attach, so
/// it is off. `rtl_tcp` and the web interface set the rate on request.
const BENCHMARK_ON_ATTACH: bool = false;

/// Schedule memory for the host controller. Static because the controller
/// holds pointers into it.
static HOST_MEMORY: HostMemory = HostMemory::new();

/// Descriptors and buffers for the streaming ring, in OCRAM.
///
/// Separate from `HOST_MEMORY` partly because of size -- the ring's slots are
/// pages -- and partly because of where it has to live. The default `.bss`
/// placement is DTCM, which other bus masters reach only through the Cortex-M7
/// AHB slave port. That works, but it puts the highest-rate DMA in the
/// firmware on the same port the core is fetching data through, alongside the
/// device-side controller doing the same for the network link. NXP's guidance
/// for this part is to keep DMA in OCRAM, which is on the AXI bus and needs no
/// such detour.
///
/// `.uninit` is not zeroed at startup, so it is cleared once before the
/// controller is ever pointed at it.
#[unsafe(link_section = ".uninit")]
static STREAM_MEMORY: imxrt_usbh::StreamMemory<BULK_RING_SLOTS> = imxrt_usbh::StreamMemory::new();

/// Slots in the bulk ring: seven pages, 28 KB. The default four cover
/// 32 ms at the 256 kHz an RTL-SDR runs at for FT8, and with FT8 and FT4
/// both decoding the sample loop comes back as late as 27 ms -- too little
/// margin. Seven cover 56 ms. The three extra pages are what OCRAM had left.
/// (The stalls that prompted this every minute or two were a descriptor
/// race instead -- see `Qtd::prepare_linked` -- but the margin was real.)
pub const BULK_RING_SLOTS: usize = 7;

/// The bulk stream every RTL-SDR and serial-dongle path reads.
pub type BulkStream = imxrt_usbh::StreamPipe<2, BULK_RING_SLOTS>;

/// Descriptors and buffers for the isochronous stream.
///
/// Separate from `STREAM_MEMORY` rather than shared, because the two queue
/// heads sit in different schedules -- the bulk one in the asynchronous ring,
/// this one in the periodic frame list -- and a device presenting both would
/// otherwise have them writing into each other's slots.
///
/// In OCRAM. Sixteen kilobytes of ring buffers do not fit in DTCM alongside
/// everything else -- adding it there overflowed `.bss` by 5,780 bytes -- and
/// the controller reaches OCRAM by DMA just as well. `.uninit` because it is
/// zeroed explicitly below; leaving it in `.bss` would have the startup code
/// clear sixteen kilobytes it does not need to.
#[cfg(feature = "funcube")]
#[unsafe(link_section = ".uninit")]
static ISO_STREAM_MEMORY: imxrt_usbh::StreamMemory<ISO_RING_SLOTS, ISO_SLOT_LEN> =
    imxrt_usbh::StreamMemory::new();

/// Slots in the isochronous ring, each a kilobyte: sixteen milliseconds.
///
/// A full-speed isochronous packet is at most 1,023 bytes and there is one a
/// frame, so a slot is a millisecond whatever its size. Four pages held four
/// milliseconds, and a FUNcube lost a quarter of its samples while FT8 was
/// being decoded: a step of that takes three to eleven. The same memory holds four
/// times as long.
#[cfg(feature = "funcube")]
pub const ISO_RING_SLOTS: usize = 16;
#[cfg(feature = "funcube")]
pub const ISO_SLOT_LEN: usize = 1024;

/// The isochronous stream a FUNcube is read by.
#[cfg(feature = "funcube")]
pub type IsoStream<const N: u8> = imxrt_usbh::StreamPipe<N, ISO_RING_SLOTS, ISO_SLOT_LEN>;

/// Zeroes [`STREAM_MEMORY`]. Must run before the controller is given a pointer
/// into it, and exactly once.
fn clear_stream_memory() {
    // SAFETY: called once, before any pipe exists, so nothing else refers to
    // this memory and the controller is not yet walking it.
    unsafe {
        core::ptr::write_bytes(
            core::ptr::addr_of!(STREAM_MEMORY) as *mut u8,
            0,
            // Of the static itself, not of the type's default: the bulk ring
            // has more slots than the default, and they must be cleared too.
            core::mem::size_of_val(&STREAM_MEMORY),
        );
        #[cfg(feature = "funcube")]
        core::ptr::write_bytes(
            core::ptr::addr_of!(ISO_STREAM_MEMORY) as *mut u8,
            0,
            core::mem::size_of_val(&ISO_STREAM_MEMORY),
        );
    }
}

/// Identity of whatever is currently attached, for the debug endpoint.
static ATTACHED: Mutex<CriticalSectionRawMutex, Option<DeviceInfo>> = Mutex::new(None);

/// Count of enumeration attempts that failed, so a flaky device is visible.
static ENUM_FAILURES: AtomicU32 = AtomicU32::new(0);

/// Whether a CDC-ACM device is attached and bridged. Drives the conditional
/// `_usbserial._tcp` advertisement.
static SERIAL_READY: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// Whether the bridged serial service should currently be advertised.
pub fn serial_available() -> bool {
    SERIAL_READY.load(Ordering::Acquire)
}

/// Whether the downstream device is still physically present.
///
/// This reads the port status register. It used to read `STATUS`, whose
/// comment claimed the same thing -- but `STATUS` is set at enumeration and
/// never cleared on unplug, so it reported "attached" forever and the bridge
/// served a device that was no longer there.
fn host_still_attached() -> bool {
    imxrt_usbh::port_connected::<2>()
}

/// Watches the host port and reports what is attached.
///
/// Takes `ccm_analog` because PLL7 has to be started here: `teensy4-bsp` only
/// restarts PLL3 for USB1, so without this the USB2 PHY has no clock.
#[embassy_executor::task]
pub async fn run(
    mut ccm_analog: ral::ccm_analog::CCM_ANALOG,
    stack: embassy_net::Stack<'static>,
) -> ! {
    // Give the bridge link a chance to come up first. Host enumeration polls,
    // and doing that while macOS is still configuring our CDC-NCM interface
    // competes for the executor at exactly the wrong moment -- the observed
    // symptom was the network interface being created but never brought up.
    //
    // Bounded rather than unconditional: if the link never comes up, the host
    // side must still run, or a network problem would hide the USB host
    // entirely and make it impossible to debug either.
    // wait_link_up, NOT wait_config_up. With a static IP the configuration is
    // up before the USB cable has even enumerated, so gating on it does
    // nothing at all -- which is exactly the mistake that made this look
    // fixed once and then come back.
    // Wait for the link before touching the host controller at all.
    //
    // Enumeration polls, and doing that while the computer is still
    // configuring the CDC-NCM interface competes for the executor at exactly
    // the wrong moment. Starting the controller earlier was tried, to stop a
    // previous session's schedule running through boot, and made things
    // measurably worse -- it also starts the host interrupt before the rest
    // of the system is up.
    //
    // Bounded rather than unconditional: if the link never comes up the host
    // side must still run, or a network problem would hide the USB host
    // entirely and make it impossible to debug either.
    match embassy_time::with_timeout(
        embassy_time::Duration::from_secs(15),
        stack.wait_link_up(),
    )
    .await
    {
        Ok(()) => defmt::info!("bridge link up, starting USB host"),
        Err(_) => defmt::warn!("bridge link not up after 15s, starting USB host anyway"),
    }
    embassy_time::Timer::after(embassy_time::Duration::from_millis(500)).await;

    // Bring the host controller up, which also stops and resets it.
    //
    // This used to happen after the link came up, and that was the bug. A
    // software reset -- which is what the link watchdog and the bootloader
    // entry both perform -- does not reset the USB host controller. It wakes
    // into the new firmware exactly as the old one left it: running, periodic
    // schedule enabled, frame list still pointing at the previous queue heads,
    // isochronous ring still armed. It then goes on fetching descriptors and
    // writing samples into OCRAM at 768 KB/s all the way through boot --
    // straight across the window where the *device* controller is enumerating
    // with the host computer.
    //
    // The symptom was the computer enabling the CDC-NCM data interface and
    // withdrawing it a few milliseconds later, two attachments in five, which
    // looked for a long time like a fault in the network class. It appeared
    // only once this firmware could stream continuously; before that the host
    // side did short transfers that finish on their own.
    //
    // `Host::new` stops and resets the controller as its first act, so simply
    // doing it here rather than later is the whole fix.
    //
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

    // Builds the control -> bulk IN -> bulk OUT ring and enables the
    // asynchronous schedule.
    // `interrupt` drives the FUNcube's tuning endpoints and has no user in an
    // RTL-SDR build, whose device has no periodic endpoints at all. The pipe
    // is still built: it costs nothing but a binding, and returning a
    // different shape per feature would push the split into every caller.
    #[cfg_attr(not(feature = "funcube"), allow(unused_variables, unused_mut))]
    let (mut pipe, mut bulk, mut interrupt) = init_schedule::<2>(&HOST_MEMORY);

    // Completion interrupts, enabled before enumeration rather than only for
    // streaming: the same wait path serves both, and enabling it once here
    // means enumeration exercises it every boot instead of leaving it
    // untested until the SDR needs it.
    //
    // SAFETY: this task owns host controller 2, and `USB_OTG2` below routes
    // its vector to the driver's handler. Unmasking without that routing
    // would land in the default handler and hang.
    unsafe { imxrt_usbh::interrupt::enable::<2>() };

    // Bulk IN goes through the streaming ring rather than `BulkPipe`, which
    // keeps a single transfer outstanding. A serial console does not need the
    // depth, but routing it here means the ring is exercised by ordinary use
    // instead of only when the SDR arrives -- and the endpoint has exactly one
    // queue head driving it, so nothing else can disturb its data toggle.
    //
    // SAFETY: `init_schedule` linked this queue head into the schedule and
    // nothing else uses it; both statics live for the program.
    clear_stream_memory();
    let mut stream = unsafe { BulkStream::new(&STREAM_MEMORY, HOST_MEMORY.stream_qh()) };
    #[cfg(feature = "funcube")]
    let mut iso_stream =
        unsafe { IsoStream::<2>::new(&ISO_STREAM_MEMORY, HOST_MEMORY.iso_qh()) };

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

                // A device needs a moment after reset before it will answer.
                embassy_time::Timer::after(embassy_time::Duration::from_millis(50)).await;

                match host.enumerate(&mut pipe, speed, DEVICE_ADDRESS).await {
                    Ok(info) => {
                        defmt::info!(
                            "enumerated: vid={=u16:#06x} pid={=u16:#06x} class={=u8:#04x}/{=u8:#04x}/{=u8:#04x} ep0={=u16} configs={=u8}",
                            info.vendor_id,
                            info.product_id,
                            info.class,
                            info.subclass,
                            info.protocol,
                            info.max_packet_size,
                            info.num_configurations
                        );
                        *ATTACHED.lock().await = Some(info);

                        // Now that the device is addressed, read its
                        // configuration and select it. This is also the first
                        // multi-packet control IN the driver performs.
                        let endpoint = Endpoint {
                            address: info.address,
                            endpoint: 0,
                            max_packet_size: info.max_packet_size,
                            speed,
                        };
                        let mut cfg_buf = [0u8; 256];
                        match host
                            .read_configuration(&mut pipe, endpoint, 0, &mut cfg_buf)
                            .await
                        {
                            Ok(raw) => {
                                defmt::info!("configuration descriptor: {=usize} bytes", raw.len());
                                // A CDC-ACM adapter puts its bulk endpoints on
                                // a CDC Data interface; a vendor device like
                                // the RTL-SDR does not, so fall back to any
                                // interface with bulk endpoints.
                                let parsed = parse_configuration(raw, Some(class::CDC_DATA))
                                    .filter(|c| c.data_interface.is_some())
                                    .or_else(|| parse_configuration(raw, None));

                                match parsed {
                                    Some(cfg) => {
                                        describe_descriptors(raw);
                                        report_configuration(&cfg);
                                        if let Err(e) = host
                                            .set_configuration(&mut pipe, endpoint, cfg.value)
                                            .await
                                        {
                                            defmt::warn!("SET_CONFIGURATION failed: {}", e);
                                        } else {
                                            defmt::info!("configuration {=u8} selected", cfg.value);

                                            if crate::funcube::is_funcube(
                                                info.vendor_id,
                                                info.product_id,
                                            ) {
                                                // Recognised in either build;
                                                // driven only where the
                                                // periodic schedule was
                                                // compiled in.
                                                #[cfg(not(feature = "funcube"))]
                                                defmt::warn!(
                                                    "a FUNcube is attached, but this is an \
                                                     RTL-SDR build -- reflash with \
                                                     --features funcube"
                                                );
                                                #[cfg(feature = "funcube")]
                                                {
                                                // Interface 2 is the HID one,
                                                // per the descriptors this
                                                // device reports.
                                                // The tuner is on the HID
                                                // interface's interrupt pair,
                                                // not on endpoint zero -- see
                                                // the note in `funcube`.
                                                match cfg.hid_interface {
                                                    Some(hid) => {
                                                        // Only now is there
                                                        // anything for the
                                                        // periodic schedule
                                                        // to do.
                                                        imxrt_usbh::enable_periodic::<2>();
                                                        crate::funcube::query(
                                                            &mut interrupt,
                                                            endpoint,
                                                            hid.interrupt_in,
                                                            hid.interrupt_out,
                                                        )
                                                        .await;

                                                        // Stream I/Q and serve
                                                        // tuning together,
                                                        // until the dongle is
                                                        // unplugged.
                                                        // Serve tuning until
                                                        // the dongle is
                                                        // unplugged. `select`
                                                        // rather than `join`:
                                                        // removal must cut the
                                                        // session short.
                                                        match cfg.iso_in {
                                                            Some(iso) => {
                                                                embassy_futures::select::select3(
                                                                    crate::funcube::serve(
                                                                        &mut interrupt,
                                                                    ),
                                                                    crate::funcube::stream_iq(
                                                                        &mut host,
                                                                        &mut pipe,
                                                                        &mut iso_stream,
                                                                        endpoint,
                                                                        iso,
                                                                    ),
                                                                    wait_for_removal(),
                                                                )
                                                                .await;
                                                            }
                                                            None => {
                                                                embassy_futures::select::select(
                                                                    crate::funcube::serve(
                                                                        &mut interrupt,
                                                                    ),
                                                                    wait_for_removal(),
                                                                )
                                                                .await;
                                                            }
                                                        }
                                                        // Take the periodic
                                                        // pipes out of
                                                        // service before the
                                                        // next device is
                                                        // enumerated into the
                                                        // same address.
                                                        iso_stream.stop();
                                                        interrupt.stop();
                                                        crate::funcube::detached();
                                                    }
                                                    None => defmt::warn!(
                                                        "funcube: no HID interface with interrupt endpoints"
                                                    ),
                                                }
                                                }
                                            } else if crate::rtlsdr::is_rtlsdr(
                                                info.vendor_id,
                                                info.product_id,
                                            ) {
                                                // The SDR path does its own
                                                // endpoint setup: the sample
                                                // endpoint is fixed at 0x81
                                                // and the chip has to be
                                                // configured before it will
                                                // produce anything.
                                                run_rtlsdr(
                                                    &mut pipe,
                                                    endpoint,
                                                    &mut stream,
                                                    cfg.data_interface
                                                        .and_then(|i| i.bulk_in)
                                                        .map(|e| e.max_packet_size)
                                                        .unwrap_or(512),
                                                    stack,
                                                )
                                                .await;
                                            } else if let Some(iface) = cfg.data_interface {
                                                // Configure once: the queue
                                                // heads track the data toggles
                                                // from here on.
                                                bulk.configure(
                                                    endpoint,
                                                    iface.bulk_in,
                                                    iface.bulk_out,
                                                );
                                                if let Some(ep) = iface.bulk_in {
                                                    stream.start(
                                                        endpoint,
                                                        ep.number(),
                                                        ep.max_packet_size,
                                                    );
                                                }

                                                // A CDC-ACM device stays mute
                                                // until DTR is asserted, so
                                                // this is required before any
                                                // bulk traffic means anything.
                                                if info.class == class::CDC_CONTROL
                                                    || iface.class == class::CDC_DATA
                                                {
                                                    open_cdc_acm(
                                                        &mut host, &mut pipe, endpoint,
                                                    )
                                                    .await;
                                                }

                                                probe_bulk(&mut bulk, &mut stream).await;

                                                // Serve the device over TCP
                                                // until it is unplugged.
                                                //
                                                // Disabling this proved the
                                                // bridge is not what breaks the
                                                // network: with it off, the
                                                // CDC-NCM link still failed to
                                                // come up and every service
                                                // died with it.
                                                if BRIDGE_ENABLED {
                                                    SERIAL_READY.store(true, Ordering::Release);
                                                    crate::serial_bridge::run(
                                                        stack,
                                                        &mut bulk,
                                                        &mut stream,
                                                        || host_still_attached(),
                                                    )
                                                    .await;
                                                    SERIAL_READY.store(false, Ordering::Release);
                                                } else {
                                                    defmt::info!(
                                                        "serial bridge DISABLED for isolation test"
                                                    );
                                                }
                                            }
                                        }
                                    }
                                    None => defmt::warn!("could not parse configuration"),
                                }
                            }
                            Err(e) => defmt::warn!("reading configuration failed: {}", e),
                        }
                    }
                    Err(e) => {
                        ENUM_FAILURES.fetch_add(1, Ordering::Relaxed);
                        defmt::warn!("enumeration failed: {}", e);
                    }
                }

                wait_for_disconnect(&mut host).await;
                *ATTACHED.lock().await = None;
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

/// Brings up the CDC-ACM control interface.
///
/// The control interface is number 0 on every CDC-ACM device seen so far; a
/// general driver should take it from the union functional descriptor.
async fn open_cdc_acm(host: &mut Host, pipe: &mut ControlPipe<2>, endpoint: Endpoint) {
    const CONTROL_INTERFACE: u8 = 0;

    match host
        .set_line_coding(pipe, endpoint, CONTROL_INTERFACE, 115_200)
        .await
    {
        Ok(()) => defmt::info!("CDC-ACM: line coding set to 115200 8N1"),
        Err(e) => defmt::warn!("CDC-ACM: SET_LINE_CODING failed: {}", e),
    }

    match host
        .set_control_line_state(pipe, endpoint, CONTROL_INTERFACE, true, true)
        .await
    {
        Ok(()) => defmt::info!("CDC-ACM: DTR and RTS asserted"),
        Err(e) => defmt::warn!("CDC-ACM: SET_CONTROL_LINE_STATE failed: {}", e),
    }
}

/// Writes a command and reads the reply, to prove bulk works in both
/// directions.
///
/// A bulk IN that times out is **not** proof of anything: a NAKed transfer
/// leaves the descriptor active while the controller retries, which is
/// indistinguishable from a schedule that never ran. Only a reply that comes
/// back distinguishes the two, which is why this writes first.
/// Brings up an RTL-SDR and measures what the transfer layer sustains.
///
/// The tuner is not configured, so the samples are noise. That is the point:
/// the chip streams at the full rate regardless, so this measures the transfer
/// layer alone, before any tuner code exists to be blamed or to hide a
/// shortfall.
async fn run_rtlsdr(
    pipe: &mut ControlPipe<2>,
    endpoint: Endpoint,
    stream: &mut crate::usb_host::BulkStream,
    max_packet_size: u16,
    stack: embassy_net::Stack<'static>,
) {
    let (state, mut tuner) =
        match crate::rtlsdr::start(pipe, endpoint, stream, endpoint, max_packet_size).await {
            Ok(result) => result,
            Err(e) => {
                defmt::error!("RTL2832U init failed: {}", e);
                return;
            }
        };
    let inverted = state.spectrum_inverted;

    if BENCHMARK_ON_ATTACH {

    // Swept rather than measured at one rate. At 2.048 Msps the dongle is the
    // pacer, so "keeps up" says nothing about headroom -- and rtl_tcp will add
    // TCP on top of this. Pushing to the chip's maximum finds the actual
    // ceiling.
        for rate in [2_048_000u32, 2_400_000, 3_200_000] {
            match crate::rtlsdr::set_sample_rate(pipe, endpoint, rate).await {
                Ok(actual) => {
                    // Restart the ring after every rate change. Setting the
                    // rate soft-resets the demodulator and flushes the endpoint
                    // FIFO, which also resets the device's data toggle; a ring
                    // still holding the old toggle receives nothing at all.
                    // That reads as 4 kB/s and looks like a throughput ceiling,
                    // which is how the first version of this sweep mismeasured
                    // 2.4 Msps.
                    stream.start(endpoint, 1, max_packet_size);
                    crate::rtlsdr::benchmark(
                        stream,
                        embassy_time::Duration::from_secs(5),
                        actual,
                        inverted,
                    )
                    .await
            }
                Err(e) => defmt::error!("RTL2832U: cannot set {=u32} Hz: {}", rate, e),
            }
        }
        // Leave it at the rate the server will actually stream at.
        let _ = crate::rtlsdr::set_sample_rate(pipe, endpoint, crate::rtlsdr::SAMPLE_RATE).await;
        stream.start(endpoint, 1, max_packet_size);
    }

    // Serve the dongle until it is unplugged. Port 1234 has been advertised
    // over DNS-SD since the first day of this project with nothing behind it.
    crate::rtl_tcp::run(
        stack,
        pipe,
        endpoint,
        stream,
        &mut tuner,
        max_packet_size,
        host_still_attached,
    )
    .await;
}

async fn probe_bulk(bulk: &mut BulkPipe<2>, stream: &mut crate::usb_host::BulkStream) {
    // "AT" is the BleuIO's identify command; a CDC device that does not speak
    // AT simply will not answer, which is a legitimate outcome.
    const COMMAND: &[u8] = b"AT\r\n";

    match bulk.write(COMMAND).await {
        Ok(n) => defmt::info!("bulk OUT: wrote {=usize} bytes", n),
        Err(e) => {
            defmt::warn!("bulk OUT failed: {}", e);
            return;
        }
    }

    // Read through the ring, not `BulkPipe::read`. Two queue heads pointed at
    // one endpoint would each track their own data toggle, and the device only
    // has one -- the second reader to run would desynchronise it.
    let mut buf = [0u8; 512];
    match stream
        .read(&mut buf, embassy_time::Duration::from_millis(1000))
        .await
    {
        Ok(0) => defmt::info!("bulk IN: nothing within the timeout"),
        Ok(n) => {
            defmt::info!(
                "bulk IN: {=usize} bytes via the ring (margin {=u32}/10, overruns {=u32})",
                n,
                stream.margin_tenths(),
                stream.overruns()
            );
            defmt::info!("  bytes: {=[u8]:02x}", buf[..n.min(32)]);
        }
        Err(e) => defmt::warn!("bulk IN failed: {}", e),
    }
}

/// Logs every interface and endpoint in the configuration descriptor.
///
/// The parser keeps only what the bridge can currently drive -- bulk, and
/// interrupt IN -- and silently drops the rest, so a device built on anything
/// else enumerates and then reports "no interface with bulk endpoints found",
/// which says nothing about what it actually is. Walking the raw bytes here
/// costs a few lines and makes an unsupported device describe itself, which
/// is the difference between "this does not work" and knowing why.
fn describe_descriptors(raw: &[u8]) {
    const INTERFACE: u8 = 4;
    const ENDPOINT: u8 = 5;

    let mut i = 0;
    while i + 2 <= raw.len() {
        let len = raw[i] as usize;
        if len < 2 || i + len > raw.len() {
            break;
        }
        let body = &raw[i..i + len];
        match body[1] {
            INTERFACE if len >= 9 => defmt::info!(
                "  iface {=u8} alt {=u8}: class={=u8:#04x}/{=u8:#04x}/{=u8:#04x}, {=u8} endpoints",
                body[2],
                body[3],
                body[5],
                body[6],
                body[7],
                body[4],
            ),
            ENDPOINT if len >= 7 => {
                let kind = match body[3] & 0x03 {
                    0 => "control",
                    1 => "isochronous",
                    2 => "bulk",
                    _ => "interrupt",
                };
                defmt::info!(
                    "    ep {=u8:#04x} {=str} {=str} max_packet={=u16} interval={=u8}",
                    body[2],
                    if body[2] & 0x80 != 0 { "IN " } else { "OUT" },
                    kind,
                    u16::from_le_bytes([body[4], body[5]]),
                    body[6],
                );
            }
            _ => {}
        }
        i += len;
    }
}

/// Blocks until the device is physically unplugged.
///
/// Polled rather than interrupt-driven: the port status register is the only
/// thing that tells the truth about removal, and it is cheap to read.
async fn wait_for_removal() {
    loop {
        if !host_still_attached() {
            return;
        }
        embassy_time::Timer::after(embassy_time::Duration::from_millis(100)).await;
    }
}

fn report_configuration(cfg: &imxrt_usbh::ConfigurationInfo) {
    defmt::info!(
        "config value={=u8} interfaces={=u8} total_len={=u16}",
        cfg.value,
        cfg.num_interfaces,
        cfg.total_length
    );
    match cfg.data_interface {
        Some(iface) => {
            defmt::info!(
                "  data interface {=u8}: class={=u8:#04x}/{=u8:#04x}/{=u8:#04x}",
                iface.number,
                iface.class,
                iface.subclass,
                iface.protocol
            );
            if let Some(ep) = iface.bulk_in {
                defmt::info!("  bulk IN  ep={=u8:#04x} max_packet={=u16}", ep.address, ep.max_packet_size);
            }
            if let Some(ep) = iface.bulk_out {
                defmt::info!("  bulk OUT ep={=u8:#04x} max_packet={=u16}", ep.address, ep.max_packet_size);
            }
        }
        // Not a warning any more when there is a HID interface: a device
        // whose useful endpoints are all periodic is now perfectly drivable,
        // and this line used to fire immediately before the FUNcube path
        // succeeded.
        None if cfg.hid_interface.is_none() => defmt::warn!(
            "  no bulk interface, and no HID interface either: nothing here \
             this bridge knows how to drive"
        ),
        None => {}
    }

    if let Some(hid) = cfg.hid_interface {
        defmt::info!("  HID interface {=u8}, driven on the periodic schedule", hid.number);
        if let Some(ep) = hid.interrupt_in {
            defmt::info!(
                "  interrupt IN  ep={=u8:#04x} max_packet={=u16}",
                ep.address,
                ep.max_packet_size
            );
        }
        if let Some(ep) = hid.interrupt_out {
            defmt::info!(
                "  interrupt OUT ep={=u8:#04x} max_packet={=u16}",
                ep.address,
                ep.max_packet_size
            );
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
