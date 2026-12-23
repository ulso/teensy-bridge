//! Network services offered over the bridge link: DHCP and mDNS/DNS-SD.
//!
//! Together these mean the user plugs in a USB cable and the board appears at
//! `teensy-bridge.local` with its services discoverable, without configuring
//! anything on the host.

use core::future::Future;
use core::net::{Ipv4Addr, SocketAddr, SocketAddrV4};
use core::pin::{pin, Pin};
use core::task::{Context, Poll};

use edge_mdns::buf::VecBufAccess;
use edge_mdns::domain::base::Ttl;
use edge_mdns::host::{Host, Service, ServiceAnswers};
use edge_mdns::io::{Mdns, IPV4_DEFAULT_SOCKET};
use edge_mdns::HostAnswersMdnsHandler;
use edge_nal::{UdpBind, UdpSplit};
use edge_nal_embassy::{Udp, UdpBuffers};
use embassy_net::Stack;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};

use bridge_core::{prefix_to_mask, SeedRng};

use crate::usb_net::{BOARD_IP, BOARD_IPV6, HOST_IP, PREFIX_LEN};

/// The name the board answers to. Resolvable as `teensy-bridge.local`.
pub const HOSTNAME: &str = "teensy-bridge";

/// TCP port for the `rtl_tcp` service.
pub const RTL_TCP_PORT: u16 = 1234;
/// TCP port for the bridged CDC-ACM serial device. Matches the sibling
/// pico-io boards, so one discovery tool sees both the same way.
pub const SERIAL_PORT: u16 = crate::serial_bridge::SERIAL_PORT;

const DHCP_SERVER_PORT: u16 = 67;

/// The IPv4 mDNS multicast group.
const MDNS_GROUP: core::net::Ipv4Addr = core::net::Ipv4Addr::new(224, 0, 0, 251);

/// Runs the DHCP server for the attached host.
///
/// The host is pinned to a single address, and the offer deliberately carries
/// **no router and no DNS option**. That matters: if this link advertised a
/// default route, the host would try to send its internet traffic down a USB
/// cable that goes nowhere. The board is a peer on a private link, not a
/// gateway.
#[embassy_executor::task]
pub async fn dhcp_server(stack: Stack<'static>) -> ! {
    let buffers = UdpBuffers::<1, 1500, 1500, 2>::new();
    let udp = Udp::new(stack, &buffers);

    let mut server = edge_dhcp::server::Server::<_, 4>::new(
        // edge-dhcp wants seconds since some epoch; uptime is monotonic and
        // that is all leases are compared against.
        || embassy_time::Instant::now().as_secs(),
        BOARD_IP.into(),
    );
    // A single-host link: hand out exactly one address, deterministically.
    server.range_start = HOST_IP.into();
    server.range_end = HOST_IP.into();

    let mut options = edge_dhcp::server::ServerOptions::new(BOARD_IP.into(), None);
    options.gateways = &[];
    options.dns = &[];
    options.subnet = Some(prefix_to_mask(PREFIX_LEN));
    options.lease_duration_secs = 7200;

    let mut buf = [0u8; 1500];

    loop {
        match udp
            .bind(SocketAddr::V4(SocketAddrV4::new(
                Ipv4Addr::UNSPECIFIED,
                DHCP_SERVER_PORT,
            )))
            .await
        {
            Ok(mut socket) => {
                defmt::info!("DHCP server listening, offering {}", defmt::Debug2Format(&HOST_IP));
                let serving = pin!(edge_dhcp::io::server::run(
                    &mut server,
                    &options,
                    &mut socket,
                    &mut buf
                ));
                if let Err(e) = FromFlash(serving).await {
                    defmt::warn!("DHCP server stopped: {}", defmt::Debug2Format(&e));
                }
            }
            Err(e) => {
                defmt::warn!("DHCP bind failed: {}", defmt::Debug2Format(&e));
            }
        }

        // The link is probably down. Back off rather than spinning on bind.
        Timer::after(Duration::from_secs(1)).await;
    }
}

/// Polls a future from flash instead of instruction memory.
///
/// An async function cannot be placed in a section, but its body is inlined
/// into the one place that polls it, and that can. For services as idle as
/// DHCP, which is spoken when the cable goes in: instruction memory is full.
pub(crate) struct FromFlash<'a, F>(pub(crate) Pin<&'a mut F>);

impl<F: Future> Future for FromFlash<'_, F> {
    type Output = F::Output;

    #[inline(never)]
    #[unsafe(link_section = ".xip.services")]
    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<F::Output> {
        self.0.as_mut().poll(cx)
    }
}

/// Runs the mDNS responder, answering for `teensy-bridge.local` and
/// advertising the bridge's services over DNS-SD.
#[embassy_executor::task]
pub async fn mdns_responder(stack: Stack<'static>, seed: u64) -> ! {
    // Binding a socket to the mDNS address is not enough: the interface has to
    // join the group, or multicast queries are filtered out before smoltcp
    // ever sees them and the responder sits silent.
    stack.wait_link_up().await;
    match stack.join_multicast_group(MDNS_GROUP) {
        Ok(()) => defmt::info!("joined mDNS multicast group"),
        Err(e) => defmt::warn!("could not join mDNS group: {}", defmt::Debug2Format(&e)),
    }

    let buffers = UdpBuffers::<1, 1500, 1500, 2>::new();
    let udp = Udp::new(stack, &buffers);

    let host = Host {
        hostname: HOSTNAME,
        ipv4: BOARD_IP.into(),
        // Taken from the stack's own configuration rather than written out
        // again: advertising an address the board does not answer on is worse
        // than advertising none, because a client resolves it, tries it, and
        // waits for the failure.
        ipv6: BOARD_IPV6.into(),
        ttl: Ttl::from_secs(60),
    };

    // Advertised over DNS-SD so SDR software that browses for services finds
    // the board without being told an address.
    let rtl_tcp = Service {
        name: HOSTNAME,
        priority: 0,
        weight: 0,
        service: "_rtl_tcp",
        protocol: "_tcp",
        port: RTL_TCP_PORT,
        service_subtypes: &[],
        txt_kvs: &[("device", "rtl-sdr-v4")],
    };

    // The browser console, matching the sibling pico-io boards. Always
    // advertised: unlike the device-dependent services it has nothing behind
    // it that can be unplugged.
    let http = Service {
        name: HOSTNAME,
        priority: 0,
        weight: 0,
        service: "_http",
        protocol: "_tcp",
        port: crate::http::PORT,
        service_subtypes: &[],
        txt_kvs: &[("path", "/")],
    };

    // Advertised only while a CDC-ACM device is actually attached, so the
    // service list never contains an endpoint that cannot be connected to.
    let usbserial = Service {
        name: HOSTNAME,
        priority: 0,
        weight: 0,
        service: "_usbserial",
        protocol: "_tcp",
        port: SERIAL_PORT,
        service_subtypes: &[],
        txt_kvs: &[("txtvers", "1"), ("protocol", "raw")],
    };

    let signal = Signal::<NoopRawMutex, ()>::new();

    loop {
        match udp.bind(IPV4_DEFAULT_SOCKET).await {
            Ok(mut socket) => {
                let (recv, send) = socket.split();
                // Mdns takes the generator by value, so make a fresh one per
                // bind, perturbed by the clock so a rebind does not replay the
                // same jitter sequence.
                let rng = SeedRng::new(seed ^ embassy_time::Instant::now().as_ticks());
                let mdns = Mdns::<_, _, _, _, _, NoopRawMutex>::new(
                    Some(BOARD_IP.into()),
                    None,
                    recv,
                    send,
                    VecBufAccess::<NoopRawMutex, 1500>::new(),
                    VecBufAccess::<NoopRawMutex, 1500>::new(),
                    rng,
                    &signal,
                );

                defmt::info!("mDNS responding for {}.local", HOSTNAME);

                let answers = BridgeAnswers {
                    rtl_tcp: ServiceAnswers::new(&host, &rtl_tcp),
                    http: ServiceAnswers::new(&host, &http),
                    usbserial: ServiceAnswers::new(&host, &usbserial),
                };
                if let Err(e) = mdns.run(HostAnswersMdnsHandler::new(&answers)).await {
                    defmt::warn!("mDNS responder stopped: {}", defmt::Debug2Format(&e));
                }
            }
            Err(e) => {
                defmt::warn!("mDNS bind failed: {}", defmt::Debug2Format(&e));
            }
        }

        Timer::after(Duration::from_secs(1)).await;
    }
}

/// How long a querier may remember that a service exists: the PTR records that
/// list it, and its TXT. RFC 6762 section 10 asks for 75 minutes for records
/// that do not carry a host's name or address.
///
/// With the host's 60 seconds here, macOS had to refresh the listing every
/// minute. When a few refreshes were lost it dropped the board and backed off
/// for up to an hour, so the board was missing from every browser on the Mac
/// while its name still resolved.
const SERVICE_TTL: Ttl = Ttl::from_secs(4500);

/// Answers for the services this bridge currently offers.
///
/// `_rtl_tcp._tcp` is always advertised; `_usbserial._tcp` only while a
/// CDC-ACM device is attached, which is checked on every query rather than
/// captured once. Withdrawing a service this way means the list never offers
/// an endpoint with nothing behind it.
///
/// Note each `ServiceAnswers` re-emits the host's own A record, so answering
/// for two services repeats it. Responders tolerate that.
struct BridgeAnswers<'a> {
    rtl_tcp: ServiceAnswers<'a>,
    http: ServiceAnswers<'a>,
    usbserial: ServiceAnswers<'a>,
}

/// Which record types the board's hostname has, as an NSEC type bitmap.
///
/// Wire format is a sequence of windows, each a window number, a length, and
/// that many bitmap bytes with the most significant bit first. Window 0,
/// six bytes: bit 1 of the first byte is A, and bit 7 of the sixth is NSEC
/// itself (type 47), which a responder includes because it is asserting the
/// record's own existence too.
///
/// Deliberately does *not* claim AAAA. That is the entire point: it states,
/// positively, that this name has no IPv6 address.
const HOST_TYPES: [u8; 8] = [0x00, 0x06, 0x40, 0x00, 0x00, 0x00, 0x00, 0x01];

impl edge_mdns::HostAnswers for BridgeAnswers<'_> {
    fn visit<F, E>(&self, mut f: F) -> Result<(), E>
    where
        F: FnMut(edge_mdns::HostAnswer) -> Result<(), E>,
        E: From<edge_mdns::MdnsError>,
    {
        // edge-mdns gives every record its host's lifetime, but the records that
        // list a service want a far longer one -- see `SERVICE_TTL`.
        //
        // Both visitors are passed on as trait objects: the library builds its
        // answers in a generic function, and a copy of it for each visitor is
        // instruction memory this firmware does not have.
        let f: &mut dyn FnMut(edge_mdns::HostAnswer) -> Result<(), E> = &mut f;
        let mut lasting = |mut answer: edge_mdns::HostAnswer| {
            use edge_mdns::{domain::rdata::AllRecordData, RecordDataChain};
            if matches!(
                answer.data(),
                RecordDataChain::This(_) | RecordDataChain::Next(AllRecordData::Ptr(_))
            ) {
                answer.set_ttl(SERVICE_TTL);
            }
            f(answer)
        };
        let lasting: &mut dyn FnMut(edge_mdns::HostAnswer) -> Result<(), E> = &mut lasting;
        self.rtl_tcp.visit(&mut *lasting)?;
        self.http.visit(&mut *lasting)?;
        // Not this one: it comes and goes with the device behind it, and
        // should be forgotten soon after that is unplugged.
        if crate::usb_host::serial_available() {
            self.usbserial.visit(&mut *f)?;
        }
        self.visit_nsec(f)
    }
}

impl BridgeAnswers<'_> {
    /// Answers "this name has an A record and no AAAA".
    ///
    /// Owning a name in mDNS means answering for every type of it, including
    /// the types that do not exist -- RFC 6762 section 6.1. Staying silent on
    /// AAAA is the one thing a responder must not do, because a querier
    /// cannot tell "no address" from "no answer yet" and has to wait out its
    /// own timeout.
    ///
    /// **This does not fix the macOS delay, and was added believing it would.**
    /// Measured there: `curl` by IP 0.03 s, by hostname 5.04 s, three runs
    /// each to the millisecond -- a timeout, not variance -- and `curl -4`,
    /// which asks only for A, instant. With this record present, correctly
    /// formed and carrying the cache-flush bit (verified by parsing the
    /// response off the wire), the delay is unchanged at 5.01 s, and
    /// `getaddrinfo` with `AF_INET6` returns a synthesised
    /// `::ffff:192.168.7.1`. macOS appears to want a positive AAAA and to
    /// apply a fixed timeout before mapping the IPv4 address, rather than
    /// accepting a denial.
    ///
    /// It is kept because answering for every type of a name you own is what
    /// the specification requires, and other resolvers may honour it -- not
    /// because it was observed to help. Removing the delay on macOS probably
    /// means actually serving IPv6, which is a real feature and not this.
    fn visit_nsec<F, E>(&self, mut f: F) -> Result<(), E>
    where
        F: FnMut(edge_mdns::HostAnswer) -> Result<(), E>,
        E: From<edge_mdns::MdnsError>,
    {
        use edge_mdns::domain::base::{iana::Class, Record, Ttl};
        use edge_mdns::domain::rdata::dnssec::RtypeBitmap;
        use edge_mdns::domain::rdata::{AllRecordData, Nsec};
        use edge_mdns::{NameSlice, RecordDataChain};

        let owner = &[HOSTNAME, "local"];
        let Ok(types) = RtypeBitmap::from_octets(HOST_TYPES.as_slice()) else {
            // The bitmap is a constant, so this cannot fail. Skipping the
            // record costs a slow lookup, not a broken one.
            return Ok(());
        };

        // `IN` with the mDNS cache-flush bit set. A responder that is the sole
        // authority for a name must set it (RFC 6762 section 10.2); without
        // it the record is "shared", and a resolver keeps waiting in case
        // another responder has more to say -- which makes this a suggestion
        // rather than a denial, and leaves the timeout in place.
        const IN_UNIQUE: u16 = 0x8001;

        f(Record::new(
            NameSlice::new(owner),
            Class::from_int(IN_UNIQUE),
            // The same lifetime as the address it qualifies, so the two never
            // disagree about whether this name still exists.
            Ttl::from_secs(60),
            RecordDataChain::Next(AllRecordData::Nsec(Nsec::new(NameSlice::new(owner), types))),
        ))
    }
}
