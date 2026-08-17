//! Network services offered over the bridge link: DHCP and mDNS/DNS-SD.
//!
//! Together these mean the user plugs in a USB cable and the board appears at
//! `teensy-bridge.local` with its services discoverable, without configuring
//! anything on the host.

use core::net::{Ipv4Addr, Ipv6Addr, SocketAddr, SocketAddrV4};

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

use crate::usb_net::{BOARD_IP, HOST_IP, PREFIX_LEN};

/// The name the board answers to. Resolvable as `teensy-bridge.local`.
pub const HOSTNAME: &str = "teensy-bridge";

/// TCP port for the `rtl_tcp` service.
pub const RTL_TCP_PORT: u16 = 1234;
/// TCP port for the bridged CDC-ACM serial device. Used once the host side
/// lands; advertised here so the port map lives in one place.
#[allow(dead_code)]
pub const SERIAL_PORT: u16 = 2000;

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
                if let Err(e) =
                    edge_dhcp::io::server::run(&mut server, &options, &mut socket, &mut buf).await
                {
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
        ipv6: Ipv6Addr::UNSPECIFIED,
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

                let answers = ServiceAnswers::new(&host, &rtl_tcp);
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
