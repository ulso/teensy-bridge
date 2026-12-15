//! The USB device side of the bridge: CDC-NCM ethernet over USB1.
//!
//! The board presents itself to the attached host as a USB ethernet adapter.
//! The host end of that link gets an address from the DHCP server in
//! [`crate::services`], and finds the board by name over mDNS.

use embassy_executor::Spawner;
use embassy_net::{Ipv4Address, Ipv4Cidr, Runner as NetRunner, Stack, StackResources};
// The local copy of the class, not embassy-usb's. See `crates/cdc-ncm`: it is
// the same code apart from sending CONNECTION_SPEED_CHANGE, without which
// macOS withdraws the data interface a few tens of milliseconds after
// enabling it, roughly two attachments in five.
use cdc_ncm::embassy_net::{
    Device, Runner as NcmRunner, State as NetDeviceState,
};
use cdc_ncm::{CdcNcmClass, State as NcmState};
use embassy_usb::{Builder, Config, UsbDevice};
use embassy_usb_imxrt::{Driver, EndpointMemory, Instances, Speed, State as UsbState};
use static_cell::{ConstStaticCell, StaticCell};

/// Ethernet MTU carried inside NCM frames.
///
/// 1514 is a standard ethernet frame with header; smoltcp counts the header in
/// its MTU, so this is what the host will negotiate down to 1500 IP bytes.
pub const MTU: usize = 1514;

/// The board's address on the bridge link.
///
/// Not 192.168.7.1, which Linux boards in USB gadget mode use, nor .8 or .9,
/// which UbiqOS boards on the same bench have: with two such devices on one
/// computer the host has two interfaces on the same subnet and reaches
/// whichever it routes to first. This was .9 for four days in December 2026,
/// and a UbiqOS board there vanished whenever this one was plugged in.
pub const BOARD_IP: Ipv4Address = Ipv4Address::new(192, 168, 10, 1);

/// The board's IPv6 link-local address, derived from [`BOARD_MAC`] by the
/// usual EUI-64 rule. Advertised over mDNS, so the two must agree.
pub const BOARD_IPV6: embassy_net::Ipv6Address =
    embassy_net::Ipv6Address::new(0xfe80, 0, 0, 0, 0x8842, 0x76ff, 0xfe01, 0x0001);
/// The address handed to the attached host by the DHCP server.
pub const HOST_IP: Ipv4Address = Ipv4Address::new(192, 168, 10, 2);
pub const PREFIX_LEN: u8 = 24;

/// MAC address of the board's end of the link.
///
/// Locally administered (bit 1 of the first octet), not multicast.
const BOARD_MAC: [u8; 6] = [0x8a, 0x42, 0x76, 0x01, 0x00, 0x01];
/// MAC address the host end of the link is told to use. Must differ from the
/// board's, or the two ends will see their own frames as their own.
const HOST_MAC: [u8; 6] = [0x8a, 0x42, 0x76, 0x01, 0x00, 0x02];

/// Endpoint data buffers: one 64-byte control endpoint in each direction, one
/// pair of 512-byte bulk endpoints, and a 16-byte interrupt endpoint, each
/// rounded up to a 32-byte cache line.
static EP_MEMORY: EndpointMemory<2048> = EndpointMemory::new();
static USB_STATE: UsbState = UsbState::new();

type UsbDriver = Driver<'static, 1>;

/// Interrupt handler for the device-side controller.
///
/// `imxrt-ral`'s `rt` feature declares this vector; naming the function after
/// it fills the slot in.
#[no_mangle]
extern "C" fn USB_OTG1() {
    crate::faultlog::phase(1);
    embassy_usb_imxrt::on_interrupt::<1>();
}

/// Everything the executor needs to run the USB device side.
pub struct NetParts {
    usb: UsbDevice<'static, UsbDriver>,
    ncm: NcmRunner<'static, UsbDriver, MTU>,
    net: NetRunner<'static, Device<'static, MTU>>,
    stack: Stack<'static>,
}

impl NetParts {
    /// Spawns the three long-running tasks and hands back the stack.
    pub fn spawn(self, spawner: Spawner) -> Stack<'static> {
        spawner.spawn(usb_task(self.usb).unwrap());
        spawner.spawn(ncm_task(self.ncm).unwrap());
        spawner.spawn(net_task(self.net).unwrap());
        self.stack
    }
}

/// Builds the USB device, the NCM class, and the network stack.
///
/// Deliberately takes no `Spawner`: this all runs before the executor starts,
/// which keeps the boot sequence linear.
///
/// Runs from flash rather than instruction memory: it runs once, at boot, and
/// the instruction memory is full.
#[inline(never)]
#[unsafe(link_section = ".xip.boot")]
pub fn build(instances: Instances<1>, seed: u64) -> NetParts {
    let driver = Driver::new(instances, &EP_MEMORY, &USB_STATE, Speed::High);
    crate::diag::stage(4);

    let mut config = Config::new(0x16c0, 0x27dd);
    config.manufacturer = Some("teensy-bridge");
    config.product = Some("Teensy Bridge");
    config.serial_number = Some("0001");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    // CDC-NCM is a multi-interface function, so the descriptors need an
    // interface association. Without this, Windows binds the wrong driver.
    //
    // Describing this as a plain CDC device instead -- class 0x02, no
    // association, which is what the class crate recommends and what a
    // single-function device arguably ought to say -- was tried against the
    // intermittent link failure, on the theory that macOS is strict about
    // composite descriptors. It made no difference whatsoever: 7 failures in
    // 20 boots either way. Not worth losing Windows for.
    config.composite_with_iads = true;
    config.device_class = 0xef;
    config.device_sub_class = 0x02;
    config.device_protocol = 0x01;

    // ConstStaticCell, not StaticCell: `StaticCell::init(v)` materialises `v`
    // on the caller's stack before moving it into the static. For the big
    // buffers below that overflows the 16 KiB stack outright. ConstStaticCell
    // builds the value in a const context, so it only ever exists in .bss.
    static CONFIG_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; 256]);
    static BOS_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; 256]);
    static MSOS_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; 256]);
    static CONTROL_BUF: ConstStaticCell<[u8; 128]> = ConstStaticCell::new([0; 128]);

    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESC.take(),
        BOS_DESC.take(),
        MSOS_DESC.take(),
        CONTROL_BUF.take(),
    );
    crate::diag::stage(5);

    static NCM_STATE: StaticCell<NcmState> = StaticCell::new();
    let class = CdcNcmClass::new(
        &mut builder,
        NCM_STATE.init(NcmState::new()),
        HOST_MAC,
        // Bulk endpoint max packet size. 512 is the only legal value for
        // high-speed bulk, and anything smaller costs throughput directly:
        // this is the packet size the whole SDR stream has to fit through.
        512,
    );
    // Endpoint allocation happened above; the queue heads and descriptors are
    // now initialised, which is the first cache-maintenance work we do.
    crate::diag::stage(6);

    // build() calls Driver::start(), the first code to touch the USB
    // registers and the PHY.
    let usb = builder.build();
    crate::diag::stage(7);

    // 16 packet buffers of MTU bytes: about 24 KiB, which must never touch
    // the stack. This one is what was faulting the board at boot.
    static NET_DEVICE_STATE: ConstStaticCell<NetDeviceState<MTU, 8, 8>> =
        ConstStaticCell::new(NetDeviceState::new());
    let (ncm, device) = class.into_embassy_net_device::<MTU, 8, 8>(NET_DEVICE_STATE.take(), BOARD_MAC);

    // Static addressing: the board is the gateway-less server side of the
    // link, and hands the host its address over DHCP.
    let mut net_config = embassy_net::Config::ipv4_static(embassy_net::StaticConfigV4 {
        address: Ipv4Cidr::new(BOARD_IP, PREFIX_LEN),
        gateway: None,
        dns_servers: heapless::Vec::new(),
    });

    // An IPv6 link-local address as well, and not for its own sake: a host
    // that asks for AAAA and gets no answer waits out its own timeout before
    // falling back. Measured on macOS, that timeout is five seconds on every
    // lookup of the board's name. Answering the question -- rather than
    // answering it negatively, which was tried and ignored -- takes the same
    // lookup to 0.01 s.
    //
    // The address is the one this MAC autoconfigures to: EUI-64, so the
    // U/L bit is flipped and ff:fe inserted in the middle. It has to match
    // what the mDNS responder advertises.
    net_config.ipv6 = embassy_net::ConfigV6::Static(embassy_net::StaticConfigV6 {
        address: embassy_net::Ipv6Cidr::new(BOARD_IPV6, 64),
        gateway: None,
        dns_servers: heapless::Vec::new(),
    });

    // StackResources holds a raw pointer so it is not Send, which rules out
    // ConstStaticCell. It is small and almost entirely MaybeUninit, so it
    // costs nothing meaningful on the stack.
    // Sized for everything that can hold a socket at once: DHCP and mDNS on
    // UDP, the debug endpoint, the serial bridge, rtl_tcp, and the HTTP
    // server's several listeners -- which a WebSocket occupies for the life of
    // the connection rather than the life of a request.
    static RESOURCES: StaticCell<StackResources<16>> = StaticCell::new();
    let (stack, net) = embassy_net::new(device, net_config, RESOURCES.init(StackResources::new()), seed);

    NetParts { usb, ncm, net, stack }
}

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, UsbDriver>) -> ! {
    device.run().await
}

#[embassy_executor::task]
async fn ncm_task(runner: NcmRunner<'static, UsbDriver, MTU>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn net_task(mut runner: NetRunner<'static, Device<'static, MTU>>) -> ! {
    runner.run().await
}
