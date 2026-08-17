//! The USB device side of the bridge: CDC-NCM ethernet over USB1.
//!
//! The board presents itself to the attached host as a USB ethernet adapter.
//! The host end of that link gets an address from the DHCP server in
//! [`crate::services`], and finds the board by name over mDNS.

use embassy_executor::Spawner;
use embassy_net::{Ipv4Address, Ipv4Cidr, Runner as NetRunner, Stack, StackResources};
use embassy_usb::class::cdc_ncm::embassy_net::{
    Device, Runner as NcmRunner, State as NetDeviceState,
};
use embassy_usb::class::cdc_ncm::{CdcNcmClass, State as NcmState};
use embassy_usb::{Builder, Config, UsbDevice};
use embassy_usb_imxrt::{Driver, EndpointMemory, Instances, Speed, State as UsbState};
use static_cell::StaticCell;

/// Ethernet MTU carried inside NCM frames.
///
/// 1514 is a standard ethernet frame with header; smoltcp counts the header in
/// its MTU, so this is what the host will negotiate down to 1500 IP bytes.
pub const MTU: usize = 1514;

/// The board's address on the bridge link.
pub const BOARD_IP: Ipv4Address = Ipv4Address::new(192, 168, 7, 1);
/// The address handed to the attached host by the DHCP server.
pub const HOST_IP: Ipv4Address = Ipv4Address::new(192, 168, 7, 2);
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
    embassy_usb_imxrt::on_interrupt::<1>();
}

/// Brings up the USB device, the NCM class, and the network stack.
///
/// Returns the stack so callers can open sockets on it.
pub fn init(spawner: Spawner, instances: Instances<1>, seed: u64) -> Stack<'static> {
    let driver = Driver::new(instances, &EP_MEMORY, &USB_STATE, Speed::High);

    let mut config = Config::new(0x16c0, 0x27dd);
    config.manufacturer = Some("teensy-bridge");
    config.product = Some("Teensy Bridge");
    config.serial_number = Some("0001");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    // CDC-NCM is a multi-interface function, so the descriptors need an
    // interface association. Without this, Windows binds the wrong driver.
    config.composite_with_iads = true;
    config.device_class = 0xef;
    config.device_sub_class = 0x02;
    config.device_protocol = 0x01;

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();

    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        MSOS_DESC.init([0; 256]),
        CONTROL_BUF.init([0; 128]),
    );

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

    let usb = builder.build();

    static NET_DEVICE_STATE: StaticCell<NetDeviceState<MTU, 8, 8>> = StaticCell::new();
    let (ncm_runner, device) = class.into_embassy_net_device::<MTU, 8, 8>(
        NET_DEVICE_STATE.init(NetDeviceState::new()),
        BOARD_MAC,
    );

    // Static addressing: the board is the gateway-less server side of the
    // link, and hands the host its address over DHCP.
    let net_config = embassy_net::Config::ipv4_static(embassy_net::StaticConfigV4 {
        address: Ipv4Cidr::new(BOARD_IP, PREFIX_LEN),
        gateway: None,
        dns_servers: heapless::Vec::new(),
    });

    static RESOURCES: StaticCell<StackResources<8>> = StaticCell::new();
    let (stack, net_runner) = embassy_net::new(
        device,
        net_config,
        RESOURCES.init(StackResources::new()),
        seed,
    );

    spawner.spawn(usb_task(usb).unwrap());
    spawner.spawn(ncm_task(ncm_runner).unwrap());
    spawner.spawn(net_task(net_runner).unwrap());

    stack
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
