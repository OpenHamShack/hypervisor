//! The Pi 400's network core: the BCM2711's own Ethernet (GENET v5 and
//! the board's BCM54213PE PHY, host/genet) in place of the Zero's USB
//! adapter, under the same smoltcp interface, DHCP, services and control
//! port as core3.rs, so every port (7300 CI-V, 7301 RF, 7302 fpctl, 7303
//! pointer, 7304 GDB, 7305 control, 7306 ft8tap with that feature)
//! behaves as it does on the Zero.
//!
//! **Why a loop of its own** rather than core3.rs's run made generic over
//! the two Ethernets: the Zero's images are kept byte for byte as they
//! were (panic locations carry line numbers, so even moving its code
//! would change them; tools/standalone_hashes.sh), and its loop is
//! interleaved with the USB host's enumeration. What is shared - the
//! services, the pointer, the control port - is core3.rs's own, reached
//! as this module's parent. The part repeated here is the setup of the
//! sockets, the address kept across a boot, and the DHCP events: if one
//! changes, change both.
//!
//! **What GENET changes.** Nothing to enumerate: the MAC is there from
//! reset, so it is brought up once, at the start (with the board's own
//! MAC address from the VideoCore, tag 0x0001_0003), and a failure prints
//! one line and parks the core, leaving the radio running without a
//! network. The PHY's link is read once a second (up to seven MDIO
//! operations, about 0.2 ms). Frames are copied in and out of the driver's
//! own 1 MB of buffers, which the MAC reaches by DMA:
//!
//! - **Caches.** hv's EL2 map makes RAM Normal write-back and inner
//!   shareable, and GENET is not coherent with the A72s' caches, so the
//!   driver cleans a transmit buffer before handing it over and
//!   invalidates a receive buffer before reading it (genet's `Dma`). hv_core
//!   has only clean-and-invalidate (`dc civac`, then `dsb sy`), which does
//!   for both: core 3 never writes a receive buffer after the start, so
//!   there is never a dirty line there for the clean half to push over a
//!   frame. The `dsb sy` also orders the clean before the descriptor's
//!   Device-memory writes.
//! - **Addresses.** GENET sees ARM physical addresses unchanged, and EL2's
//!   map is the identity, so a buffer's address is its bus address. The
//!   buffers are in .bss, below 1 GB.
//! - **Resets.** A control-port `boot` stops both DMA engines and the MAC
//!   just before the watchdog reset, as the sibling kernel does on every reset path,
//!   so no frame is written into RAM the next image is using while it
//!   comes up. Other resets (the run's end, ZRST from serial) are core 0's
//!   and do not stop it; the Pi 4's watchdog reset restarts the whole chip
//!   through its boot ROM, and the sibling kernel's netboot step found RAM kept
//!   and the next boot clean across it.
//! With `usb-eth`, usbnet.rs adds a hot-plug interface; GENET failure leaves it running.
//! The driver's own notes (sources, licence, the model it is tested
//! against) are in host/genet.
#![cfg_attr(feature = "usb-eth", allow(unused_variables, unused_mut, dead_code, unused_braces, unreachable_code))]
use super::*;
use genet::{Genet, Memory};

/// GENET's registers, at EL2 where the map makes 0xFC00_0000 up Device
/// nGnRnE (bcm2711::memmap::el2_block).
struct Mmio;
impl genet::Bus for Mmio {
    fn read(&self, addr: usize) -> u32 {
        unsafe { core::ptr::read_volatile(addr as *const u32) }
    }
    fn write(&self, addr: usize, value: u32) {
        unsafe { core::ptr::write_volatile(addr as *mut u32, value) }
    }
}

struct Ticks;
impl genet::Clock for Ticks {
    fn micros(&self) -> u64 {
        micros()
    }
}

struct Caches;
impl genet::Dma for Caches {
    fn clean(&self, addr: usize, len: usize) {
        hv_core::arch::dc_civac_range(addr as u64, len as u64);
    }
    fn invalidate(&self, addr: usize, len: usize) {
        hv_core::arch::dc_civac_range(addr as u64, len as u64);
    }
}

static MMIO: Mmio = Mmio;
static TICKS: Ticks = Ticks;
static CACHES: Caches = Caches;
/// The frame buffers: 256 receive and 256 transmit, 2 KB each, in .bss.
static mut MEM: Memory = Memory::new();

type Eth = Genet<'static, Mmio, Caches, Ticks>;

/// The generic counter in microseconds (the Zero has bcm2710-usb's time
/// for this; the arithmetic is the same and avoids a 128-bit divide).
fn micros() -> u64 {
    let (t, f): (u64, u64);
    unsafe {
        // Keep the ISB and timeout sample ordered with polled memory.
        core::arch::asm!("isb", "mrs {}, cntpct_el0", out(reg) t, options(nostack));
        // nomem: fixed counter frequency is independent of memory.
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f, options(nomem, nostack));
    }
    t / f * 1_000_000 + t % f * 1_000_000 / f
}

/// Used when the firmware gives no MAC address: locally administered,
/// unicast, "IHV" after it, so a lease table shows it as ours and as a
/// fallback. (The sibling kernel's fallback is 02:4e:43:..., "NC".)
const FALLBACK_MAC: [u8; 6] = [0x02, b'I', b'H', b'V', 0x00, 0x01];

/// Start the network on core 3. Call once, from core 0, with the MMU on.
pub fn start() -> Result<(), bcm2711::smp::Error> {
    let top = (&raw mut STACK) as usize + STACK_BYTES;
    unsafe { bcm2711::smp::start(3, top, entry, 0) }
}

extern "C" fn entry(_arg: u64) -> ! {
    run()
}

/// smoltcp's view of the MAC.
/// smoltcp's view of the MAC. `eth` is None when GENET is not in use (a
/// `wifi-only` build, or GENET failing to start while Wi-Fi carries on):
/// the interface is then inert, receiving and sending nothing.
struct Nic<'a> {
    eth: Option<&'a mut Eth>, #[cfg(feature = "usb-eth")] diagnostics: Option<&'a mut crate::genet_ctl::Session>,
    rx: &'a mut [u8; 2048],
}

struct Rx<'a>(&'a [u8]);
struct Tx<'a>(&'a mut Eth);

impl phy::RxToken for Rx<'_> {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
        f(self.0)
    }
}

impl phy::TxToken for Tx<'_> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut frame = [0u8; 1536];
        let r = f(&mut frame[..len]);
        if self.0.send(&frame[..len]).is_ok() {
            FRAMES_OUT.fetch_add(1, Ordering::Relaxed);
        }
        r
    }
}

impl phy::Device for Nic<'_> {
    type RxToken<'a>
        = Rx<'a>
    where
        Self: 'a;
    type TxToken<'a>
        = Tx<'a>
    where
        Self: 'a;

    fn receive(&mut self, _now: Instant) -> Option<(Rx<'_>, Tx<'_>)> {
        let eth = self.eth.as_deref_mut()?;
        let n = eth.recv(&mut self.rx[..])?;
        #[cfg(feature = "usb-eth")] if let Some(d) = self.diagnostics.as_mut() { d.observe(&self.rx[..n]); } FRAMES_IN.fetch_add(1, Ordering::Relaxed);
        Some((Rx(&self.rx[..n]), Tx(eth)))
    }

    fn transmit(&mut self, _now: Instant) -> Option<Tx<'_>> {
        let eth = self.eth.as_deref_mut()?;
        if !matches!(eth.link(), genet::Link::Up { .. }) {
            return None;
        }
        Some(Tx(eth))
    }

    fn capabilities(&self) -> DeviceCapabilities {
        let mut caps = DeviceCapabilities::default();
        caps.medium = Medium::Ethernet;
        caps.max_transmission_unit = 1514;
        caps.max_burst_size = Some(1);
        caps
    }
}

/// GENET, brought up once; None (after one line) if it is not to be used.
/// Without Wi-Fi a GENET that does not start parks the core, as before:
/// there is nothing else for it to do.
fn ethernet(mac: [u8; 6]) -> Option<Eth> {
    if cfg!(feature = "wifi-only") {
        print_line(format_args!("net: GENET left off (a wifi-only build): every port is on Wi-Fi alone"));
        return None;
    }
    let then = if cfg!(feature = "wifi") { "Wi-Fi alone carries the ports" }
        else if cfg!(feature = "sd-image") { "SD image worker remains active" } else { "core 3 parks" };
    let mem = unsafe { &mut *(&raw mut MEM) };
    match Genet::new(&MMIO, &CACHES, &TICKS, genet::BASE, mem, mac) {
        Ok(e) => {
            let i = e.info();
            if e.delay() == genet::Delay::NoIdMode {
                print_line(format_args!("net: GENET RGMII trial: ID mode disabled (ICOM_HV_GENET_DELAY=no-id)"));
            }
            print_line(format_args!(
                "net: genet {}.{} at {:#x}, phy {:08x} at mdio {}, mac {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}; waiting for a link",
                i.major, i.minor, genet::BASE, i.phy_id, i.phy_addr, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
            ));
            Some(e)
        }
        Err(e) => {
            match e {
                genet::Error::NotGenet(rev) => print_line(format_args!("net: no Ethernet: {} (read {rev:#010x}); {then}", e.describe())),
                _ => print_line(format_args!("net: no Ethernet: {}; {then}", e.describe())),
            }
            if !cfg!(any(feature = "wifi", feature = "usb-eth", feature = "sd-image")) {
                park();
            }
            None
        }
    }
}

/// The address hv calls its own (links::ADDRESS, in the reports): the
/// Ethernet's whenever it has one and its cable has link, else the
/// Wi-Fi's, else whatever the Ethernet has. This is what "Ethernet is
/// preferred" means for an hv that only ever listens: every reply leaves
/// by the interface its connection came in on, so there is no route to
/// choose, only which address to tell people about.
fn preferred(eth: u32, eth_link: bool, wifi: u32) -> u32 {
    if eth != 0 && (eth_link || wifi == 0) { eth } else { wifi }
}

#[allow(unreachable_code)] // qemu+pidebug has a diagnostic worker below
fn run() -> ! {
    #[cfg(all(feature = "qemu", feature = "pidebug"))]
    {
        crate::debug::boot();
        print_line(format_args!("debug: QEMU core 3 diagnostic worker; GENET unavailable, no TCP ports"));
        loop {
            crate::debug::service();
            unsafe { core::arch::asm!("wfe", options(nostack, preserves_flags)); }
        }
    }
    #[cfg(not(feature = "wifi"))]
    print_line(format_args!("net: core 3 up: GENET Ethernet and TCP/IP, polled"));
    #[cfg(feature = "wifi")]
    print_line(format_args!("net: core 3 up: GENET Ethernet, Wi-Fi and TCP/IP, polled"));
    #[cfg(feature = "usb")]
    let mut usb = crate::usb3::Usb::new(micros());
    #[cfg(feature = "usb")]
    if zboot_slots::policy::current().is_some_and(|p|p.medium==zboot_slots::policy::USB) {
        usb.start_boot_medium();
    }
    load_host_settings();
    #[cfg(feature="pidebug")] crate::debug::boot();
    let serial = bcm2711::mbox::call(0x0001_0004, [0, 0, 0]).map(|v| v[0] as u64 | (v[1] as u64) << 32).unwrap_or(0);
    let mac = match bcm2711::mbox::call(0x0001_0003, [0, 0, 0]).and_then(genet::mac_from_words) {
        Some(m) => m,
        None => {
            print_line(format_args!("net: the firmware gave no MAC address; using the fallback 02:49:48:56:00:01"));
            FALLBACK_MAC
        }
    };
    let mut eth = ethernet(mac);

    // DHCP, CI-V, RF, fpctl, pointer, GDB (with `gdb`), the control port,
    // ft8tap (with `ft8tap`), and NTP.
    #[cfg(not(feature = "ft8tap"))]
    let mut sockets_storage: [SocketStorage; 9 + cfg!(feature="self-update") as usize + cfg!(feature="netboot") as usize + super::RSBA1_SOCKETS + GUEST_UDP_SLOTS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize + 3 * cfg!(feature = "ohs9700-relay") as usize] = { #[cfg(feature = "guest-lan")] { core::array::from_fn(|_| SocketStorage::EMPTY) } #[cfg(not(feature = "guest-lan"))] { Default::default() } };
    #[cfg(feature = "ft8tap")]
    let mut sockets_storage: [SocketStorage; 10 + cfg!(feature="self-update") as usize + cfg!(feature="netboot") as usize + super::RSBA1_SOCKETS + GUEST_UDP_SLOTS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize + 3 * cfg!(feature = "ohs9700-relay") as usize] = { #[cfg(feature = "guest-lan")] { core::array::from_fn(|_| SocketStorage::EMPTY) } #[cfg(not(feature = "guest-lan"))] { Default::default() } };
    let mut sockets = SocketSet::new(&mut sockets_storage[..]); #[cfg(feature = "usb-eth")] let mut sockets = SocketSet::new(usbnet::storage(0));
    let mut dhcp = sockets.add(dhcpv4::Socket::new());
    sockets.get_mut::<dhcpv4::Socket>(dhcp).set_outgoing_options(hostname_options());
    let mut address_mode=crate::settings::AddressMode::default();
    let (civ_rx, civ_tx, rf_rx, rf_tx) =
        unsafe { (&mut *(&raw mut CIV_RX), &mut *(&raw mut CIV_TX), &mut *(&raw mut RF_RX), &mut *(&raw mut RF_TX)) };
    let mut civ = Service { port: CIV_PORT, name: "CI-V", link: { #[cfg(not(feature = "rsba1"))] { &CIV } #[cfg(feature = "rsba1")] { crate::rsba1::tcp_link() } }, handle: sockets.add(tcp_socket(civ_rx, civ_tx)), client: false, auth: crate::access::Guard::new() }; #[cfg(feature = "guest-udp")] let mut aux = crate::aux705::ethernet(&mut sockets); #[cfg(feature = "guest-udp")] let mut civ705 = unsafe { crate::civ705::interface(&mut sockets, 0) };
    #[cfg(feature = "serial7300")]
    let mut usb_civ = crate::serial7300::interface(&mut sockets, 0);
    #[cfg(feature = "serial9700")]
    let mut data_civ = crate::serial7300::data_interface(&mut sockets, 0);
    let mut rf = Service { port: RF_PORT, name: "RF", link: &RF, handle: sockets.add(tcp_socket(rf_rx, rf_tx)), client: false, auth: crate::access::Guard::new() };
    let (fp_rx, fp_tx, ptr_rx, ptr_tx) =
        unsafe { (&mut *(&raw mut FP_RX), &mut *(&raw mut FP_TX), &mut *(&raw mut PTR_RX), &mut *(&raw mut PTR_TX)) };
    let mut fp = Service { port: FP_PORT, name: "fpctl", link: &FP, handle: sockets.add(tcp_socket(fp_rx, fp_tx)), client: false, auth: crate::access::Guard::new() };
    #[cfg(feature = "ft8tap")]
    let mut tap = {
        let (rx, tx) = unsafe { (&mut *(&raw mut FT8TAP_RX), &mut *(&raw mut FT8TAP_TX)) };
        TapService { handle: sockets.add(tcp_socket(rx, tx)), client: false }
    };
    let mut audio = AudioService::new(sockets.add(unsafe { tcp_socket(&mut *(&raw mut AUDIO_RX), &mut *(&raw mut AUDIO_TX)) }));
    let mut pointer = PointerService::new(sockets.add(tcp_socket(ptr_rx, ptr_tx)));
    // The official touchscreen, when the firmware drives one (bcm2711
    // touch.rs): its first finger is the pointer, through the same word as
    // tcp 7303's lines, so the renderer picks and gestures a finger as it
    // does a remote mouse. Read every 10 ms; the firmware writes about once
    // a frame.
    match bcm2711::touch::start() {
        Some(at) => print_line(format_args!("net: touch: the firmware's touch buffer at {at:#x}")),
        None => print_line(format_args!("net: touch: the firmware offers no touch buffer")),
    }
    let mut next_touch = 0u64;
    // USB, for the stream controller (usb3.rs): brought up a little
    // after this loop starts, then stepped on every pass.
    #[cfg(feature = "gdb")]
    let mut gdb = {
        let (rx, tx) = unsafe { (&mut *(&raw mut GDB_RX), &mut *(&raw mut GDB_TX)) };
        Service { port: crate::links::GDB_PORT, name: "GDB", link: &crate::links::GDB, handle: sockets.add(tcp_socket(rx, tx)), client: false, auth: crate::access::Guard::new() }
    };
    #[cfg(feature = "gdb")]
    let mut gdb_seen = (0u32, 0u32, false);
    let mut ctl = Ctl::new(sockets.add(tcp_socket(unsafe { &mut *(&raw mut CTL_RX) }, unsafe { &mut *(&raw mut CTL_TX) })));
    #[cfg(all(feature = "ohs9700-relay", not(any(feature = "wifi", feature = "usb-eth"))))]
    let mut ohs_relay = {
        let console = sockets.add(tcp_socket(unsafe { &mut *(&raw mut crate::ohs9700_relay::HOST_CONSOLE_RX) }, unsafe { &mut *(&raw mut crate::ohs9700_relay::HOST_CONSOLE_TX) }));
        let loader = sockets.add(tcp_socket(unsafe { &mut *(&raw mut crate::ohs9700_relay::HOST_LOADER_RX) }, unsafe { &mut *(&raw mut crate::ohs9700_relay::HOST_LOADER_TX) }));
        let skin = sockets.add(tcp_socket(unsafe { &mut *(&raw mut crate::ohs9700_relay::HOST_SKIN_RX) }, unsafe { &mut *(&raw mut crate::ohs9700_relay::HOST_SKIN_TX) }));
        crate::ohs9700_relay::Relay::new(micros(), serial ^ micros() ^ 1, console, loader, skin)
    };
    #[cfg(feature="self-update")]
    let mut updater = {
        static mut UPDATE_RX:[u8;32768]=[0;32768];
        static mut UPDATE_TX:[u8;2048]=[0;2048];
        let socket=unsafe { tcp_socket(&mut *(&raw mut UPDATE_RX),&mut *(&raw mut UPDATE_TX)) };
        crate::update::client::Client::new(sockets.add(socket),crate::update_identity::KEY)
    };
    #[cfg(feature="netboot")]
    let mut netboot = {
        static mut NETBOOT_RX: [u8; 32768] = [0; 32768];
        static mut NETBOOT_TX: [u8; 2048] = [0; 2048];
        let socket = unsafe { tcp_socket(&mut *(&raw mut NETBOOT_RX), &mut *(&raw mut NETBOOT_TX)) };
        let note = unsafe { core::slice::from_raw_parts(crate::netboot_wire::NOTE as *const u8, crate::netboot_wire::DESCRIPTOR) };
        let url = crate::netboot::Descriptor::parse(note).and_then(|d| crate::netboot::http::Url::parse(d.url));
        let mut name = [0; 64]; let n = ctl::RADIO.get(&mut name);
        print_line(format_args!("netboot: SD access disabled; settings read-only; source {}", url.as_ref().map_or("invalid loader descriptor", |u| u.path.as_str())));
        crate::netboot::Client::new(sockets.add(socket), url, &name[..n] == b"picker")
    };
    let mut time = NetTime::new(sockets.add(ntp_socket(0))); #[cfg(feature = "rsba1")] let mut rsba = crate::rsba1::Lan::configured(&mut sockets); #[cfg(feature = "guest-lan")] let mut gudp = GuestUdp::new(&mut sockets); // guest_udp.rs, on this line so none below moves

    let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(mac)));
    config.random_seed = serial ^ micros();
    let mut rx = [0u8; 2048];
    let mut iface = {
        let mut nic = Nic { eth: eth.as_mut(), rx: &mut rx, #[cfg(feature = "usb-eth")] diagnostics: None };
        Interface::new(config, &mut nic, Instant::from_micros(micros() as i64))
    };

    // The last image's address, if it left one (ctl.rs, NET_NOTE): used at
    // once, and cleared so a later cold boot does not trust it. Not without
    // GENET, which would only report an address nothing answers on.
    let mut dhcp_owned = false;
    let mut router = [0u8; 4];
    let mut eth_ip = 0u32;
    {
        let note = unsafe { &mut *(ctl::NET_NOTE as *mut [u8; 24]) };
        hv_core::arch::dc_civac_range(ctl::NET_NOTE as u64, 24);
        if let (Some((a, prefix, r)), true) = (ctl::read_net_note(note), eth.is_some()) {
            let addr = Ipv4Address::new(a[0], a[1], a[2], a[3]);
            iface.update_ip_addrs(|x| {
                x.clear();
                let _ = x.push(IpCidr::new(addr.into(), prefix));
            });
            let _ = iface.routes_mut().add_default_ipv4_route(Ipv4Address::new(r[0], r[1], r[2], r[3]));
            router = r;
            eth_ip = u32::from_be_bytes(a);
            print_line(format_args!("net: address {addr}/{prefix} kept from the last image; DHCP confirms it later"));
        }
        note.fill(0);
        hv_core::arch::dc_civac_range(ctl::NET_NOTE as u64, 24);
    }

    // The Wi-Fi interface (wifi3.rs): its own sockets for every service,
    // paired with the Ethernet's below so each service still has one
    // client at a time, whichever interface it came in on.
    #[cfg(feature = "wifi")]
    let mut wifi = wifi3::Wifi::new(micros());
    #[cfg(feature = "wifi")]
    let (mut wsock_storage, mut wrx): ([SocketStorage; 10 + cfg!(feature="self-update") as usize + super::RSBA1_SOCKETS + GUEST_UDP_SLOTS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize + cfg!(feature = "wifi-radio") as usize], [u8; 2048]) = ({ #[cfg(feature = "guest-lan")] { core::array::from_fn(|_| SocketStorage::EMPTY) } #[cfg(not(feature = "guest-lan"))] { Default::default() } }, [0; 2048]);
    #[cfg(feature = "wifi")]
    let mut wsock = SocketSet::new(&mut wsock_storage[..]); #[cfg(feature = "usb-eth")] let mut wsock = SocketSet::new(usbnet::storage(1)); #[cfg(all(feature = "wifi", feature = "guest-udp"))] let mut waux = crate::aux705::wifi(&mut wsock); #[cfg(all(feature = "wifi", feature = "guest-udp"))] let mut wciv705 = unsafe { crate::civ705::interface(&mut wsock, 1) };
    #[cfg(feature = "wifi")]
    let (mut wdhcp, mut wciv, mut wrf, mut wfp, mut wpointer, mut wctl) = {
        use wifi3 as w;
        let b = |rx: *mut [u8], tx: *mut [u8]| unsafe { tcp_socket(&mut *rx, &mut *tx) };
        (
            wsock.add(dhcpv4::Socket::new()),
            Service { port: CIV_PORT, name: "CI-V over Wi-Fi", link: { #[cfg(not(feature = "rsba1"))] { &CIV } #[cfg(feature = "rsba1")] { crate::rsba1::tcp_link() } }, handle: wsock.add(b(&raw mut w::CIV_RX, &raw mut w::CIV_TX)), client: false, auth: crate::access::Guard::new() },
            Service { port: RF_PORT, name: "RF over Wi-Fi", link: &RF, handle: wsock.add(b(&raw mut w::RF_RX, &raw mut w::RF_TX)), client: false, auth: crate::access::Guard::new() },
            Service { port: FP_PORT, name: "fpctl over Wi-Fi", link: &FP, handle: wsock.add(b(&raw mut w::FP_RX, &raw mut w::FP_TX)), client: false, auth: crate::access::Guard::new() },
            PointerService::new(wsock.add(b(&raw mut w::PTR_RX, &raw mut w::PTR_TX))),
            Ctl::new(wsock.add(b(&raw mut w::CTL_RX, &raw mut w::CTL_TX))),
        )
    };
    #[cfg(all(feature = "wifi", feature = "gdb"))]
    let mut wgdb = Service {
        port: crate::links::GDB_PORT,
        name: "GDB over Wi-Fi",
        link: &crate::links::GDB,
        handle: wsock.add(unsafe { tcp_socket(&mut *(&raw mut wifi3::GDB_RX), &mut *(&raw mut wifi3::GDB_TX)) }),
        client: false, auth: crate::access::Guard::new(),
    };
    #[cfg(all(feature = "wifi", feature = "ft8tap"))]
    let mut wtap = TapService { handle: wsock.add(unsafe { tcp_socket(&mut *(&raw mut wifi3::FT8TAP_RX), &mut *(&raw mut wifi3::FT8TAP_TX)) }), client: false };
    #[cfg(all(feature = "wifi", feature = "serial7300"))]
    let mut wusb_civ = crate::serial7300::interface(&mut wsock, 1);
    #[cfg(all(feature = "wifi", feature = "serial9700"))]
    let mut wdata_civ = crate::serial7300::data_interface(&mut wsock, 1);
    #[cfg(feature = "wifi")]
    let mut waudio = AudioService::new(wsock.add(unsafe { tcp_socket(&mut *(&raw mut wifi3::AUDIO_RX), &mut *(&raw mut wifi3::AUDIO_TX)) }));
    #[cfg(feature = "wifi")]
    let wntp = wsock.add(ntp_socket(1)); #[cfg(all(feature = "wifi", feature = "rsba1"))] if let Some(r) = rsba.as_mut() { r.add_interface(&mut wsock, 1); } #[cfg(all(feature = "wifi", feature = "guest-lan"))] gudp.add_wifi(&mut wsock);
    #[cfg(feature = "wifi")]
    let mut wiface: Option<Interface> = None; #[cfg(feature = "wifi-radio")] let mut radio_network: Option<crate::radio_network::Network> = None;
    #[cfg(feature = "wifi-radio")] let mut wkept = None;
    #[cfg(feature = "wifi")]
    let (mut wdhcp_owned, mut wrouter, mut wlinked) = (false, [0u8; 4], false);
    // A lease belongs to an SSID; never reuse a previous image's address
    // on another network or on the recovery AP.
    #[cfg(feature = "wifi")]
    let mut wgeneration = 0u32;
    #[cfg(feature = "wifi")]
    let mut wap_dhcp = crate::wifi_dhcp::Server::new();

    #[cfg(feature = "usb-eth")]
    {
        let mut name = [0; 64];
        let n = ctl::RADIO.get(&mut name);
        let name = core::str::from_utf8(&name[..n]).unwrap_or("");
        if let Some(name) = crate::roles::radio_name(name) {
            match if HOST_SAVED.load(Ordering::Relaxed) {Ok(if crate::settings::snapshot().split {crate::roles::Layout::Split}else{crate::roles::Layout::Single})}else{card().and_then(|d| radios::load_layout(d, &radios::save_name(name)))} {
                Ok(layout) => {let mut cfg=crate::settings::snapshot();cfg.split=layout==crate::roles::Layout::Split;let _=crate::settings::publish(cfg);}
                Err(e) => print_line(format_args!("net: layout not loaded ({e}); default split")),
            }
        } else if !HOST_SAVED.load(Ordering::Relaxed) {let mut cfg=crate::settings::snapshot();cfg.split=false;let _=crate::settings::publish(cfg);}
    }
    #[cfg(feature = "usb-eth")] let mut third = usbnet::Third::new(); #[cfg(all(feature = "usb-eth", feature = "rsba1"))] if let Some(r) = rsba.as_mut() { r.add_interface(&mut third.sockets, 2); } #[cfg(all(feature = "usb-eth", feature = "guest-lan"))] gudp.add_usb(&mut third.sockets); let mut trial = TrialWatch::start();

    #[cfg(feature = "usb-gadget")]
    let mut gadget = crate::usb_gadget::Worker::start();
    let mut loops = 0u32;
    let mut second = micros() + 1_000_000;
    let mut next_link = 0u64;
    let mut next_diagnostics=0u64;
    let mut rf_applied=false;
    let mut local_auth=crate::access::Session::new();
    #[cfg(feature="usb-eth")] let mut local_test:Option<u16>=None;
    #[cfg(feature="wifi")] let mut wifi_address_mode=crate::settings::AddressMode::default();
    // Every scope is entered outside socket dispatch. Only this closure owns
    // the network while card code runs; it never calls card code itself.
    macro_rules! card_work {
        ($input:expr, $body:expr) => {{
            let input: Option<(bool, smoltcp::iface::SocketHandle)> = $input;
            let view = crate::settings::access_policy();
            let revision = view.1;
            let mut next_link_poll = 0;
            unsafe { crate::card_io::with(|bytes| crate::settings::with_network_view(view, || {
                let now = micros();
                if now >= next_link_poll {
                    next_link_poll = now + 1_000_000;
                    if let Some(e)=eth.as_mut() { let _=e.poll_link(); }
                }
                {
                    let mut nic=Nic {eth:eth.as_mut(),rx:&mut rx, #[cfg(feature="usb-eth")] diagnostics:Some(&mut third.diagnostics)};
                    iface.poll(Instant::from_micros(now as i64),&mut nic,&mut sockets);
                }
                #[cfg(feature="wifi")]
                if let (Some(w),Some(i))=(wifi.as_mut(),wiface.as_mut()) {
                    w.transport(now);
                    let mut nic=wifi3::WNic {w,rx:&mut wrx};
                    i.poll(Instant::from_micros(now as i64),&mut nic,&mut wsock);
                }
                // Application byte rings and audio continue along with TCP,
                // ARP and ICMP. Control remains owned by the current command.
                #[cfg(not(any(feature="wifi",feature="usb-eth")))] {
                    civ.step(&mut sockets);rf.step(&mut sockets);fp.step(&mut sockets);pointer.step(&mut sockets);
                    audio.step(&mut sockets,(now/1000) as i64);
                }
                #[cfg(all(feature="wifi",not(feature="usb-eth")))] {
                    pair(&mut civ,&mut sockets,&mut wciv,&mut wsock);
                    pair(&mut rf,&mut sockets,&mut wrf,&mut wsock);
                    pair(&mut fp,&mut sockets,&mut wfp,&mut wsock);
                    pair(&mut pointer,&mut sockets,&mut wpointer,&mut wsock);
                    pair(&mut audio,&mut sockets,&mut waudio,&mut wsock);
                }
                #[cfg(feature="usb-eth")] {
                    third.poll(now,serial);
                    third.services(&mut civ,&mut rf,&mut fp,&mut pointer,&mut sockets, #[cfg(feature="wifi")] (&mut wciv,&mut wrf,&mut wfp,&mut wpointer,&mut wsock));
                    third.audio(&mut audio,&mut sockets, #[cfg(feature="wifi")] (&mut waudio,&mut wsock));
                }
                crate::progress::network(now);
                if let Some((wireless,handle))=input {
                    let set = {
                        #[cfg(feature="wifi")] { if wireless {&mut wsock} else {&mut sockets} }
                        #[cfg(not(feature="wifi"))] {let _=wireless;&mut sockets}
                    };
                    let s=set.get_mut::<tcp::Socket>(handle);
                    if crate::settings::access_policy().1 != revision { return Err("upload access revoked"); }
                    if !s.is_active() || (!bytes.is_empty() && !s.may_recv()) { return Err("upload disconnected"); }
                    if !bytes.is_empty() {return Ok(s.recv_slice(bytes).unwrap_or(0));}
                }
                Ok(0)
            }), || $body) }
        }};
    }
    loop {
        let _perf = hv_core::perf::Scope::new(hv_core::perf::NETWORK);
        #[cfg(feature = "usb-gadget")]
        gadget.poll();
        let now = micros();
        if now>=next_diagnostics{check_card_error();next_diagnostics=now+1_000_000;crate::settings::TEMPERATURE.store(bcm2711::mbox::call(0x0003_0006,[0,0,0]).map_or(0,|v|v[1]),Ordering::Relaxed);crate::settings::THROTTLED.store(bcm2711::mbox::call(0x0003_0046,[0,0,0]).map_or(0,|v|v[0]),Ordering::Relaxed);}
        if !rf_applied&&now>10_000_000 {rf_applied=true;apply_radio_source();}
        if let Some((mut line,n,mut body,bn))=crate::settings::take() {
            let reply=card_work!(None, local_command(&line[..n],&body[..bn],now/1000,&mut local_auth));
            line.fill(0);body.fill(0);crate::settings::complete(&reply);
        }
        if crate::settings::RESTART.load(Ordering::Acquire)&&ctl.reset_at.is_none(){ctl.reset_at=Some(now+300_000);}
        crate::roles::gate_debug(&mut sockets, 0);
        #[cfg(feature = "wifi")] crate::roles::gate_debug(&mut wsock, 1);
        #[cfg(feature = "usb-eth")]
        {
            card_work!(None, { usb.step(now); usb.publish_boot_device(); });
            third.prepare();
        }
        #[cfg(feature = "rsba1")]
        if let Some(r) = rsba.as_mut() {
            r.prepare(&mut sockets,
                { #[cfg(feature = "wifi")] { Some(&mut wsock) } #[cfg(not(feature = "wifi"))] { None } },
                { #[cfg(feature = "usb-eth")] { Some(&mut third.sockets) } #[cfg(not(feature = "usb-eth"))] { None } },
                crate::roles::policy());
        } #[cfg(feature = "guest-lan")] gudp.set_links(LINK_MBPS.load(Ordering::Relaxed) != 0, { #[cfg(feature = "wifi")] { wlinked } #[cfg(not(feature = "wifi"))] { false } }, { #[cfg(feature = "usb-eth")] { crate::usbeth3::MBPS.load(Ordering::Relaxed) != 0 } #[cfg(not(feature = "usb-eth"))] { false } });
        #[cfg(all(feature = "usb-eth", feature = "guest-lan"))] gudp.step_three(&mut sockets, { #[cfg(feature = "wifi")] { Some(&mut wsock) } #[cfg(not(feature = "wifi"))] { None } }, &mut third.sockets, &mut iface, { #[cfg(feature = "wifi")] { wiface.as_mut() } #[cfg(not(feature = "wifi"))] { None } }, third.iface.as_mut());
        #[cfg(all(feature = "guest-lan", not(feature = "usb-eth")))]
        gudp.step(&mut sockets, { #[cfg(feature = "wifi")] { Some(&mut wsock) } #[cfg(not(feature = "wifi"))] { None } }, &mut iface, { #[cfg(feature = "wifi")] { wiface.as_mut() } #[cfg(not(feature = "wifi"))] { None } });
        #[cfg(feature="self-update")]
        if crate::settings::READY.load(Ordering::Acquire) && (updater.busy() || (ADDRESS.load(Ordering::Relaxed)!=0 && LINK_MBPS.load(Ordering::Relaxed)!=0)) {
            let picker= {let mut name=[0;64];let n=ctl::RADIO.get(&mut name);&name[..n]==b"picker"};
            let mut controls_idle=matches!(ctl.state,CtlState::Line);
            #[cfg(feature="wifi")] {controls_idle &= matches!(wctl.state,CtlState::Line) && wctl.reset_at.is_none();}
            #[cfg(feature="usb-eth")] {controls_idle &= third.update_idle();}
            let allowed=controls_idle && radios::FLASH_JOB.load(Ordering::Acquire)==0 && picker && TRIAL.load(Ordering::Relaxed)!=TRIAL_WATCHING && ctl.reset_at.is_none() && radios::LAUNCH.load(Ordering::Acquire)==0 && !crate::settings::recovery_needed() && crate::stickinstall::PHASE.load(Ordering::Acquire)==crate::stickinstall::IDLE;
            if let Ok(dev)=card() {
                let stage=bcm2711::memmap::INSTALL_STAGING;
                let out=unsafe {core::slice::from_raw_parts_mut(stage.start as *mut u8,stage.end-stage.start)};
                let cfg=crate::settings::snapshot();
                if updater.network_step(&mut sockets,&mut iface,out,&cfg,allowed,now) {ctl.reset_at=Some(micros()+300_000);}
                card_work!(None, updater.card_work(dev,out,cfg.update_auto && allowed));
            }
        }
        if card_work!(None, trial.step(now)) {
            reset_to_zboot();
        }
        #[cfg(feature="netboot")]
        if ctl.reset_at.is_none() {
            let stage = bcm2711::memmap::INSTALL_STAGING;
            let out = unsafe { core::slice::from_raw_parts_mut(stage.start as *mut u8, stage.end-stage.start) };
            let ready = ADDRESS.load(Ordering::Relaxed) != 0 && LINK_MBPS.load(Ordering::Relaxed) != 0;
            let allowed = matches!(ctl.state, CtlState::Line | CtlState::PickWait { .. });
            if let Some((len, crc)) = netboot.step(&mut sockets, &mut iface, out, ready, allowed, now) {
                let boot = bcm2711::memmap::BOOT_STAGING.start;
                unsafe { core::ptr::copy_nonoverlapping(out.as_ptr(), boot as *mut u8, len) };
                hv_core::arch::dc_civac_range(boot as u64, len as u64);
                let m = cardstore::handoff::Mailbox { image: boot as u64, len: len as u32, crc };
                let mb = cardstore::handoff::MAILBOX;
                unsafe { core::ptr::copy_nonoverlapping(m.encode().as_ptr(), mb as *mut u8, cardstore::handoff::MAILBOX_LEN) };
                hv_core::arch::dc_civac_range(mb as u64, cardstore::handoff::MAILBOX_LEN as u64);
                hv_core::arch::dsb_sy();
                crate::pick::CONTROL.launched(Ok(()));
                print_line(format_args!("netboot: verified radio {} bytes CRC {crc:08x}; resetting through network loader", len));
                ctl.reset_at = Some(micros() + 300_000);
            }
        }
        // The picker's choice, or a radio going back to it (radios.rs):
        // both end in the same reset as a control-port boot, once
        // nothing else is resetting.
        if ctl.reset_at.is_none() && card_work!(None, picker_step()) {
            // Staging can take seconds; give the deferred pick reply time on the wire.
            ctl.reset_at = Some(micros() + 300_000);
        }
        if let Some(e) = eth.as_mut()
            && now >= next_link
        {
            next_link = now + 1_000_000;

            let before = e.link();
            match e.poll_link() {
                Ok(after) if after != before => match after {
                    genet::Link::Up { mbps, full } => {
                        LINK_MBPS.store(mbps as u32, Ordering::Relaxed);
                        print_line(format_args!("net: link up, {mbps} Mb/s {} duplex", if full { "full" } else { "half" }));
                    }
                    genet::Link::Down => {
                        LINK_MBPS.store(0, Ordering::Relaxed);
                        print_line(format_args!("net: link down"));
                    }
                },
                Ok(_) => {}
                Err(e) => print_line(format_args!("net: reading the PHY: {}", e.describe())),
            }
            if let Some(report) = e.take_fallback() {
                print_line(format_args!("net: {report}"));
            }
        }
        let desired=if now>=crate::settings::APPLY_AFTER.load(Ordering::Relaxed){crate::settings::ip(0)}else{address_mode.active()};
        let use_dhcp=address_mode.apply(desired,&mut iface,&mut sockets,dhcp);
        if let Some(ip)=desired {eth_ip=u32::from_be_bytes(ip.address);router=ip.gateway;#[cfg(feature="guest-lan")]gudp.dns_servers(&mut sockets,0,core::iter::once(Ipv4Address::from(ip.dns)));}
        {
            let mut nic = Nic { eth: eth.as_mut(), rx: &mut rx, #[cfg(feature = "usb-eth")] diagnostics: Some(&mut third.diagnostics) };
            iface.poll(Instant::from_micros(now as i64), &mut nic, &mut sockets);
        }
        #[cfg(feature="usb-eth")] {
            let n=crate::settings::DIAG_TEST.swap(0,Ordering::AcqRel);if n>0&&local_test.is_none(){local_test=Some((n-1) as u16);}
            if let Some(n)=local_test {if ctl.genet_command.is_none(){if let Some(reply)=third.diagnostics.execute(eth.as_mut(),crate::genet_ctl::Command::Ping(n),iface.ipv4_addr().map(|a|(a.octets(),iface.ip_addrs().first().map_or(24,|c|c.prefix_len()),router)),now){crate::settings::diagnostic_done(core::str::from_utf8(&reply.bytes[..reply.len]).unwrap_or("err diagnostic response"));local_test=None;}}}
        }
        address_mode.restore(&mut sockets,&mut dhcp);
        match if use_dhcp {sockets.get_mut::<dhcpv4::Socket>(dhcp).poll()}else{None} {
            Some(dhcpv4::Event::Configured(c)) => {
                dhcp_owned = true;
                router = c.router.map_or([0; 4], |r| r.octets());
                ctl.addr = None;
                // Left for whatever runs after a reset of any kind (a boot, ZRST,
                // the end of a hold), not only for a control-port boot.
                let note = ctl::net_note(c.address.address().octets(), c.address.prefix_len(), router);
                unsafe { core::ptr::copy_nonoverlapping(note.as_ptr(), ctl::NET_NOTE as *mut u8, note.len()) };
                hv_core::arch::dc_civac_range(ctl::NET_NOTE as u64, note.len() as u64);
                iface.update_ip_addrs(|a| {
                    a.clear();
                    let _ = a.push(IpCidr::Ipv4(c.address));
                });
                match c.router {
                    Some(r) => {
                        let _ = iface.routes_mut().add_default_ipv4_route(r);
                    }
                    None => {
                        iface.routes_mut().remove_default_ipv4_route();
                    }
                }
                eth_ip = u32::from_be_bytes(c.address.address().octets());
                #[cfg(not(feature = "ft8tap"))]
                print_line(format_args!(
                    "net: address {} by DHCP (server {}, router {}); CI-V on tcp {CIV_PORT}, RF on tcp {RF_PORT}, fpctl on tcp {FP_PORT}, pointer on tcp {POINTER_PORT}",
                    c.address,
                    c.server.address,
                    c.router.unwrap_or(Ipv4Address::UNSPECIFIED)
                ));
                #[cfg(feature = "ft8tap")]
                print_line(format_args!(
                    "net: address {} by DHCP (server {}, router {}); CI-V on tcp {CIV_PORT}, RF on tcp {RF_PORT}, fpctl on tcp {FP_PORT}, pointer on tcp {POINTER_PORT}, ft8tap on tcp {}",
                    c.address,
                    c.server.address,
                    c.router.unwrap_or(Ipv4Address::UNSPECIFIED),
                    crate::links::FT8TAP_PORT
                )); #[cfg(feature = "guest-lan")] { let servers = c.dns_servers; gudp.dns_servers(&mut sockets, 0, servers.into_iter()); }
            }
            // At the start smoltcp reports this once with nothing to lose; an
            // address kept from the last image must survive it.
            Some(dhcpv4::Event::Deconfigured) if !dhcp_owned => {}
            Some(dhcpv4::Event::Deconfigured) => {
                iface.update_ip_addrs(|a| a.clear());
                iface.routes_mut().remove_default_ipv4_route();
                // smoltcp reports this once at the start too, with nothing
                // to lose: only a lease that existed is news.
                if core::mem::take(&mut eth_ip) != 0 {
                    print_line(format_args!("net: DHCP lease lost"));
                }
            }
            None => {}
        }

        #[cfg(feature = "wifi")]
        if let Some(w) = wifi.as_mut() { w.step(now); }
        #[cfg(feature = "wifi-radio")]
        if let Some(w) = wifi.as_ref() {
            if w.radio_requested() != radio_network.is_some() {
                if let Some(network) = radio_network.take() { network.release(&mut wsock); }
                else { wsock.remove(wdhcp); }
                wdhcp = wsock.add(dhcpv4::Socket::new());
                if w.radio_requested() { radio_network = Some(wifi3_network::new(&mut wsock, wdhcp)); }
                wiface = None;
                wdhcp_owned = false;
                wlinked = false;
                wrouter = [0; 4];
                crate::wifi::ADDRESS.store(0, Ordering::Relaxed);
                gudp.dns_servers(&mut wsock, 1, core::iter::empty());
                for (_, socket) in wsock.iter_mut() {
                    if let smoltcp::socket::Socket::Tcp(t) = socket { t.abort(); }
                }
            }
        }
        // The Wi-Fi: the station, then its interface once the station has
        // given its MAC, then its DHCP.
        #[cfg(feature = "wifi")]
        if let Some(w) = wifi.as_mut().filter(|w| { #[cfg(feature = "wifi-radio")] { !w.radio_requested() } #[cfg(not(feature = "wifi-radio"))] { let _ = w; true } }) {
            #[cfg(feature = "wifi-radio")] w.radio_scan();
            let linked = w.linked();
            let ap = w.ap();
            let changed = w.generation != wgeneration || (wlinked && !linked);
            if changed || (wiface.is_none() && w.mac.is_some()) {
                for (_, socket) in wsock.iter_mut() {
                    if let smoltcp::socket::Socket::Tcp(t) = socket { t.abort(); }
                }
                wsock.remove(wdhcp);
                wdhcp = if ap { wsock.add(wifi3::dhcp_socket()) } else { wsock.add(dhcpv4::Socket::new()) };
                if !ap {wsock.get_mut::<dhcpv4::Socket>(wdhcp).set_outgoing_options(hostname_options());}
                wap_dhcp = crate::wifi_dhcp::Server::new();
                wdhcp_owned = false;
                wrouter = [0;4];
                crate::wifi::ADDRESS.store(0, Ordering::Relaxed);
                wiface = None;wifi_address_mode=crate::settings::AddressMode::default();
                wgeneration = w.generation;
            }
            if let (None, Some(m)) = (wiface.as_ref(), w.mac) {
                let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(m)));
                config.random_seed = serial ^ micros() ^ 0x5749_4649;
                let mut nic = wifi3::WNic { w: &mut *w, rx: &mut wrx };
                let mut i = Interface::new(config, &mut nic, Instant::from_micros(now as i64));
                if ap {
                    i.update_ip_addrs(|a| { let _ = a.push(IpCidr::new(Ipv4Address::new(192,168,4,1).into(),24)); });
                    crate::wifi::ADDRESS.store(u32::from_be_bytes(crate::wifi_manager::AP_ADDR), Ordering::Relaxed);
                }
                wiface = Some(i);
            }
            if let Some(i) = wiface.as_mut() {
                let desired=if now>=crate::settings::APPLY_AFTER.load(Ordering::Relaxed){crate::settings::ip(1)}else{wifi_address_mode.active()};
                let use_dhcp=if !ap {wifi_address_mode.apply(desired,i,&mut wsock,wdhcp)}else{true};
                if !ap {if let Some(ip)=desired {wrouter=ip.gateway;crate::wifi::ADDRESS.store(u32::from_be_bytes(ip.address),Ordering::Relaxed);#[cfg(feature="guest-lan")]gudp.dns_servers(&mut wsock,1,core::iter::once(Ipv4Address::from(ip.dns)));}}
                let mut nic = wifi3::WNic { w: &mut *w, rx: &mut wrx };
                i.poll(Instant::from_micros(now as i64), &mut nic, &mut wsock);
                wifi_address_mode.restore(&mut wsock,&mut wdhcp);
                if ap {
                    let socket = wsock.get_mut::<udp::Socket>(wdhcp);
                    for _ in 0..4 {
                        let response = match socket.recv() {
                            Ok((b, peer)) if peer.endpoint.port == 68 => wap_dhcp.reply(b, now/1000),
                            Ok(_) => None,
                            Err(_) => break,
                        };
                        if let Some(b) = response {
                            let _ = socket.send_slice(&b, (Ipv4Address::BROADCAST,68));
                        }
                    }
                } else {
                    if linked && !wlinked && !wdhcp_owned { wsock.get_mut::<dhcpv4::Socket>(wdhcp).reset(); }
                    match if use_dhcp {wsock.get_mut::<dhcpv4::Socket>(wdhcp).poll()}else{None} {
                        Some(dhcpv4::Event::Configured(c)) => {
                            wdhcp_owned = true;
                            wrouter = c.router.map_or([0;4], |r| r.octets());
                            i.update_ip_addrs(|a| { a.clear(); let _ = a.push(IpCidr::Ipv4(c.address)); });
                            i.routes_mut().remove_default_ipv4_route();
                            if let Some(r) = c.router { let _ = i.routes_mut().add_default_ipv4_route(r); }
                            crate::wifi::ADDRESS.store(u32::from_be_bytes(c.address.address().octets()), Ordering::Relaxed);
                            print_line(format_args!("net: wifi address {} by DHCP; every port as on Ethernet", c.address));
                            #[cfg(feature = "guest-lan")] { let servers = c.dns_servers; gudp.dns_servers(&mut wsock, 1, servers.into_iter()); }
                        }
                        Some(dhcpv4::Event::Deconfigured) if !wdhcp_owned => {},
                        Some(dhcpv4::Event::Deconfigured) => {
                            i.update_ip_addrs(|a| a.clear());
                            i.routes_mut().remove_default_ipv4_route();
                            wdhcp_owned = false;
                            crate::wifi::ADDRESS.store(0, Ordering::Relaxed);
                        }
                        None => {},
                    }
                }
            }
            wlinked = linked;
        }

        #[cfg(feature = "wifi-radio")] if let Some(w) = wifi.as_mut().filter(|w| w.radio_requested()) { wifi3_network::step(w, &mut wiface, &mut wsock, radio_network.as_mut().unwrap(), &mut wrx, serial, now, &mut wlinked, &mut wkept, &mut wrouter, &mut gudp); } // The time of day for the radio's clock (sntp.rs): asked over the
        // interface hv calls its own, Ethernet while it has an address and a
        // link, else the Wi-Fi; answers are taken from either.
        #[cfg(not(feature = "usb-eth"))] {
            let eth_ok = eth_ip != 0 && LINK_MBPS.load(Ordering::Relaxed) != 0;
            time.take(now, &mut sockets);
            #[cfg(feature = "wifi")]
            time.take_on(now, &mut wsock, wntp);
            #[cfg(not(feature = "wifi"))]
            time.ask(now, &mut sockets, None, eth_ok, router);
            #[cfg(feature = "wifi")]
            if eth_ok || !crate::roles::policy().role(1).debug() || crate::wifi::ADDRESS.load(Ordering::Relaxed) == 0 {
                time.ask(now, &mut sockets, None, eth_ok, router);
            } else {
                time.ask(now, &mut wsock, Some(wntp), true, wrouter);
            }
        }

        #[cfg(not(any(feature = "wifi", feature = "usb-eth")))]
        {
            civ.step(&mut sockets); #[cfg(feature = "guest-udp")] aux.step_allowed(&mut sockets, &crate::aux705::LINK, crate::roles::policy().role(0).debug());
            rf.step(&mut sockets);
            fp.step(&mut sockets);
            pointer.step(&mut sockets);
            #[cfg(feature = "ft8tap")]
            tap.step(&mut sockets);
            #[cfg(feature = "ohs9700-relay")]
            ohs_relay.step(now, &mut sockets);
        }
        #[cfg(all(feature = "wifi", not(feature = "usb-eth")))]
        {
            pair(&mut civ, &mut sockets, &mut wciv, &mut wsock); #[cfg(feature = "guest-udp")] aux.pair_allowed(&mut sockets, &mut waux, &mut wsock, &crate::aux705::LINK, [crate::roles::policy().role(0).debug(), crate::roles::policy().role(1).debug()]);
            pair(&mut rf, &mut sockets, &mut wrf, &mut wsock);
            pair(&mut fp, &mut sockets, &mut wfp, &mut wsock);
            pair(&mut pointer, &mut sockets, &mut wpointer, &mut wsock);
            #[cfg(feature = "ft8tap")]
            pair(&mut tap, &mut sockets, &mut wtap, &mut wsock);
        }
        #[cfg(all(feature = "usb-eth", feature = "guest-udp", not(feature = "wifi")))]
        aux.step_allowed(&mut sockets, &crate::aux705::LINK, crate::roles::policy().role(0).debug());
        #[cfg(all(feature = "usb-eth", feature = "guest-udp", feature = "wifi"))]
        aux.pair_allowed(&mut sockets, &mut waux, &mut wsock, &crate::aux705::LINK, [crate::roles::policy().role(0).debug(), crate::roles::policy().role(1).debug()]);
        #[cfg(all(feature = "serial7300", not(any(feature = "wifi", feature = "usb-eth"))))]
        usb_civ.step(&mut sockets);
        #[cfg(all(feature = "serial7300", feature = "wifi", not(feature = "usb-eth")))]
        crate::serial7300::Service::arbitrate(&mut [
            (&mut usb_civ, &mut sockets, crate::serial7300::enabled() && crate::roles::policy().role(0).debug()),
            (&mut wusb_civ, &mut wsock, crate::serial7300::enabled() && crate::roles::policy().role(1).debug())],
            &crate::links::USB_CIV);
        #[cfg(all(feature = "serial7300", feature = "usb-eth"))]
        third.serial7300(&mut usb_civ, &mut sockets, #[cfg(feature = "wifi")] (&mut wusb_civ, &mut wsock));
        #[cfg(all(feature = "serial9700", not(any(feature = "wifi", feature = "usb-eth"))))]
        data_civ.step_link(&mut sockets, &crate::links::DATA_CIV, crate::serial7300::data_enabled() && crate::roles::policy().role(0).debug());
        #[cfg(all(feature = "serial9700", feature = "wifi", not(feature = "usb-eth")))]
        crate::serial7300::Service::arbitrate(&mut [
            (&mut data_civ, &mut sockets, crate::serial7300::data_enabled() && crate::roles::policy().role(0).debug()),
            (&mut wdata_civ, &mut wsock, crate::serial7300::data_enabled() && crate::roles::policy().role(1).debug())], &crate::links::DATA_CIV);
        #[cfg(all(feature = "serial9700", feature = "usb-eth"))]
        third.data9700(&mut data_civ, &mut sockets, #[cfg(feature = "wifi")] (&mut wdata_civ, &mut wsock));
        #[cfg(not(any(feature = "wifi", feature = "usb-eth")))]
        audio.step(&mut sockets, (now / 1000) as i64);
        #[cfg(all(feature = "wifi", not(feature = "usb-eth")))]
        pair(&mut audio, &mut sockets, &mut waudio, &mut wsock);
        #[cfg(feature = "usb-eth")]
        third.audio(&mut audio, &mut sockets, #[cfg(feature = "wifi")] (&mut waudio, &mut wsock));
        #[cfg(feature = "usb-eth")] { third.poll(now, serial); #[cfg(feature = "guest-lan")] third.dns(&mut gudp); third.time(&mut time, &mut sockets, eth_ip != 0 && LINK_MBPS.load(Ordering::Relaxed) != 0, router, now, #[cfg(feature = "wifi")] (&mut wsock, wntp, wrouter)); } #[cfg(feature = "guest-udp")] civ705.step(&mut sockets); #[cfg(all(feature = "guest-udp", feature = "wifi"))] wciv705.step(&mut wsock); if now >= next_touch {
            next_touch = now + 10_000;
            #[cfg(feature="pidebug")] card_work!(None,crate::debug::service());
            if let Some((p, n)) = bcm2711::touch::poll() {
                // This is the sole confirmation input: never use POINTER,
                // fpctl or the settings request mailbox for a speaker grant.
                #[cfg(feature="usb-audio")]
                let consumed = crate::usb_speakers::physical_touch(match n {
                    0 => None, 1 => Some((p[0].x,p[0].y)), _ => Some((u16::MAX,u16::MAX)),
                });
                #[cfg(not(feature="usb-audio"))] let consumed = false;
                if !consumed {
                let w = input::share::touch_word(&pointer.word, (n > 0).then(|| (p[0].x, p[0].y)));
                if w != pointer.word {
                    pointer.word = w;
                    input::share::POINTER.publish(&w);
                }
                }
            }
        }
        #[cfg(all(feature = "usb", not(feature = "usb-eth")))]
        card_work!(None, { usb.step(now); usb.publish_boot_device(); });
        #[cfg(feature = "usb-eth")] { third.services(&mut civ, &mut rf, &mut fp, &mut pointer, &mut sockets, #[cfg(feature = "wifi")] (&mut wciv, &mut wrf, &mut wfp, &mut wpointer, &mut wsock)); #[cfg(feature = "ft8tap")] third.tap(&mut tap, &mut sockets, #[cfg(feature = "wifi")] (&mut wtap, &mut wsock)); } // Core 0 looks at the GDB link only when told something changed:
        // bytes in, or a client come or gone.
        #[cfg(feature = "gdb")]
        {
            use crate::links::{GDB, GDB_ATTN};
            #[cfg(not(any(feature = "wifi", feature = "usb-eth")))]
            gdb.step(&mut sockets);
            #[cfg(all(feature = "wifi", not(feature = "usb-eth")))]
            pair(&mut gdb, &mut sockets, &mut wgdb, &mut wsock);
            #[cfg(feature = "usb-eth")] third.gdb(&mut gdb, &mut sockets, #[cfg(feature = "wifi")] (&mut wgdb, &mut wsock)); let seen = (GDB.bytes_in.load(Ordering::Relaxed), GDB.clients.load(Ordering::Relaxed), GDB.is_connected());
            if seen != gdb_seen {
                gdb_seen = seen;
                GDB_ATTN.store(true, Ordering::Release);
            }
        }
        #[cfg(feature = "usb-eth")] { third.commands(&mut ctl, &mut sockets, eth.as_mut(), iface.ipv4_addr().map(|a| (a.octets(), 24, router)), now); #[cfg(feature = "wifi")] third.commands(&mut wctl, &mut wsock, eth.as_mut(), iface.ipv4_addr().map(|a| (a.octets(), 24, router)), now); } if ctl.addr.is_none() || loops == 0 {
            ctl.addr = iface.ipv4_addr().map(|a| {
                let prefix = iface.ip_addrs().first().map_or(24, |c| c.prefix_len());
                (a.octets(), prefix, router)
            });
        }
        // A boot accepted on the control port (either interface's) resets
        // in its ctl.step once the reply has gone: both DMA engines stopped
        // first (module notes), and the Wi-Fi's address left for the next
        // image and its network left, as the Ethernet's is in Ctl::boot.
        #[cfg(not(feature = "wifi"))]
        let resetting = ctl.reset_at.is_some_and(|t| now >= t);
        #[cfg(feature = "wifi")]
        let resetting = ctl.reset_at.or(wctl.reset_at).is_some_and(|t| now >= t);
        #[cfg(feature = "usb-eth")] let resetting = resetting || third.resetting(now); if resetting {
            // Leave Wi-Fi while its transport still runs. Ctl::step then
            // enters the shared owner-core card/DMA reset sequence once.
            #[cfg(feature = "wifi")]
            if let Some(w) = wifi.as_mut() {
                if { #[cfg(feature = "wifi-radio")] { w.radio.request.action == hv_core::wifi_radio::Action::Fallback } #[cfg(not(feature = "wifi-radio"))] { true } } { if let Some(a) = wiface.as_ref().and_then(|i| i.ipv4_addr().map(|a| (a, i.ip_addrs().first().map_or(24, |c| c.prefix_len())))) {
                    let note = ctl::wifi_note(a.0.octets(), a.1, wrouter);
                    unsafe { core::ptr::copy_nonoverlapping(note.as_ptr(), ctl::WIFI_NOTE as *mut u8, note.len()) };
                    hv_core::arch::dc_civac_range(ctl::WIFI_NOTE as u64, note.len() as u64);
                }
                } w.leave();
            }
        }
        #[cfg(not(any(feature = "wifi", feature = "usb-eth")))]
        ctl.step(&mut sockets, now);
        // One control client across both interfaces, as for every port;
        // but a boot under way on either always gets its step, which is
        // where it resets.
        #[cfg(all(feature = "wifi", not(feature = "usb-eth")))]
        {
            if wctl.client && ctl.reset_at.is_none() {
                refuse(&mut sockets, ctl.handle);
            } else {
                ctl.step(&mut sockets, now);
            }
            if ctl.client && wctl.reset_at.is_none() {
                refuse(&mut wsock, wctl.handle);
            } else {
                wctl.step(&mut wsock, now);
            }
        }
        #[cfg(feature = "usb-eth")] { third.control(&mut ctl, &mut sockets, #[cfg(feature = "wifi")] (&mut wctl, &mut wsock), now); }
        if ctl.work.is_some() {
            let reply=card_work!(Some((false,ctl.handle)),ctl.card_work());
            let s=sockets.get_mut::<tcp::Socket>(ctl.handle);
            let _=s.send_slice(&reply);
        }
        #[cfg(feature="wifi")]
        if wctl.work.is_some() {
            let reply=card_work!(Some((true,wctl.handle)),wctl.card_work());
            let s=wsock.get_mut::<tcp::Socket>(wctl.handle);
            let _=s.send_slice(&reply);
        }
 #[cfg(feature = "sd-image")] card_work!(None, service_sd_image()); card_work!(None, crate::links::run_idle()); #[cfg(feature = "rsba1")] if let Some(r) = rsba.as_mut() { r.step(now / 1000, &mut sockets, { #[cfg(feature = "wifi")] { Some(&mut wsock) } #[cfg(not(feature = "wifi"))] { None } }, { #[cfg(feature = "usb-eth")] { Some(&mut third.sockets) } #[cfg(not(feature = "usb-eth"))] { None } }); }   #[cfg(all(feature = "guest-lan", feature = "wifi", not(feature = "usb-eth")))] gudp.step(&mut sockets, Some(&mut wsock), &mut iface, wiface.as_mut()); #[cfg(all(feature = "guest-lan", not(feature = "wifi"), not(feature = "usb-eth")))] gudp.step(&mut sockets, None, &mut iface, None);
        #[cfg(not(feature = "wifi"))]
        let wifi_ip = 0;
        #[cfg(feature = "wifi")]
        let wifi_ip = if crate::roles::policy().role(1).debug() { crate::wifi::ADDRESS.load(Ordering::Relaxed) } else { 0 };
        let pref = preferred(eth_ip, LINK_MBPS.load(Ordering::Relaxed) != 0, wifi_ip);
        #[cfg(feature = "usb-eth")]
        {
            crate::roles::BUILTIN_ADDR.store(eth_ip, Ordering::Relaxed);
            let p = crate::roles::policy();
            let radio = if p.radio_interface() == 1 {
                #[cfg(feature = "wifi")] { crate::wifi::ADDRESS.load(Ordering::Relaxed) }
                #[cfg(not(feature = "wifi"))] { 0 }
            } else if p.radio_interface() == 2 {
                if crate::usbeth3::MBPS.load(Ordering::Relaxed) != 0 { crate::usbeth3::ADDRESS.load(Ordering::Relaxed) } else { 0 }
            } else { pref };
            crate::roles::RADIO_ADDR.store(radio, Ordering::Relaxed);
        }
        if pref != ADDRESS.load(Ordering::Relaxed) {
            ADDRESS.store(pref, Ordering::Relaxed);
        }
        crate::progress::network(micros());
        loops += 1;
        if now >= second {
            LOOPS_PER_S.store(loops, Ordering::Relaxed);
            loops = 0;
            second = now + 1_000_000;
        }
    }
}


// ---------------------------------------------------------------------
// The Pi's own SD card (cardinstall.rs): EMMC2 under zboot's slot code,
// the control port's `install` and `card`, and the trial watch. Here
// rather than in core3.rs because only this host has it, and so that not
// one line of the Zero's code moves.

use crate::cardinstall::{self, Health, Step};
use crate::radios;
use bcm2711::emmc2::{self, Emmc2};
use core::sync::atomic::{AtomicU8, AtomicU64};
use zboot_slots::{HANDOFF, HANDOFF_LEN, Handoff, Source};

/// Where an image for the card arrives, and a file read from it waits to
/// go (memmap.rs says why not BOOT_STAGING); and the longest either may
/// be: what zboot takes, which is what fits.
const CARD_STAGING: usize = bcm2711::memmap::INSTALL_STAGING.start;
const CARD_MAX: usize = zboot_slots::MAX_LEN;
const _: () = assert!(CARD_MAX <= bcm2711::memmap::INSTALL_STAGING.end - CARD_STAGING);

impl emmc2::Bus for Mmio {
    fn read(&self, addr: usize) -> u32 {
        unsafe { core::ptr::read_volatile(addr as *const u32) }
    }
    fn write(&self, addr: usize, value: u32) {
        unsafe { core::ptr::write_volatile(addr as *mut u32, value) }
    }
}

impl emmc2::Clock for Ticks {
    fn micros(&self) -> u64 {
        // A clock read must not poll TCP/USB/Wi-Fi inside a PIO command.
        // Dev services transport only between completed SD commands.
        micros()
    }
}

/// The card is retained after driver errors for reset preparation, then
/// reidentified on next use. The device write lock survives that. Core 3 only.
struct Card {
    host: Emmc2<'static, Mmio, Ticks>,
    card: emmc2::Card,
}
static mut CARD: Option<Card> = None;
static mut SAFE_CARD: Option<fatfs::card::Card<Dev>> = None;
static CARD_FAILED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

fn check_card_error(){
    if let Some(c)=unsafe{(&mut *(&raw mut SAFE_CARD)).as_mut()}{
        if c.locked()&&!c.checked_after_error(){c.mark_checked_after_error();let _=crate::cardcheck::command(c);}
    }
}

/// The firmware's EMMC2 clock (mailbox clock id 0xC), as zboot and
/// the sibling kernel's kernel ask for it; 0 if it does not say, and the driver
/// then reads the controller's capabilities.
fn emmc2_clock() -> u32 {
    match bcm2711::mbox::call(0x0003_0002, [0xC, 0, 0]) {
        Some([0xC, hz]) => hz,
        _ => 0,
    }
}

/// The whole card as `fatfs` sees it, from sector 0.
struct Dev;

/// The card, identified if it was not.
///
/// As a trait object: the FAT, exFAT and zboot code is generic over its
/// device, and with the USB stick and the radio's RAM card (usb3.rs) as
/// devices too, each type got its own copy of all of it - the picker's
/// code grew 4 KB past the 1 MB before the payload. One device type, `dyn
/// BlockDevice`, for all three keeps one copy; a sector read costs one
/// indirect call more.
pub(crate) fn card() -> Result<&'static mut dyn fatfs::BlockDevice, &'static str> {
    crate::netboot::local_card(crate::netboot::ENABLED, card_inner)
}
fn card_inner() -> Result<&'static mut dyn fatfs::BlockDevice, &'static str> {
    if zboot_slots::policy::current().is_some_and(|p|p.medium==zboot_slots::policy::USB) {
        #[cfg(feature="usb")] {return crate::usb3::boot_card();}
        #[cfg(not(feature="usb"))] {return Err("USB boot requires the usb feature; SD writes refused");}
    }
    let safe = unsafe { &mut *(&raw mut SAFE_CARD) };
    if let Some(s) = safe {
        if s.locked() && !s.checked_after_error() { s.mark_checked_after_error();let _=crate::cardcheck::command(&mut *s); }
        return Ok(s);
    }
    if CARD_FAILED.load(Ordering::Relaxed) { return Err("card writes disabled until reboot; card initialization/recovery failed"); }
    let c = unsafe { &mut *(&raw mut CARD) };
    if c.is_none() {
        let hz = emmc2_clock();
        let failed=|e| {CARD_FAILED.store(true,Ordering::Relaxed);print_line(format_args!("card: initialization: {e}; writes disabled until reboot"));"card initialization failed; writes disabled until reboot"};
        let (mut host, info) = Emmc2::new(&MMIO, &TICKS, emmc2::EMMC2, hz).map_err(failed)?;
        let card = host.identify().map_err(failed)?;
        print_line(format_args!(
            "card: emmc2 card {} {} MB, base clock {} MHz ({}), data clock {} kHz",
            core::str::from_utf8(&card.name).unwrap_or("?"),
            card.sectors / 2048,
            info.base_hz / 1_000_000,
            if hz != 0 { "firmware" } else { "not from the firmware" },
            host.data_hz() / 1000
        ));
        *c = Some(Card { host, card });
    }
    // SD remains dormant: inspect it read-only, never replay or repair it.
    let opened=crate::cardcheck::open(Dev,false);
    match opened {
        Ok(s) => { *safe = Some(s); Ok(safe.as_mut().unwrap()) },
        Err(e) => { CARD_FAILED.store(true, Ordering::Relaxed); Err(e.describe()) },
    }
}

/// At most 128 sectors (64 KB) a command, as zboot and the sibling
/// kernel's own kernel move them.
const RUN: usize = 128 * emmc2::SECTOR;

impl fatfs::BlockDevice for Dev {
    fn sectors(&self) -> u64 {
        unsafe { (*(&raw const CARD)).as_ref().map_or(0, |c| c.card.sectors) }
    }
    fn read(&mut self, lba: u64, buf: &mut [u8]) -> fatfs::Result<()> {
        let c = unsafe { &mut *(&raw mut CARD) };
        let Some(s) = c.as_mut() else { return Err(fatfs::Error::Io) };
        for (k, chunk) in buf.chunks_mut(RUN).enumerate() {
            crate::card_io::service();
            if let Err(e) = s.host.read_sectors(&s.card, lba + (k * RUN / emmc2::SECTOR) as u64, chunk) {
                print_line(format_args!("card: reading sector {} ({} blocks): {e}; {:?}; writes locked until reboot", lba + (k * RUN / emmc2::SECTOR) as u64, chunk.len() / emmc2::SECTOR, s.host.last_error()));
                CARD_FAILED.store(true, Ordering::Relaxed);
                return Err(fatfs::Error::Io);
            }
            crate::progress::storage(micros());
        }
        Ok(())
    }
    fn write(&mut self, lba: u64, buf: &[u8]) -> fatfs::Result<()> {
        if crate::netboot::ENABLED { return Err(fatfs::Error::ReadOnly); }
        if CARD_FAILED.load(Ordering::Relaxed) { return Err(fatfs::Error::WriteLocked); }
        let c = unsafe { &mut *(&raw mut CARD) };
        let Some(s) = c.as_mut() else { return Err(fatfs::Error::Io) };
        for (k, chunk) in buf.chunks(RUN).enumerate() {
            crate::card_io::service();
            if let Err(e) = s.host.write_sectors(&s.card, lba + (k * RUN / emmc2::SECTOR) as u64, chunk) {
                print_line(format_args!("card: writing sector {} ({} blocks): {e}; {:?}; writes locked until reboot", lba + (k * RUN / emmc2::SECTOR) as u64, chunk.len() / emmc2::SECTOR, s.host.last_error()));
                CARD_FAILED.store(true, Ordering::Relaxed);
                return Err(fatfs::Error::Io);
            }
            crate::progress::storage(micros());
        }
        Ok(())
    }
}

fn log_card_memory() {
    let (live, free, largest) = crate::arena::availability();
    print_line(format_args!("card: install heap live={live} free={free} largest={largest}"));
    #[cfg(feature = "wifi")]
    {
        let (live, free, largest) = crate::heap::availability();
        print_line(format_args!("card: network heap live={live} free={free} largest={largest}"));
    }
}

/// How zboot started this image (its record at 0x70020, read once at the
/// network core's start), and where the trial stands, for `card status`.
static BOOT: AtomicU8 = AtomicU8::new(0);
static SEQUENCE: AtomicU64 = AtomicU64::new(0);
static TRIAL: AtomicU8 = AtomicU8::new(TRIAL_NONE);
const TRIAL_NONE: u8 = 0;
const TRIAL_WATCHING: u8 = 1;
const TRIAL_CONFIRMED: u8 = 2;
const TRIAL_SETTLED: u8 = 3;
const TRIAL_FAILED: u8 = 4;
const TRIAL_GAVE_UP: u8 = 5;

fn handoff() -> Option<Handoff> {
    match BOOT.load(Ordering::Relaxed) {
        0 => None,
        b => Some(Handoff {
            source: match b {
                1 => Source::Serial,
                2 => Source::Card,
                3 => Source::Trial,
                5 => Source::Recovery,
                _ => Source::Network,
            },
            sequence: SEQUENCE.load(Ordering::Relaxed),
        }),
    }
}

/// The generic counter's ticks (core 0's `now()`) in microseconds.
fn counter_us(t: u64) -> u64 {
    let f: u64;
    // nomem: fixed counter frequency is independent of memory.
    unsafe { core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f, options(nomem, nostack)) };
    t / f * 1_000_000 + t % f * 1_000_000 / f
}

/// The trial, seen through from the network core: once a second, whether
/// this boot may confirm yet (cardinstall::judge).
struct TrialWatch {
    started: u64,
    next: u64,
    waiting_for: &'static str,
    failures: u32,
}

impl TrialWatch {
    /// Read zboot's record and say how this image was booted.
    fn start() -> TrialWatch {
        hv_core::arch::dc_civac_range(HANDOFF as u64, HANDOFF_LEN as u64);
        let mut b = [0u8; HANDOFF_LEN];
        for (i, x) in b.iter_mut().enumerate() {
            *x = unsafe { ((HANDOFF + i) as *const u8).read_volatile() };
        }
        let h = Handoff::decode(&b);
        if let Some(h) = h {
            BOOT.store(
                match h.source {
                    Source::Serial => 1,
                    Source::Card => 2,
                    Source::Trial => 3,
                    Source::Recovery => 5,
                    _ => 4,
                },
                Ordering::Relaxed,
            );
            SEQUENCE.store(h.sequence, Ordering::Relaxed);
        }
        match h.map(|h| h.source) {
            Some(Source::Trial) => {
                TRIAL.store(TRIAL_WATCHING, Ordering::Relaxed);
                print_line(format_args!(
                    "card: zboot booted this image from the card on trial (sequence {}); it confirms once the radio has run {} s with core 0 ticking and the network up, or resets for zboot to roll it back after {} s",
                    h.unwrap().sequence,
                    cardinstall::CONFIRM_AFTER_S,
                    cardinstall::GIVE_UP_S
                ));
            }
            Some(Source::Card) => print_line(format_args!("card: zboot booted this image from the card (its confirmed program)")),
            Some(Source::Network) | Some(Source::Serial) => {
                print_line(format_args!("card: zboot booted this image from RAM ({}): not the card's program, nothing to confirm", cardinstall::boot_word(h)))
            }
            _ => print_line(format_args!("card: no record from zboot at {HANDOFF:#x}: not booted by zboot, nothing to confirm")),
        }
        TrialWatch { started: micros(), next: 0, waiting_for: "", failures: 0 }
    }

    /// Once a second while on trial. True: give the board back to zboot.
    fn step(&mut self, now: u64) -> bool {
        if now < self.next || TRIAL.load(Ordering::Relaxed) != TRIAL_WATCHING {
            return false;
        }
        self.next = now + 1_000_000;
        let at = |t: u64| (t != 0).then(|| counter_us(t));
        let h = Health {
            now_us: now,
            main_since_us: {
                #[cfg(feature="self-update")] if !crate::update::client::BANK_OK.load(Ordering::Acquire) {None} else {at(crate::links::MAIN_AT.load(Ordering::Relaxed))}
                #[cfg(not(feature="self-update"))] at(crate::links::MAIN_AT.load(Ordering::Relaxed))
            },
            last_tick_us: at(crate::links::TICK_AT.load(Ordering::Relaxed)),
            address: { #[cfg(feature = "stick-install")] { crate::stickinstall::trial_address(ADDRESS.load(Ordering::Relaxed) != 0) } #[cfg(not(feature = "stick-install"))] { ADDRESS.load(Ordering::Relaxed) != 0 } },
        };
        match cardinstall::judge(&h, self.started) {
            Step::Wait(why) => {
                if why != self.waiting_for {
                    self.waiting_for = why;
                    print_line(format_args!("card: trial: not confirming yet: {why}"));
                }
                false
            }
            Step::Confirm => {
                let t0 = micros();
                let sequence = SEQUENCE.load(Ordering::Relaxed);
                let secs = (now - self.started) / 1_000_000;
                match card().and_then(|d| cardinstall::confirm(d, sequence)) {
                    Ok(true) => {
                        TRIAL.store(TRIAL_CONFIRMED, Ordering::Relaxed);
                        let a = ADDRESS.load(Ordering::Relaxed).to_be_bytes();
                        print_line(format_args!(
                            "card: trial confirmed {secs} s after the network core started (address {}.{}.{}.{}; {} ms on the card): this image stays on the card",
                            a[0], a[1], a[2], a[3], (micros() - t0) / 1000
                        ));
                    }
                    Ok(false) => {
                        TRIAL.store(TRIAL_SETTLED, Ordering::Relaxed);
                        print_line(format_args!("card: trial already settled (a newer install, or confirmed): nothing to confirm"));
                    }
                    Err(e) => {
                        self.failures += 1;
                        if self.failures >= 3 {
                            TRIAL.store(TRIAL_FAILED, Ordering::Relaxed);
                            print_line(format_args!("card: NOT confirming the trial: {e}, three times; the next boot puts the previous program back"));
                        } else {
                            print_line(format_args!("card: confirming the trial: {e}; trying again in 10 s"));
                            self.next = now + 10_000_000;
                        }
                    }
                }
                false
            }
            Step::GiveUp(why) => {
                TRIAL.store(TRIAL_GAVE_UP, Ordering::Relaxed);
                print_line(format_args!(
                    "card: trial not healthy after {} s ({why}): resetting so that zboot puts the previous program back",
                    cardinstall::GIVE_UP_S
                ));
                true
            }
        }
    }
}

impl Ctl {
    /// `install` and `card` (ctl.rs): the Pi's own card. `tag` is the run's.
    pub(super) fn card(&mut self, s: &mut impl Reply, c: ctl::Cmd, tag: &[u8]) {
        match c {
            ctl::Cmd::Install { len, crc, tag: want } => {
                if want != tag {
                    self.state = CtlState::Drain { left: len };
                    return Self::reply(s, format_args!("err the run up is not the one named\n"));
                }
                if len == 0 || len > CARD_MAX {
                    self.state = CtlState::Drain { left: len };
                    return Self::reply(s, format_args!("err an image for the card is 1 to {CARD_MAX} bytes\n"));
                }
                print_line(format_args!("ctl: receiving an image for the card, {len} bytes"));
                self.state = CtlState::In { what: Dest::Install, at: CARD_STAGING, upload: crate::ctl_stream::Upload::new(len, crc) };
            }
            ctl::Cmd::CardStatus => {
                let trial = match TRIAL.load(Ordering::Relaxed) {
                    TRIAL_WATCHING => "watching",
                    TRIAL_CONFIRMED => "confirmed",
                    TRIAL_SETTLED => "settled",
                    TRIAL_FAILED => "failed",
                    TRIAL_GAVE_UP => "gave-up",
                    _ => "none",
                };
                let mut b = Buf { b: [0; 512], n: 0 };
                let h = handoff();
                let _ = core::fmt::write(
                    &mut b,
                    format_args!("ok boot={} medium={} sequence={} trial={trial} ", cardinstall::boot_word(h),
                        match zboot_slots::policy::current().map(|p|p.medium){Some(1)=>"sd",Some(2)=>"network",Some(4)=>"usb",_=>"unknown"},h.map_or(0, |h| h.sequence)),
                );
                let r = card().and_then(cardinstall::state);
                let _ = match r {
                    Ok(st) => cardinstall::state_words(st, &mut b),
                    Err(e) => core::fmt::write(&mut b, format_args!("state=unread:{}", e.replace(' ', "_"))),
                };
                let _ = core::fmt::write(&mut b, format_args!("\n"));
                let _ = s.send_slice(&b.b[..b.n]);
            }
            ctl::Cmd::CardList { dir } => {
                let r = core::str::from_utf8(dir).map_err(|_| "not a name").and_then(|d| card().and_then(|c| cardinstall::listing(c, d)));
                self.card_bytes(s, r)
            }
            ctl::Cmd::CardGet { name } => {
                let r = core::str::from_utf8(name).map_err(|_| "not a name").and_then(|n| card().and_then(|d| cardinstall::file(d, n)));
                self.card_bytes(s, r)
            }
            ctl::Cmd::Put { path, len, crc, tag: want } => {
                let target = match core::str::from_utf8(path).map_err(|_| "not a name").and_then(crate::upload::Target::parse) {
                    Ok(target) => target,
                    Err(e) => {
                        self.state = CtlState::Drain { left: len };
                        return Self::reply(s, format_args!("err {e}\n"));
                    }
                };
                if want != tag {
                    self.state = CtlState::Drain { left: len };
                    return Self::reply(s, format_args!("err the run up is not the one named\n"));
                }
                let mut radio = [0; 64];
                let n = ctl::RADIO.get(&mut radio);
                if let Err(e) = target.check(len, &radio[..n]) {
                    self.state = CtlState::Drain { left: len };
                    return Self::reply(s, format_args!("err {e}\n"));
                }
                self.put_stream(s, target, len, crc);
            }

            ctl::Cmd::CardRemove { path } => {
                let r = core::str::from_utf8(path).map_err(|_| "not a name").and_then(radios::parse_path);
                match r.and_then(|f| card().and_then(|d| radios::remove(d, f))) {
                    Ok(()) => {
                        print_line(format_args!("card: removed {}", core::str::from_utf8(path).unwrap_or("?")));
                        publish_radios();
                        Self::reply(s, format_args!("ok removed\n"))
                    }
                    Err(e) => Self::reply(s, format_args!("err {e}\n")),
                }
            }
            _ => {}
        }
    }

    /// Send what a card read gave, through CARD_STAGING (the heap is empty
    /// again before the bytes go, and the reply streams from RAM).
    fn card_bytes(&mut self, s: &mut impl Reply, r: Result<alloc::vec::Vec<u8>, &'static str>) {
        match r {
            Ok(b) if b.len() <= CARD_MAX => {
                unsafe { core::ptr::copy_nonoverlapping(b.as_ptr(), CARD_STAGING as *mut u8, b.len()) };
                let crc = hv_core::crc32::update(0, &b);
                Self::reply(s, format_args!("ok {} {crc:08x}\n", b.len()));
                self.state = CtlState::Out { at: CARD_STAGING, left: b.len() };
            }
            Ok(b) => Self::reply(s, format_args!("err {} bytes is more than the control port stages ({CARD_MAX})\n", b.len())),
            Err(e) => Self::reply(s, format_args!("err {e}\n")),
        }
    }

    /// The image is at CARD_STAGING and its CRC checked: to the card as
    /// zboot's next trial, the reply, and a reset into it once the reply
    /// has gone.
    pub(super) fn install(&mut self, s: &mut impl Reply, len: usize, crc: u32) {
        let program = unsafe { core::slice::from_raw_parts(CARD_STAGING as *const u8, len) };
        print_line(format_args!("card: installing {len} bytes, CRC {crc:08x}, through zboot's slot code"));
        let t0 = micros();
        match card().and_then(|d| cardinstall::install(d, program)) {
            Ok(i) => {
                if !i.changed {
                    Self::reply(s,format_args!("ok unchanged {}:{:08x}; confirmed picker and distinct rollback retained\n",i.image.len,i.image.crc));return;
                }
                print_line(format_args!(
                    "card: installed {} bytes crc {:08x}, read back OK, in {} ms (heap {} KB); previous {} bytes crc {:08x}; state sequence {}, trial on the next boot",
                    i.image.len,
                    i.image.crc,
                    (micros() - t0) / 1000,
                    crate::arena::used() / 1024,
                    i.previous.len,
                    i.previous.crc,
                    i.sequence
                ));
                if let Some(a) = self.addr {
                    let note = ctl::net_note(a.0, a.1, a.2);
                    unsafe { core::ptr::copy_nonoverlapping(note.as_ptr(), ctl::NET_NOTE as *mut u8, note.len()) };
                    hv_core::arch::dc_civac_range(ctl::NET_NOTE as u64, note.len() as u64);
                }
                Self::reply(
                    s,
                    format_args!(
                        "ok installed {}:{:08x} previous {}:{:08x} sequence {}; resetting into the trial\n",
                        i.image.len, i.image.crc, i.previous.len, i.previous.crc, i.sequence
                    ),
                );
                self.reset_at = Some(micros() + 300_000);
            }
            Err(e) => {
                print_line(format_args!("card: install failed after {} ms: {e}", (micros() - t0) / 1000));
                log_card_memory();
                // Each file goes to fresh clusters before the old ones are
                // freed, so an install needs room for the new program and,
                // when the old one is kept, for .old beside it.
                if let Ok((total, free)) = card().and_then(|d| {let mut v=fatfs::Volume::open_data(d).map_err(fatfs::Error::describe)?;Ok::<_,&'static str>((v.size(),v.free().map_err(fatfs::Error::describe)?))}) {
                    print_line(format_args!("card: the boot partition has {free} bytes free of {total}"));
                }
                Self::reply(s, format_args!("err {e}\n"));
            }
        }
    }
}

impl Ctl {
    pub(super) fn defer(&mut self, line: &[u8]) {
        self.work = Some(CardWork::Command(line.to_vec()));
        self.state = CtlState::CardWork;
    }

    /// Called with no live socket references, inside the card I/O scope.
    fn card_work(&mut self) -> alloc::vec::Vec<u8> {
        let Some(work) = self.work.take() else { return alloc::vec::Vec::new() };
        self.state = CtlState::Line;
        let mut out = alloc::vec::Vec::new();
        match work {
            CardWork::Install { len, crc } => self.install(&mut out, len, crc),
            CardWork::Login => {
                let result = self.login.take().ok_or("login abandoned").and_then(|r| login_save(&r));
                match result { Ok(()) => Self::reply(&mut out, format_args!("ok rsba1 login saved\n")), Err(e) => Self::reply(&mut out, format_args!("err {e}\n")) }
            }
            CardWork::Command(mut line) => {
                let mut tag = [0;64]; let n = ctl::TAG.get(&mut tag);
                match ctl::parse(&line) {
                    Ok(ctl::Cmd::Host(cmd)) => out.extend_from_slice(host_command(cmd, micros()/1000, &mut self.auth).as_bytes()),
                    #[cfg(feature="wifi")]
                    Ok(ctl::Cmd::Wifi(cmd)) => {
                        let len = match cmd { ctl::WifiCmd::Add { len } | ctl::WifiCmd::ApKey { len } => len, _ => 0 };
                        out.extend_from_slice(wifi_command(cmd, &self.wifi_body[..len]).as_bytes());
                        self.wifi_body.fill(0);
                    }
                    #[cfg(feature="usb-eth")]
                    Ok(ctl::Cmd::Net(cmd)) => self.net_command(&mut out,cmd),
                    Ok(ctl::Cmd::Deck { turn, light }) => {
                        let r = if turn.is_some() || light.is_some() {
                            card().and_then(|d| crate::settings::modify_on(d, |cfg| { if let Some(t)=turn { cfg.deck_turn=t; } if let Some(l)=light { cfg.deck_light=l; } Ok(()) }))
                        } else { Ok(()) };
                        match r {
                            Ok(()) => {
                                if let Some(t)=turn {ctl::DECK_TURN.store((t/90) as u8,Ordering::Relaxed);}
                                if let Some(l)=light {ctl::DECK_LIGHT.store(l,Ordering::Relaxed);}
                                let mut st=[0;64];let n=ctl::DECK_STATE.get(&mut st);
                                let state=if n==0 {"none"} else {core::str::from_utf8(&st[..n]).unwrap_or("?")};
                                Self::reply(&mut out,format_args!("ok deck={state} turn={} light={}\n",ctl::DECK_TURN.load(Ordering::Relaxed) as u32*90,ctl::DECK_LIGHT.load(Ordering::Relaxed)));
                            }
                            Err(e) => Self::reply(&mut out,format_args!("err {e}\n")),
                        }
                    }
                    Ok(cmd) => self.card(&mut out, cmd, &tag[..n]),
                    Err(e) => Self::reply(&mut out, format_args!("err {e}\n")),
                }
                line.fill(0);
            }
        }
        if crate::settings::RESTART.load(Ordering::Acquire) { self.reset_at=Some(micros()+300_000); }
        out
    }

    fn put_stream(&mut self, s: &mut impl Reply, target: crate::upload::Target<'_>, len: usize, crc: u32) {
        let staging=unsafe {core::slice::from_raw_parts_mut(CARD_STAGING as *mut u8,len)};
        let (received,result)=match card() {
            Ok(dev)=>crate::upload::put_target(dev,target,len,crc,staging,micros),
            Err(e)=>(0,Err(e)),
        };
        match result {
            Ok(()) => {
                if matches!(target, crate::upload::Target::Image(_)) { publish_radios(); }
                Self::reply(s,format_args!("ok put {} {len} {crc:08x}\n",target.path()));
            }
            Err(e) => {
                print_line(format_args!("card: put {} failed at {received}/{len}: {e}",target.path()));
                log_card_memory();
                Self::reply(s,format_args!("err {e}\n"));
                // A rejected/failed body is never reinterpreted as commands.
                self.state=CtlState::Drain {left:len-received};
            }
        }
    }
}

/// Which of the picker's radios have images on the card, for core 0
/// (radios::ON_CARD); read once at start and after every put or rm.
fn publish_radios() {
    let r = card().and_then(radios::list);
    match r {
        Ok(list) => {
            let mut mask = radios::LISTED;
            for (name, size) in &list {
                if let Some(i) = input::tiles::find(name) {
                    mask |= 1 << i;
                }
                print_line(format_args!("card: radio {name} on the card, {size} bytes"));
            }
            if list.is_empty() {
                print_line(format_args!("card: no radios on the card yet (tools/net_radios.py puts them there)"));
            }
            radios::ON_CARD.store(mask, Ordering::Release);
        }
        Err(e) => {
            print_line(format_args!("card: the radios folder: {e}"));
            radios::ON_CARD.store(radios::LISTED | radios::UNREADABLE, Ordering::Release);
        }
    }
}

/// The picker's firmware page: each radio's saved flash and the one
/// Undo would put back (radios::flash_slots).
fn publish_flash() {
    let mut f = radios::FlashSlots { listed: true, cur: [None; 4], prev: [None; 4] };
    for (i, r) in input::tiles::RADIOS.iter().enumerate().filter(|(_, r)| r.ported) {
        match card().and_then(|d| radios::flash_state(d, &radios::save_name(r.name))) {
            Ok((c, p)) => {
                f.cur[i] = c;
                f.prev[i] = p;
            }
            Err(e) => print_line(format_args!("card: {}'s saved flash: {e}", r.label)),
        }
    }
    radios::publish_flash(&f);
}

/// Once a loop pass: the picker's requests (radios.rs's statics). True:
/// reset now, the mailbox written if a radio is to start.
fn picker_step() -> bool {
    if crate::netboot::ENABLED {
        if radios::FLASH_INFO_WANTED.swap(false, Ordering::AcqRel) {
            radios::publish_flash(&radios::FlashSlots { listed: true, cur: [None; 4], prev: [None; 4] });
        }
        if radios::take_job(radios::JOB_UNDO).is_some() { radios::job_done(format_args!("{}", crate::netboot::READ_ONLY)); }
        return radios::RESET.swap(false, Ordering::AcqRel);
    }
    if radios::LIST_WANTED.swap(false, Ordering::AcqRel) {
        publish_radios();
    }
    if radios::FLASH_INFO_WANTED.swap(false, Ordering::AcqRel) {
        publish_flash();
    }
    if let Some((i, _)) = radios::take_job(radios::JOB_UNDO) {
        if let Some(r) = input::tiles::RADIOS.get(i) {
            let name = radios::save_name(r.name);
            match card().and_then(|d| radios::undo_flash(d, &name)) {
                Ok(u) => {
                    let what = match u {
                        radios::Undone::Previous => "the flash it had before",
                        radios::Undone::ImageFlash => "its image's flash",
                    };
                    print_line(format_args!("card: undo: {} starts on {what} again ({})", r.label, radios::flash_path(&name)));
                    radios::job_done(format_args!("Undone: the {} starts on {what}", r.label));
                }
                Err(e) => {
                    print_line(format_args!("card: undo for {}: {e}", r.label));
                    radios::job_done(format_args!("Not undone: {e}"));
                }
            }
            publish_flash();
        }
    }
    if radios::RESET.swap(false, Ordering::AcqRel) {
        print_line(format_args!("card: back to the picker: resetting into the card's program"));
        return true;
    }
    let want = radios::LAUNCH.swap(0, Ordering::AcqRel);
    if want == 0 {
        return false;
    }
    let Some(r) = input::tiles::RADIOS.get(want as usize - 1) else { return false };
    let result = launch(r.name);
    crate::pick::CONTROL.launched(result);
    match result {
        Ok(()) => true,
        Err(e) => {
            print_line(format_args!("card: {} not started: {e}", r.name));
            radios::set_failure(e);
            false
        }
    }
}

/// Start a radio from the card: settle a trial first (choosing a radio is
/// proof enough that the picker works, and a radio's run is a RAM boot,
/// after which zboot would roll back a trial left unconfirmed), then the
/// image and its records to BOOT_STAGING and zboot's mailbox.
fn launch(name: &str) -> Result<(), &'static str> {
    #[cfg(feature="self-update")] {
        if crate::update::client::BUSY.load(Ordering::Acquire) {return Err("update in progress");}
        if crate::update_identity::RELEASE!=0 {card().and_then(|d|crate::update::validate_bank(d,crate::update_identity::RELEASE,crate::update_identity::GENERATION,&crate::update_identity::KEY))?;}
    }
    if TRIAL.load(Ordering::Relaxed) == TRIAL_WATCHING {
        let sequence = SEQUENCE.load(Ordering::Relaxed);
        match card().and_then(|d| cardinstall::confirm(d, sequence)) {
            Ok(c) => {
                TRIAL.store(if c { TRIAL_CONFIRMED } else { TRIAL_SETTLED }, Ordering::Relaxed);
                print_line(format_args!("card: trial confirmed by the first radio chosen: this picker stays on the card"));
            }
            Err(e) => {
                print_line(format_args!("card: confirming the trial before starting a radio: {e}"));
                return Err("the picker could not confirm itself on the card");
            }
        }
    }
    let stage = bcm2711::memmap::BOOT_STAGING;
    let out = unsafe { core::slice::from_raw_parts_mut(stage.start as *mut u8, stage.end - stage.start) };
    let t0 = micros();
    let fs = bcm2711::memmap::FLASH_STAGING;
    let flash_out = unsafe { core::slice::from_raw_parts_mut(fs.start as *mut u8, fs.end - fs.start) };

    let st = card().and_then(|d| radios::stage(d, name, out, flash_out, fs.start))?;
    let last=input::tiles::find(name).ok_or("invalid radio")? as u8;if let Err(e)=card().and_then(|d|crate::settings::modify_on(d,|host|{host.last=last;Ok(())})){print_line(format_args!("settings: last-used radio was not saved: {e}"));}
    if let Some(f) = st.flash {
        // The reset keeps RAM, but not what is still in this core's cache.
        hv_core::arch::dc_civac_range(fs.start as u64, f.size as u64);
        print_line(format_args!("card: {name} starts on its saved flash ({}, crc {:08x}), not its image's", f.source(), f.crc));
    } else if st.bad_flash {
        print_line(format_args!("card: {name}'s saved flash is damaged: it starts on its image's flash"));
    }
    let image = &out[..st.len];
    let crc = hv_core::crc32::update(0, image);
    let m = cardstore::handoff::Mailbox { image: stage.start as u64, len: st.len as u32, crc };
    m.check()?;
    hv_core::arch::dc_civac_range(stage.start as u64, st.len as u64);
    let mb = cardstore::handoff::MAILBOX;
    unsafe { core::ptr::copy_nonoverlapping(m.encode().as_ptr(), mb as *mut u8, cardstore::handoff::MAILBOX_LEN) };
    hv_core::arch::dc_civac_range(mb as u64, cardstore::handoff::MAILBOX_LEN as u64);
    hv_core::arch::dsb_sy();
    print_line(format_args!(
        "card: starting {name}: image {} bytes, EEPROM {}, {} bytes with records, crc {crc:08x}, read in {} ms; through zboot's mailbox",
        st.image_len,
        match (st.eeprom, st.bad_save) {
            (Some(_), _) => "from its last save",
            (None, true) => "from the image (its save on the card is damaged)",
            (None, false) => "from the image (no save yet)",
        },
        st.len,
        (micros() - t0) / 1000
    ));
    Ok(())
}

/// A radio started by the picker saves its EEPROM (hv's picked.rs): from
/// core 3's idle hook only, as every card operation here is core 3's.
/// The time it took, in microseconds.
pub fn save_eeprom(name: &str, eeprom: &[u8]) -> Result<u64, &'static str> {
    let t0 = micros();
    card().and_then(|d| radios::save(d, name, eeprom))?;
    Ok(micros() - t0)
}

/// A radio's flash saved to the card (radios.rs `save_flash`): after its
/// own updater changed it (hv's picked.rs) or a raw image from the USB
/// stick (usb3.rs). Core 3's alone, as every card operation is. The time
/// it took, in microseconds.
pub fn save_flash(name: &str, flash: &[u8], source: &str, unix: i64) -> Result<u64, &'static str> {
    let t0 = micros();
    card().and_then(|d| radios::save_flash(d, name, flash, source, unix))?;
    Ok(micros() - t0)
}

/// The picker's Undo (radios.rs `undo_flash`).
pub fn undo_flash(name: &str) -> Result<radios::Undone, &'static str> {
    card().and_then(|d| radios::undo_flash(d, name))
}

/// A radio's saved flashes, for the picker.
pub fn flash_state(name: &str) -> Result<(Option<radios::FlashInfo>, Option<radios::FlashInfo>), &'static str> {
    card().and_then(|d| radios::flash_state(d, name))
}

/// Give the board back to zboot: both DMA engines stopped, as a `boot`
/// does, then the watchdog.
pub(super) fn reset_to_zboot() -> ! {
    genet::quiesce(&MMIO, genet::BASE);
    #[cfg(feature = "usb")]
    crate::usb3::quiesce();
    // Stop further watchdog feeds while the owner core drains the card.
    crate::progress::failed();
    if let Some(c) = unsafe { (&mut *(&raw mut CARD)).as_mut() } {
        if let Err(e) = c.host.prepare_reset(&c.card) {
            print_line(format_args!("card: reset preparation: {e}; {:?}", c.host.last_error()));
        }
    }
    bcm2711::uart::flush();
    bcm2711::watchdog::reset()
}

/// A service with a socket on each interface (the `wifi` feature).
#[cfg(any(feature = "wifi", feature = "usb-eth"))]
trait Port {
    fn busy(&self) -> bool;
    fn handle(&self) -> smoltcp::iface::SocketHandle;
    fn run(&mut self, sockets: &mut SocketSet);
}

#[cfg(any(feature = "wifi", feature = "usb-eth"))]
impl<const IN: usize, const OUT: usize> Port for Service<IN, OUT> {
    fn busy(&self) -> bool {
        self.client
    }
    fn handle(&self) -> smoltcp::iface::SocketHandle {
        self.handle
    }
    fn run(&mut self, sockets: &mut SocketSet) {
        self.step(sockets)
    }
}

#[cfg(any(feature = "wifi", feature = "usb-eth"))]
impl Port for PointerService {
    fn busy(&self) -> bool {
        self.client
    }
    fn handle(&self) -> smoltcp::iface::SocketHandle {
        self.handle
    }
    fn run(&mut self, sockets: &mut SocketSet) {
        self.step(sockets)
    }
}

#[cfg(all(any(feature = "wifi", feature = "usb-eth"), feature = "ft8tap"))]
impl Port for TapService {
    fn busy(&self) -> bool {
        self.client
    }
    fn handle(&self) -> smoltcp::iface::SocketHandle {
        self.handle
    }
    fn run(&mut self, sockets: &mut SocketSet) {
        self.step(sockets)
    }
}

#[cfg(any(feature = "wifi", feature = "usb-eth"))]
impl Port for AudioService {
    fn busy(&self) -> bool { self.client }
    fn handle(&self) -> smoltcp::iface::SocketHandle { self.handle }
    fn run(&mut self, sockets: &mut SocketSet) { self.step(sockets, (micros() / 1000) as i64); }
}

/// One service's two sockets, Ethernet's `e` and Wi-Fi's `w`, kept to one
/// client between them, as every port has one client: while either has a
/// client the other's socket is closed, so a second client is refused
/// (RST) whichever interface it tries. The idle side is not stepped at
/// all - a service with no client drains its ring as a bus with nobody on
/// it, which would take the busy side's bytes.
#[cfg(any(feature = "wifi", feature = "usb-eth"))]
fn pair<P: Port>(e: &mut P, se: &mut SocketSet, w: &mut P, sw: &mut SocketSet) {
    if w.busy() {
        refuse(se, e.handle());
    } else {
        e.run(se);
    }
    if e.busy() {
        refuse(sw, w.handle());
    } else {
        w.run(sw);
    }
}

#[cfg(any(feature = "wifi", feature = "usb-eth"))]
fn refuse(sockets: &mut SocketSet, h: smoltcp::iface::SocketHandle) {
    let s = sockets.get_mut::<tcp::Socket>(h);
    if s.is_open() {
        s.abort();
    }
}

#[cfg(feature = "wifi")]
#[path = "wifi3.rs"]
mod wifi3;


// ---------------------------------------------------------------------
// The time of day (sntp.rs): one UDP socket on each interface, the client
// deciding when and whom to ask.

use smoltcp::socket::udp;

// Each interface's: receive and transmit metadata, then their payloads.
static mut NTP_ETH: ([udp::PacketMetadata; 4], [udp::PacketMetadata; 4], [u8; 512], [u8; 512]) =
    ([udp::PacketMetadata::EMPTY; 4], [udp::PacketMetadata::EMPTY; 4], [0; 512], [0; 512]);
#[cfg(feature = "wifi")]
static mut NTP_WIFI: ([udp::PacketMetadata; 4], [udp::PacketMetadata; 4], [u8; 512], [u8; 512]) =
    ([udp::PacketMetadata::EMPTY; 4], [udp::PacketMetadata::EMPTY; 4], [0; 512], [0; 512]);

/// Interface `i`'s (0 Ethernet, 1 Wi-Fi) NTP socket, bound to our port.
/// Each is made once.
fn ntp_socket(i: usize) -> udp::Socket<'static> {
    #[cfg(feature = "wifi")]
    let b = unsafe { if i == 0 { &mut *(&raw mut NTP_ETH) } else { &mut *(&raw mut NTP_WIFI) } };
    #[cfg(not(feature = "wifi"))]
    let b = {
        let _ = i;
        unsafe { &mut *(&raw mut NTP_ETH) }
    };
    let rx = udp::PacketBuffer::new(&mut b.0[..], &mut b.2[..]);
    let tx = udp::PacketBuffer::new(&mut b.1[..], &mut b.3[..]);
    let mut s = udp::Socket::new(rx, tx);
    let _ = s.bind(crate::sntp::LOCAL_PORT);
    s
}

struct NetTime {
    client: crate::sntp::Client,
    eth: smoltcp::iface::SocketHandle,
    configured:[u8;4],
}

impl NetTime {
    fn new(eth: smoltcp::iface::SocketHandle) -> NetTime {
        NetTime { client: crate::sntp::Client::new(crate::sntp::fallback()), eth, configured:[0;4] }
    }

    fn take(&mut self, now: u64, sockets: &mut SocketSet) {
        let h = self.eth;
        self.take_on(now, sockets, h);
    }

    /// Answers waiting on one interface's socket.
    fn take_on(&mut self, now: u64, sockets: &mut SocketSet, h: smoltcp::iface::SocketHandle) {
        let s = sockets.get_mut::<udp::Socket>(h);
        while let Ok((data, meta)) = s.recv() {
            let smoltcp::wire::IpAddress::Ipv4(from) = meta.endpoint.addr;
            match self.client.answer(now, from.octets(), data) {
                Some(Ok(unix_us)) => {
                    let first = self.client.answers == 1;
                    crate::sntp::publish(now, unix_us);
                    if first {
                        let c = crate::sntp::Civil::of(unix_us.div_euclid(1_000_000));
                        print_line(format_args!(
                            "net: time {c} UTC from {from} by NTP; the radio's clock follows it, and is checked every 15 minutes"
                        ));
                    }
                }
                Some(Err(e)) => print_line(format_args!("net: NTP answer from {from} not used: {e}")),
                None => {}
            }
        }
    }

    /// Ask, if it is time, on this socket (`h`, or the Ethernet's).
    fn ask(&mut self, now: u64, sockets: &mut SocketSet, h: Option<smoltcp::iface::SocketHandle>, ready: bool, router: [u8; 4]) {
        let configured=crate::settings::ntp();
        if configured!=self.configured{self.configured=configured;self.client=crate::sntp::Client::new(if configured==[0;4]{crate::sntp::fallback()}else{configured});}
        let r = if configured==[0;4]{(router != [0; 4]).then_some(router)}else{None};
        if let crate::sntp::Ask::Send { server, cookie } = self.client.poll(now, r, ready) {
            let s = sockets.get_mut::<udp::Socket>(h.unwrap_or(self.eth));
            let to = smoltcp::wire::IpEndpoint::new(Ipv4Address::from(server).into(), crate::sntp::PORT);
            let _ = s.send_slice(&crate::sntp::request(cookie), to);
        }
    }
}

// ---------------------------------------------------------------------
// IC-705-only socket storage. Keep these uses on their original lines:
// moving shared code changes panic locations in the other radios' images.
#[cfg(feature = "guest-lan")]
const GUEST_UDP_SLOTS: usize = crate::guest_udp::SLOTS + crate::guest_tcp::SLOTS + 1;
#[cfg(not(feature = "guest-lan"))]
const GUEST_UDP_SLOTS: usize = 0;
#[cfg(feature = "guest-lan")]
use crate::guest_stack::Stack as GuestUdp;

// The offline install shares the control port's shutdown of both DMA engines.
#[cfg(feature = "stick-install")]
pub(crate) fn install_reset() -> ! { reset_to_zboot() }

#[cfg(feature = "usb-eth")]
#[path = "usbnet.rs"]
mod usbnet;

#[cfg(feature = "wifi")]
pub(super) fn wifi_command(cmd: ctl::WifiCmd<'_>, body: &[u8]) -> alloc::string::String {
    wifi3::command(cmd, body)
}
#[cfg(feature = "wifi-radio")]
#[path = "wifi3_network.rs"]
mod wifi3_network;

static HOST_SAVED:core::sync::atomic::AtomicBool=core::sync::atomic::AtomicBool::new(false);
fn load_host_settings(){
    use crate::settings as s;
    let loaded=if crate::netboot::ENABLED || cfg!(feature="ram-try") || cardinstall::recovery_boot(){Ok(None)}else{card().and_then(s::load)};
    HOST_SAVED.store(matches!(loaded,Ok(Some(_))),Ordering::Relaxed);
    if let Err(e)=loaded {print_line(format_args!("settings: {e}; network defaults, remote access locked; tap Open access on the Pi to save open defaults"));}
    if let Err(e)=s::initialize(loaded) {print_line(format_args!("settings: {e}"));}
    let cfg=s::snapshot();
    // ram-try-rf (TEST ONLY): a RAM try's RF port open whatever the slot says, since it can neither
    // load nor save one. Receive only: the port takes RF frames in, and nothing on it keys the radio.
    if let Some(i)=current_radio(){s::RF_ENABLED.store(cfg.rf[i].kind==1||cfg!(feature="ram-try-rf"),Ordering::Relaxed);}
    if let Ok((_,free))=card().and_then(|d|{let mut v=fatfs::Volume::open_data(d).map_err(fatfs::Error::describe)?;Ok::<_,&'static str>((v.size(),v.free().map_err(fatfs::Error::describe)?))}) {s::FREE_MIB.store((free/(1024*1024)) as u32,Ordering::Relaxed);}
}
fn hostname_options()->&'static [smoltcp::wire::DhcpOption<'static>]{
    use alloc::{boxed::Box,string::ToString};
    static mut OPTIONS:Option<&'static [smoltcp::wire::DhcpOption<'static>]> = None;
    if let Some(options)=unsafe{*(&raw const OPTIONS)}{return options;}
    let name=Box::leak(crate::settings::snapshot().hostname.as_str().to_string().into_boxed_str());
    let options=Box::leak(Box::new([smoltcp::wire::DhcpOption {kind:12,data:name.as_bytes()}]));
    unsafe{*(&raw mut OPTIONS)=Some(options);}
    options
}
pub(super) fn login_save(request:&crate::login::LoginRequest)->Result<(),&'static str>{
    #[cfg(feature="rsba1")] {crate::rsba1::set_login(request)}
    #[cfg(not(feature="rsba1"))] {request.finish(|u,p|card().and_then(|d|radios::save_rsba1(d,u,p)).map(|_|()))}
}
#[cfg_attr(feature="usb-gps",allow(unreachable_code))] pub(super) fn host_command(line:&str,now_ms:u64,session:&mut crate::access::Session)->alloc::string::String {
    use crate::settings as s;use alloc::{format,string::String};
    if line=="card check" {return match card(){Ok(d)=>crate::cardcheck::command(d),Err(e)=>format!("err card problem: {e}\n")};}
    #[cfg(feature="usb-key")] if matches!(line, "cw-input list" | "cw-input status") { return crate::key_input::status(); }
    #[cfg(feature="usb-gps")] if line=="gps status" {return format!("ok {} clock_source={} data9700={}\n",crate::gps::TimeStatus(crate::gps::LIVE.snapshot().unwrap_or(crate::gps::Snapshot::EMPTY),micros()),crate::gps::source(),crate::gps::data_feed());} if let Some(count)=line.strip_prefix("diagnostics test ") {return match count.parse::<u32>().ok().filter(|n|*n<=64) {Some(n)=>{s::DIAG_TEST.store(n+1,Ordering::Release);String::from("ok test queued; diagnostics reports the result\n")},None=>String::from("err diagnostics test 0..64\n")};}
    if line.starts_with("rf ") {
        let words: alloc::vec::Vec<_> = line.split_ascii_whitespace().collect();
        if words.get(2) == Some(&"calibration") {
            return match words.as_slice() {
                ["rf", radio, "calibration", value] => match crate::rf_status::set(radio, value) {
                    Ok(()) => String::from("ok runtime calibration updated\n"), Err(e) => format!("err {e}\n"),
                },
                _ => String::from("err rf RADIO calibration DB10\n"),
            };
        }
    }
    if line == "rf status" {
        use core::fmt::Write;
        let mut out = s::public(&s::snapshot()); out.pop();
        let _ = crate::rf_status::append(&mut out); let _ = writeln!(out);
        return out;
    }
    if s::read_only(line){
        if line=="system log" {let log=bcm2711::uart::log::snapshot();let tail=&log[log.len().saturating_sub(450)..];let mut out=String::from("ok ");for b in tail{out.push(if (32..=126).contains(b){*b as char}else{' '});}out.push('\n');return out;}

        if line=="diagnostics"||line=="system status" {
            if let Ok((_,free))=card().and_then(|d|{let mut v=fatfs::Volume::open_data(d).map_err(fatfs::Error::describe)?;Ok::<_,&'static str>((v.size(),v.free().map_err(fatfs::Error::describe)?))}){s::FREE_MIB.store((free/(1024*1024)) as u32,Ordering::Relaxed);s::CARD_OK.store(true,Ordering::Relaxed);}
            let mut tag=[0;64];let n=ctl::TAG.get(&mut tag); #[cfg(feature="usb-gps")] return crate::gps::diagnostics(format!("ok test={} tag={} card={} free_mib={} temperature_mC={} throttled={:08x} link_mbps={} radio_clock=UTC tx=disabled settings_damaged={}\n",s::diagnostic_reply().as_str().replace(' ',"_"),core::str::from_utf8(&tag[..n]).unwrap_or("?"),s::CARD_OK.load(Ordering::Relaxed),s::FREE_MIB.load(Ordering::Relaxed),s::TEMPERATURE.load(Ordering::Relaxed),s::THROTTLED.load(Ordering::Relaxed),LINK_MBPS.load(Ordering::Relaxed),s::LOAD_DAMAGED.load(Ordering::Relaxed)));
            return format!("ok test={} tag={} card={} free_mib={} temperature_mC={} throttled={:08x} link_mbps={} radio_clock=UTC tx=disabled settings_damaged={}\n",s::diagnostic_reply().as_str().replace(' ',"_"),core::str::from_utf8(&tag[..n]).unwrap_or("?"),s::CARD_OK.load(Ordering::Relaxed),s::FREE_MIB.load(Ordering::Relaxed),s::TEMPERATURE.load(Ordering::Relaxed),s::THROTTLED.load(Ordering::Relaxed),LINK_MBPS.load(Ordering::Relaxed),s::LOAD_DAMAGED.load(Ordering::Relaxed));
        }
        return s::public(&s::snapshot());
    }
    if line=="system restart"{s::RESTART.store(true,Ordering::Release);return String::from("ok restarting\n");}
    if line=="system reset"||line=="system reset confirm" {
        if !s::reset_allowed(){return String::from("err use access open before resetting host settings\n");}
        if !session.reset_confirm(line.ends_with(" confirm"),now_ms){return String::from(if line.ends_with(" confirm"){"err reset not armed or expired\n"}else{"ok confirm within four seconds with system reset confirm\n"});}
        return match card().and_then(radios::reset_host){Ok(())=>{s::RESTART.store(true,Ordering::Release);String::from("ok host settings reset; restarting\n")},Err(e)=>format!("err {e}\n")};
    }
    session.reset_until=None;
    let recovering=s::recovery_needed();
    match s::update(line,|cfg|card().and_then(|d|radios::host_save(d,cfg))){
        Ok(warning)=>{if recovering&&!s::recovery_needed(){print_line(format_args!("settings: recovery saved; access={}; prior load error: {}",s::snapshot().access,s::load_error().unwrap_or("unknown")));}HOST_SAVED.store(true,Ordering::Relaxed);s::APPLY_AFTER.store(now_ms*1000+300_000,Ordering::Relaxed);if line.starts_with("rf ")&&line.split_ascii_whitespace().nth(1).and_then(input::tiles::find)==current_radio(){apply_radio_source();}format!("ok saved{}\n",if line.contains(" kiwi "){"; Kiwi reception requires an external RF bridge"}else{warning.map_or("",|_|"; invalid static address; DHCP selected")})},
        Err(e)=>{if recovering{print_line(format_args!("settings: recovery save failed: {e}"));}format!("err {e}\n")},
    }
}
fn local_command(line:&[u8],body:&[u8],now_ms:u64,session:&mut crate::access::Session)->alloc::string::String {
    use alloc::{format,string::String};
    let cmd=match ctl::parse(line){Ok(c)=>c,Err(e)=>return format!("err {e}\n")};
    match cmd {
        ctl::Cmd::Panel("status")=>{let mut reply=String::new();let _=ctl::panel_status(&mut reply);reply},
        ctl::Cmd::Host(line)=>host_command(line,now_ms,session),
        #[cfg(feature="wifi")]ctl::Cmd::Wifi(cmd)=>wifi_command(cmd,body),
        #[cfg(feature="usb-eth")]ctl::Cmd::Net(crate::roles::Command::Layout(_))=>host_command(core::str::from_utf8(line).unwrap_or(""),now_ms,session),
        ctl::Cmd::Rsba1User{user,len}=>{let Some(mut request)=crate::login::LoginRequest::new(user,len)else{return String::from("err invalid login\n")};request.feed(body);match login_save(&request){Ok(())=>String::from("ok login saved\n"),Err(e)=>format!("err {e}\n")}},
        ctl::Cmd::IqStop=>{crate::iq::request_stop();String::from("ok stopped\n")},
        ctl::Cmd::IqPlay{path}=>match crate::iq::request_play(path){Ok(())=>String::from("ok playback requested\n"),Err(e)=>format!("err {e}\n")},
        _=>String::from("err unsupported local action\n"),
    }
}

fn current_radio()->Option<usize>{let mut name=[0;64];let n=ctl::RADIO.get(&mut name);let name=core::str::from_utf8(&name[..n]).unwrap_or("");input::tiles::find(name).or_else(||crate::roles::radio_name(name).and_then(input::tiles::find))}
fn apply_radio_source(){
    let Some(i)=current_radio()else{return;};
    let rf=crate::settings::snapshot().rf[i];crate::settings::RF_ENABLED.store(rf.kind==1||cfg!(feature="ram-try-rf"),Ordering::Relaxed);match rf.kind {0=>{crate::links::rf_release(crate::links::RF_NETWORK);crate::iq::request_stop();},2=>{if let Err(e)=crate::iq::request_play(rf.source.as_str()){print_line(format_args!("settings: saved I/Q source unavailable: {e}"));}},_=>print_line(format_args!("settings: Kiwi favourite selected; waiting for the remote RF bridge"))}
}

/// All I/O uses the existing core-3 card owner, including without Ethernet.
#[cfg(feature = "sd-image")]
fn service_sd_image() {
    use crate::sdimage::{self, Image, OPEN};
    static mut IMAGE: Option<Image> = None;
    sdimage::READY.store(true, Ordering::Release);
    sdimage::IO.service(|request| {
        let image = unsafe { &mut *(&raw mut IMAGE) };
        if request.op == OPEN {
            *image = None;
            request.result = card().map_err(|_| fatfs::Error::Io).and_then(|dev| Image::open_card(dev, request.card)).map(|opened| {
                request.read_only = opened.read_only();
                let blocks = opened.blocks();
                *image = Some(opened);
                blocks
            });
        } else {
            match (image.as_ref(), card()) {
                (Some(image), Ok(dev)) => image.transfer(dev, request),
                _ => request.result = Err(fatfs::Error::Io),
            }
        }
    });
}

/// Core 3 only, just as settings persistence.
pub fn boot_load(name:&str)->Result<cardstore::boots::History,&'static str> {
    card().and_then(|d|radios::boot_history(d,name,None))
}
pub fn boot_store(r:&cardstore::boots::Record)->Result<(),&'static str> {
    card().and_then(|d|radios::boot_history(d,r.radio.as_str(),Some(r))).map(|_|())
}
