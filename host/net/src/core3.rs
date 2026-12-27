//! The network core: core 3 runs USB, the Ethernet adapter, TCP/IP and the
//! two services, polled, at EL2, with no interrupts.
//!
//! Why its own core: the guest owns core 0 and every microsecond spent at
//! EL2 there is taken from the radio's firmware (notes/milestone2.md), the
//! renderer has core 1 and the audio core 2. USB host work is all polling
//! (the DWC2 has interrupts, but core 3 takes none, as bcm2710::smp
//! starts it), so a core that does nothing else can poll at full speed
//! without costing the guest anything but memory bandwidth, and it never
//! touches the guest's state: only the rings in `links`.
//!
//! What it does, in a loop: the USB host's port watch (every quarter
//! second; enumeration happens there), the adapter's link once a second,
//! smoltcp's poll (DHCP, ARP, TCP, ping), the services' bytes between
//! their sockets and their rings, and the remote pointer's lines.

use crate::links::{ADDRESS, CIV_PORT, FP, FP_PORT, FRAMES_IN, FRAMES_OUT, LINK_MBPS, LOOPS_PER_S, Link, POINTER_PORT, RF, RF_PORT};
#[cfg(not(feature = "rsba1"))] use crate::links::CIV;
#[cfg(not(feature = "pi400"))] use bcm2710::uart::print_line; #[cfg(feature = "pi400")] use bcm2711::uart::print_line; // the Pi 400 (genet3.rs, at the end): its host crate under the name this file uses
#[cfg(not(feature = "pi400"))] use bcm2710_usb::axge::{self, Adapter, MAX_AGGREGATE};
#[cfg(not(feature = "pi400"))] use bcm2710_usb::eth::Link as EthLink;
#[cfg(not(feature = "pi400"))] use bcm2710_usb::{Bus, Device, Drivers, Host, time};
use core::sync::atomic::Ordering;
use core::fmt::Write;
use smoltcp::iface::{Config, Interface, SocketSet, SocketStorage};
use smoltcp::phy::{self, DeviceCapabilities, Medium};
use smoltcp::socket::{dhcpv4, tcp};
use smoltcp::time::{Duration, Instant};
use smoltcp::wire::{EthernetAddress, HardwareAddress, IpCidr, Ipv4Address};

use crate::audio::Service as AudioService;
static mut AUDIO_RX: [u8; 256] = [0; 256];
static mut AUDIO_TX: [u8; 8192] = [0; 8192];

const STACK_BYTES: usize = if cfg!(any(feature = "usb-eth", feature = "rsba1")) { 512 * 1024 } else { 256 * 1024 };

#[repr(C, align(16))]
struct Stack([u8; STACK_BYTES]);
static mut STACK: Stack = Stack([0; STACK_BYTES]);

// Everything large is a zeroed static (it lands in .bss, not the image),
// handed out once to the core that owns it.
#[cfg(not(feature = "pi400"))] static mut HOST: Host = Host::new();
#[cfg(not(feature = "pi400"))] static mut AGGREGATE: [u8; MAX_AGGREGATE] = [0; MAX_AGGREGATE];
static mut CIV_RX: [u8; 4096] = [0; 4096];
static mut CIV_TX: [u8; 4096] = [0; 4096];
static mut RF_RX: [u8; 32768] = [0; 32768];
static mut RF_TX: [u8; 4096] = [0; 4096];
static mut FP_RX: [u8; 4096] = [0; 4096];
static mut FP_TX: [u8; 4096] = [0; 4096];
static mut PTR_RX: [u8; 4096] = [0; 4096];
static mut PTR_TX: [u8; 256] = [0; 256];
#[cfg(feature = "gdb")]
static mut GDB_RX: [u8; 4096] = [0; 4096];
#[cfg(feature = "gdb")]
static mut GDB_TX: [u8; 16384] = [0; 16384];
// The control port moves megabytes: large windows, so a boot image or a
// flash dump goes at the link's pace rather than the round trip's.
static mut CTL_RX: [u8; 65536] = [0; 65536];
static mut CTL_TX: [u8; 65536] = [0; 65536];
// `ft8tap`: nothing is ever read from the client, so its rx window is
// nominal; the tx window is 8192 bytes (4096 samples, 85 ms at 48 kHz) -
// smoltcp's own queue ahead of links::FT8TAP's 1.37 s ring.
#[cfg(feature = "ft8tap")]
static mut FT8TAP_RX: [u8; 256] = [0; 256];
#[cfg(feature = "ft8tap")]
static mut FT8TAP_TX: [u8; 8192] = [0; 8192];

/// Start the network on core 3. Call once, from core 0, with the MMU on.
#[cfg(not(feature = "pi400"))] pub fn start() -> Result<(), bcm2710::smp::Error> {
    let top = (&raw mut STACK) as usize + STACK_BYTES;
    unsafe { bcm2710::smp::start(3, top, entry, 0) }
}

#[cfg(not(feature = "pi400"))] extern "C" fn entry(_arg: u64) -> ! {
    // Only this core ever touches these statics.
    let host = unsafe { &mut *(&raw mut HOST) };
    let aggregate = unsafe { &mut *(&raw mut AGGREGATE) };
    run(host, aggregate)
}

/// The owner's class drivers: the Ethernet adapter, for now. HID (the 3D
/// radio's mouse or touchscreen) is meant to be claimed here too.
#[cfg(not(feature = "pi400"))] struct Owner {
    adapter: Option<Adapter>,
    /// The aggregate buffer while no adapter holds it.
    spare: Option<&'static mut [u8; MAX_AGGREGATE]>,
    serial: u64,
}

#[cfg(not(feature = "pi400"))] impl Drivers for Owner {
    fn prefer(&self, vendor: u16, product: u16, cfg: &[u8]) -> bool {
        axge::claims(vendor, product).is_some() && bcm2710_usb::eth::bulk_endpoints(cfg).is_some()
    }

    fn attach(&mut self, bus: &mut Bus, dev: &Device, cfg: &[u8]) -> bool {
        let Some(name) = axge::claims(dev.vendor, dev.product) else { return false };
        if self.adapter.is_some() {
            print_line(format_args!("usb: a second {name} at address {}: only one adapter is used", dev.addr));
            return true;
        }
        print_line(format_args!("usb: network adapter {:04x}:{:04x} ({name}): driver axge at address {}", dev.vendor, dev.product, dev.addr));
        let Some(buf) = self.spare.take() else { return false };
        match Adapter::attach(bus, dev, cfg, self.serial, buf) {
            Ok(a) => self.adapter = Some(a),
            Err((e, buf)) => {
                print_line(format_args!("usb: {name} did not start: {e:?}"));
                self.spare = Some(buf);
            }
        }
        true
    }

    fn detach(&mut self, bus: &mut Bus, addr: u8) {
        if self.adapter.as_ref().is_some_and(|a| a.addr == addr) {
            let a = self.adapter.take().unwrap();
            print_line(format_args!("usb: {} at address {addr} has gone", a.name));
            self.spare = Some(a.detach(bus));
            LINK_MBPS.store(0, Ordering::Relaxed);
        }
    }
}

/// smoltcp's view of the adapter.
#[cfg(not(feature = "pi400"))] struct Nic<'a> {
    bus: &'a mut Bus,
    owner: &'a mut Owner,
    rx: &'a mut [u8; 2048],
}

#[cfg(not(feature = "pi400"))] struct Rx<'a>(&'a [u8]);
#[cfg(not(feature = "pi400"))] struct Tx<'a> {
    bus: &'a mut Bus,
    adapter: &'a mut Adapter,
}

#[cfg(not(feature = "pi400"))] impl phy::RxToken for Rx<'_> {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
        f(self.0)
    }
}

#[cfg(not(feature = "pi400"))] impl phy::TxToken for Tx<'_> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut frame = [0u8; 1536];
        let r = f(&mut frame[..len]);
        if self.adapter.send(self.bus, &frame[..len]) {
            FRAMES_OUT.fetch_add(1, Ordering::Relaxed);
        }
        r
    }
}

#[cfg(not(feature = "pi400"))] impl phy::Device for Nic<'_> {
    type RxToken<'a>
        = Rx<'a>
    where
        Self: 'a;
    type TxToken<'a>
        = Tx<'a>
    where
        Self: 'a;

    fn receive(&mut self, _now: Instant) -> Option<(Rx<'_>, Tx<'_>)> {
        let adapter = self.owner.adapter.as_mut()?;
        let n = adapter.recv(self.bus, &mut self.rx[..])?;
        FRAMES_IN.fetch_add(1, Ordering::Relaxed);
        Some((Rx(&self.rx[..n]), Tx { bus: self.bus, adapter }))
    }

    fn transmit(&mut self, _now: Instant) -> Option<Tx<'_>> {
        let adapter = self.owner.adapter.as_mut().filter(|a| a.link_up())?;
        Some(Tx { bus: self.bus, adapter })
    }

    fn capabilities(&self) -> DeviceCapabilities {
        let mut caps = DeviceCapabilities::default();
        caps.medium = Medium::Ethernet;
        caps.max_transmission_unit = 1514;
        caps.max_burst_size = Some(1);
        caps
    }
}

/// One service: its socket, its link and whether a client is on it.
struct Service<const IN: usize, const OUT: usize> {
    auth: crate::access::Guard,
    port: u16,
    name: &'static str,
    link: &'static Link<IN, OUT>,
    handle: smoltcp::iface::SocketHandle,
    client: bool,
}

impl<const IN: usize, const OUT: usize> Service<IN, OUT> {
    fn step(&mut self, sockets: &mut SocketSet) {
        #[cfg(feature = "guest-udp")]
        if self.port == CIV_PORT { return; }
        let before = self.client;
        crate::usb_service::step_guarded(
            sockets.get_mut::<tcp::Socket>(self.handle), self.port,
            &mut self.client, self.link, &mut self.auth,
        );
        if before != self.client {
            print_line(format_args!("net: {} client {} on port {}", self.name,
                if self.client { "connected" } else { "gone" }, self.port));
        }
    }
}

use crate::pointer_service::Service as PointerService;
impl PointerService {
    fn step(&mut self, sockets: &mut SocketSet) {
        let before = self.client;
        self.step_socket(sockets.get_mut::<tcp::Socket>(self.handle), crate::access::now_ms());
        if before != self.client {
            print_line(format_args!("net: pointer client {} ({} lines)",
                if self.client { "connected" } else { "gone" }, self.lines()));
        }
    }
}

/// `ft8tap`: a one-way stream of `links::FT8TAP` out tcp `FT8TAP_PORT`,
/// raw s16le, no framing. One client; a second is refused the port is
/// freed for (smoltcp answers RST while a socket is taken, as every
/// service here does with one listener). Nothing is ever read from the
/// client - a `recv` here would be dropped, as the pointer service's
/// stray bytes are, but nothing here calls it, so an RFC-correct client
/// (which sends nothing) never fills a buffer this service forgets to
/// drain. With nobody connected the ring is drained and thrown away each
/// pass, so a client that connects later gets live audio, not a backlog.
#[cfg(feature = "ft8tap")]
struct TapService {
    handle: smoltcp::iface::SocketHandle,
    client: bool,
}

#[cfg(feature = "ft8tap")]
impl TapService {
    fn step(&mut self, sockets: &mut SocketSet) {
        use crate::links::{FT8TAP, FT8TAP_PORT};
        let s = sockets.get_mut::<tcp::Socket>(self.handle);
        if !s.is_open() {
            let _ = s.listen(FT8TAP_PORT);
        }
        let up = s.state() == tcp::State::Established;
        if up && !self.client {
            self.client = true;
            if let Some(r) = s.remote_endpoint() {
                print_line(format_args!("net: ft8tap client {r} on port {FT8TAP_PORT}"));
            }
        }
        if self.client && !s.is_active() {
            self.client = false;
            print_line(format_args!("net: ft8tap client gone"));
        }
        let mut buf = [0i16; 256];
        if !self.client {
            // No listener: the tap behaves as a bus nobody is on (the
            // other services' own rule) - drained so a later client
            // starts live rather than with everything queued meanwhile.
            while FT8TAP.pop(&mut buf) > 0 {}
            return;
        }
        if !s.may_recv() && s.state() == tcp::State::CloseWait {
            s.close();
        }
        // At most what the socket's own send buffer still has room for
        // this pass; the ring (not this loop) is where the rest waits,
        // or is dropped, under its own full-buffer rule.
        while s.can_send() {
            let room = s.send_capacity().saturating_sub(s.send_queue());
            if room < 2 {
                break;
            }
            let want = (room / 2).min(buf.len());
            let n = FT8TAP.pop(&mut buf[..want]);
            if n == 0 {
                break;
            }
            let mut bytes = [0u8; 512];
            for i in 0..n {
                bytes[2 * i..2 * i + 2].copy_from_slice(&buf[i].to_le_bytes());
            }
            if s.send_slice(&bytes[..n * 2]).is_err() {
                break;
            }
        }
    }
}

fn tcp_socket(rx: &'static mut [u8], tx: &'static mut [u8]) -> tcp::Socket<'static> {
    let mut s = tcp::Socket::new(tcp::SocketBuffer::new(rx), tcp::SocketBuffer::new(tx));
    // A client that vanishes (the bridge's host rebooting) must not hold
    // the port for ever: keep-alives find it, the timeout drops it.
    s.set_keep_alive(Some(Duration::from_secs(5)));
    s.set_timeout(Some(Duration::from_secs(20)));
    // CI-V frames and the status lines are small and latency matters more
    // than packet count.
    s.set_nagle_enabled(false);
    s
}

#[cfg(not(feature = "pi400"))] fn run(host: &'static mut Host, aggregate: &'static mut [u8; MAX_AGGREGATE]) -> ! {
    print_line(format_args!("net: core 3 up: USB host, Ethernet and TCP/IP, polled"));
    let serial = bcm2710::mbox::call(0x0001_0004, [0, 0, 0]).map(|v| v[0] as u64 | (v[1] as u64) << 32).unwrap_or(0);
    let mut owner = Owner { adapter: None, spare: Some(aggregate), serial };
    if let Err(e) = host.start() {
        print_line(format_args!("net: USB did not start: {e}; core 3 parks"));
        park();
    }

    // Wait for the adapter (enumeration runs inside Host::poll), then
    // build the interface with its address.
    let mac = loop {
        host.poll(time::micros(), &mut owner);
        if let Some(a) = &owner.adapter {
            break a.mac;
        }
    };

    // DHCP, CI-V, RF, fpctl, pointer, GDB (with `gdb`), the control port,
    // and ft8tap (with `ft8tap`).
    #[cfg(not(feature = "ft8tap"))]
    let mut sockets_storage: [SocketStorage; 8 + RSBA1_SOCKETS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize] = Default::default();
    #[cfg(feature = "ft8tap")]
    let mut sockets_storage: [SocketStorage; 9 + RSBA1_SOCKETS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize] = Default::default();
    let mut sockets = SocketSet::new(&mut sockets_storage[..]);
    let dhcp = sockets.add(dhcpv4::Socket::new());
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

    #[cfg(feature = "gdb")]
    let mut gdb = {
        let (rx, tx) = unsafe { (&mut *(&raw mut GDB_RX), &mut *(&raw mut GDB_TX)) };
        Service { port: crate::links::GDB_PORT, name: "GDB", link: &crate::links::GDB, handle: sockets.add(tcp_socket(rx, tx)), client: false, auth: crate::access::Guard::new() }
    };
    #[cfg(feature = "gdb")]
    let mut gdb_seen = (0u32, 0u32, false);
    let mut ctl = Ctl::new(sockets.add(tcp_socket(unsafe { &mut *(&raw mut CTL_RX) }, unsafe { &mut *(&raw mut CTL_TX) })));

    let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(mac))); #[cfg(feature = "rsba1")] let mut rsba = crate::rsba1::Lan::configured(&mut sockets);
    config.random_seed = serial ^ time::micros();
    let mut rx = [0u8; 2048];
    let mut iface = {
        let mut nic = Nic { bus: &mut host.bus, owner: &mut owner, rx: &mut rx };
        Interface::new(config, &mut nic, Instant::from_micros(time::micros() as i64))
    };

    // The last image's address, if it left one (ctl.rs, NET_NOTE): used at
    // once, and cleared so a later cold boot does not trust it.
    let mut dhcp_owned = false;
    let mut router = [0u8; 4];
    {
        let note = unsafe { &mut *(ctl::NET_NOTE as *mut [u8; 24]) };
        hv_core::arch::dc_civac_range(ctl::NET_NOTE as u64, 24);
        if let Some((a, prefix, r)) = ctl::read_net_note(note) {
            let addr = Ipv4Address::new(a[0], a[1], a[2], a[3]);
            iface.update_ip_addrs(|x| {
                x.clear();
                let _ = x.push(IpCidr::new(addr.into(), prefix));
            });
            let _ = iface.routes_mut().add_default_ipv4_route(Ipv4Address::new(r[0], r[1], r[2], r[3]));
            router = r;
            ADDRESS.store(u32::from_be_bytes(a), Ordering::Relaxed);
            print_line(format_args!("net: address {addr}/{prefix} kept from the last image; DHCP confirms it later"));
        }
        note.fill(0);
        hv_core::arch::dc_civac_range(ctl::NET_NOTE as u64, 24);
    }

    let mut loops = 0u32;
    let mut second = time::micros() + 1_000_000;
    loop {
        let _perf = hv_core::perf::Scope::new(hv_core::perf::NETWORK);
        let now = time::micros();
        host.poll(now, &mut owner);
        if let Some(a) = owner.adapter.as_mut() {
            if a.poll_link(&mut host.bus, now) {
                match a.link {
                    EthLink::Up { mbps, full, .. } => {
                        LINK_MBPS.store(mbps as u32, Ordering::Relaxed);
                        print_line(format_args!("net: link up, {mbps} Mb/s {} duplex", if full { "full" } else { "half" }));
                    }
                    l => {
                        LINK_MBPS.store(0, Ordering::Relaxed);
                        print_line(format_args!("net: link {l:?}"));
                    }
                }
            }
        }
        {
            let mut nic = Nic { bus: &mut host.bus, owner: &mut owner, rx: &mut rx };
            iface.poll(Instant::from_micros(now as i64), &mut nic, &mut sockets);
        }
        match sockets.get_mut::<dhcpv4::Socket>(dhcp).poll() {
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
                ADDRESS.store(u32::from_be_bytes(c.address.address().octets()), Ordering::Relaxed);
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
                ));
            }
            // At the start smoltcp reports this once with nothing to lose; an
            // address kept from the last image must survive it.
            Some(dhcpv4::Event::Deconfigured) if !dhcp_owned => {}
            Some(dhcpv4::Event::Deconfigured) => {
                iface.update_ip_addrs(|a| a.clear());
                iface.routes_mut().remove_default_ipv4_route();
                // smoltcp reports this once at the start too, with nothing
                // to lose: only a lease that existed is news.
                if ADDRESS.swap(0, Ordering::Relaxed) != 0 {
                    print_line(format_args!("net: DHCP lease lost"));
                }
            }
            None => {}
        }
        #[cfg(feature = "serial7300")]
        usb_civ.step(&mut sockets);
        #[cfg(feature = "serial9700")]
        data_civ.step_link(&mut sockets, &crate::links::DATA_CIV, crate::serial7300::data_enabled() && crate::roles::policy().role(0).debug());
        civ.step(&mut sockets); #[cfg(feature = "guest-udp")] aux.step(&mut sockets, &crate::aux705::LINK); #[cfg(feature = "guest-udp")] civ705.step(&mut sockets);
        rf.step(&mut sockets);
        fp.step(&mut sockets);
        pointer.step(&mut sockets);
        audio.step(&mut sockets, (time::micros() / 1000) as i64);
        #[cfg(feature = "ft8tap")]
        tap.step(&mut sockets);
        // Core 0 looks at the GDB link only when told something changed:
        // bytes in, or a client come or gone.
        #[cfg(feature = "gdb")]
        {
            use crate::links::{GDB, GDB_ATTN};
            gdb.step(&mut sockets);
            let seen = (GDB.bytes_in.load(Ordering::Relaxed), GDB.clients.load(Ordering::Relaxed), GDB.is_connected());
            if seen != gdb_seen {
                gdb_seen = seen;
                GDB_ATTN.store(true, Ordering::Release);
            }
        }
        if ctl.addr.is_none() || loops == 0 {
            ctl.addr = iface.ipv4_addr().map(|a| {
                let prefix = iface.ip_addrs().first().map_or(24, |c| c.prefix_len());
                (a.octets(), prefix, router)
            });
        }
        ctl.step(&mut sockets, now); #[cfg(feature = "rsba1")] if let Some(r) = rsba.as_mut() { r.step(now / 1000, &mut sockets, None, None); }
        crate::links::run_idle();
        loops += 1;
        if now >= second {
            LOOPS_PER_S.store(loops, Ordering::Relaxed);
            loops = 0;
            second = now + 1_000_000;
        }
    }
}

/// The control port (ctl.rs): one client, a command line, then bytes.
pub(crate) trait Reply {
    fn send_slice(&mut self, bytes: &[u8]) -> Result<usize, ()>;
}
impl Reply for tcp::Socket<'_> {
    fn send_slice(&mut self, bytes: &[u8]) -> Result<usize, ()> { tcp::Socket::send_slice(self, bytes).map_err(|_| ()) }
}
#[cfg(feature = "pi400")]
impl Reply for alloc::vec::Vec<u8> {
    fn send_slice(&mut self, bytes: &[u8]) -> Result<usize, ()> { self.extend_from_slice(bytes); Ok(bytes.len()) }
}
#[cfg(feature = "pi400")]
enum CardWork { Command(alloc::vec::Vec<u8>), Install { len: usize, crc: u32 }, Login }

struct Ctl {
    perf_output: [u8; 49152],
    perf_len: usize,
    boot_output: crate::boots::Output,
    #[cfg(feature = "usb-audio")] audio_reply: crate::usb_audio::Reply,
    #[cfg(feature="pidebug")] debug_output: alloc::vec::Vec<u8>,
    auth: crate::access::Session,
    #[cfg(feature = "wifi")]
    wifi_body: [u8; crate::wifi_config::ADD_MAX],
    handle: smoltcp::iface::SocketHandle,
    client: bool,
    line: crate::ctl_stream::Line,
    state: CtlState,
    #[cfg(feature = "pi400")] login: Option<crate::login::LoginRequest>,
    /// A boot accepted: reset once the reply has gone (host µs).
    reset_at: Option<u64>,
    /// This image's address, prefix and router, for the next one.
    addr: Option<([u8; 4], u8, [u8; 4])>,
    #[cfg(feature = "pi400")] work: Option<CardWork>, #[cfg(feature = "usb-eth")] genet_command: Option<crate::genet_ctl::Command>,
}

#[derive(Clone, Copy)]
enum CtlState {
    #[cfg(feature = "pi400")] CardWork,
    PanelWait { deadline: u64 },
    PerfOut { offset: usize }, #[cfg(feature = "ic9700-regrank")] RegrankWait { deadline: u64 },
    #[cfg(feature = "usb-audio")] UsbAudioOut { offset: usize },
    #[cfg(feature="rtos")] TasksOut {offset:usize},
    PickWait { sequence: u32, deadline: u64 },
    BootsOut {offset:usize},
    #[cfg(feature="pidebug")] DebugOut {offset:usize},
    #[cfg(feature = "fwtrace")]
    TraceWait,
    #[cfg(feature = "fwtrace")]
    TraceOut { offset: usize, total: usize },
    #[cfg(feature = "wifi")]
    WifiIn { received: usize, len: usize, ap_key: bool },
    Line,
    #[cfg(feature = "pi400")] Login,
    /// A bounded upload into the staging region beginning at `at`.
    In { what: Dest, at: usize, upload: crate::ctl_stream::Upload },
    /// Bytes to the client from `at`, `left` more.
    Out { at: usize, left: usize },
    /// A refused upload's bytes, thrown away so the line after it parses.
    Drain { left: usize },
    #[cfg(feature = "pi400")]
    IqList { index: usize, revision: u32 },
}

#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(not(feature = "pi400"), allow(dead_code))] // Install and Put are the Pi's
enum Dest {
    Boot,
    Sd,
    /// An image for the Pi's own card (genet3.rs, `install`).
    Install,
}

use crate::ctl;
#[cfg(not(feature = "pi400"))] use cardstore::handoff::{self, Mailbox, STAGING}; #[cfg(feature = "pi400")] use {cardstore::handoff::{self, Mailbox}, crate::ctl::BOOT_STAGING as STAGING}; // the Pi 400 stages above its GPU arena

/// The most a boot image may be: zboot copies it to 0x80000 and hv's .bss
/// starts at 48 MiB.
const BOOT_MAX: usize = cardstore::image::IMAGE_MAX;
#[cfg(not(feature = "pi400"))]
const _: () = assert!(BOOT_MAX <= bcm2710::memmap::BOOT_STAGING.end - STAGING);
#[cfg(feature = "pi400")]
const _: () = assert!(BOOT_MAX <= bcm2711::memmap::BOOT_STAGING.end - STAGING);

impl Ctl {
    fn new(handle: smoltcp::iface::SocketHandle) -> Ctl {
        Ctl {
            #[cfg(feature = "usb-audio")] audio_reply: crate::usb_audio::Reply::new(),
            perf_output: [0; 49152], perf_len: 0,            #[cfg(feature="pidebug")] debug_output: alloc::vec::Vec::new(),
            boot_output: crate::boots::Output::new(),
            auth:crate::access::Session::new(),
            #[cfg(feature = "wifi")]
            wifi_body: [0; crate::wifi_config::ADD_MAX],
            handle,
            client: false,
            line: crate::ctl_stream::Line::new(),
            state: CtlState::Line,
            #[cfg(feature = "pi400")] login: None,
            reset_at: None,
            addr: None,
            #[cfg(feature = "pi400")]
            work: None, #[cfg(feature = "usb-eth")] genet_command: None,
        }
    }

    fn reply(s: &mut impl Reply, args: core::fmt::Arguments) {
        let mut b = Buf { b: [0; 512], n: 0 };
        let _ = core::fmt::write(&mut b, args);
        let _ = s.send_slice(&b.b[..b.n]);
    }

    fn step(&mut self, sockets: &mut SocketSet, now: u64) {
        if let Some(t) = self.reset_at {
            if now >= t {
                print_line(format_args!("ctl: resetting into the new image"));
                #[cfg(feature = "pi400")]
                genet3::reset_to_zboot();
                #[cfg(not(feature = "pi400"))]
                { bcm2710::uart::flush(); bcm2710::watchdog::reset(); }
            }
            // A pick's launch can schedule the reset before its deferred reply.
            if !matches!(self.state, CtlState::PickWait { .. }) { return; }
        }
        let s = sockets.get_mut::<tcp::Socket>(self.handle); #[cfg(feature = "usb-eth")] if self.genet_command.is_some() { return; }
        if !s.is_open() {
            let _ = s.listen(ctl::CTL_PORT);
        }
        if crate::tcp_close::accepted(s) && !self.client {
            #[cfg(feature = "wifi")]
            self.wifi_body.fill(0);
            self.client = true;
            self.state = CtlState::Line;
            self.auth.reset();self.line.clear();
            #[cfg(feature = "pi400")] { self.login = None; }
        }
        if self.client && !s.is_active() { #[cfg(feature = "ic9700-regrank")] if matches!(self.state, CtlState::RegrankWait {..}) { crate::regrank::EXCHANGE.cancel(); }
            if matches!(self.state, CtlState::PanelWait { .. }) { crate::panel::CONTROL.abandon(); }
            if let CtlState::PickWait { sequence, .. } = self.state {
                crate::pick::CONTROL.abandon(sequence);
            }
            #[cfg(feature = "fwtrace")]
            if matches!(self.state, CtlState::TraceWait | CtlState::TraceOut { .. }) {
                ctl::TRACE.cancel();
            }
            #[cfg(feature="pidebug")]
            { self.debug_output = alloc::vec::Vec::new(); }
            #[cfg(feature = "wifi")]
            self.wifi_body.fill(0);
            self.client = false;self.auth.reset();self.line.clear();
            #[cfg(feature = "pi400")] { self.login = None; self.work = None; }
            self.state = CtlState::Line;
        }
        if !self.client {
            return;
        }
        // Revoke an in-flight read/upload as well as the next command.
        let needs_auth = !matches!(self.state, CtlState::Line);
        #[cfg(feature = "usb-audio")]
        let needs_auth = needs_auth && !matches!(self.state, CtlState::UsbAudioOut { .. });
        if needs_auth && !self.auth.allowed(crate::access::peer(s)) {
            s.abort();
            return;
        }
        loop {
            match self.state {
                #[cfg(feature = "pi400")] CtlState::CardWork => return,
                CtlState::PanelWait { deadline } => {
                    if s.send_capacity() - s.send_queue() < crate::panel::REPLY_MAX + 1 { return; }
                    let mut bytes = [0; crate::panel::REPLY_MAX];
                    if let Some(len) = crate::panel::CONTROL.response(&mut bytes) {
                        let text = core::str::from_utf8(&bytes[..len]).unwrap_or("err invalid panel reply");
                        Self::reply(s, format_args!("{text}\n"));
                        self.state = CtlState::Line;
                        continue;
                    }
                    if now >= deadline {
                        crate::panel::CONTROL.abandon();
                        Self::reply(s, format_args!("err panel input timed out\n"));
                        self.state = CtlState::Line;
                        continue;
                    }
                    return;
                }
#[cfg(feature = "ic9700-regrank")] CtlState::RegrankWait {deadline} => { if !regrank_transport::poll(self, s, now, deadline) { return; } },
                #[cfg(feature = "usb-audio")]
                CtlState::UsbAudioOut { mut offset } => {
                    if self.audio_reply.drain(&mut offset, |bytes| s.send_slice(bytes).unwrap_or(0)) {
                        self.state = CtlState::Line;
                        continue;
                    }
                    self.state = CtlState::UsbAudioOut { offset };
                    return;
                }
                CtlState::PerfOut { offset } => {
                    if offset == self.perf_len { self.state = CtlState::Line; continue; }
                    let sent = s.send_slice(&self.perf_output[offset..self.perf_len]).unwrap_or(0);
                    if sent == 0 { return; }
                    self.state = CtlState::PerfOut { offset: offset + sent };
                },
                #[cfg(feature="rtos")] CtlState::TasksOut {offset}=>{
                    let bytes=unsafe {crate::rtos::output(offset)};
                    if bytes.is_empty() {self.state=CtlState::Line;continue;}
                    let sent=s.send_slice(bytes).unwrap_or(0);
                    if sent==0 {return;}self.state=CtlState::TasksOut{offset:offset+sent};
                },
                CtlState::PickWait { sequence, deadline } => {
                    if s.send_capacity() - s.send_queue() < 128 { return; }
                    if now >= deadline {
                        crate::pick::CONTROL.complete(sequence, Err("the picker did not answer; try again"));
                    }
                    let mut buf = [0; 64];
                    let Some(n) = crate::pick::CONTROL.response(sequence, &mut buf) else { return; };
                    let reply = core::str::from_utf8(&buf[..n]).unwrap_or("invalid pick response");
                    Self::reply(s, format_args!("{reply}\n"));
                    self.state = CtlState::Line;
                    if self.reset_at.is_some() { return; }
                }
                CtlState::BootsOut {offset} => {
                    if offset==self.boot_output.len() {self.boot_output.clear();self.state=CtlState::Line;continue;}
                    let sent=s.send_slice(&self.boot_output.bytes()[offset..]).unwrap_or(0);
                    if sent==0 {return;} self.state=CtlState::BootsOut {offset:offset+sent};
                },
                #[cfg(feature="pidebug")] CtlState::DebugOut {offset}=>{
                    // The core-3 arena resets only with no live allocations.
                    // clear() would retain capacity and pin it across requests.
                    if offset==self.debug_output.len(){self.debug_output=alloc::vec::Vec::new();self.state=CtlState::Line;continue;}
                    let sent=s.send_slice(&self.debug_output[offset..]).unwrap_or(0);
                    if sent==0{return;}self.state=CtlState::DebugOut{offset:offset+sent};
                },
                #[cfg(feature = "fwtrace")]
                CtlState::TraceWait => {
                    if s.send_capacity() - s.send_queue() < 128 { return; }
                    let Some(result) = ctl::TRACE.response() else { return; };
                    match result {
                        Ok(total) if total > 0 => {
                            Self::reply(s, format_args!("ok {total} trace\n"));
                            self.state = CtlState::TraceOut { offset: 0, total };
                        }
                        result => {
                            match result {
                                Ok(_) => Self::reply(s, format_args!("ok\n")),
                                Err(e) => Self::reply(s, format_args!("err {e}\n")),
                            }
                            ctl::TRACE.release(); self.state = CtlState::Line;
                        }
                    }
                }
                #[cfg(feature = "fwtrace")]
                CtlState::TraceOut { offset, total } => {
                    if offset == total { ctl::TRACE.release(); self.state = CtlState::Line; continue; }
                    let mut bytes = [0u8; 1024];
                    let n = ctl::TRACE.read_dump(offset, &mut bytes);
                    let sent = s.send_slice(&bytes[..n]).unwrap_or(0);
                    if sent == 0 { return; }
                    self.state = CtlState::TraceOut { offset: offset + sent, total };
                }
                #[cfg(feature = "pi400")]
                CtlState::IqList { mut index, revision } => {
                    if s.send_capacity()-s.send_queue() < 768 {return;}
                    if revision != crate::iq::revision() {
                        Self::reply(s, format_args!("changed; repeat iq ls\n.\n"));self.state=CtlState::Line;continue;
                    }
                    if index == crate::iq::count() {
                        Self::reply(s,format_args!(".\n"));self.state=CtlState::Line;continue;
                    }
                    if let Some(it)=crate::iq::item(index) {
                        let mut b=Buf { b:[0;768], n:0 };
                        let (centre,rate)=it.metadata.map_or((0,0),|m|(m.centre,m.rate));
                        let _=write!(&mut b,"{}\t{}\t{}\t{}\t{}\n",if it.playable() {"ready"} else {"unavailable"},centre,rate,it.path(),it.reason());
                        let _=s.send_slice(&b.b[..b.n]);
                    }
                    index+=1;self.state=CtlState::IqList { index,revision };
                }
                #[cfg(feature = "wifi")]
                CtlState::WifiIn { received, len, ap_key } => {
                    if received == len {
                        let cmd = if ap_key { ctl::WifiCmd::ApKey { len } } else { ctl::WifiCmd::Add { len } };
                        let command = match cmd {
                            ctl::WifiCmd::Add { .. } => alloc::format!("wifi add {len}"),
                            _ => alloc::format!("wifi ap-key {len}"),
                        };
                        self.defer(command.as_bytes());
                        continue;
                    }
                    let n = s.recv_slice(&mut self.wifi_body[received..len]).unwrap_or(0);
                    if n == 0 {
                        if !s.may_recv() { self.wifi_body.fill(0); self.state = CtlState::Line; s.close(); }
                        return;
                    }
                    self.state = CtlState::WifiIn { received: received+n, len, ap_key };
                }
                CtlState::Line => {
                    let mut got = None;
                    while got.is_none() && s.can_recv() {
                        let mut b = [0u8; 1];
                        if s.recv_slice(&mut b).unwrap_or(0) == 0 {
                            break;
                        }
                        got = self.line.push(b[0]);
                    }
                    let Some(result) = got else {
                        crate::tcp_close::finish(s, true);
                        return;
                    };
                    let n = match result {
                        Ok(n) => n,
                        Err(e) => { self.line.clear(); Self::reply(s, format_args!("err {e}\n")); continue; }
                    };
                    let mut line = self.line.bytes; self.line.clear();
                    self.command(s, &line[..n], now);line.fill(0);if !self.client {return;} #[cfg(feature = "usb-eth")] if self.genet_command.is_some() { return; }
                }
                #[cfg(feature = "pi400")]
                CtlState::Login => {
                    let request = self.login.as_mut().unwrap();
                    let mut body = [0;16];
                    let left = request.remaining();
                    let n = s.recv_slice(&mut body[..left]).unwrap_or(0);
                    request.feed(&body[..n]);
                    body.fill(0);
                    if request.remaining()==0 {
                        self.work = Some(CardWork::Login);
                        self.state = CtlState::CardWork;
                    } else {
                        if !s.may_recv() { self.login=None; self.state=CtlState::Line; s.close(); }
                        return;
                    }
                }
                CtlState::In { what, at, mut upload } => {
                    let dst = unsafe { core::slice::from_raw_parts_mut(at as *mut u8, upload.len()) };
                    let progress = upload.receive(s, dst);
                    self.state = CtlState::In { what, at, upload };
                    match progress {
                        Ok(crate::ctl_stream::Progress::Pending) => return,
                        Ok(crate::ctl_stream::Progress::Closed) => {
                            self.state = CtlState::Line;
                            s.close();
                            return;
                        }
                        Err(e) => {
                            self.state = CtlState::Line;
                            Self::reply(s, format_args!("err {e}\n"));
                            continue;
                        }
                        Ok(crate::ctl_stream::Progress::Complete) => {}
                    }
                    self.state = CtlState::Line;
                    let len = upload.len();
                    if what == Dest::Boot {
                        self.boot(s, len, upload.crc(), now);
                        return;
                    }
                    #[cfg(feature = "pi400")]
                    if what == Dest::Install {
                        self.work = Some(CardWork::Install { len, crc: upload.crc() });
                        self.state = CtlState::CardWork;
                        return;
                    }
                    Self::reply(s, format_args!("ok\n"));
                }
                CtlState::Out { at, left } => {
                    if left == 0 {
                        self.state = CtlState::Line;
                        continue;
                    }
                    let src = unsafe { core::slice::from_raw_parts(at as *const u8, left) };
                    let n = s.send_slice(src).unwrap_or(0);
                    if n == 0 {
                        return;
                    }
                    self.state = CtlState::Out { at: at + n, left: left - n };
                }
                CtlState::Drain { mut left } => {
                    let progress = crate::ctl_stream::drain(s, &mut left);
                    self.state = CtlState::Drain { left };
                    match progress {
                        crate::ctl_stream::Progress::Complete => self.state = CtlState::Line,
                        crate::ctl_stream::Progress::Closed => {
                            self.state = CtlState::Line; s.close(); return;
                        }
                        crate::ctl_stream::Progress::Pending => return,
                    }
                }
            }
        }
    }

    fn command(&mut self, s: &mut tcp::Socket, line: &[u8], _now: u64) {
        match self.auth.control(line, crate::access::peer(s), _now / 1000) {
            Ok(true) => return Self::reply(s, format_args!("ok authenticated\n")),
            Ok(false) => {},
            Err(e) => {
                Self::reply(s, format_args!("err {e}\n"));
                s.close();
                self.client = false;
                return;
            },
        }
        let mut tag = [0u8; 64];
        let tag_len = ctl::TAG.get(&mut tag);
        let cmd = match ctl::parse(line) {
            Ok(c) => c,
            Err(e) => return Self::reply(s, format_args!("err {e}\n")),
        };
        #[cfg(feature="netboot")]
        if let ctl::Cmd::Boot { len, .. } | ctl::Cmd::Install { len, .. } | ctl::Cmd::Put { len, .. } = cmd {
            self.state = CtlState::Drain { left: len };
            return Self::reply(s, format_args!("err {}; use netboot_publish on the build host\n", crate::netboot::READ_ONLY));
        }
        #[cfg(feature="self-update")]
        if crate::update::client::BUSY.load(Ordering::Acquire) {
            Self::reply(s,format_args!("err update in progress\n"));s.close();return;
        }
        if !matches!(cmd,ctl::Cmd::Host("system reset"|"system reset confirm")) {self.auth.reset_until=None;}
        match cmd {
            ctl::Cmd::Timing => {
                let mut out = crate::perf::Buffer::new(&mut self.perf_output);
                if hv_core::timing::MAIN.report(&mut out).is_err() {
                    return Self::reply(s, format_args!("err timing response full\n"));
                }
                self.perf_len = out.len();
                let crc = hv_core::crc32::update(0, &self.perf_output[..self.perf_len]);
                Self::reply(s, format_args!("ok {} {crc:08x}\n", self.perf_len));
                self.state = CtlState::PerfOut { offset: 0 };
            },
#[cfg(feature = "ic9700-regrank")] ctl::Cmd::Regrank {phase} => regrank_transport::command(self, s, _now, phase),
            ctl::Cmd::Panel(command) => match crate::panel::CONTROL.submit(command) {
                Ok(()) => self.state = CtlState::PanelWait { deadline: _now + 8_000_000 },
                Err(why) => Self::reply(s, format_args!("err {why}\n")),
            },
            ctl::Cmd::Perf => {
                let mut radio = [0; 64];
                let len = ctl::RADIO.get(&mut radio);
                let radio = core::str::from_utf8(&radio[..len]).unwrap_or("unknown");
                let mut out = crate::perf::Buffer::new(&mut self.perf_output);
                if hv_core::perf::report(&mut out, radio).is_err() {
                    return Self::reply(s, format_args!("err perf response full\n"));
                }
                self.perf_len = out.len();
                let crc = hv_core::crc32::update(0, &self.perf_output[..self.perf_len]);
                Self::reply(s, format_args!("ok {} {crc:08x}\n", self.perf_len));
                self.state = CtlState::PerfOut { offset: 0 };
            },
            #[cfg(feature="rtos")] ctl::Cmd::Tasks(selection)=>{
                match unsafe {crate::rtos::answer(selection)} {
                    Ok((len,crc))=>{Self::reply(s,format_args!("ok {len} {crc:08x}\n"));self.state=CtlState::TasksOut{offset:0};},
                    Err(why)=>Self::reply(s,format_args!("err {why}\n")),
                }
            },
            ctl::Cmd::BootMark {guest} => match crate::boots::mark_operate(guest) {Ok(())=>Self::reply(s,format_args!("ok operate observed\n")),Err(e)=>Self::reply(s,format_args!("err {e}\n"))},
            ctl::Cmd::Boots {radio} => {
                self.boot_output.clear();
                match crate::boots::answer_into(radio,&mut self.boot_output).and_then(|()|self.boot_output.frame()) {
                    Ok(())=>self.state=CtlState::BootsOut {offset:0},
                    Err(e)=>Self::reply(s,format_args!("err {e}\n")),
                }
            },
            #[cfg(feature="pidebug")] ctl::Cmd::Debug(command)=>{
                match crate::debug::answer(command,hv_core::arch::cntpct_el0()){
                    Ok(bytes)=>{let len=bytes.len();let crc=hv_core::crc32::update(0,&bytes);
                        self.debug_output=bytes;Self::reply(s,format_args!("ok {len} {crc:08x}\n"));self.state=CtlState::DebugOut{offset:0};},
                    Err(why)=>Self::reply(s,format_args!("err {why}\n")),
                }
            },
            #[cfg(feature = "fwtrace")]
            ctl::Cmd::Trace(command) => {
                #[cfg(feature="pidebug")] if command==hv_core::fwtrace::Command::Stop {let _=crate::debug::configure(crate::debug::Command::Stop,hv_core::arch::cntpct_el0());}
                match ctl::TRACE.request(command) {
                Ok(()) => self.state = CtlState::TraceWait,
                Err(e) => Self::reply(s, format_args!("err {e}\n")),
            }},
            ctl::Cmd::Auth(_)=>{},
            ctl::Cmd::Host(line)=>{
                #[cfg(feature="pi400")] self.defer(line.as_bytes());
                #[cfg(not(feature="pi400"))] {let _=line;Self::reply(s,format_args!("err host settings need a Pi 4 build\n"));}
            },
            #[cfg(feature = "pi400")]
            ctl::Cmd::IqList => {
                Self::reply(s,format_args!("ok iq list omitted={}\n",crate::iq::DROPPED.load(Ordering::Relaxed)));
                self.state=CtlState::IqList {index:0,revision:crate::iq::revision()};
            }
            #[cfg(feature = "pi400")]
            ctl::Cmd::IqStatus => {
                let mut b=Buf {b:[0;768],n:0};let _=write!(&mut b,"ok ");let _=crate::iq::status(&mut b);let _=writeln!(&mut b);
                let _=s.send_slice(&b.b[..b.n]);
            }
            #[cfg(feature = "usb")]
            ctl::Cmd::IqPlay {path} => {
                match crate::iq::request_play(path) { Ok(())=>Self::reply(s,format_args!("ok iq play queued; iq status reports qualification\n")),Err(e)=>Self::reply(s,format_args!("err {e}\n")) }
            }
            #[cfg(all(feature = "pi400", not(feature = "usb")))]
            ctl::Cmd::IqPlay {..} => Self::reply(s,format_args!("err build needs USB (deck or iq-playback feature)\n")),
            #[cfg(feature = "pi400")]
            ctl::Cmd::IqStop => {crate::iq::request_stop();Self::reply(s,format_args!("ok iq stop queued\n"));}
            #[cfg(not(feature = "pi400"))]
            ctl::Cmd::IqList | ctl::Cmd::IqStatus | ctl::Cmd::IqStop | ctl::Cmd::IqPlay {..} => Self::reply(s,format_args!("err I/Q playback needs a Pi 4 USB build\n")),
            ctl::Cmd::Wifi(c) => {
                if let ctl::WifiCmd::Add { len } | ctl::WifiCmd::ApKey { len } = c {
                    #[cfg(feature = "wifi")]
                    if len <= crate::wifi_config::ADD_MAX {
                        self.wifi_body.fill(0);
                        self.state = CtlState::WifiIn { received: 0, len, ap_key: matches!(c, ctl::WifiCmd::ApKey { .. }) };
                        return;
                    }
                    self.state = CtlState::Drain { left: len };
                    return Self::reply(s, format_args!("err Wi-Fi body unavailable or too large\n"));
                }
                #[cfg(feature = "wifi")]
                { let _ = c; self.defer(line); }
                #[cfg(not(feature = "wifi"))]
                Self::reply(s, format_args!("err build with wifi to manage networks\n"));
            } #[cfg(feature = "usb-audio")] ctl::Cmd::UsbAudio(c) => self.usb_audio_command(c),
            #[cfg(feature = "usb-eth")] ctl::Cmd::Info => self.usb_info(s), #[cfg(feature = "usb-eth")] ctl::Cmd::Net(c) => {if matches!(c,crate::roles::Command::Layout(_)) {self.defer(line);} else {self.net_command(s,c);}}, #[cfg(feature = "usb-eth")] ctl::Cmd::Genet(c) => { self.genet_command = Some(c); } #[cfg(not(feature = "usb-eth"))] ctl::Cmd::Info => {
                let mut radio = [0u8; 64];
                let rn = ctl::RADIO.get(&mut radio);
                let sd = ctl::SD_STATE.load(Ordering::Acquire);
                let t = core::str::from_utf8(&tag[..tag_len]).unwrap_or("?");
                let r = core::str::from_utf8(&radio[..rn]).unwrap_or("?");
                let (_, fl) = ctl::FLASH.get();
                let (_, el) = ctl::EEPROM.get();
                let sd_word = match sd {
                    0 => "none",
                    x if x & ctl::SD_IN != 0 => "in",
                    _ => "out",
                };
                let g = |i: usize| ctl::LCD_GEOM[i].load(Ordering::Relaxed);
                Self::reply(s, format_args!("ok tag={t} radio={r} flash={fl} eeprom={el} sd={sd_word}:{} flashlog={},{} lcd={},{},{} audio_clients={} audio_dropped={} audio_channels={} ",
                                            sd & 0x3fff_ffff, ctl::FLASH_ERASES.load(Ordering::Relaxed), ctl::FLASH_PROGRAMS.load(Ordering::Relaxed),
                                            g(0), g(1), g(2), crate::links::AUDIO.clients.load(Ordering::Relaxed), crate::links::AUDIO.dropped.load(Ordering::Relaxed), crate::links::AUDIO.channels()));
                let ip = Ipv4Address::from(ADDRESS.load(Ordering::Relaxed).to_be_bytes());
                Self::reply(s, format_args!("layout=single builtin_role=debug+radio builtin_addr={ip} debug_addr={ip} radio_addr={ip} "));
                Self::info_extra(s);
            }
            ctl::Cmd::Boot { len, crc, tag: want } => {
                if want != &tag[..tag_len] {
                    self.state = CtlState::Drain { left: len };
                    return Self::reply(s, format_args!("err the run up is not the one named\n"));
                }
                if len == 0 || len > BOOT_MAX {
                    self.state = CtlState::Drain { left: len };
                    return Self::reply(s, format_args!("err an image is 1 to {BOOT_MAX} bytes\n"));
                }
                print_line(format_args!("ctl: receiving a boot image, {len} bytes"));
                self.state = CtlState::In { what: Dest::Boot, at: STAGING, upload: crate::ctl_stream::Upload::new(len, crc) };
            }
            ctl::Cmd::Read { which, off, len } => {
                let (addr, size) = match which {
                    ctl::Which::Flash => ctl::FLASH.get(),
                    ctl::Which::Eeprom => ctl::EEPROM.get(),
                    ctl::Which::Sd => ctl::SD_RAM.get(),
                    ctl::Which::Lcd => ctl::LCD.get(),
                    ctl::Which::Log => log_region(),
                    ctl::Which::Ram => ctl::RAM.get(),
                    ctl::Which::Ext => ctl::EXT.get(),
                };
                let start = match ctl::read_address(which, addr, size, off, len) {
                    Ok(start) => start,
                    Err(e) => return Self::reply(s, format_args!("err {e} (size {size})\n")),
                };
                // Core 0 (or the guest, uncached) wrote these: drop any
                // line this core still holds from an earlier read.
                hv_core::arch::dc_civac_range(start as u64, len as u64);
                let bytes = unsafe { core::slice::from_raw_parts(start as *const u8, len) };
                let crc = hv_core::crc32::update(0, bytes);
                Self::reply(s, format_args!("ok {len} {crc:08x}\n"));
                self.state = CtlState::Out { at: start, left: len };
            }
            ctl::Cmd::Rsba1User { user, len } => {
                #[cfg(feature = "pi400")] {
                    self.login = crate::login::LoginRequest::new(user,len);
                    self.state = CtlState::Login;
                }
                #[cfg(not(feature = "pi400"))] {
                    let _ = user;
                    Self::reply(s,format_args!("err rsba1 is not built in\n"));
                    self.state = CtlState::Drain { left:len };
                }
            }
            ctl::Cmd::WriteSd { off, len, crc } => {
                let (addr, size) = ctl::SD_RAM.get();
                if ctl::SD_STATE.load(Ordering::Acquire) & ctl::SD_IN != 0 {
                    self.state = CtlState::Drain { left: len };
                    return Self::reply(s, format_args!("err the card is in the radio: eject it first\n"));
                }
                if size == 0 || !ctl::within(off, len, size) {
                    self.state = CtlState::Drain { left: len };
                    return Self::reply(s, format_args!("err out of range (size {size})\n"));
                }
                self.state = CtlState::In { what: Dest::Sd, at: addr + off, upload: crate::ctl_stream::Upload::new(len, crc) };
            }
            ctl::Cmd::SdInsert { blocks } => {
                let (_, size) = ctl::SD_RAM.get();
                if size == 0 || blocks == 0 || blocks as usize * 512 > size || blocks >= ctl::SD_OUT {
                    return Self::reply(s, format_args!("err 1 to {} blocks\n", size / 512));
                }
                ctl::SD_REQUEST.store(ctl::SD_INSERT | blocks, Ordering::Release);
                Self::reply(s, format_args!("ok\n"));
            }
            ctl::Cmd::Deck { turn, light } => {
                #[cfg(feature="pi400")] { let _ = (turn, light); self.defer(line); }
                #[cfg(not(feature="pi400"))] {
                if let Some(t) = turn {
                    ctl::DECK_TURN.store((t / 90) as u8, Ordering::Relaxed);
                }
                if let Some(l) = light {
                    ctl::DECK_LIGHT.store(l, Ordering::Relaxed);
                }
                let mut st = [0u8; 64];
                let n = ctl::DECK_STATE.get(&mut st);
                let state = if n == 0 { "none" } else { core::str::from_utf8(&st[..n]).unwrap_or("?") };
                Self::reply(s, format_args!("ok deck={state} turn={} light={}\n", ctl::DECK_TURN.load(Ordering::Relaxed) as u32 * 90, ctl::DECK_LIGHT.load(Ordering::Relaxed)));
                }
            }
            ctl::Cmd::Pick { name } => {
                #[cfg(feature="netboot")] s.set_timeout(Some(Duration::from_secs(130)));
                match crate::pick::CONTROL.submit(name) {
                    Ok(sequence) => self.state = CtlState::PickWait { sequence, deadline: _now + if cfg!(feature="netboot") { 125_000_000 } else { 3_000_000 } },
                    Err(e) => Self::reply(s, format_args!("err {e}\n")),
                }
            }
            ctl::Cmd::SdEject => {
                ctl::SD_REQUEST.store(ctl::SD_EJECT, Ordering::Release);
                Self::reply(s, format_args!("ok\n"));
            }
            // The Pi's own card (genet3.rs); the Zero's card is cardstore's.
            #[cfg(feature = "pi400")]
            c @ (ctl::Cmd::Install { .. }
            | ctl::Cmd::CardStatus
            | ctl::Cmd::CardList { .. }
            | ctl::Cmd::CardGet { .. }
            | ctl::Cmd::Put { .. }
            | ctl::Cmd::CardRemove { .. }) => { let _ = c; self.defer(line); },
            #[cfg(not(feature = "pi400"))]
            ctl::Cmd::Install { len, .. } | ctl::Cmd::Put { len, .. } => {
                self.state = CtlState::Drain { left: len };
                Self::reply(s, format_args!("err this host installs to its card through the picker, not here\n"));
            }
            #[cfg(not(feature = "pi400"))]
            ctl::Cmd::CardStatus | ctl::Cmd::CardList { .. } | ctl::Cmd::CardGet { .. } | ctl::Cmd::CardRemove { .. } => Self::reply(s, format_args!("err no card of its own on this host\n")),
        }
    }

    /// The image is at STAGING and its CRC checked: zboot's mailbox, and a
    /// reset once the reply has had time to leave.
    fn boot(&mut self, s: &mut tcp::Socket, len: usize, crc: u32, now: u64) {
        let image = unsafe { core::slice::from_raw_parts(STAGING as *const u8, len) };
        let check = cardstore::image::Layout::decode(image)
            .and_then(|layout| cardstore::image::validate(image, layout.kind));
        if let Err(e) = check {
            return Self::reply(s, format_args!("err {e}\n"));
        }
        let m = Mailbox { image: STAGING as u64, len: len as u32, crc };
        if let Err(e) = m.check() {
            return Self::reply(s, format_args!("err {e}\n"));
        }
        hv_core::arch::dc_civac_range(STAGING as u64, len as u64);
        unsafe { core::ptr::copy_nonoverlapping(m.encode().as_ptr(), handoff::MAILBOX as *mut u8, handoff::MAILBOX_LEN) };
        hv_core::arch::dc_civac_range(handoff::MAILBOX as u64, handoff::MAILBOX_LEN as u64);
        hv_core::arch::dsb_sy();
        print_line(format_args!("ctl: boot image {len} bytes, CRC {crc:08x}, through zboot's mailbox"));
        if let Some(a) = self.addr {
            let note = ctl::net_note(a.0, a.1, a.2);
            unsafe { core::ptr::copy_nonoverlapping(note.as_ptr(), ctl::NET_NOTE as *mut u8, note.len()) };
            hv_core::arch::dc_civac_range(ctl::NET_NOTE as u64, note.len() as u64);
        }
        Self::reply(s, format_args!("ok booting\n"));
        self.reset_at = Some(now + 300_000);
    }
}

struct Buf<const N: usize = 512> {
    b: [u8; N],
    n: usize,
}

impl<const N: usize> core::fmt::Write for Buf<N> {
    fn write_str(&mut self, x: &str) -> core::fmt::Result {
        let k = x.len().min(self.b.len() - self.n);
        self.b[self.n..self.n + k].copy_from_slice(&x.as_bytes()[..k]);
        self.n += k;
        Ok(())
    }
}

fn park() -> ! {
    loop {
        unsafe { core::arch::asm!("wfe") };
    }
}

// The Pi 400's loop: GENET in place of the USB adapter, the services above
// shared. A child module, so they need not be public; at the end of the
// file, and the Zero's items cfg-gated on their own lines, so not one line
// of the Zero's code moved (its panic locations, and so its images, are
// byte for byte as before: tools/standalone_hashes.sh).
#[cfg(feature = "pi400")]
#[path = "genet3.rs"]
pub mod genet3;

/// `read log`: the Pi's UART ring, oldest first (bcm2711 uart::log). The
/// Zero keeps none: its serial cable is always there.
fn log_region() -> (usize, usize) {
    #[cfg(feature = "pi400")]
    {
        let l = bcm2711::uart::log::snapshot();
        (l.as_ptr() as usize, l.len())
    }
    #[cfg(not(feature = "pi400"))]
    (0, 0)
}

// Zero when absent: existing socket layout and panic lines stay put.
#[cfg(feature = "rsba1")]
const RSBA1_SOCKETS: usize = crate::rsba1::SOCKETS;
#[cfg(not(feature = "rsba1"))]
const RSBA1_SOCKETS: usize = 0;
impl Ctl {
    fn info_extra(s: &mut tcp::Socket<'_>) {
        let mut radio = [0; 64];
        let n = ctl::RADIO.get(&mut radio);
        if core::str::from_utf8(&radio[..n]).is_ok_and(|name| name.eq_ignore_ascii_case("IC-9700") || name == "ic9700") {
            let mut tx = Buf { b: [0; 512], n: 0 };
            let _ = tx_guard::guest_tx_log(&mut tx);
            let _ = s.send_slice(&tx.b[..tx.n]);
        }
        #[cfg(feature="pi400")]
        Self::reply(s, format_args!(" medium={} store_id={:016x}",
            zboot_slots::policy::medium_name(zboot_slots::policy::current().map_or(0, |p| p.medium)),
            zboot_slots::policy::current().map_or(0, |p| p.id)));
        #[cfg(feature="usb-gps")] Self::reply(s,format_args!(" {} clock_source={} data9700={}",crate::gps::status(),crate::gps::source(),crate::gps::data_feed()));
        #[cfg(feature = "usb-audio")]
        Self::usb_audio_info(s);
        #[cfg(feature = "wifi-radio")]
        {
            let mut out = Buf { b: [0; 512], n: 0 };
            let _ = crate::wifi_radio::info(&mut out);
            let _ = s.send_slice(&out.b[..out.n]);
        }
        #[cfg(feature="pi400")] Self::reply(s,format_args!(" access={} settings=1 tx=disabled",["open","pin","hosts"][crate::settings::snapshot().access as usize]));
        #[cfg(feature="pi400")] Self::reply(s, format_args!(" netboot={} persistence={}", crate::netboot::ENABLED as u8, if crate::netboot::ENABLED { "readonly-export-to-build-host" } else { "card" }));
        Self::reply(s, format_args!(" pidebug={} settings_cap={}\n", cfg!(feature="pidebug") as u8, cardstore::settings::CAPABILITY));
    }
}

// Optional audio helpers stay after existing code to preserve other image hashes.
#[cfg(feature = "usb-audio")]
impl Ctl {
    fn usb_audio_command(&mut self, c: crate::usb_audio::Command) {
        self.audio_reply = crate::usb_audio::response(c);
        self.state = CtlState::UsbAudioOut { offset: 0 };
    }
    fn usb_audio_info(s: &mut tcp::Socket<'_>) {
        use core::fmt::Write;
        let mut reply = crate::usb_audio::Reply::new();
        let _ = write!(reply, " {}", crate::usb_audio::Info);
        let _ = s.send_slice(reply.as_bytes());
    }
}

// Gated hooks above share existing lines to preserve ordinary panic locations.
#[cfg(feature = "ic9700-regrank")]
mod regrank_transport {
    use super::*;
    pub fn poll(c: &mut Ctl, s: &mut tcp::Socket<'_>, now: u64, deadline: u64) -> bool {
        if s.send_capacity() - s.send_queue() < 128 { return false; }
        if let Some(n) = crate::regrank::EXCHANGE.take(&mut c.perf_output) {
            c.perf_len = n;
            let crc = hv_core::crc32::update(0, &c.perf_output[..n]);
            Ctl::reply(s, format_args!("ok {n} {crc:08x}\n"));
            c.state = CtlState::PerfOut { offset: 0 };
        } else if now >= deadline {
            crate::regrank::EXCHANGE.cancel();
            Ctl::reply(s, format_args!("err register owner timeout\n"));
            c.state = CtlState::Line;
        } else { return false; }
        true
    }
    pub fn command(c: &mut Ctl, s: &mut tcp::Socket<'_>, now: u64, phase: Option<u8>) {
        if let Some(phase) = phase {
            crate::regrank::PHASE.store(phase, Ordering::Release);
            Ctl::reply(s, format_args!("ok phase={phase}\n"));
        } else {
            match crate::regrank::EXCHANGE.request() {
                Ok(()) => c.state = CtlState::RegrankWait { deadline: now + 3_000_000 },
                Err(e) => Ctl::reply(s, format_args!("err {e}\n")),
            }
        }
    }
}
