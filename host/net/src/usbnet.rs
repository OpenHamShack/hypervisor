//! Third interface in genet3: each port has independent socket storage,
//! while arbitration preserves one client per service across all three.
use super::*;
use crate::{
    genet_ctl,
    usb_ether::{self, Lease},
    usbeth3 as u,
};

macro_rules! buffers { ($($name:ident:$n:expr),* $(,)?) => { $(static mut $name: [u8; $n] = [0; $n];)* }; }
buffers!(UAUDIO_RX:256, UAUDIO_TX:8192);
buffers!(UCIV_RX:4096, UCIV_TX:4096, URF_RX:32768, URF_TX:4096, UFP_RX:4096, UFP_TX:4096, UPTR_RX:4096, UPTR_TX:256, UCTL_RX:65536, UCTL_TX:65536);
#[cfg(feature = "gdb")]
buffers!(UGDB_RX:4096, UGDB_TX:16384);
#[cfg(feature = "ft8tap")]
buffers!(UTAP_RX:256, UTAP_TX:8192);
static mut STORAGE: [SocketStorage<'static>; 10 + cfg!(feature="netboot") as usize + super::super::RSBA1_SOCKETS + GUEST_UDP_SLOTS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize] =
    [const { SocketStorage::EMPTY }; 10 + cfg!(feature="netboot") as usize + super::super::RSBA1_SOCKETS + GUEST_UDP_SLOTS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize];
static mut NTP: (
    [udp::PacketMetadata; 4],
    [udp::PacketMetadata; 4],
    [u8; 512],
    [u8; 512],
) = (
    [udp::PacketMetadata::EMPTY; 4],
    [udp::PacketMetadata::EMPTY; 4],
    [0; 512],
    [0; 512],
);

pub(super) struct Third {
    pub sockets: SocketSet<'static>,
    pub(super) iface: Option<Interface>,
    lease: Lease,
    address_mode:crate::settings::AddressMode<'static>,
    kept: Option<usb_ether::Address>,
    generation: u32,
    linked: bool,
    enabled: bool,
    rx: [u8; 2048],
    dhcp: smoltcp::iface::SocketHandle,
    civ: Service<2048, 4096>, #[cfg(feature = "guest-udp")] civ705: crate::civ705::Services,
    #[cfg(feature = "serial7300")]
    usb_civ: crate::serial7300::Service,
    #[cfg(feature = "serial9700")]
    data_civ: crate::serial7300::Service,
    rf: Service<65536, 4096>,
    fp: Service<2048, 4096>,
    pointer: PointerService,
    audio: AudioService,
    ctl: Ctl,
    ntp: smoltcp::iface::SocketHandle,
    #[cfg(feature = "gdb")]
    gdb: Service<4096, 16384>,
    #[cfg(feature = "ft8tap")]
    tap: TapService,
    pub diagnostics: genet_ctl::Session,
    #[cfg(feature = "guest-lan")]
    dns: Option<([Ipv4Address; 3], usize)>,
}
impl Third {
    #[cfg(feature="self-update")] pub fn update_idle(&self)->bool { matches!(self.ctl.state,CtlState::Line) && self.ctl.reset_at.is_none() }
    pub fn new() -> Self {
        let mut sockets = SocketSet::new(unsafe { &mut (&mut *(&raw mut STORAGE))[..] });
        let mut dhcp_socket = dhcpv4::Socket::new();
        let mut name = [0; 64];
        let n = ctl::RADIO.get(&mut name);
        dhcp_socket.set_outgoing_options(crate::roles::dhcp_options(core::str::from_utf8(&name[..n]).unwrap_or("")));
        let dhcp = sockets.add(dhcp_socket);
        macro_rules! sock {
            ($r:ident, $t:ident) => {
                sockets.add(unsafe { tcp_socket(&mut *(&raw mut $r), &mut *(&raw mut $t)) })
            };
        }
        let civ = Service {
            port: CIV_PORT,
            name: "CI-V over USB",
            link: { #[cfg(not(feature = "rsba1"))] { &CIV } #[cfg(feature = "rsba1")] { crate::rsba1::tcp_link() } },
            handle: sock!(UCIV_RX, UCIV_TX),
            client: false, auth: crate::access::Guard::new(),
        };
        #[cfg(feature = "serial7300")]
        let usb_civ = crate::serial7300::interface(&mut sockets, 2);
        #[cfg(feature = "serial9700")]
        let data_civ = crate::serial7300::data_interface(&mut sockets, 2);
        let rf = Service {
            port: RF_PORT,
            name: "RF over USB",
            link: &RF,
            handle: sock!(URF_RX, URF_TX),
            client: false, auth: crate::access::Guard::new(),
        };
        let fp = Service {
            port: FP_PORT,
            name: "fpctl over USB",
            link: &FP,
            handle: sock!(UFP_RX, UFP_TX),
            client: false, auth: crate::access::Guard::new(),
        };
        let pointer = PointerService::new(sock!(UPTR_RX, UPTR_TX));
        let ctl = Ctl::new(sock!(UCTL_RX, UCTL_TX));
        let audio = AudioService::new(sock!(UAUDIO_RX, UAUDIO_TX));
        #[cfg(feature = "gdb")]
        let gdb = Service {
            port: crate::links::GDB_PORT,
            name: "GDB over USB",
            link: &crate::links::GDB,
            handle: sock!(UGDB_RX, UGDB_TX),
            client: false, auth: crate::access::Guard::new(),
        };
        #[cfg(feature = "ft8tap")]
        let tap = TapService {
            handle: sock!(UTAP_RX, UTAP_TX),
            client: false,
        };
        let b = unsafe { &mut *(&raw mut NTP) };
        let mut ntp = udp::Socket::new(
            udp::PacketBuffer::new(&mut b.0[..], &mut b.2[..]),
            udp::PacketBuffer::new(&mut b.1[..], &mut b.3[..]),
        );
        // No host NTP listener on the radio interface.
        let ntp = sockets.add(ntp);
        hv_core::arch::dc_civac_range(ctl::USB_NOTE as u64, 24);
        let note = unsafe { &mut *(ctl::USB_NOTE as *mut [u8; 24]) };
        let kept = ctl::read_usb_note(note);
        note.fill(0);
        hv_core::arch::dc_civac_range(ctl::USB_NOTE as u64, 24);
        #[cfg(feature = "guest-udp")] let civ705 = unsafe { crate::civ705::interface(&mut sockets, 2) }; Self {
            sockets,
            iface: None,
            lease: Lease::default(),
            address_mode:crate::settings::AddressMode::default(),
            kept,
            generation: 0,
            linked: false,
            enabled: false,
            rx: [0; 2048],
            dhcp,
            civ, #[cfg(feature = "guest-udp")] civ705,
            #[cfg(feature = "serial7300")]
            usb_civ,
            #[cfg(feature = "serial9700")]
            data_civ,
            rf,
            fp,
            pointer,
            audio,
            ctl,
            ntp,
            #[cfg(feature = "gdb")]
            gdb,
            #[cfg(feature = "ft8tap")]
            tap,
            diagnostics: genet_ctl::Session::new(),
            #[cfg(feature = "guest-lan")]
            dns: None,
        }
    }
    pub fn prepare(&mut self) {
        crate::roles::PRESENT.store(u::mac().is_some(), Ordering::Relaxed);
        let enabled = crate::roles::policy().role(2).radio();
        if enabled != self.enabled {
            self.enabled = enabled;
            self.iface = None;
            self.lease = Lease::default();self.address_mode=crate::settings::AddressMode::default();
            self.kept = None;
            self.linked = false;
            self.sockets.get_mut::<dhcpv4::Socket>(self.dhcp).reset();
            u::frames().clear();
            self.publish();
        }
        // No debug listeners (including uploads/installs) exist on radio.
        for (_, socket) in self.sockets.iter_mut() {
            if let smoltcp::socket::Socket::Tcp(s) = socket {
                if matches!(s.listen_endpoint().port, 7300..=7309) { crate::roles::gate_tcp(s, false); }
            }
        }
    }
    pub fn poll(&mut self, now: u64, serial: u64) {
        let generation = u::GENERATION.load(Ordering::Relaxed);
        if generation != self.generation {
            self.generation = generation;
            self.iface = None;
            self.lease = Lease::default();self.address_mode=crate::settings::AddressMode::default();
            self.linked = false;
            self.sockets.get_mut::<dhcpv4::Socket>(self.dhcp).reset();
            for (_, s) in self.sockets.iter_mut() {
                if let smoltcp::socket::Socket::Tcp(s) = s {
                    s.abort();
                }
            }
            // Run disconnect handling before any other interface takes over.
            if self.civ.client {
                self.civ.step(&mut self.sockets);
            }
            if self.rf.client {
                self.rf.step(&mut self.sockets);
            }
            if self.fp.client {
                self.fp.step(&mut self.sockets);
            }
            if self.pointer.client {
                self.pointer.step(&mut self.sockets);
            }
            #[cfg(feature = "gdb")]
            if self.gdb.client {
                self.gdb.step(&mut self.sockets);
            }
            #[cfg(feature = "ft8tap")]
            if self.tap.client {
                self.tap.step(&mut self.sockets);
            }
            if self.audio.client { self.audio.step(&mut self.sockets, (now / 1000) as i64); }
            self.ctl.client = false;
            self.ctl.genet_command = None;
            if u::location().is_none() {
                self.kept = None;
            }
        }
        if !self.enabled { return; }
        if self.iface.is_none() {
            if let Some(mac) = u::mac() {
                let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(mac)));
                config.random_seed = serial ^ now ^ 0x5553_4245;
                let mut nic = usb_ether::Nic {
                    frames: u::frames(),
                    rx: &mut self.rx,
                };
                let mut iface = Interface::new(config, &mut nic, Instant::from_micros(now as i64));
                if let Some(a) = self.kept.take() {
                    self.lease.kept(&mut iface, a);
                    self.publish();
                }
                self.iface = Some(iface);
            }
        }
        if let Some(iface) = self.iface.as_mut() {
            let linked = u::MBPS.load(Ordering::Relaxed) != 0;
            if linked && !self.linked {
                self.sockets.get_mut::<dhcpv4::Socket>(self.dhcp).reset();
            }
            self.linked = linked;
            let desired=if now>=crate::settings::APPLY_AFTER.load(Ordering::Relaxed){crate::settings::ip(2)}else{self.address_mode.active()};
            let use_dhcp=self.address_mode.apply(desired,iface,&mut self.sockets,self.dhcp);
            if let Some(ip)=desired{self.lease.address=Some((ip.address,ip.prefix,ip.gateway));#[cfg(feature="guest-lan")] {self.dns=Some(([Ipv4Address::from(ip.dns),Ipv4Address::UNSPECIFIED,Ipv4Address::UNSPECIFIED],1));}}
            let mut nic = usb_ether::Nic {
                frames: u::frames(),
                rx: &mut self.rx,
            };
            iface.poll(
                Instant::from_micros(now as i64),
                &mut nic,
                &mut self.sockets,
            );
            self.address_mode.restore(&mut self.sockets,&mut self.dhcp);
            if let Some(event) = if use_dhcp {self.sockets.get_mut::<dhcpv4::Socket>(self.dhcp).poll()}else{None} {
                #[cfg(feature = "guest-lan")]
                if let dhcpv4::Event::Configured(c) = &event {
                    let mut a = [Ipv4Address::UNSPECIFIED; 3];
                    let mut n = 0;
                    for ip in c.dns_servers.iter().take(3) {
                        a[n] = *ip;
                        n += 1;
                    }
                    self.dns = Some((a, n));
                }
                if self.lease.event(iface, event) {
                    self.publish();
                    if let Some((ip, prefix, _)) = self.lease.address {
                        print_line(format_args!(
                            "net: USB Ethernet address {}/{prefix} by DHCP; radio services only",
                            Ipv4Address::from(ip)
                        ));
                    }
                }
            }
            if desired.is_some(){self.publish();}
        }
    }
    #[cfg(feature = "guest-lan")]
    pub fn dns(&mut self, guest: &mut GuestUdp) {
        if let Some((a, n)) = self.dns.take() {
            guest.dns_servers(&mut self.sockets, 2, a.into_iter().take(n));
        }
    }
    fn publish(&self) {
        let note = self
            .lease
            .address
            .map_or([0; 24], |a| ctl::usb_note(a.0, a.1, a.2));
        u::ADDRESS.store(
            self.lease.address.map_or(0, |a| u32::from_be_bytes(a.0)),
            Ordering::Relaxed,
        );
        unsafe {
            core::ptr::copy_nonoverlapping(note.as_ptr(), ctl::USB_NOTE as *mut u8, 24);
        }
        hv_core::arch::dc_civac_range(ctl::USB_NOTE as u64, 24);
    }
    pub fn services(
        &mut self,
        civ: &mut Service<2048, 4096>,
        rf: &mut Service<65536, 4096>,
        fp: &mut Service<2048, 4096>,
        pointer: &mut PointerService,
        se: &mut SocketSet,
        #[cfg(feature = "wifi")] wifi: (
            &mut Service<2048, 4096>,
            &mut Service<65536, 4096>,
            &mut Service<2048, 4096>,
            &mut PointerService,
            &mut SocketSet,
        ),
    ) {
        #[cfg(feature = "wifi")]
        let (wciv, wrf, wfp, wpointer, sw) = wifi;
        #[cfg(feature = "guest-udp")] self.civ705.step(&mut self.sockets); many(
            civ,
            se,
            &mut self.civ,
            &mut self.sockets,
            #[cfg(feature = "wifi")]
            (wciv, sw),
        );
        many(
            rf,
            se,
            &mut self.rf,
            &mut self.sockets,
            #[cfg(feature = "wifi")]
            (wrf, sw),
        );
        many(
            fp,
            se,
            &mut self.fp,
            &mut self.sockets,
            #[cfg(feature = "wifi")]
            (wfp, sw),
        );
        many(
            pointer,
            se,
            &mut self.pointer,
            &mut self.sockets,
            #[cfg(feature = "wifi")]
            (wpointer, sw),
        );
    }
    #[cfg(feature = "ft8tap")]
    pub fn tap(
        &mut self,
        eth: &mut TapService,
        se: &mut SocketSet,
        #[cfg(feature = "wifi")] wifi: (&mut TapService, &mut SocketSet),
    ) {
        many(
            eth,
            se,
            &mut self.tap,
            &mut self.sockets,
            #[cfg(feature = "wifi")]
            wifi,
        );
    }
    #[cfg(feature = "serial7300")]
    pub fn serial7300(&mut self, eth: &mut crate::serial7300::Service, se: &mut SocketSet<'static>,
        #[cfg(feature = "wifi")] wifi: (&mut crate::serial7300::Service, &mut SocketSet<'static>)) {
        let enabled = crate::serial7300::enabled();
        crate::serial7300::Service::arbitrate(&mut [
            (eth, se, enabled && crate::roles::policy().role(0).debug()),
            #[cfg(feature = "wifi")]
            (wifi.0, wifi.1, enabled && crate::roles::policy().role(1).debug()),
            (&mut self.usb_civ, &mut self.sockets, enabled && crate::roles::policy().role(2).debug())],
            &crate::links::USB_CIV);
    }
    #[cfg(feature = "serial9700")]
    pub fn data9700(&mut self, eth: &mut crate::serial7300::Service, se: &mut SocketSet<'static>,
        #[cfg(feature = "wifi")] wifi: (&mut crate::serial7300::Service, &mut SocketSet<'static>)) {
        let enabled = crate::serial7300::data_enabled();
        crate::serial7300::Service::arbitrate(&mut [
            (eth, se, enabled && crate::roles::policy().role(0).debug()),
            #[cfg(feature = "wifi")]
            (wifi.0, wifi.1, enabled && crate::roles::policy().role(1).debug()),
            (&mut self.data_civ, &mut self.sockets, enabled && crate::roles::policy().role(2).debug())],
            &crate::links::DATA_CIV);
    }
    pub fn audio(&mut self, eth: &mut AudioService, se: &mut SocketSet,
        #[cfg(feature = "wifi")] wifi: (&mut AudioService, &mut SocketSet)) {
        many(eth, se, &mut self.audio, &mut self.sockets, #[cfg(feature = "wifi")] wifi);
    }
    #[cfg(feature = "gdb")]
    pub fn gdb(
        &mut self,
        eth: &mut Service<4096, 16384>,
        se: &mut SocketSet,
        #[cfg(feature = "wifi")] wifi: (&mut Service<4096, 16384>, &mut SocketSet),
    ) {
        many(
            eth,
            se,
            &mut self.gdb,
            &mut self.sockets,
            #[cfg(feature = "wifi")]
            wifi,
        );
    }
    pub fn commands(
        &mut self,
        ctl: &mut Ctl,
        sockets: &mut SocketSet,
        mut eth: Option<&mut Eth>,
        address: Option<usb_ether::Address>,
        now: u64,
    ) {
        if let Some(c) = ctl.genet_command {
            let socket = sockets.get_mut::<tcp::Socket>(ctl.handle);
            if !socket.is_active() {
                ctl.genet_command = None;
                self.diagnostics.cancel();
                return;
            }
            if socket.send_capacity() - socket.send_queue() < 2048 {
                return;
            }
            if let Some(reply) = self
                .diagnostics
                .execute(eth.as_deref_mut(), c, address, now)
            {
                let _ = socket.send_slice(&reply.bytes[..reply.len]);
                ctl.genet_command = None;
                if let Some(e) = eth.as_ref() {
                    LINK_MBPS.store(
                        match e.link() {
                            genet::Link::Up { mbps, .. } => mbps as u32,
                            _ => 0,
                        },
                        Ordering::Relaxed,
                    );
                }
            }
        }
    }
    pub fn resetting(&self, now: u64) -> bool {
        self.ctl.reset_at.is_some_and(|t| now >= t)
    }
    pub fn control(
        &mut self,
        eth: &mut Ctl,
        se: &mut SocketSet,
        #[cfg(feature = "wifi")] wifi: (&mut Ctl, &mut SocketSet),
        now: u64,
    ) {
        #[cfg(feature = "wifi")]
        let (w, sw) = wifi;
        self.sockets.get_mut::<tcp::Socket>(self.ctl.handle).abort();
        self.ctl.client = false;
        self.ctl.genet_command = None;
        let usb_busy = false;
        let wifi_busy = {
            #[cfg(feature = "wifi")]
            {
                w.client
            }
            #[cfg(not(feature = "wifi"))]
            {
                false
            }
        };
        if (usb_busy || wifi_busy) && eth.reset_at.is_none() {
            refuse(se, eth.handle);
        } else {
            eth.step(se, now);
        }
        #[cfg(feature = "wifi")]
        if (usb_busy || eth.client) && w.reset_at.is_none() {
            refuse(sw, w.handle);
        } else {
            w.step(sw, now);
        }
        if (eth.client || wifi_busy) && self.ctl.reset_at.is_none() {
            refuse(&mut self.sockets, self.ctl.handle);
        } else {
            self.sockets.get_mut::<tcp::Socket>(self.ctl.handle).abort();
        }
    }
    pub fn time(
        &mut self,
        time: &mut NetTime,
        se: &mut SocketSet,
        eth_ok: bool,
        router: [u8; 4],
        now: u64,
        #[cfg(feature = "wifi")] wifi: (&mut SocketSet, smoltcp::iface::SocketHandle, [u8; 4]),
    ) {
        time.take(now, se);
        #[cfg(feature = "wifi")]
        let (sw, wh, wr) = wifi;
        #[cfg(feature = "wifi")]
        time.take_on(now, sw, wh);
        if eth_ok {
            time.ask(now, se, None, true, router);
        } else {
            #[cfg(feature = "wifi")]
            time.ask(
                now,
                sw,
                Some(wh),
                crate::roles::policy().role(1).debug() && crate::wifi::ADDRESS.load(Ordering::Relaxed) != 0,
                wr,
            );
        }
    }
}
fn many<P: Port>(
    e: &mut P,
    se: &mut SocketSet,
    u: &mut P,
    su: &mut SocketSet,
    #[cfg(feature = "wifi")] wifi: (&mut P, &mut SocketSet),
) {
    #[cfg(feature = "wifi")]
    let (w, sw) = wifi;
    if !crate::roles::gate_tcp(su.get_mut::<tcp::Socket>(u.handle()), crate::roles::policy().role(2).debug()) {
        if u.busy() { u.run(su); su.get_mut::<tcp::Socket>(u.handle()).abort(); }
        #[cfg(feature = "wifi")]
        { super::pair(e, se, w, sw); }
        #[cfg(not(feature = "wifi"))]
        { e.run(se); }
        return;
    }
    let wb = {
        #[cfg(feature = "wifi")]
        {
            w.busy()
        }
        #[cfg(not(feature = "wifi"))]
        {
            false
        }
    };
    if u.busy() || wb {
        refuse(se, e.handle());
    } else {
        e.run(se);
    }
    #[cfg(feature = "wifi")]
    if u.busy() || e.busy() {
        refuse(sw, w.handle());
    } else {
        w.run(sw);
    }
    if e.busy() || wb {
        refuse(su, u.handle());
    } else {
        u.run(su);
    }
}
impl Ctl {
    pub(crate) fn usb_info(&mut self, s: &mut tcp::Socket) {
        let mut out = genet_ctl::Reply {
            bytes: [0; 2048],
            len: 0,
        };
        use core::fmt::Write;
        let (mut tag, mut radio) = ([0; 64], [0; 64]);
        let tn = ctl::TAG.get(&mut tag);
        let rn = ctl::RADIO.get(&mut radio);
        let sd = ctl::SD_STATE.load(Ordering::Acquire);
        let sdw = if sd == 0 {
            "none"
        } else if sd & ctl::SD_IN != 0 {
            "in"
        } else {
            "out"
        };
        let a = Ipv4Address::from(u::ADDRESS.load(Ordering::Relaxed).to_be_bytes());
        let _ = write!(
            out,
            "ok tag={} radio={} flash={} eeprom={} sd={sdw}:{} flashlog={},{} lcd={},{},{} usb_eth={} usb_chip={} usb_speed={} usb_addr={} {} audio_clients={} audio_dropped={} audio_channels={}",
            core::str::from_utf8(&tag[..tn]).unwrap_or("?"),
            core::str::from_utf8(&radio[..rn]).unwrap_or("?"),
            ctl::FLASH.get().1,
            ctl::EEPROM.get().1,
            sd & 0x3fff_ffff,
            ctl::FLASH_ERASES.load(Ordering::Relaxed),
            ctl::FLASH_PROGRAMS.load(Ordering::Relaxed),
            ctl::LCD_GEOM[0].load(Ordering::Relaxed),
            ctl::LCD_GEOM[1].load(Ordering::Relaxed),
            ctl::LCD_GEOM[2].load(Ordering::Relaxed),
            if u::location().is_none() {
                "absent"
            } else if u::MBPS.load(Ordering::Relaxed) == 0 {
                "down"
            } else {
                "up"
            },
            u::chip(),
            u::MBPS.load(Ordering::Relaxed),
            a,
            network_words(),
            crate::links::AUDIO.clients.load(Ordering::Relaxed),
            crate::links::AUDIO.dropped.load(Ordering::Relaxed),
            crate::links::AUDIO.channels()
        );
        let _ = s.send_slice(&out.bytes[..out.len]);
        Self::info_extra(s);
    }
}

fn network_words() -> genet_ctl::Reply {
    use core::fmt::Write;
    let mut out = genet_ctl::Reply { bytes: [0; 2048], len: 0 };
    let p = crate::roles::policy();
    let ip = |a: u32| Ipv4Address::from(a.to_be_bytes());
    let _ = write!(out, "layout={} builtin_role={} builtin_addr={} usb_role={} debug_addr={} radio_addr={}",
        p.layout.word(), p.role(0).word(), ip(crate::roles::BUILTIN_ADDR.load(Ordering::Relaxed)),
        p.role(2).word(), ip(ADDRESS.load(Ordering::Relaxed)), ip(crate::roles::RADIO_ADDR.load(Ordering::Relaxed)));
    #[cfg(feature = "wifi")]
    let _ = write!(out, " wifi_role={} wifi_addr={}", p.role(1).word(), ip(crate::wifi::ADDRESS.load(Ordering::Relaxed)));
    out
}
impl core::fmt::Display for genet_ctl::Reply {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("?"))
    }
}
impl Ctl {
    pub(crate) fn net_command(&mut self, socket: &mut impl super::Reply, command: crate::roles::Command) {
        use crate::roles::{self, Command};
        let result = match command {
            Command::Roles => Ok(()),
            Command::Layout(layout) => {
                card().and_then(|d|crate::settings::modify_on(d,|cfg|{cfg.split=layout==roles::Layout::Split;Ok(())}))
            }
            Command::Link(up) if roles::policy().role(2).radio() => u::configure(Some(up), None),
            Command::Speed(speed) if roles::policy().role(2).radio() => u::configure(None, Some(speed)),
            _ => Err("no separate radio interface; use split with an adapter"),
        };
        match result {
            Ok(()) => { let out = network_words(); let _ = socket.send_slice(b"ok "); let _ = socket.send_slice(&out.bytes[..out.len]); let _ = socket.send_slice(b"\n"); }
            Err(e) => Self::reply(socket, format_args!("err {e}\n")),
        }
    }
}

static mut ETH_STORAGE: [SocketStorage<'static>; 10 + cfg!(feature="netboot") as usize + super::super::RSBA1_SOCKETS + GUEST_UDP_SLOTS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize] =
    [const { SocketStorage::EMPTY }; 10 + cfg!(feature="netboot") as usize + super::super::RSBA1_SOCKETS + GUEST_UDP_SLOTS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize];
static mut WIFI_STORAGE: [SocketStorage<'static>; 10 + cfg!(feature = "wifi-radio") as usize + super::super::RSBA1_SOCKETS + GUEST_UDP_SLOTS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize] =
    [const { SocketStorage::EMPTY }; 10 + cfg!(feature = "wifi-radio") as usize + super::super::RSBA1_SOCKETS + GUEST_UDP_SLOTS + (1 + 4) * cfg!(feature = "guest-udp") as usize + cfg!(feature = "serial7300") as usize + cfg!(feature = "serial9700") as usize];
/// All three banks have the same lifetime for the IC-705 guest bridge.
pub(super) fn storage(i: usize) -> &'static mut [SocketStorage<'static>] {
    unsafe {
        if i == 0 {
            &mut (&mut *(&raw mut ETH_STORAGE))[..]
        } else {
            &mut (&mut *(&raw mut WIFI_STORAGE))[..]
        }
    }
}
