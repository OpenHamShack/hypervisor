//! The third interface's bounded frame queues and address lifecycle.
//! No controller or physical addresses here, so host tests poll the same
//! smoltcp device and DHCP handling as core 3.
use smoltcp::{
    iface::Interface,
    phy::{self, DeviceCapabilities, Medium},
    socket::dhcpv4,
    time::Instant,
    wire::{IpCidr, Ipv4Address},
};

pub const MTU: usize = 1514;
const DEPTH: usize = 4;
struct Queue {
    frames: [[u8; MTU]; DEPTH],
    lengths: [usize; DEPTH],
    head: usize,
    n: usize,
}
impl Queue {
    const fn new() -> Self {
        Self {
            frames: [[0; MTU]; DEPTH],
            lengths: [0; DEPTH],
            head: 0,
            n: 0,
        }
    }
    fn push(&mut self, frame: &[u8]) -> bool {
        if self.n == DEPTH || frame.len() > MTU {
            return false;
        }
        let at = (self.head + self.n) % DEPTH;
        self.frames[at][..frame.len()].copy_from_slice(frame);
        self.lengths[at] = frame.len();
        self.n += 1;
        true
    }
    fn pop(&mut self, out: &mut [u8]) -> Option<usize> {
        if self.n == 0 {
            return None;
        }
        let len = self.lengths[self.head];
        if len > out.len() {
            return None;
        }
        out[..len].copy_from_slice(&self.frames[self.head][..len]);
        self.head = (self.head + 1) % DEPTH;
        self.n -= 1;
        Some(len)
    }
}
pub struct Frames {
    rx: Queue,
    tx: Queue,
    pub linked: bool,
}
impl Frames {
    pub const fn new() -> Self {
        Self {
            rx: Queue::new(),
            tx: Queue::new(),
            linked: false,
        }
    }
    pub fn clear(&mut self) {
        *self = Self::new();
    }
    pub fn received(&mut self, frame: &[u8]) -> bool {
        self.rx.push(frame)
    }
    pub fn outgoing(&mut self, out: &mut [u8]) -> Option<usize> {
        self.tx.pop(out)
    }
    pub fn rx_room(&self) -> bool {
        self.rx.n < DEPTH
    }
}
pub struct Nic<'a> {
    pub frames: &'a mut Frames,
    pub rx: &'a mut [u8; 2048],
}
pub struct Rx<'a>(&'a [u8]);
pub struct Tx<'a>(&'a mut Queue);
impl phy::RxToken for Rx<'_> {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
        f(self.0)
    }
}
impl phy::TxToken for Tx<'_> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut frame = [0; MTU];
        let r = f(&mut frame[..len]);
        self.0.push(&frame[..len]);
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
    fn receive(&mut self, _: Instant) -> Option<(Rx<'_>, Tx<'_>)> {
        if !self.frames.linked || self.frames.tx.n == DEPTH {
            return None;
        }
        let n = self.frames.rx.pop(self.rx)?;
        Some((Rx(&self.rx[..n]), Tx(&mut self.frames.tx)))
    }
    fn transmit(&mut self, _: Instant) -> Option<Tx<'_>> {
        (self.frames.linked && self.frames.tx.n < DEPTH).then_some(Tx(&mut self.frames.tx))
    }
    fn capabilities(&self) -> DeviceCapabilities {
        let mut c = DeviceCapabilities::default();
        c.medium = Medium::Ethernet;
        c.max_transmission_unit = MTU;
        c.max_burst_size = Some(1);
        c
    }
}
pub type Address = ([u8; 4], u8, [u8; 4]);
#[derive(Default)]
pub struct Lease {
    pub address: Option<Address>,
    owned: bool,
}
impl Lease {
    pub fn apply(iface: &mut Interface, a: Option<Address>) {
        iface.update_ip_addrs(|ips| {
            ips.clear();
            if let Some((ip, p, _)) = a {
                let _ = ips.push(IpCidr::new(Ipv4Address::from(ip).into(), p));
            }
        });
        iface.routes_mut().remove_default_ipv4_route();
        if let Some((_, _, r)) = a.filter(|a| a.2 != [0; 4]) {
            let _ = iface
                .routes_mut()
                .add_default_ipv4_route(Ipv4Address::from(r));
        }
    }
    pub fn kept(&mut self, iface: &mut Interface, address: Address) {
        self.address = Some(address);
        Self::apply(iface, self.address);
    }
    /// Returns true when an address/note needs publishing. The initial
    /// Deconfigured event must preserve a note inherited across netboot.
    pub fn event(&mut self, iface: &mut Interface, event: dhcpv4::Event<'_>) -> bool {
        match event {
            dhcpv4::Event::Configured(c) => {
                self.owned = true;
                self.address = Some((
                    c.address.address().octets(),
                    c.address.prefix_len(),
                    c.router.map_or([0; 4], |r| r.octets()),
                ));
            }
            dhcpv4::Event::Deconfigured if !self.owned => return false,
            dhcpv4::Event::Deconfigured => {
                self.address = None;
                self.owned = false;
            }
        }
        Self::apply(iface, self.address);
        true
    }
}
