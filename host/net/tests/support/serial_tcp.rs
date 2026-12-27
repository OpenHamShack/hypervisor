use bcm2710_net::{links::USB_CIV_PORT as PORT, serial7300::Service};
use smoltcp::{
    iface::{Config, Interface, SocketHandle, SocketSet, SocketStorage},
    phy::{Device, DeviceCapabilities, Medium, RxToken, TxToken},
    socket::tcp,
    time::Instant,
    wire::{EthernetAddress, HardwareAddress, IpCidr, Ipv4Address},
};
use std::{cell::RefCell, collections::VecDeque, rc::Rc};

type Queue = Rc<RefCell<VecDeque<Vec<u8>>>>;
struct Wire {
    rx: Queue,
    tx: Queue,
}
struct Rx(Vec<u8>);
struct Tx(Queue);
impl RxToken for Rx {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
        f(&self.0)
    }
}
impl TxToken for Tx {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut packet = vec![0; len];
        let r = f(&mut packet);
        self.0.borrow_mut().push_back(packet);
        r
    }
}
impl Device for Wire {
    type RxToken<'a> = Rx;
    type TxToken<'a> = Tx;
    fn receive(&mut self, _: Instant) -> Option<(Rx, Tx)> {
        self.rx
            .borrow_mut()
            .pop_front()
            .map(|p| (Rx(p), Tx(self.tx.clone())))
    }
    fn transmit(&mut self, _: Instant) -> Option<Tx> {
        Some(Tx(self.tx.clone()))
    }
    fn capabilities(&self) -> DeviceCapabilities {
        let mut c = DeviceCapabilities::default();
        c.medium = Medium::Ethernet;
        c.max_transmission_unit = 1514;
        c
    }
}

fn buffer() -> &'static mut [u8] {
    Box::leak(vec![0; 128].into_boxed_slice())
}
pub struct End {
    wire: Wire,
    iface: Interface,
    pub sockets: SocketSet<'static>,
}
impl End {
    fn new(mut wire: Wire, id: u8) -> Self {
        let mut c = Config::new(HardwareAddress::Ethernet(EthernetAddress([
            2, 0, 0, 0, 0, id,
        ])));
        c.random_seed = id as u64;
        let mut iface = Interface::new(c, &mut wire, Instant::ZERO);
        iface.update_ip_addrs(|a| {
            a.push(IpCidr::new(Ipv4Address::new(10, 0, 0, id).into(), 24))
                .unwrap();
        });
        let storage: Box<[SocketStorage; 2]> = Box::new(Default::default());
        Self {
            wire,
            iface,
            sockets: SocketSet::new(&mut Box::leak(storage)[..]),
        }
    }
    pub fn poll(&mut self, now: u64) {
        self.iface.poll(
            Instant::from_millis(now as i64),
            &mut self.wire,
            &mut self.sockets,
        );
    }
}
pub struct Transport {
    pub server: End,
    client: End,
    pub service: Service,
    handle: SocketHandle,
    ip: Ipv4Address,
}
impl Transport {
    pub fn new(id: u8) -> Self { Self::new_port(id, PORT) }
    pub fn new_port(id: u8, port: u16) -> Self {
        let a: Queue = Default::default();
        let b: Queue = Default::default();
        let mut server = End::new(
            Wire {
                rx: a.clone(),
                tx: b.clone(),
            },
            id,
        );
        let mut client = End::new(Wire { rx: b, tx: a }, id + 1);
        let service = Service::new_port(&mut server.sockets, buffer(), buffer(), id as usize / 2, port);
        let mut s = tcp::Socket::new(
            tcp::SocketBuffer::new(buffer()),
            tcp::SocketBuffer::new(buffer()),
        );
        s.set_nagle_enabled(false);
        let handle = client.sockets.add(s);
        Self {
            server,
            client,
            service,
            handle,
            ip: Ipv4Address::new(10, 0, 0, id),
        }
    }
    pub fn socket(&mut self) -> &mut tcp::Socket<'static> {
        self.client.sockets.get_mut(self.handle)
    }
    pub fn connect(&mut self, port: u16) {
        self.connect_to(PORT, port);
    }
    pub fn connect_to(&mut self, destination: u16, port: u16) {
        let ctx = self.client.iface.context();
        self.client
            .sockets
            .get_mut::<tcp::Socket>(self.handle)
            .connect(ctx, (self.ip, destination), port)
            .unwrap();
    }
    pub fn poll(&mut self, now: u64) {
        self.server.poll(now);
        self.client.poll(now);
    }
}
