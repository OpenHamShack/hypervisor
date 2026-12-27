use smoltcp::{
    iface::{Config, Interface, SocketSet, SocketStorage},
    phy::{self, DeviceCapabilities, Medium},
    socket::tcp,
    time::Instant,
    wire::{EthernetAddress, HardwareAddress, IpCidr, Ipv4Address},
};
use std::{cell::RefCell, collections::VecDeque, rc::Rc};
type Frames = Rc<RefCell<VecDeque<Vec<u8>>>>;
struct Nic {
    rx: Frames,
    tx: Frames,
}
struct Rx(Vec<u8>);
struct Tx(Frames);
impl phy::RxToken for Rx {
    fn consume<R, F: FnOnce(&[u8]) -> R>(self, f: F) -> R {
        f(&self.0)
    }
}
impl phy::TxToken for Tx {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, n: usize, f: F) -> R {
        let mut b = vec![0; n];
        let out = f(&mut b);
        self.0.borrow_mut().push_back(b);
        out
    }
}
impl phy::Device for Nic {
    type RxToken<'a> = Rx;
    type TxToken<'a> = Tx;
    fn receive(&mut self, _: Instant) -> Option<(Rx, Tx)> {
        let b = self.rx.borrow_mut().pop_front()?;
        Some((Rx(b), Tx(self.tx.clone())))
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
fn interface(nic: &mut Nic, id: u8) -> Interface {
    let cfg = Config::new(HardwareAddress::Ethernet(EthernetAddress([
        2, 0, 0, 0, 0, id,
    ])));
    let mut i = Interface::new(cfg, nic, Instant::from_millis(0));
    i.update_ip_addrs(|ips| {
        ips.push(IpCidr::new(Ipv4Address::new(10, 0, 0, id).into(), 24))
            .unwrap();
    });
    i
}
fn socket(tx: usize) -> tcp::Socket<'static> {
    let rx = Box::leak(vec![0; 8192].into_boxed_slice());
    let tx = Box::leak(vec![0; tx].into_boxed_slice());
    let mut s = tcp::Socket::new(tcp::SocketBuffer::new(rx), tcp::SocketBuffer::new(tx));
    s.set_nagle_enabled(false);
    s
}
