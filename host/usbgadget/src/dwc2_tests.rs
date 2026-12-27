use super::*;
use crate::dwc2::{Dwc2, Registers};
use core::cell::RefCell;
struct Regs {
    words: RefCell<[u32; 0x1100 / 4]>,
    writes: Vec<(usize, u32)>,
    rx: RefCell<VecDeque<u32>>,
    status: RefCell<VecDeque<u32>>,
    stuck: bool,
}
impl Regs {
    fn new() -> Self {
        let mut w = [0; 0x1100 / 4];
        w[0] = 1 << 19; // host VBUS
        w[0x040 / 4] = 0x4f54_280a;
        w[0x048 / 4] = 3 << 10;
        w[0x04c / 4] = 1024 << 16;
        w[0x050 / 4] = (1 << 25) | (3 << 26);
        w[0x010 / 4] = 1 << 31;
        w[0x808 / 4] = 2;
        for ep in 0..4 {
            w[(0x918 + ep * 0x20) / 4] = 64;
        }
        Self {
            words: RefCell::new(w),
            writes: vec![],
            rx: RefCell::new(VecDeque::new()),
            status: RefCell::new(VecDeque::new()),
            stuck: false,
        }
    }
    fn put(&self, o: usize, v: u32) {
        self.words.borrow_mut()[o / 4] = v;
    }
    fn receive(&self, ep: u8, kind: u32, data: &[u8]) {
        self.status
            .borrow_mut()
            .push_back(ep as u32 | (data.len() as u32) << 4 | kind << 17);
        for c in data.chunks(4) {
            let mut b = [0; 4];
            b[..c.len()].copy_from_slice(c);
            self.rx.borrow_mut().push_back(u32::from_le_bytes(b));
        }
    }
}
impl Registers for Regs {
    fn read(&self, o: usize) -> u32 {
        if o == 0x020 {
            return self.status.borrow_mut().pop_front().unwrap_or(0);
        }
        if o == 0x1000 {
            return self.rx.borrow_mut().pop_front().unwrap_or(0);
        }
        let v = self.words.borrow()[o / 4];
        if o == 0x014 && !self.status.borrow().is_empty() {
            v | (1 << 4)
        } else {
            v
        }
    }
    fn write(&mut self, o: usize, v: u32) {
        self.writes.push((o, v));
        if o >= 0x1000 {
            return;
        }
        let mut w = self.words.borrow_mut();
        if o == 0x010 && !self.stuck {
            w[o / 4] = 1 << 31;
        } else if o == 0x014 || o == 4 || ((0x900..0xc00).contains(&o) && o & 0x1f == 8) {
            w[o / 4] &= !v;
        } else if (0x900..0xc00).contains(&o) && o & 0x1f == 0 && v & (1 << 30) != 0 {
            w[o / 4] = v & !(1 << 31);
        } else {
            w[o / 4] = v;
        }
    }
    fn delay_us(&mut self, _us: u32) {}
}
#[test]
fn programs_device_mode_full_speed_fifos_and_pio_without_touching_host_or_dma() {
    let mut c = Dwc2::new(Regs::new());
    assert!(c.connect().is_err());
    c.init().unwrap();
    c.connect().unwrap();
    assert_eq!(c.registers.read(0x00c) & (3 << 29), 1 << 30);
    assert_eq!(c.registers.read(0x800) & 3, 1);
    assert_eq!(c.registers.read(0x008), 0);
    assert_eq!(c.registers.read(0x024), 128);
    assert_eq!(c.registers.read(0x10c), (64 << 16) | 208);
    assert!(
        c.registers
            .writes
            .iter()
            .all(|(a, _)| !(0x400..0x800).contains(a))
    );
    assert!(
        c.registers
            .writes
            .iter()
            .all(|(a, _)| !(0x900..0xc00).contains(a) || a & 0x1f != 0x14)
    );
    c.configure(true);
    c.audio_alt(true, true);
    c.registers.put(0x808, 2); // current even frame
    assert!(c.write_in(3, &[1, 2, 3]));
    assert!(!c.ready(3));
    assert_eq!(c.registers.read(0x970), (1 << 29) | (1 << 19) | 3);
    assert!(c.registers.writes.contains(&(0x4000, 0x0003_0201)));
    assert_ne!(c.registers.read(0x960) & (1 << 29), 0);
    c.registers.put(0x968, 1);
    assert_eq!(c.event(&mut [0; 128]), Event::InComplete(3));
    assert!(c.ready(3));
}
#[test]
fn timeouts_and_unsupported_hardware_leave_the_pullup_disconnected() {
    let mut r = Regs::new();
    r.stuck = true;
    r.put(0x010, 0);
    let mut c = Dwc2::new(r);
    assert!(c.init().is_err());
    assert!(c.connect().is_err());
    assert_ne!(c.registers.read(0x804) & 2, 0);
    let r = Regs::new();
    r.put(0x050, 0);
    let mut c = Dwc2::new(r);
    assert!(c.init().is_err());
    assert!(c.connect().is_err());
}
#[test]
fn fifo_setup_out_packets_and_status_ack_have_correct_event_order() {
    let mut c = Dwc2::new(Regs::new());
    c.init().unwrap();
    c.connect().unwrap();
    c.registers.receive(0, 6, &[0, 5, 42, 0, 0, 0, 0, 0]);
    c.registers.put(0x908, 1);
    let mut b = [0; 128];
    assert_eq!(c.event(&mut b), Event::InComplete(0));
    assert_eq!(
        c.event(&mut b),
        Event::Setup(Setup {
            kind: 0,
            request: 5,
            value: 42,
            index: 0,
            length: 0
        })
    );
    c.registers.receive(1, 2, &[9, 8, 7, 6, 5]);
    assert_eq!(c.event(&mut b), Event::Out { ep: 1, len: 5 });
    assert_eq!(&b[..5], &[9, 8, 7, 6, 5]);
    c.address(42);
    c.registers.put(0x014, 1 << 12);
    assert_eq!(c.event(&mut b), Event::Reset);
    c.reset();
    assert_eq!(c.registers.read(0x800) & (0x7f << 4), 0);
}
#[test]
fn fake_register_host_enumerates_the_real_backend() {
    let b = Bridge::new();
    let mut c = Dwc2::new(Regs::new());
    c.init().unwrap();
    c.connect().unwrap();
    let mut d = Device::new(c, &b, ID, 0x98).unwrap();
    d.controller
        .registers
        .receive(0, 6, &[0x80, 6, 0, 1, 0, 0, 18, 0]);
    d.poll();
    assert_eq!(d.controller.registers.read(0x910), (1 << 19) | 18);
    let words: Vec<_> = d
        .controller
        .registers
        .writes
        .iter()
        .filter(|(a, _)| *a == 0x1000)
        .map(|(_, v)| *v)
        .collect();
    let bytes: Vec<_> = words
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .take(18)
        .collect();
    assert_eq!(bytes, ID.device());
    d.controller.registers.put(0x908, 1);
    d.poll();
    d.controller.registers.receive(0, 2, &[]);
    d.poll();
    d.controller
        .registers
        .receive(0, 6, &[0, 5, 42, 0, 0, 0, 0, 0]);
    d.poll();
    assert_eq!(d.controller.registers.read(0x800) & (0x7f << 4), 0);
    d.controller.registers.put(0x908, 1);
    d.poll();
    assert_eq!((d.controller.registers.read(0x800) >> 4) & 0x7f, 42);
}

#[test]
fn vbus_loss_disconnects_and_later_vbus_allows_attachment() {
    let mut c = Dwc2::new(Regs::new());
    c.init().unwrap();
    c.connect().unwrap();
    assert_eq!(c.registers.read(0x804) & 2, 0);
    c.registers.put(0, 0);
    assert_eq!(c.event(&mut [0; 128]), Event::Disconnect);
    assert_ne!(c.registers.read(0x804) & 2, 0);
    c.registers.put(0, 1 << 19);
    assert_eq!(c.event(&mut [0; 128]), Event::Progress);
    assert_eq!(c.registers.read(0x804) & 2, 0);
}

#[test]
fn ep0_retries_when_fifo_space_arrives_without_a_completion_interrupt() {
    let bridge = Bridge::new();
    let mut c = Dwc2::new(Regs::new());
    c.init().unwrap();
    c.connect().unwrap();
    let mut d = Device::new(c, &bridge, ID, 0x98).unwrap();
    d.controller.registers.put(0x918, 0);
    d.controller
        .registers
        .receive(0, 6, &[0x80, 6, 0, 1, 0, 0, 18, 0]);
    d.poll();
    assert_eq!(d.controller.registers.read(0x910), 0);
    d.controller.registers.put(0x918, 64);
    d.poll();
    assert_eq!(d.controller.registers.read(0x910), (1 << 19) | 18);
}

#[test]
fn ic9700_checks_extra_endpoints_and_fifo_space_before_attach() {
    use crate::descriptors::Profile;
    let mut d = Dwc2::with_profile(Regs::new(), Profile::Ic9700);
    assert!(d.init().is_err()); // legacy 3 nonzero endpoints cannot fit
    let r = Regs::new();
    r.put(0x048, 5 << 10);
    r.put(0x050, (1 << 25) | (5 << 26));
    r.put(0x04c, 319 << 16);
    let mut d = Dwc2::with_profile(r, Profile::Ic9700);
    assert!(d.init().is_err());
    d.registers.put(0x04c, 320 << 16);
    assert!(d.init().is_ok());
    assert_eq!(d.registers.read(0x110), (32 << 16) | 272);
    assert_eq!(d.registers.read(0x114), (16 << 16) | 304);
    d.configure(true);
    assert_ne!(d.registers.read(0x980) & (1 << 15), 0); // IN4 CDC B
    assert_ne!(d.registers.read(0xb80) & (1 << 15), 0); // OUT4 CDC B
    assert_eq!(d.registers.read(0xb60) & (1 << 15), 0); // OUT3 absent
    d.audio_alt(true, true);
    assert_eq!(d.registers.read(0x960) & 0x7ff, 196);
    d.audio_alt(false, true);
    assert_eq!(d.registers.read(0xb60) & (1 << 15), 0);
}
