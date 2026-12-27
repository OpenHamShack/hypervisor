//! A host drives real SETUP/data/status sequencing into the peripheral
//! engine. Fixtures are synthetic; no radio/firmware or D3XX driver is used.
use bcm2710_usb::{
    device::*,
    dwc2_device::{Dwc2Device, Error, Registers},
};
use std::collections::BTreeMap;

const ID: Identity = Identity {
    vendor: 0xcafe,
    product: 0x0001,
    revision: 0x0100,
};

fn setup(kind: u8, request: u8, value: u16, index: u16, length: u16) -> [u8; 8] {
    let [vl, vh] = value.to_le_bytes();
    let [il, ih] = index.to_le_bytes();
    let [ll, lh] = length.to_le_bytes();
    [kind, request, vl, vh, il, ih, ll, lh]
}

#[derive(Default)]
struct FakeController {
    address: u8,
    configurations: Vec<(bool, Speed)>,
}

impl Controller for FakeController {
    fn set_address(&mut self, address: u8) {
        self.address = address;
    }
    fn configuration_supported(&self, _: Speed) -> bool {
        true
    }
    fn set_configured(&mut self, configured: bool, speed: Speed) {
        self.configurations.push((configured, speed));
    }
}

struct Host(Device<FakeController>);

impl Host {
    fn new(speed: Speed) -> Self {
        let mut device = Device::new(FakeController::default(), ID);
        device.bus_reset(speed);
        Self(device)
    }

    fn read(&mut self, packet: [u8; 8]) -> Vec<u8> {
        let Action::In { bytes, len } = self.0.setup(packet) else {
            panic!("expected data IN")
        };
        assert!(len <= u16::from_le_bytes([packet[6], packet[7]]) as usize);
        assert_eq!(self.0.in_complete(), Action::ReceiveStatus);
        assert_eq!(self.0.out_status(0), Action::Idle);
        bytes[..len].to_vec()
    }

    fn write(&mut self, packet: [u8; 8]) {
        assert!(matches!(self.0.setup(packet), Action::In { len: 0, .. }));
        assert_eq!(self.0.in_complete(), Action::Idle);
    }

    fn address(&mut self) {
        self.write(setup(0, 5, 7, 0, 0));
    }
    fn configure(&mut self) {
        self.write(setup(0, 9, 1, 0, 0));
    }
}

#[test]
fn host_enumerates_both_speeds_and_walks_the_synthetic_pipe_layout() {
    for (speed, mps, other_mps) in [(Speed::High, 512, 64), (Speed::Full, 64, 512)] {
        let mut h = Host::new(speed);
        let first = h.read(setup(0x80, 6, 0x100, 0, 8));
        assert_eq!(first, [18, 1, 0, 2, 0, 0, 0, 64]);
        h.address();
        let device = h.read(setup(0x80, 6, 0x100, 0, 255));
        assert_eq!(device.len(), 18);
        assert_eq!(&device[8..14], &[0xfe, 0xca, 1, 0, 0, 1]);
        assert_eq!(device[17], 1);
        let header = h.read(setup(0x80, 6, 0x200, 0, 9));
        let total = u16::from_le_bytes([header[2], header[3]]);
        let cfg = h.read(setup(0x80, 6, 0x200, 0, total));
        assert_eq!(cfg.len(), usize::from(total));
        assert!(bcm2710_usb::well_formed(&cfg));
        assert_eq!(&cfg[4..9], &[1, 1, 0, 0xc0, 1]);
        assert_eq!(&cfg[9..18], &[9, 4, 0, 0, 3, 0xff, 0, 0, 0]);
        let endpoints: Vec<_> = bcm2710_usb::descriptors(&cfg)
            .filter(|d| d[1] == 5)
            .collect();
        assert_eq!(
            endpoints.iter().map(|d| d[2]).collect::<Vec<_>>(),
            [0x02, 0x82, 0x84]
        );
        for e in endpoints {
            assert_eq!(e[3], 2, "bulk, never a host-to-radio audio endpoint");
            assert_eq!(u16::from_le_bytes([e[4], e[5]]), mps);
        }
        let qualifier = h.read(setup(0x80, 6, 0x600, 0, 10));
        assert_eq!(qualifier, [10, 6, 0, 2, 0, 0, 0, 64, 1, 0]);
        let other = h.read(setup(0x80, 6, 0x700, 0, 255));
        assert_eq!(other[1], 7);
        for e in bcm2710_usb::descriptors(&other).filter(|d| d[1] == 5) {
            assert_eq!(u16::from_le_bytes([e[4], e[5]]), other_mps);
        }
        assert_eq!(h.read(setup(0x80, 8, 0, 0, 1)), [0]);
        h.configure();
        assert_eq!(h.read(setup(0x80, 8, 0, 0, 1)), [1]);
        assert_eq!(h.read(setup(0x81, 10, 0, 0, 1)), [0]);
        assert_eq!(h.read(setup(0x80, 0, 0, 0, 2)), [1, 0]);
        assert_eq!(h.read(setup(0x81, 0, 0, 0, 2)), [0, 0]);
        h.write(setup(1, 11, 0, 0, 0));
        assert_eq!(h.0.controller().configurations.last(), Some(&(true, speed)));
        h.write(setup(0, 9, 0, 0, 0));
        assert_eq!(h.0.configuration(), 0);
        assert_eq!(
            h.0.controller().configurations.last(),
            Some(&(false, speed))
        );
    }
}

#[test]
fn status_ack_is_the_commit_point_and_setup_or_reset_cancels_changes() {
    let mut h = Host::new(Speed::High);
    h.0.setup(setup(0, 5, 42, 0, 0));
    assert_eq!((h.0.address(), h.0.controller().address), (0, 0));
    h.read(setup(0x80, 6, 0x100, 0, 8)); // abort SET_ADDRESS
    assert_eq!(h.0.address(), 0);
    h.address();
    assert_eq!((h.0.address(), h.0.controller().address), (7, 7));
    h.0.setup(setup(0, 9, 1, 0, 0));
    assert_eq!(h.0.configuration(), 0);
    assert_eq!(
        h.0.controller().configurations.last(),
        Some(&(false, Speed::High))
    );
    assert_eq!(h.0.out_status(0), Action::Stall); // wrong direction never commits
    assert_eq!(h.0.in_complete(), Action::Stall);
    h.configure();
    h.0.setup(setup(0, 9, 0, 0, 0));
    h.0.bus_reset(Speed::Full);
    assert_eq!((h.0.address(), h.0.configuration()), (0, 0));
    assert_eq!(h.0.controller().address, 0);
    assert_eq!(
        h.0.controller().configurations.last(),
        Some(&(false, Speed::Full))
    );
    assert_eq!(h.0.in_complete(), Action::Stall);
    h.address();
    h.0.setup(setup(0, 5, 19, 0, 0));
    h.0.bus_reset(Speed::High);
    assert_eq!(h.0.in_complete(), Action::Stall);
    assert_eq!(h.0.address(), 0);
}

#[test]
fn malformed_unsupported_and_transmit_related_controls_stall_then_recover() {
    let mut h = Host::new(Speed::High);
    assert_eq!(h.0.setup(setup(0, 9, 1, 0, 0)), Action::Stall); // default state
    h.address();
    h.configure();
    let requests = [
        setup(0, 5, 8, 0, 0), // cannot change address while configured
        setup(0, 9, 2, 0, 0),
        setup(0, 9, 0, 1, 0),
        setup(0, 9, 0, 0, 1),
        setup(0x80, 6, 0x201, 0, 39),
        setup(0x80, 6, 0x100, 1, 18),
        setup(0x80, 6, 0x300, 0, 255), // no string indices advertised
        setup(0x80, 6, 0x0f00, 0, 5),  // no USB3 BOS
        setup(0, 3, 1, 0, 0),          // remote wakeup absent
        setup(0x81, 10, 0, 1, 1),
        setup(1, 11, 1, 0, 0),
        setup(0x80, 8, 0, 0, 2),
        setup(0x80, 0, 1, 0, 2),
        setup(0x21, 0x22, 3, 0, 0),      // no CDC DTR/RTS-to-PTT handler
        setup(0x21, 1, 0, 0, 2),         // no audio OUT control
        setup(0x40, 0x1a, 0x0b01, 0, 0), // not an I/Q vendor EP0 request
    ];
    for packet in requests {
        assert_eq!(h.0.setup(packet), Action::Stall, "{packet:02x?}");
        assert_eq!(h.0.configuration(), 1);
        assert_eq!(h.0.address(), 7);
        assert_eq!(h.read(setup(0x80, 8, 0, 0, 1)), [1]);
    }
    h.write(setup(0, 9, 0, 0, 0));
    for packet in [
        setup(0, 5, 128, 0, 0),
        setup(0, 5, 1, 1, 0),
        setup(0, 5, 1, 0, 1),
    ] {
        assert_eq!(h.0.setup(packet), Action::Stall);
        assert_eq!(h.0.address(), 7);
    }
}

#[test]
fn empty_reads_and_bad_status_packets_are_bounded() {
    let mut h = Host::new(Speed::High);
    h.write(setup(0x80, 6, 0x100, 0, 0));
    h.0.setup(setup(0x80, 6, 0x200, 0, u16::MAX));
    assert_eq!(h.0.out_status(0), Action::Stall); // data not ACKed yet
    h.0.setup(setup(0x80, 6, 0x100, 0, 18));
    assert_eq!(h.0.in_complete(), Action::ReceiveStatus);
    assert_eq!(h.0.out_status(1), Action::Stall);
    h.read(setup(0x80, 6, 0x100, 0, 18));
}

struct FakeRegisters {
    values: BTreeMap<usize, u32>,
    writes: Vec<(usize, u32)>,
    delays: Vec<u32>,
}

impl Default for FakeRegisters {
    fn default() -> Self {
        Self {
            values: BTreeMap::from([
                (0x040, 0x4f54_280a),
                (0x00c, (1 << 29) | 0x1400),
                (0x800, (93 << 4) | 0x800_0000),
                (0x804, 0xf << 7),
            ]),
            writes: Vec::new(),
            delays: Vec::new(),
        }
    }
}

impl Registers for FakeRegisters {
    fn read(&mut self, offset: usize) -> u32 {
        *self.values.get(&offset).unwrap_or(&0)
    }
    fn write(&mut self, offset: usize, value: u32) {
        self.writes.push((offset, value));
        self.values.insert(offset, value);
    }
    fn delay_us(&mut self, us: u32) {
        self.delays.push(us);
    }
}

#[test]
fn dwc2_register_skeleton_selects_device_role_stays_detached_and_refuses_configuration() {
    let mut dwc = Dwc2Device::new(FakeRegisters::default());
    assert!(!dwc.prepared());
    assert_eq!(dwc.prepare_detached(), Ok(()));
    assert!(dwc.prepared());
    let mut dev = Device::new(dwc, ID);
    dev.setup(setup(0, 5, 17, 0, 0));
    assert_eq!(dev.in_complete(), Action::Idle);
    assert_eq!(dev.setup(setup(0, 9, 1, 0, 0)), Action::Stall);
    assert_eq!(dev.configuration(), 0);
    // Exercise the same engine against the register-backed controller.
    assert!(matches!(
        dev.setup(setup(0x80, 6, 0x100, 0, 18)),
        Action::In { len: 18, .. }
    ));
    assert_eq!(dev.in_complete(), Action::ReceiveStatus);
    assert_eq!(dev.out_status(0), Action::Idle);
    dev.bus_reset(Speed::High);
    // Inspect a separately prepared controller's register trace, including
    // preserving unrelated DCFG bits and never writing host-port power.
    let mut dwc = Dwc2Device::new(FakeRegisters::default());
    dwc.prepare_detached().unwrap();
    dwc.set_address(17);
    let regs = dwc.into_registers();
    assert_eq!(regs.values[&0x00c], (1 << 30) | 0x1400);
    assert_eq!(regs.values[&0x800], 0x800_0000 | (17 << 4));
    assert_eq!(regs.values[&0x804], 2);
    assert_eq!(regs.values[&0x81c], 0);
    assert_eq!(regs.delays, [50_000]);
    assert!(
        regs.writes
            .iter()
            .all(|(offset, _)| [0x00c, 0x800, 0x804, 0x81c].contains(offset))
    );
}

#[test]
fn absent_core_and_stuck_host_mode_fail_without_device_register_writes() {
    let mut regs = FakeRegisters::default();
    regs.values.insert(0x040, 0);
    let mut dwc = Dwc2Device::new(regs);
    assert_eq!(dwc.prepare_detached(), Err(Error::NotDwc2));
    assert!(dwc.into_registers().writes.is_empty());
    let mut regs = FakeRegisters::default();
    regs.values.insert(0x014, 1);
    let mut dwc = Dwc2Device::new(regs);
    assert_eq!(dwc.prepare_detached(), Err(Error::DeviceModeTimeout));
    assert!(!dwc.prepared());
    let regs = dwc.into_registers();
    assert_eq!(regs.writes.len(), 1);
    assert_eq!(regs.writes[0].0, 0x00c);
    assert_eq!(regs.delays.iter().sum::<u32>(), 60_000);
}
