#![cfg(feature = "usb-gps")]
#![allow(dead_code)] // support/xhci_model.rs has more than any one test uses
include!("support/xhci_model.rs");
use vl805::{
    audio_tree::{Discovery, Event},
    cdc_acm::{self, Serial},
    tree,
};
fn start<'a>(f: &'a Fake, m: &'a mut Memory) -> Xhci<'a, Fake, NoCache, Fake> {
    let mut x = Xhci::new(f, &NoCache, f, BASE, m).unwrap();
    x.start().unwrap();
    x
}
#[test]
fn enumerate_ublox_and_generic_acm_and_receive_short_packets() {
    for vendor in [0x1546, 0x1234] {
        let f = Fake::cdc(vendor);
        let mut mem = Box::new(Memory::new());
        let mut x = start(&f, &mut mem);
        let mut log = String::new();
        let w = tree::walk(&mut x, &mut log, &cdc_acm::candidate).unwrap();

        let d = w
            .found
            .iter()
            .flatten()
            .find(|d| d.descriptor.vendor == vendor)
            .unwrap_or_else(|| panic!("{log}"));
        let mut s = Serial::attach(&mut x, *d, 9600).unwrap().unwrap();
        let st = f.st.borrow();
        let req = &st.cdc.as_ref().unwrap().requests;
        assert!(
            req.iter()
                .any(|(s, d)| s.request == 0x20 && d == &[0x80, 0x25, 0, 0, 0, 0, 8])
        );
        drop(st);
        s.set_rate(&mut x, 4800).unwrap();
        s.set_rate(&mut x, 115200).unwrap();
        assert!(s.set_rate(&mut x, 0).is_err());
        let mut out = [0; 64];
        assert_eq!(s.poll(&mut x, &mut out), None);
        assert_eq!(s.poll(&mut x, &mut out), None);
        f.press(b"$GPRMC,fragment");
        assert_eq!(s.poll(&mut x, &mut out), Some(Ok(15)));
        assert_eq!(&out[..15], b"$GPRMC,fragment");
        assert!(
            f.st.borrow().stick_in.is_empty(),
            "GPS does not borrow Ethernet DMA buffers"
        );
        x.disable_slot(d.slot).unwrap();
    }
}
#[test]
fn descriptor_links_sizes_and_composite_interfaces_are_checked() {
    let good = cdc_configuration();
    let acm = cdc_acm::parse(&good).unwrap();
    assert_eq!(
        (acm.control, acm.data, acm.input, acm.mps),
        (0, 1, 0x81, 64)
    );
    for n in 0..good.len() {
        assert!(cdc_acm::parse(&good[..n]).is_none());
    }
    let mut bad = good.clone();
    bad[36] = 7;
    assert!(
        cdc_acm::parse(&bad).is_none(),
        "Union must name the data interface"
    );
    let mut bad = good.clone();
    bad[57] = 0;
    bad[58] = 0;
    assert!(cdc_acm::parse(&bad).is_none(), "zero MPS");
    let mut bad = good.clone();
    bad[9] = 0;
    assert!(cdc_acm::parse(&bad).is_none());
}
#[test]
fn discovery_delivers_unplug_and_reenumerates_a_receiver_on_a_hub() {
    let f = Fake::cdc(0x1546);
    let mut mem = Box::new(Memory::new());
    let mut x = start(&f, &mut mem);
    let mut discovery = Discovery::new();
    let mut serial = None;
    let mut removed = false;
    let mut replugged = false;
    for _ in 0..30000 {
        match discovery.step(&mut x) {
            Some(Event::Device(d)) if d.descriptor.vendor == 0x1546 => {
                serial = Serial::attach(&mut x, d, 9600).unwrap();
                if removed {
                    replugged = true;
                    break;
                } else {
                    f.unplug();
                }
            }
            Some(Event::Device(d)) => discovery.release(d.slot),
            Some(Event::Gone(slot)) if serial.as_ref().is_some_and(|s| s.device.slot == slot) => {
                serial = None;
                removed = true;
                f.plug();
            }
            Some(Event::Failed(e)) => panic!("{}", e.describe()),
            _ => {}
        }
        f.now.set(f.now.get() + 1000);
    }
    assert!(removed && replugged);
    assert!(serial.is_some());
}

#[test]
fn serial_attach_control_requests_never_assert_modem_keying_lines() {
    for interface in 0..=255 {
        let s = cdc_acm::control_line_state(interface);
        assert_eq!((s.request_type, s.request, s.value, s.index, s.length),
                   (0x21, 0x22, 0, interface as u16, 0));
    }
}
