//! The USB facts in `usb.rs`: setup packets laid out as USB 2.0 9.3 has
//! them, descriptors parsed from bytes written out from the
//! specification's tables, the hub's port status words, and the boot
//! keyboard report's changes as the kernel's hid.rs computes them.

use vl805::usb::{self, BootKeyboard, Configuration, DeviceDescriptor, Setup, Speed, hub, req};

#[test]
fn setup_packets_are_little_endian_in_the_specified_order() {
    let s = usb::get_descriptor(req::DEVICE, 0, 18);
    assert_eq!(s.bytes(), [0x80, 6, 0, 1, 0, 0, 18, 0]);
    assert!(s.device_to_host());
    let s = usb::set_configuration(1);
    assert_eq!(s.bytes(), [0, 9, 1, 0, 0, 0, 0, 0]);
    assert!(!s.device_to_host());
    assert_eq!(usb::hid_set_protocol_boot(2).bytes(), [0x21, 0x0B, 0, 0, 2, 0, 0, 0]);
    assert_eq!(usb::hid_set_idle(0, 0).bytes(), [0x21, 0x0A, 0, 0, 0, 0, 0, 0]);
    assert_eq!(usb::hid_set_idle(1, 125).bytes(), [0x21, 0x0A, 0, 125, 1, 0, 0, 0], "500 ms idle: 125 x 4 ms in the high byte");
    assert_eq!(hub::get_descriptor(9).bytes(), [0xA0, 6, 0, 0x29, 0, 0, 9, 0]);
    assert_eq!(hub::get_port_status(3).bytes(), [0xA3, 0, 0, 0, 3, 0, 4, 0]);
    assert_eq!(hub::set_port_feature(3, hub::PORT_RESET).bytes(), [0x23, 3, 4, 0, 3, 0, 0, 0]);
    assert_eq!(hub::clear_port_feature(3, hub::C_PORT_RESET).bytes(), [0x23, 1, 20, 0, 3, 0, 0, 0]);
    assert_eq!(Setup::new(0x80, 6, 0x0302, 0x0409, 255).bytes(), [0x80, 6, 2, 3, 9, 4, 255, 0]);
}

#[test]
fn device_descriptor_from_eight_bytes_or_all_eighteen() {
    let d = [18u8, 1, 0x10, 0x01, 0, 0, 0, 8, 0xd9, 0x04, 0x07, 0x00, 0x01, 0x01, 1, 2, 0, 1];
    let first = DeviceDescriptor::parse(&d[..8]).unwrap();
    assert_eq!(first.mps0, 8);
    assert_eq!(first.usb, 0x0110);
    assert_eq!((first.vendor, first.product), (0, 0), "not read yet");
    let full = DeviceDescriptor::parse(&d).unwrap();
    assert_eq!((full.vendor, full.product), (0x04d9, 0x0007));
    assert_eq!(full.configurations, 1);
    assert!(!full.is_hub());
    assert!(DeviceDescriptor::parse(&d[..7]).is_none());
    let mut wrong = d;
    wrong[1] = 2;
    assert!(DeviceDescriptor::parse(&wrong).is_none());
    let hub = [18u8, 1, 0, 2, 9, 0, 1, 64, 0x09, 0x21, 0x31, 0x34, 0x23, 0x04, 0, 0, 0, 1];
    assert!(DeviceDescriptor::parse(&hub).unwrap().is_hub());
}

#[test]
fn configuration_walk_finds_interfaces_and_their_interrupt_endpoints() {
    // A boot keyboard with the HID descriptor between the interface and
    // its endpoint, then a second interface (a consumer control) with an
    // interrupt OUT before its IN.
    let mut c = vec![9u8, 2, 0, 0, 2, 1, 0, 0xA0, 50];
    c.extend_from_slice(&[9, 4, 0, 0, 1, 3, 1, 1, 0]);
    c.extend_from_slice(&[9, 0x21, 0x11, 0x01, 0, 1, 0x22, 65, 0]);
    c.extend_from_slice(&[7, 5, 0x81, 3, 8, 0, 10]);
    c.extend_from_slice(&[9, 4, 1, 0, 2, 3, 0, 0, 0]);
    c.extend_from_slice(&[7, 5, 0x02, 3, 4, 0, 1]);
    c.extend_from_slice(&[7, 5, 0x82, 3, 16, 0, 2]);
    let total = c.len() as u16;
    c[2..4].copy_from_slice(&total.to_le_bytes());
    let header = Configuration::parse(&c[..9]).unwrap();
    assert_eq!(header.total_length, total);
    assert_eq!(header.value, 1);
    assert_eq!(header.interfaces, 2);
    let ifaces: Vec<_> = Configuration::interfaces(&c).collect();
    assert_eq!(ifaces.len(), 2);
    assert!(ifaces[0].is_boot_keyboard());
    let ep = ifaces[0].interrupt_in.unwrap();
    assert_eq!((ep.number, ep.mps, ep.interval), (1, 8, 10));
    assert!(!ifaces[1].is_boot_keyboard());
    let ep = ifaces[1].interrupt_in.unwrap();
    assert_eq!((ep.number, ep.mps, ep.interval), (2, 16, 2), "the OUT endpoint is not it");
    // Cut short: the walk ends, nothing is read past the end.
    let cut: Vec<_> = Configuration::interfaces(&c[..30]).collect();
    assert_eq!(cut.len(), 1);
    assert!(cut[0].interrupt_in.is_none());
    // A zero-length descriptor ends it too.
    let mut broken = c.clone();
    broken[18] = 0;
    assert_eq!(Configuration::interfaces(&broken).count(), 1);
}

#[test]
fn hub_descriptor_and_port_status_fields() {
    let d = [9u8, 0x29, 4, 0xE9, 0x00, 50, 100, 0x00, 0xff];
    let h = hub::Descriptor::parse(&d).unwrap();
    assert_eq!(h.ports, 4);
    assert_eq!(h.tt_think_time(), 3, "bits 6:5 of wHubCharacteristics");
    assert_eq!(h.power_on_us(), 100_000);
    assert!(hub::Descriptor::parse(&d[..6]).is_none());
    let s = hub::PortStatus::parse(&[0x03, 0x03, 0x10, 0x00]).unwrap();
    assert!(s.connected() && s.enabled() && !s.in_reset());
    assert_eq!(s.speed(), Speed::Low, "bit 9");
    assert_eq!(s.change, hub::CHANGE_RESET);
    assert_eq!(hub::PortStatus::parse(&[0x01, 0x05, 0, 0]).unwrap().speed(), Speed::High);
    assert_eq!(hub::PortStatus::parse(&[0x01, 0x01, 0, 0]).unwrap().speed(), Speed::Full);
    assert!(hub::PortStatus::parse(&[0x11, 0x01, 0, 0]).unwrap().in_reset());
}

#[test]
fn speeds_number_as_the_xhci_does_and_size_endpoint_zero() {
    assert_eq!(Speed::from_id(1), Some(Speed::Full));
    assert_eq!(Speed::from_id(2), Some(Speed::Low));
    assert_eq!(Speed::from_id(3), Some(Speed::High));
    // SuperSpeed since the USB stick (a USB 3 stick in a blue socket).
    assert_eq!(Speed::from_id(4), Some(Speed::Super));
    assert_eq!(Speed::from_id(5), None, "SuperSpeedPlus is not handled");
    assert_eq!(Speed::Low.default_mps0(), 8);
    assert_eq!(Speed::Full.default_mps0(), 8);
    assert_eq!(Speed::High.default_mps0(), 64);
    assert_eq!(Speed::Super.default_mps0(), 512);
    // bMaxPacketSize0 is an exponent at SuperSpeed only.
    assert_eq!(Speed::Super.mps0_from_descriptor(9), 512);
    assert_eq!(Speed::High.mps0_from_descriptor(64), 64);
}

/// A USB 3 stick's configuration as SanDisk and Kingston sticks give it:
/// one interface, bulk IN 0x81 and bulk OUT 0x02 of 1024 bytes, each
/// followed by its SuperSpeed companion; then an alternate setting 1
/// (UAS, protocol 0x62) whose endpoints must not replace setting 0's.
#[test]
fn a_usb3_sticks_bulk_endpoints_and_their_bursts_are_read() {
    let mut d = vec![9, 2, 0, 0, 2, 1, 0, 0x80, 50];
    d.extend_from_slice(&[9, 4, 0, 0, 2, 8, 6, 0x50, 0]);
    d.extend_from_slice(&[7, 5, 0x81, 2, 0x00, 0x04, 0]);
    d.extend_from_slice(&[6, 0x30, 15, 0, 0, 0]);
    d.extend_from_slice(&[7, 5, 0x02, 2, 0x00, 0x04, 0]);
    d.extend_from_slice(&[6, 0x30, 7, 0, 0, 0]);
    d.extend_from_slice(&[9, 4, 0, 1, 4, 8, 6, 0x62, 0]);
    d.extend_from_slice(&[7, 5, 0x83, 2, 0x00, 0x04, 0]);
    d.extend_from_slice(&[6, 0x30, 3, 0, 0, 0]);
    d.extend_from_slice(&[7, 5, 0x04, 2, 0x00, 0x04, 0]);
    let n = d.len() as u16;
    d[2..4].copy_from_slice(&n.to_le_bytes());
    let all: Vec<_> = Configuration::interfaces(&d).collect();
    assert_eq!(all.len(), 1, "the alternate setting is not an interface of its own");
    let i = all[0];
    assert!(i.is_bulk_only_storage());
    let (bi, bo) = (i.bulk_in.unwrap(), i.bulk_out.unwrap());
    assert_eq!((bi.number, bi.mps, bi.burst), (1, 1024, 15));
    assert_eq!((bo.number, bo.mps, bo.burst), (2, 1024, 7));
}

#[test]
fn a_usb2_stick_has_bulk_endpoints_and_no_burst() {
    let mut d = vec![9, 2, 32, 0, 1, 1, 0, 0x80, 50];
    d.extend_from_slice(&[9, 4, 0, 0, 2, 8, 6, 0x50, 0]);
    d.extend_from_slice(&[7, 5, 0x02, 2, 0x00, 0x02, 0]);
    d.extend_from_slice(&[7, 5, 0x81, 2, 0x00, 0x02, 0]);
    let i = Configuration::interfaces(&d).next().unwrap();
    assert!(i.is_bulk_only_storage());
    assert_eq!(i.bulk_in.unwrap().mps, 512);
    assert_eq!(i.bulk_out.unwrap().burst, 0);
    assert!(i.interrupt_in.is_none());
    // A HID interface is not storage.
    let mut h = vec![9, 2, 25, 0, 1, 1, 0, 0x80, 50];
    h.extend_from_slice(&[9, 4, 0, 0, 1, 3, 0, 0, 0]);
    h.extend_from_slice(&[7, 5, 0x81, 3, 0x00, 0x02, 1]);
    assert!(!Configuration::interfaces(&h).next().unwrap().is_bulk_only_storage());
}

#[test]
fn boot_report_changes_are_presses_and_releases() {
    let mut k = BootKeyboard::default();
    let c = k.update(&[0x02, 0, 0x04, 0x05, 0, 0, 0, 0]);
    assert_eq!(c.modifiers, 0x02);
    assert_eq!(&c.pressed[..2], &[0x04, 0x05]);
    assert_eq!(c.released, [0; 6]);
    // Hold one, add one: only the new one is a press.
    let c = k.update(&[0x02, 0, 0x05, 0x06, 0, 0, 0, 0]);
    assert_eq!(c.pressed[0], 0x06);
    assert_eq!(c.pressed[1], 0);
    assert_eq!(c.released[0], 0x04);
    // Roll-over: every slot 1, nothing pressed or released.
    let c = k.update(&[0, 0, 1, 1, 1, 1, 1, 1]);
    assert_eq!(c.pressed, [0; 6]);
    assert_eq!(&c.released[..2], &[0x05, 0x06]);
    let c = k.update(&[0; 8]);
    assert_eq!(c.pressed, [0; 6]);
    assert_eq!(c.released, [0; 6]);
}
