//! The xHCI driver and the keyboard enumeration against a model of an
//! xHCI controller written from the specification: the capability,
//! operational and runtime register sets, the command ring consumed on
//! doorbell 0 (link TRBs followed, cycle bits honoured), transfer rings
//! consumed on the slot doorbells, events written to the event ring with
//! the consumer's cycle state, device and endpoint contexts read from the
//! input context and written to the output one. Behind it a model of the
//! Pi 400's USB tree: the VL805's own high-speed hub on root port 1 and a
//! full-speed boot keyboard on the hub's port 3 (the real keyboard is low
//! speed; full speed with a 64-byte endpoint 0 exercises Evaluate
//! Context too, and both need the TT fields). The model refuses what the
//! controller would refuse - a device behind a hub whose slot does not
//! say it is a hub, a slot context without the TT fields, a halted
//! endpoint rung again - so a driver that skips a step fails here.
#![allow(dead_code)] // support/xhci_model.rs has more than any one test uses

extern crate alloc;

include!("support/xhci_model.rs");

use vl805::tree;
use vl805::usb::{BootKeyboard, Configuration};
use vl805::xhci::{EndpointSetup, Error};

#[test]
#[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
fn start_follows_the_initialisation_sequence() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
    let info = x.start().unwrap();
    assert_eq!(info.version, 0x0100);
    assert_eq!(info.max_slots, MAX_SLOTS);
    assert_eq!(info.max_ports, PORTS as u8);
    assert!(info.context64);
    assert_eq!(info.scratchpads, 4);
    assert_eq!(info.usb2_ports, (1, 1));
    assert_eq!(info.usb3_ports, (2, 4));
    assert!(x.is_usb2_port(1) && !x.is_usb2_port(2));
    drop(x);
    let st = fake.st.borrow();
    assert_eq!(st.config, MAX_SLOTS as u32);
    assert_eq!(st.dcbaap, mem.dcbaa.as_ptr() as u64);
    assert_eq!(mem.dcbaa[0], mem.scratch_index.as_ptr() as u64, "scratchpad index in entry 0");
    for i in 0..4 {
        assert_eq!(mem.scratch_index[i], mem.scratch.0[i].as_ptr() as u64);
        assert_eq!(mem.scratch_index[i] % 4096, 0);
    }
    assert_eq!(mem.scratch_index[4], 0);
    assert_eq!(st.crcr, mem.cmd.as_ptr() as u64 | 1);
    assert_eq!(st.erstba, mem.erst.as_ptr() as u64);
    assert_eq!(st.event_base, mem.event.as_ptr() as u64);
    assert_eq!(st.event_size, xhci::EVENT_TRBS as u64);
    assert_eq!(st.usbcmd & reg::CMD_RUN, reg::CMD_RUN);
    assert_eq!(st.usbsts & reg::STS_HALTED, 0);
    assert_eq!(st.log, vec!["reset", "run"]);
    // No ring crosses a 64 KB boundary (4.9.2.1), wherever it falls in
    // a block that is now larger than 64 KB.
    let base = &*mem as *const Memory as usize;
    assert_eq!(base % 65536, 0);
    let within = |at: usize, len: usize| at / 65536 == (at + len - 1) / 65536;
    assert!(within(mem.cmd.as_ptr() as usize, xhci::CMD_TRBS * 16));
    assert!(within(mem.event.as_ptr() as usize, xhci::EVENT_TRBS * 16));
    for s in mem.slots.iter() {
        for r in s.rings.iter() {
            assert!(within(r.0.as_ptr() as usize, xhci::RING_TRBS * 16));
        }
    }
}

#[test]
fn too_many_scratchpads_are_refused_before_running() {
    let fake = Fake::new();
    fake.st.borrow_mut().scratchpads = xhci::SCRATCH_MAX as u32 + 1;
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
    assert!(matches!(x.start(), Err(Error::Unsupported(_))));
    assert_eq!(fake.st.borrow().usbcmd & reg::CMD_RUN, 0);
}

#[test]
fn no_capability_registers_is_reported_not_run() {
    struct Dead;
    impl Bus for Dead {
        fn read(&self, _: usize) -> u32 {
            0xffff_ffff
        }
        fn write(&self, _: usize, _: u32) {
            panic!("a write to a controller that is not there");
        }
    }
    let fake = Fake::new();
    let mut mem = memory();
    assert!(matches!(Xhci::new(&Dead, &NoCache, &fake, BASE, &mut mem), Err(Error::Unsupported(_))));
}

#[test]
#[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
fn commands_complete_and_the_ring_wraps_through_its_link_trb() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
    x.start().unwrap();
    for _ in 0..(xhci::CMD_TRBS * 2 + 5) {
        x.noop().unwrap();
    }
    let dropped = x.dropped_events();
    drop(x);
    let st = fake.st.borrow();
    assert_eq!(trb::ty(mem.cmd[xhci::CMD_TRBS - 1].0[3]), trb::LINK, "the last slot holds the link");
    assert_ne!(mem.cmd[xhci::CMD_TRBS - 1].0[3] & trb::TOGGLE_CYCLE, 0);
    assert!(st.erdp_writes >= xhci::CMD_TRBS as u32 * 2, "the dequeue pointer moves with every event");
    assert_eq!(dropped, 0);
}

#[test]
fn events_for_other_readers_are_kept_while_a_command_waits() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
    x.start().unwrap();
    fake.inject_port_change(1);
    x.noop().unwrap();
    let e = x.poll_event().expect("the port change was stashed");
    assert_eq!(e.ty, trb::PORT_STATUS_CHANGE);
    assert_eq!(e.port(), 1);
    assert!(x.poll_event().is_none());
}

fn log_has(log: &str, needle: &str) -> bool {
    log.lines().any(|l| l.contains(needle))
}

fn started<'a>(fake: &'a Fake, mem: &'a mut Memory) -> Xhci<'a, Fake, NoCache, Fake> {
    let mut x = Xhci::new(fake, &NoCache, fake, BASE, mem).unwrap();
    x.start().unwrap();
    x
}

fn is_keyboard(d: &vl805::usb::DeviceDescriptor) -> bool {
    (d.vendor, d.product) == (0x04d9, 0x0007)
}

#[test]
fn walk_goes_root_port_hub_and_hub_port() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    let w = tree::walk(&mut x, &mut log, &is_keyboard).unwrap();
    let hub = w.hub.expect("the VL805's hub");
    assert_eq!((hub.slot, hub.ports, hub.root_port), (1, HUB_PORTS, 1));
    let k = w.first().expect("the keyboard");
    assert_eq!((k.descriptor.vendor, k.descriptor.product), (0x04d9, 0x0007));
    assert_eq!((k.root_port, k.hub_port, k.speed, k.slot), (1, Some(KEYBOARD_PORT), Speed::Full, 2));
    // What the controller saw, in order.
    let fl = fake.st.borrow().log.join("\n");
    let order = ["port 1 reset", "enable slot -> 1", "address device slot 1 -> Hub", "configure endpoint slot 1 add 0x1 eps [] hub true ports 4 ttt 3", "enable slot -> 2", "address device slot 2 -> Keyboard route 0x3 speed 1 parent 1/3 ttt 0", "evaluate context slot 2 mps0 64"];
    let mut at = 0;
    for step in order {
        let i = fl[at..].find(step).unwrap_or_else(|| panic!("missing or out of order: {step}\n{fl}"));
        at += i + step.len();
    }
    for line in ["slot 1: device 2109:3431 class 9 usb 2.00, high speed, on root port 1", "hub on slot 1: 4 ports", "slot 2: device 04d9:0007 class 0 usb 1.10, full speed, on root port 1, hub port 3"] {
        assert!(log_has(&log, line), "missing {line:?} in\n{log}");
    }
    assert!(!log.contains("FAILED"), "{log}");
}

#[test]
fn a_device_not_wanted_is_let_go() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    let w = tree::walk(&mut x, &mut log, &|_| false).unwrap();
    assert!(w.hub.is_some() && w.first().is_none());
    let fl = fake.st.borrow().log.join("\n");
    assert!(fl.contains("disable slot 2"), "{fl}");
}

#[test]
fn keyboard_reports_come_through_the_interrupt_endpoint() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    let k = tree::walk(&mut x, &mut log, &is_keyboard).unwrap().first().unwrap();
    let mut buf = [0u8; 256];
    let (c, n) = tree::configure_device(&mut x, &mut log, k.slot, &mut buf).unwrap();
    let i = Configuration::interfaces(&buf[..n]).next().unwrap();
    let ep = i.interrupt_in.unwrap();
    let dci = x.configure(k.slot, Some(EndpointSetup { number: ep.number, input: true, mps: ep.mps, interval: 6 }), None).unwrap();
    assert_eq!((c.value, dci), (1, 3));
    assert_eq!(fake.st.borrow().slots[2].eps[3].interval, 6, "the Interval field as configured");
    let mut report = [0u8; 8];
    let mut keys = BootKeyboard::default();
    // Nothing pressed: the transfer stays pending.
    x.interrupt_start(k.slot, dci, ep.mps as usize).unwrap();
    assert!(x.interrupt_poll(&mut report).is_none());
    assert!(x.interrupt_pending());
    assert!(matches!(x.interrupt_start(k.slot, dci, 8), Err(Error::Unsupported(_))), "one at a time");
    // A press completes it.
    fake.press(&[0x02, 0, 0x04, 0, 0, 0, 0, 0]);
    assert_eq!(x.interrupt_poll(&mut report), Some(Ok(8)));
    assert_eq!(report, [0x02, 0, 0x04, 0, 0, 0, 0, 0]);
    assert_eq!(keys.update(&report).pressed[0], 0x04);
    // Enough polls to wrap the transfer ring.
    for i in 0..(xhci::RING_TRBS * 2) {
        x.interrupt_start(k.slot, dci, 8).unwrap();
        let r = [0, 0, 0x05 + (i % 3) as u8, 0, 0, 0, 0, 0];
        fake.press(&r);
        assert_eq!(x.interrupt_poll(&mut report), Some(Ok(8)), "poll {i}");
        assert_eq!(report, r);
    }
    assert_eq!(x.dropped_events(), 0);
}

#[test]
fn a_keyboard_straight_on_a_root_port_is_found_too() {
    let fake = Fake::new();
    {
        let mut st = fake.st.borrow_mut();
        st.keyboard_on_root = true;
        st.keyboard_speed = Speed::Low;
    }
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    let w = tree::walk(&mut x, &mut log, &is_keyboard).unwrap();
    let k = w.first().expect("the keyboard");
    assert_eq!((w.hub, k.hub_port, k.speed, k.slot), (None, None, Speed::Low, 1));
    let fl = fake.st.borrow().log.join("\n");
    assert!(fl.contains("address device slot 1 -> Keyboard route 0x0 speed 2 parent 0/0 ttt 0"));
    assert!(!fl.contains("evaluate context"), "endpoint 0 is 8 bytes at low speed already");
}

#[test]
fn an_empty_hub_is_no_device_and_no_failure() {
    let fake = Fake::new();
    fake.st.borrow_mut().keyboard_present = false;
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    let w = tree::walk(&mut x, &mut log, &is_keyboard).unwrap();
    assert!(w.hub.is_some() && w.first().is_none());
    assert!(!log.contains("FAILED"), "{log}");
}

#[test]
fn an_address_that_is_refused_is_a_failed_step_and_frees_its_slot() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    // Nothing is on root port 2.
    let r = tree::address(&mut x, &mut log, Speed::High, 2, None);
    assert_eq!(r.err(), Some(Error::Transaction));
    assert!(log_has(&log, "usb: FAILED address device: transaction error"), "{log}");
    assert!(fake.st.borrow().log.join("\n").contains("disable slot 1"));
}

fn is_stream(d: &vl805::usb::DeviceDescriptor) -> bool {
    (d.vendor, d.product) == (0x0300, 0x3002)
}

/// The AKP03E as hv's network core brings it up: found behind the hub,
/// its HID interface's two endpoints configured, its report descriptor
/// read for the output length, an input report in and output reports out.
#[test]
fn a_stream_controller_gets_its_in_and_out_endpoints() {
    let fake = Fake::new();
    fake.st.borrow_mut().stream = true;
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    let d = tree::walk(&mut x, &mut log, &is_stream).unwrap().first().unwrap_or_else(|| panic!("the stream controller\n{log}\n{}", fake.st.borrow().log.join("\n")));
    let mut buf = [0u8; 256];
    let (_, n) = tree::configure_device(&mut x, &mut log, d.slot, &mut buf).unwrap();
    let i = Configuration::interfaces(&buf[..n]).find(|i| i.class == 3).unwrap();
    let (inp, out) = (i.interrupt_in.unwrap(), i.interrupt_out.unwrap());
    assert_eq!((inp.number, out.number, i.hid_report_length), (1, 2, 34));
    let mut rd = [0u8; 64];
    let got = x.control(d.slot, vl805::usb::hid_report_descriptor(i.number, i.hid_report_length), &mut rd).unwrap();
    assert_eq!(got, 34);
    let in_dci = x.configure(d.slot, Some(EndpointSetup { number: 1, input: true, mps: inp.mps, interval: 3 }), None).unwrap();
    let out_dci = x.configure(d.slot, Some(EndpointSetup { number: 2, input: false, mps: out.mps, interval: 3 }), None).unwrap();
    assert_eq!((in_dci, out_dci), (3, 4), "endpoint 1 IN is DCI 3, endpoint 2 OUT DCI 4");
    // An input report of 512 bytes while an output report goes out.
    x.interrupt_start(d.slot, in_dci, 512).unwrap();
    let mut picture = vec![0u8; 1024];
    picture[..8].copy_from_slice(b"CRT\0\0STP");
    x.interrupt_out_start(d.slot, out_dci, &picture).unwrap();
    assert!(matches!(x.interrupt_out_start(d.slot, out_dci, &picture), Err(Error::Unsupported(_))), "one at a time");
    assert_eq!(x.interrupt_poll_on(d.slot, out_dci, &mut []), Some(Ok(1024)));
    assert_eq!(fake.st.borrow().out_reports, vec![picture.clone()]);
    let mut report = vec![0u8; 512];
    report[..7].copy_from_slice(b"ACK\0\0OK");
    report[9] = 0x51;
    fake.press(&report);
    let mut got = [0u8; 512];
    assert_eq!(x.interrupt_poll_on(d.slot, in_dci, &mut got), Some(Ok(512)));
    assert_eq!(&got[..10], &report[..10]);
    // OUTs enough to wrap their ring.
    for k in 0..(xhci::RING_TRBS * 2) {
        picture[9] = k as u8;
        x.interrupt_out_start(d.slot, out_dci, &picture).unwrap();
        assert_eq!(x.interrupt_poll_on(d.slot, out_dci, &mut []), Some(Ok(1024)));
    }
    assert_eq!(fake.st.borrow().out_reports.len(), 1 + xhci::RING_TRBS * 2);
    assert!(x.interrupt_out_start(d.slot, in_dci, &picture).is_err(), "an IN endpoint takes no OUT");
}

/// Unplugged and plugged back in: the hub's port says so, the slot goes,
/// and the device is found again on the same port.
#[test]
fn unplugging_and_plugging_back_show_on_the_hub_port() {
    let fake = Fake::new();
    fake.st.borrow_mut().stream = true;
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    let w = tree::walk(&mut x, &mut log, &is_stream).unwrap();
    let (h, d) = (w.hub.unwrap(), w.first().unwrap());
    let st = tree::hub_port_status(&mut x, &h, KEYBOARD_PORT).unwrap();
    assert!(st.connected() && st.change & vl805::usb::hub::CHANGE_CONNECTION == 0, "{st:?}");
    fake.unplug();
    let st = tree::hub_port_status(&mut x, &h, KEYBOARD_PORT).unwrap();
    assert!(!st.connected() && st.change & vl805::usb::hub::CHANGE_CONNECTION != 0);
    x.disable_slot(d.slot).unwrap();
    assert_eq!(tree::hub_port_device(&mut x, &mut log, &h, KEYBOARD_PORT).unwrap(), None, "nothing there");
    let st = tree::hub_port_status(&mut x, &h, KEYBOARD_PORT).unwrap();
    assert_eq!(st.change & vl805::usb::hub::CHANGE_CONNECTION, 0, "the change was acknowledged");
    fake.plug();
    let again = tree::hub_port_device(&mut x, &mut log, &h, KEYBOARD_PORT).unwrap().expect("back");
    assert!(is_stream(&again.descriptor));
    assert_eq!(again.hub_port, Some(KEYBOARD_PORT));
    assert!(!log.contains("FAILED"), "{log}");
}

#[test]
fn control_transfers_report_short_answers() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
    x.start().unwrap();
    let mut log = String::new();
    x.port_power(1);
    let speed = x.port_reset(1).unwrap();
    let d = tree::address(&mut x, &mut log, speed, 1, None).unwrap();
    let mut buf = [0u8; 64];
    let n = x.control(d.slot, usb::get_descriptor(usb::req::CONFIGURATION, 0, 64), &mut buf).unwrap();
    assert_eq!(n, 25, "the hub's configuration is 25 bytes, asked for 64");
    assert_eq!(&buf[..9], &hub_configuration()[..9]);
    // A stalled request halts endpoint 0 until it is recovered.
    assert_eq!(x.control(d.slot, usb::get_descriptor(usb::req::STRING, 0, 2), &mut buf), Err(Error::Stall));
    assert!(matches!(x.control(d.slot, usb::get_descriptor(usb::req::DEVICE, 0, 8), &mut buf), Err(Error::Timeout(_))));
    x.recover_ep0(d.slot).unwrap();
    assert_eq!(x.control(d.slot, usb::get_descriptor(usb::req::DEVICE, 0, 8), &mut buf), Ok(8));
}

#[test]
fn interval_field_follows_the_specification_table() {
    // 6.2.3.6: full/low speed frames -> 3 + log2, high speed -> b - 1.
    assert_eq!(xhci::interval_field(Speed::Low, 1), 3);
    assert_eq!(xhci::interval_field(Speed::Low, 8), 6);
    assert_eq!(xhci::interval_field(Speed::Full, 10), 6);
    assert_eq!(xhci::interval_field(Speed::Full, 255), 10);
    assert_eq!(xhci::interval_field(Speed::Full, 0), 3);
    assert_eq!(xhci::interval_field(Speed::High, 4), 3);
    assert_eq!(xhci::interval_field(Speed::High, 1), 0);
    assert_eq!(xhci::interval_field(Speed::High, 0), 0);
    assert_eq!(xhci::interval_field(Speed::High, 16), 15);
}

#[test]
fn ports_without_a_device_are_reported_and_skipped() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
    x.start().unwrap();
    assert_eq!(x.port_reset(2), Err(Error::NoDevice));
}

/// The USB stick as hv's network core brings it up: a USB 3 stick in a
/// blue socket is on a USB 3 root port at SuperSpeed (not behind the
/// hub), with endpoint zero at 512 bytes from the start; its two bulk
/// endpoints are configured as bulk with their bursts, and one bulk
/// transfer is one TRB each way.
#[test]
fn a_usb3_stick_on_a_root_port_gets_bulk_endpoints_and_moves_data() {
    let fake = Fake::with_stick();
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    let w = tree::walk(&mut x, &mut log, &|d| d.class == 0 && (d.vendor, d.product) == (0x0781, 0x5581)).unwrap();
    let d = w.first().unwrap_or_else(|| panic!("the stick\n{log}\n{}", fake.st.borrow().log.join("\n")));
    assert_eq!((d.root_port, d.hub_port, d.speed), (2, None, vl805::usb::Speed::Super));
    assert!(log.contains("super speed, on root port 2"), "{log}");
    let fl = fake.st.borrow().log.join("\n");
    let after = &fl[fl.find("port 2 reset").expect("root port 2 reset")..];
    assert!(!after.contains(&format!("evaluate context slot {} ", d.slot)), "512 at SuperSpeed from the start: {after}");
    let mut buf = [0u8; 256];
    let (_, n) = tree::configure_device(&mut x, &mut log, d.slot, &mut buf).unwrap();
    let i = Configuration::interfaces(&buf[..n]).find(|i| i.is_bulk_only_storage()).expect("storage interface");
    let (bi, bo) = (i.bulk_in.unwrap(), i.bulk_out.unwrap());
    let in_dci = x.configure_bulk(d.slot, bi.number, true, bi.mps, bi.burst).unwrap();
    let out_dci = x.configure_bulk(d.slot, bo.number, false, bo.mps, bo.burst).unwrap();
    assert_eq!((in_dci, out_dci), (3, 4));
    assert_eq!(fake.st.borrow().stick_eps, vec![(3, 6, 15, 1024), (4, 2, 15, 1024)]);

    let mut cbw = [0x55u8; 31];
    assert_eq!(x.bulk(d.slot, out_dci, &mut cbw, 1_000_000), Ok(31));
    assert_eq!(fake.st.borrow().stick_out, vec![vec![0x55u8; 31]]);
    let payload = vec![0x71; 65536];
    assert_eq!(x.bulk_out(d.slot, out_dci, &payload, 1_000_000), Ok(payload.len()));
    assert_eq!(fake.st.borrow().stick_out.last().unwrap(), &payload);
    // A full 64 KB IN, then a short one.
    fake.st.borrow_mut().stick_in.push_back((0..65536u32).map(|k| k as u8).collect());
    let mut big = vec![0u8; 65536];
    assert_eq!(x.bulk(d.slot, in_dci, &mut big, 1_000_000), Ok(65536));
    assert_eq!(big[1000], (1000 % 256) as u8);
    fake.st.borrow_mut().stick_in.push_back(vec![7; 13]);
    let mut csw = [0u8; 512];
    assert_eq!(x.bulk(d.slot, in_dci, &mut csw, 1_000_000), Ok(13));
    assert_eq!(&csw[..13], &[7; 13]);
}

/// A stalled bulk IN halts the endpoint; once reset, the next transfer
/// runs. One that never completes is stopped and the ring moved on.
#[test]
fn a_stalled_or_silent_bulk_in_leaves_the_endpoint_usable() {
    let fake = Fake::with_stick();
    let mut mem = memory();
    let mut x = started(&fake, &mut mem);
    let mut log = String::new();
    let d = tree::walk(&mut x, &mut log, &|d| d.vendor == 0x0781).unwrap().first().unwrap();
    let mut buf = [0u8; 256];
    tree::configure_device(&mut x, &mut log, d.slot, &mut buf).unwrap();
    let in_dci = x.configure_bulk(d.slot, 1, true, 1024, 0).unwrap();
    fake.st.borrow_mut().stick_stall_in = true;
    let mut b = [0u8; 512];
    assert_eq!(x.bulk(d.slot, in_dci, &mut b, 1_000_000), Err(Error::Stall));
    x.reset_endpoint(d.slot, in_dci).unwrap();
    fake.st.borrow_mut().stick_in.push_back(vec![1, 2, 3]);
    assert_eq!(x.bulk(d.slot, in_dci, &mut b, 1_000_000), Ok(3));
    // Silence: the transfer times out, is stopped, and the ring moves
    // past it, so the next IN gets the next answer and not a stale one.
    assert!(matches!(x.bulk(d.slot, in_dci, &mut b, 50_000), Err(Error::Timeout(_))));
    let fl = fake.st.borrow().log.join("\n");
    assert!(fl.contains("stop endpoint slot") && fl.contains("set tr dequeue slot"), "{fl}");
    fake.st.borrow_mut().stick_in.push_back(vec![9; 13]);
    assert_eq!(x.bulk(d.slot, in_dci, &mut b, 1_000_000), Ok(13));
    assert_eq!(b[0], 9);
}
