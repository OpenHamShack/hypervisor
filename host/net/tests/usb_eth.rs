//! Real AX88179 sequences over the real queued xHCI driver and its model.
#![cfg(feature = "usb-eth")]
extern crate alloc;
include!("../../xhci/tests/support/xhci_model.rs");
use bcm2710_usb::{
    Error as UsbError, axge,
    axge_async::{Adapter, Transport},
    eth,
};
use vl805::tree;

struct Pipes<'a, 'b> {
    x: &'a mut Xhci<'b, Fake, NoCache, Fake>,
    slot: u8,
    input: u8,
    output: u8,
}
fn usb_error(e: xhci::Error) -> UsbError {
    match e {
        xhci::Error::Stall => UsbError::Stall,
        _ => UsbError::Transaction,
    }
}
impl Transport for Pipes<'_, '_> {
    fn control_start(&mut self, k: u8, r: u8, v: u16, i: u16, d: &[u8]) -> Result<(), UsbError> {
        self.x
            .control_start(self.slot, Setup::new(k, r, v, i, d.len() as u16), d)
            .map_err(usb_error)
    }
    fn control_poll(&mut self, d: &mut [u8]) -> Option<Result<usize, UsbError>> {
        self.x
            .control_poll(self.slot, d)
            .map(|r| r.map_err(usb_error))
    }
    fn in_start(&mut self, n: usize) -> Result<(), UsbError> {
        self.x
            .bulk_in_start(self.slot, self.input, n)
            .map_err(usb_error)
    }
    fn in_poll(&mut self, d: &mut [u8]) -> Option<Result<usize, UsbError>> {
        self.x
            .bulk_poll(self.slot, self.input, d)
            .map(|r| r.map_err(usb_error))
    }
    fn out_start(&mut self, d: &[u8]) -> Result<(), UsbError> {
        self.x
            .bulk_start(self.slot, self.output, d)
            .map_err(usb_error)
    }
    fn out_poll(&mut self) -> Option<Result<usize, UsbError>> {
        self.x
            .bulk_poll(self.slot, self.output, &mut [])
            .map(|r| r.map_err(usb_error))
    }
}
struct Direct<'a>(&'a Fake);
impl eth::Usb for Direct<'_> {
    fn control(&mut self, k: u8, r: u8, v: u16, i: u16, d: &mut [u8]) -> Result<usize, UsbError> {
        let b = self
            .0
            .axge_control(
                Setup::new(k, r, v, i, d.len() as u16),
                if k & 128 != 0 { &[] } else { d },
            )
            .map_err(|_| UsbError::Stall)?;
        let n = b.len().min(d.len());
        if k & 128 != 0 {
            d[..n].copy_from_slice(&b[..n]);
        }
        Ok(n)
    }
    fn sleep_us(&mut self, _: u64) {}
}
fn aggregate(frame: &[u8]) -> Vec<u8> {
    let offset = (frame.len() + 7) & !7;
    let mut b = frame.to_vec();
    b.resize(offset, 0);
    b.extend(((frame.len() as u32) << 16).to_le_bytes());
    b.extend(1u16.to_le_bytes());
    b.extend((offset as u16).to_le_bytes());
    b
}
#[test]
fn enumerate_initialize_link_frames_and_unplug_without_waiting() {
    let fake = Fake::with_axge();
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
    x.start().unwrap();
    let walk = tree::walk(&mut x, &mut String::new(), &|d| {
        axge::claims(d.vendor, d.product).is_some()
    })
    .unwrap();
    let d = walk
        .first()
        .expect("vendor-class AX88179 claimed on root port");
    assert_eq!((d.descriptor.vendor, d.descriptor.product), (0xb95, 0x1790));
    let mut cfg = [0; 512];
    let (_, n) = tree::configure_device(&mut x, &mut String::new(), d.slot, &mut cfg).unwrap();
    let i = usb::Configuration::interfaces(&cfg[..n]).next().unwrap();
    let (bi, bo) = (i.bulk_in.unwrap(), i.bulk_out.unwrap());
    let input = x
        .configure_bulk(d.slot, bi.number, true, bi.mps, bi.burst)
        .unwrap();
    let output = x
        .configure_bulk(d.slot, bo.number, false, bo.mps, bo.burst)
        .unwrap();
    let mut a = Adapter::new(
        true,
        42,
        d.address,
        bo.mps,
        Box::leak(Box::new([0; axge::MAX_AGGREGATE])),
    );
    let mut now = 0;
    while a.mac.is_none() {
        a.step(
            &mut Pipes {
                x: &mut x,
                slot: d.slot,
                input,
                output,
            },
            now,
        )
        .unwrap();
        if now < 350_000 {
            assert!(a.mac.is_none(), "PHY and clock waits yielded");
        }
        now += 10_000;
        assert!(now < 2_000_000);
    }
    let synchronous = Fake::with_axge();
    let expected = axge::initialize(&mut Direct(&synchronous), true, 42, d.address).unwrap();
    assert_eq!(a.mac, Some(expected.0));
    assert_eq!(
        fake.st.borrow().axge_requests,
        synchronous.st.borrow().axge_requests,
        "same control setup as the Zero"
    );
    while !a.can_send() {
        a.step(
            &mut Pipes {
                x: &mut x,
                slot: d.slot,
                input,
                output,
            },
            now,
        )
        .unwrap();
        now += 1000;
        assert!(now < 3_000_000);
    }
    assert_eq!(
        a.link,
        eth::Link::Up {
            mbps: 1000,
            full: true,
            pause: true
        }
    );
    let frame = vec![0x42; 60];
    a.send(
        &mut Pipes {
            x: &mut x,
            slot: d.slot,
            input,
            output,
        },
        &frame,
    )
    .unwrap();
    assert!(!a.can_send());
    a.step(
        &mut Pipes {
            x: &mut x,
            slot: d.slot,
            input,
            output,
        },
        now,
    )
    .unwrap();
    assert_eq!(a.sent, 1);
    assert_eq!(&fake.st.borrow().stick_out[0][8..], frame);
    a.send(
        &mut Pipes {
            x: &mut x,
            slot: d.slot,
            input,
            output,
        },
        &[0x42; 1016],
    )
    .unwrap();
    a.step(
        &mut Pipes {
            x: &mut x,
            slot: d.slot,
            input,
            output,
        },
        now,
    )
    .unwrap();
    assert_eq!(a.sent, 1, "the ZLP is still pending");
    a.step(
        &mut Pipes {
            x: &mut x,
            slot: d.slot,
            input,
            output,
        },
        now,
    )
    .unwrap();
    assert_eq!(a.sent, 2);
    assert_eq!(fake.st.borrow().stick_out.last().unwrap().len(), 0);
    let mut out = [0; 2048];
    let at = fake.now.get();
    assert_eq!(
        a.recv(
            &mut Pipes {
                x: &mut x,
                slot: d.slot,
                input,
                output
            },
            &mut out
        ),
        Ok(None)
    );
    assert!(
        fake.now.get() - at < 1000,
        "no cable traffic never waits on a timeout"
    );
    fake.press(&aggregate(&frame));
    assert_eq!(
        a.recv(
            &mut Pipes {
                x: &mut x,
                slot: d.slot,
                input,
                output
            },
            &mut out
        ),
        Ok(None)
    );
    assert_eq!(
        a.recv(
            &mut Pipes {
                x: &mut x,
                slot: d.slot,
                input,
                output
            },
            &mut out
        ),
        Ok(Some(frame.len()))
    );
    assert_eq!(&out[..60], frame);
    assert_eq!(a.received, 1);
    // A pending RX and a control completion coexist; poll_event cannot steal it.
    let _ = a.recv(
        &mut Pipes {
            x: &mut x,
            slot: d.slot,
            input,
            output,
        },
        &mut out,
    );
    x.control_start(d.slot, Setup::new(0xc0, 1, 2, 1, 1), &[0])
        .unwrap();
    while x.poll_event().is_some() {} // unrelated hub events only
    assert_eq!(x.control_poll(d.slot, &mut out), Some(Ok(1)));
    assert_eq!(out[0], 4);
    fake.st.borrow_mut().portsc[2] = reg::PORT_CONNECT_CHANGE;
    x.bulk_start(d.slot, output, &frame).unwrap(); // completion races Disable Slot
    x.disable_slot(d.slot).unwrap();
    while let Some(event) = x.poll_event() {
        assert!(
            event.ty != trb::TRANSFER_EVENT || event.slot() != d.slot,
            "stale transfer survived slot reuse"
        );
    }
    assert!(!x.interrupt_pending_on(d.slot, input));
    let buffer = a.into_buffer();
    assert_eq!(buffer.len(), axge::MAX_AGGREGATE);
    assert!(!fake.st.borrow().slots[d.slot as usize].enabled);
}
#[test]
fn every_existing_axge_id_is_claimed() {
    for (v, p) in [
        (0xb95, 0x1790),
        (0xb95, 0x178a),
        (0x50d, 0x128),
        (0x2001, 0x4a00),
        (0x17ef, 0x304b),
        (0xdf6, 0x72),
    ] {
        assert!(axge::claims(v, p).is_some());
    }
    assert!(axge::claims(0x1234, 0x5678).is_none());
}
#[test]
fn adapter_is_found_on_every_hub_port_and_can_replug() {
    for port in 1..=HUB_PORTS {
        let fake = Fake::axge_on_hub(port);
        let mut mem = memory();
        let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
        x.start().unwrap();
        let w = tree::walk(&mut x, &mut String::new(), &|d| {
            axge::claims(d.vendor, d.product).is_some()
        })
        .unwrap();
        let d = w.first().unwrap();
        assert_eq!((d.hub_port, d.speed), (Some(port), Speed::High));
        assert_eq!(d.parent_slot, w.hub.map(|h| h.slot));
        fake.unplug();
        let h = w.hub.unwrap();
        let status = tree::hub_port_status(&mut x, &h, port).unwrap();
        assert!(!status.connected());
        assert_ne!(status.change & usb::hub::CHANGE_CONNECTION, 0);
        x.disable_slot(d.slot).unwrap();
        tree::hub_port_seen(&mut x, &h, port).unwrap();
        fake.plug();
        let again = tree::hub_port_device(&mut x, &mut String::new(), &h, port)
            .unwrap()
            .unwrap();
        assert!(axge::claims(again.descriptor.vendor, again.descriptor.product).is_some());
        x.disable_slot(again.slot).unwrap();
    }
}

// RTL8152 and AX88179 use the same selector and queued transport as core 3.
use bcm2710_usb::{axge_async::Kind, rtl8152};
fn configure_ethernet(
    x: &mut Xhci<'_, Fake, NoCache, Fake>,
    d: tree::Addressed,
    buf: &'static mut [u8; axge::MAX_AGGREGATE],
) -> (Adapter, u8, u8) {
    let mut cfg = [0; 512];
    let (_, n) = tree::configure_device(x, &mut String::new(), d.slot, &mut cfg).unwrap();
    let i = usb::Configuration::interfaces(&cfg[..n]).next().unwrap();
    let (bi, bo) = (i.bulk_in.unwrap(), i.bulk_out.unwrap());
    let input = x
        .configure_bulk(d.slot, bi.number, true, bi.mps, bi.burst)
        .unwrap();
    let output = x
        .configure_bulk(d.slot, bo.number, false, bo.mps, bo.burst)
        .unwrap();
    let kind = Kind::claims(d.descriptor.vendor, d.descriptor.product).unwrap();
    let a = Adapter::selected(
        kind,
        kind == Kind::Ax88179,
        d.speed == Speed::Full,
        42,
        d.address,
        bo.mps,
        buf,
    );
    (a, input, output)
}
fn wait_link(a: &mut Adapter, p: &mut Pipes<'_, '_>, now: &mut u64) {
    for _ in 0..10_000 {
        a.step(p, *now).unwrap();
        *now += 1_000;
        if a.can_send() {
            return;
        }
    }
    panic!("link did not become ready");
}
fn rtl_records(frames: &[Vec<u8>], pad_last: bool) -> Vec<u8> {
    let mut b = Vec::new();
    for (i, frame) in frames.iter().enumerate() {
        let start = b.len();
        let len = frame.len() + 4;
        b.extend((len as u32).to_le_bytes());
        b.resize(start + rtl8152::RX_HEADER, 0);
        b.extend(frame);
        b.extend([0xde, 0xad, 0xbe, 0xef]); // CRC must never reach smoltcp
        if i + 1 != frames.len() || pad_last {
            b.resize(start + rtl8152::RX_HEADER + len.next_multiple_of(8), 0);
        }
    }
    b
}
fn receive_frame(a: &mut Adapter, p: &mut Pipes<'_, '_>, expected: &[u8]) {
    let mut out = [0; 2048];
    for _ in 0..4 {
        if let Some(n) = a.recv(p, &mut out).unwrap() {
            assert_eq!(&out[..n], expected);
            return;
        }
    }
    panic!("missing received frame");
}
fn transmit_frame(a: &mut Adapter, p: &mut Pipes<'_, '_>, now: u64, frame: &[u8]) {
    a.send(p, frame).unwrap();
    assert!(!a.can_send());
    a.step(p, now).unwrap();
    // A packet-aligned transfer has a second queued completion (the ZLP).
    if !a.can_send() {
        a.step(p, now).unwrap();
    }
    assert!(a.can_send());
}
#[test]
fn rtl8152_versions_usb_speeds_and_every_hub_port_carry_frames() {
    for (version, speed, port) in [
        (0x4c00, Speed::High, None),
        (0x4c10, Speed::High, Some(1)),
        (0x4c10, Speed::High, Some(2)),
        (0x4c10, Speed::High, Some(3)),
        (0x4c10, Speed::High, Some(4)),
        (0x4c10, Speed::Full, Some(2)),
    ] {
        let fake = if let Some(port) = port {
            Fake::rtl8152_on_hub(port, version, speed)
        } else {
            Fake::with_rtl8152(version)
        };
        let mut mem = memory();
        let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
        x.start().unwrap();
        let w = tree::walk(&mut x, &mut String::new(), &|d| {
            Kind::claims(d.vendor, d.product).is_some()
        })
        .unwrap();
        let d = w.first().unwrap();
        assert_eq!(
            (d.descriptor.vendor, d.descriptor.product),
            (0x0bda, 0x8152)
        );
        assert_eq!((d.hub_port, d.speed), (port, speed));
        let (mut a, input, output) =
            configure_ethernet(&mut x, d, Box::leak(Box::new([0; axge::MAX_AGGREGATE])));
        let mut p = Pipes {
            x: &mut x,
            slot: d.slot,
            input,
            output,
        };
        let mut now = 0;
        wait_link(&mut a, &mut p, &mut now);
        assert_eq!(
            a.link,
            eth::Link::Up {
                mbps: 100,
                full: true,
                pause: true
            }
        );
        assert_eq!(
            a.chip(),
            if version == 0x4c10 {
                "RTL8152B"
            } else {
                "RTL8152"
            }
        );
        assert_eq!(a.mac, Some([2, 0xda, 0x81, 0x52, 0, 1]));
        {
            let st = fake.st.borrow();
            let r = st.rtl8152.as_ref().unwrap();
            assert_eq!(
                r.get16(0x100, 0xe612),
                version,
                "TCR0's halfword write preserves TCR1"
            );
            assert_eq!(r.get16(0x100, 0xc016), 1522);
            assert_eq!(
                r.get16(0x100, 0xc0a4),
                if speed == Speed::Full { 0x60 } else { 0x38 }
            );
            assert_eq!(
                r.get16(0x100, 0xc0a8),
                if speed == Speed::Full { 0x78 } else { 0x48 }
            );
            assert_eq!(
                r.get16(0x100, 0xc010) & 15,
                14,
                "station, multicast, broadcast; no promiscuous mode"
            );
            assert_eq!(
                r.get16(0x100, 0xe812) >> 8,
                12,
                "MAC receiver and transmitter enabled"
            );
            assert_eq!(r.get16(0x100, 0xe85a) & 8, 0, "RX ungated");
            assert_eq!(r.get16(0x200, 0x2010), 0x0310);
            assert_eq!(r.get16(0x200, 0xa400), 0x1200);
            assert_eq!(r.get16(0x200, 0xa408), 0x05e1);
            assert_eq!(r.mac_resets, 2);
        }
        let frame = vec![0x42; 60];
        transmit_frame(&mut a, &mut p, now, &frame);
        let sent = fake.st.borrow().stick_out[0].clone();
        assert_eq!(&sent[..8], &[60, 0, 0, 0xc0, 0, 0, 0, 0]);
        assert_eq!(&sent[8..], frame);
        transmit_frame(&mut a, &mut p, now, &[0x24; 504]);
        assert!(
            fake.st.borrow().stick_out.last().unwrap().is_empty(),
            "512 bytes require a ZLP on high/full speed"
        );
        assert_eq!(a.sent, 2);
        let mut out = [0; 2048];
        let before = fake.now.get();
        assert_eq!(a.recv(&mut p, &mut out), Ok(None));
        assert!(fake.now.get() - before < 1000, "idle RX yields");
        fake.press(&rtl_records(&[frame.clone()], true));
        receive_frame(&mut a, &mut p, &frame);
        let batch = [vec![0x11; 61], vec![0x22; 1514], vec![0x33; 17]];
        assert_eq!(a.recv(&mut p, &mut out), Ok(None));
        fake.press(&rtl_records(&batch, false));
        for frame in &batch {
            receive_frame(&mut a, &mut p, frame);
        }
        assert_eq!(a.received, 4);
        p.x.disable_slot(d.slot).unwrap();
        let _ = a.into_buffer();
    }
}
#[test]
fn rtl8153_and_8156_fail_before_any_register_write_or_bulk_transfer() {
    assert_eq!(Kind::claims(0x0bda, 0x8152), Some(Kind::Rtl8152));
    for product in [0x8153, 0x8156, 0x1234] {
        assert_eq!(Kind::claims(0x0bda, product), None);
    }
    for version in [0x5c00, 0x5c10, 0x6000, 0x7020, 0x7410, 0xffff] {
        let fake = Fake::with_rtl8152(version);
        let mut mem = memory();
        let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
        x.start().unwrap();
        let w = tree::walk(&mut x, &mut String::new(), &|d| {
            Kind::claims(d.vendor, d.product).is_some()
        })
        .unwrap();
        let d = w.first().unwrap();
        let (mut a, input, output) =
            configure_ethernet(&mut x, d, Box::leak(Box::new([0; axge::MAX_AGGREGATE])));
        let mut p = Pipes {
            x: &mut x,
            slot: d.slot,
            input,
            output,
        };
        assert_eq!(a.step(&mut p, 0), Err(UsbError::NoDevice));
        assert_eq!(a.chip_version(), Some(version & 0x7cf0));
        assert_eq!(a.mac, None);
        assert!(!a.can_send());
        assert!(fake.st.borrow().stick_out.is_empty());
        let requests = fake.st.borrow().rtl8152.as_ref().unwrap().requests.clone();
        assert_eq!(requests.len(), 1);
        assert_eq!(
            (requests[0].0.request_type, requests[0].0.value),
            (0xc0, 0xe610)
        );
        p.x.disable_slot(d.slot).unwrap();
        let _ = a.into_buffer();
    }
}
#[test]
fn rtl_reset_waits_are_cooperative_bounded_and_not_limited_by_replay_storage() {
    for fault in 0..4 {
        let fake = Fake::with_rtl8152(0x4c10);
        {
            let mut st = fake.st.borrow_mut();
            let r = st.rtl8152.as_mut().unwrap();
            // Far beyond the replay log's capacity; readiness must still work.
            r.list_wait = if fault == 0 {
                700
            } else if fault == 3 {
                10_000
            } else {
                0
            };
            r.mac_stuck = fault == 1;
            r.phy_stuck = fault == 2;
            r.put16(0x200, 0xe000, 0); // ALDPS is best effort after 20 tries
        }
        let mut mem = memory();
        let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
        x.start().unwrap();
        let w = tree::walk(&mut x, &mut String::new(), &|d| {
            Kind::claims(d.vendor, d.product).is_some()
        })
        .unwrap();
        let d = w.first().unwrap();
        let (mut a, input, output) =
            configure_ethernet(&mut x, d, Box::leak(Box::new([0; axge::MAX_AGGREGATE])));
        let mut p = Pipes {
            x: &mut x,
            slot: d.slot,
            input,
            output,
        };
        let mut terminal = false;
        for tick in 0..10_000 {
            let at = fake.now.get();
            let controls = fake.st.borrow().rtl8152.as_ref().unwrap().requests.len();
            let result = a.step(&mut p, tick * 1000);
            assert!(fake.now.get() - at < 1000, "no synchronous reset waits");
            assert!(fake.st.borrow().rtl8152.as_ref().unwrap().requests.len() <= controls + 1);
            if let Err(e) = result {
                assert_ne!(fault, 0);
                assert_eq!(e, UsbError::Timeout);
                terminal = true;
                break;
            }
            if a.can_send() {
                assert_eq!(fault, 0);
                terminal = true;
                break;
            }
        }
        assert!(terminal);
        p.x.disable_slot(d.slot).unwrap();
        let _ = a.into_buffer();
    }
}
#[test]
fn unplug_and_swap_between_realtek_and_axge_reuses_only_stopped_storage() {
    for realtek_first in [true, false] {
        let fake = if realtek_first {
            Fake::rtl8152_on_hub(2, 0x4c10, Speed::High)
        } else {
            Fake::axge_on_hub(2)
        };
        let mut mem = memory();
        let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
        x.start().unwrap();
        let w = tree::walk(&mut x, &mut String::new(), &|d| {
            Kind::claims(d.vendor, d.product).is_some()
        })
        .unwrap();
        let h = w.hub.unwrap();
        let mut d = w.first().unwrap();
        let mut buffer = Box::leak(Box::new([0; axge::MAX_AGGREGATE]));
        let mut now = 0;
        for turn in 0..2 {
            let is_realtek = realtek_first == (turn == 0);
            let (mut a, input, output) = configure_ethernet(&mut x, d, buffer);
            assert_eq!(a.mac, None);
            assert_eq!(a.link, eth::Link::Unknown);
            assert_eq!((a.received, a.sent), (0, 0));
            let mut p = Pipes {
                x: &mut x,
                slot: d.slot,
                input,
                output,
            };
            wait_link(&mut a, &mut p, &mut now);
            assert_eq!(a.chip(), if is_realtek { "RTL8152B" } else { "AX88179" });
            let frame = vec![turn as u8 + 0x40; 60];
            transmit_frame(&mut a, &mut p, now, &frame);
            let mut out = [0; 2048];
            let _ = a.recv(&mut p, &mut out).unwrap();
            fake.press(&if is_realtek {
                rtl_records(&[frame.clone()], false)
            } else {
                aggregate(&frame)
            });
            receive_frame(&mut a, &mut p, &frame);
            let _ = a.recv(&mut p, &mut out).unwrap(); // leave IN pending
            a.send(&mut p, &frame).unwrap(); // race an OUT completion with Disable Slot
            fake.unplug();
            let status = tree::hub_port_status(p.x, &h, 2).unwrap();
            assert!(!status.connected());
            assert_ne!(status.change & usb::hub::CHANGE_CONNECTION, 0);
            p.x.disable_slot(d.slot).unwrap();
            assert!(!p.x.interrupt_pending_on(d.slot, input));
            while let Some(e) = p.x.poll_event() {
                assert!(e.ty != trb::TRANSFER_EVENT || e.slot() != d.slot);
            }
            buffer = a.into_buffer();
            tree::hub_port_seen(p.x, &h, 2).unwrap();
            if turn == 0 {
                let mut st = fake.st.borrow_mut();
                st.axge = is_realtek;
                st.rtl8152 = if is_realtek {
                    None
                } else {
                    Some(RtlModel::new(0x4c10))
                };
                st.axge_registers.clear();
                drop(st);
                fake.plug();
                d = tree::hub_port_device(p.x, &mut String::new(), &h, 2)
                    .unwrap()
                    .unwrap();
            }
        }
    }
}

#[test]
fn realtek_derives_a_missing_mac_and_restores_it_on_link_changes() {
    let fake = Fake::with_rtl8152(0x4c10);
    {
        let mut st = fake.st.borrow_mut();
        let r = st.rtl8152.as_mut().unwrap();
        for i in 0..6 {
            r.registers.insert((0x100, 0xc000 + i), 0);
        }
    }
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
    x.start().unwrap();
    let w = tree::walk(&mut x, &mut String::new(), &|d| {
        Kind::claims(d.vendor, d.product).is_some()
    })
    .unwrap();
    let d = w.first().unwrap();
    let (mut a, input, output) =
        configure_ethernet(&mut x, d, Box::leak(Box::new([0; axge::MAX_AGGREGATE])));
    let mut p = Pipes {
        x: &mut x,
        slot: d.slot,
        input,
        output,
    };
    let mut now = 0;
    wait_link(&mut a, &mut p, &mut now);
    let mac = eth::derive_mac(42, d.address);
    assert_eq!(a.mac, Some(mac));
    for (status, partner, expected) in [
        (0, 0, eth::Link::Down),
        (
            0x24,
            0x20,
            eth::Link::Up {
                mbps: 10,
                full: false,
                pause: false,
            },
        ),
        (
            0x24,
            0x05e1,
            eth::Link::Up {
                mbps: 100,
                full: true,
                pause: true,
            },
        ),
    ] {
        {
            let mut st = fake.st.borrow_mut();
            let r = st.rtl8152.as_mut().unwrap();
            r.put16(0x200, 0xa402, status);
            r.put16(0x200, 0xa40a, partner);
            r.put16(0x100, 0xe812, 0); // link change lost MAC enable
            for i in 0..6 {
                r.registers.insert((0x100, 0xc000 + i), 0);
            }
        }
        for tick in 0..2000 {
            a.step(&mut p, now).unwrap();
            now += 1000;
            if a.link == expected {
                break;
            }
            assert!(tick < 1999, "link change did not complete");
        }
        if expected == eth::Link::Down {
            assert!(!a.can_send());
        } else {
            let st = fake.st.borrow();
            let r = st.rtl8152.as_ref().unwrap();
            assert_eq!(r.get16(0x100, 0xe812) >> 8, 12);
            for i in 0..6 {
                assert_eq!(r.registers[&(0x100, 0xc000 + i)], mac[i as usize]);
            }
        }
    }
    p.x.disable_slot(d.slot).unwrap();
    let _ = a.into_buffer();
}

#[test]
fn radio_phy_faults_change_only_the_supplied_usb_adapter() {
    use bcm2710_usb::axge_async::LinkConfig;
    for realtek in [false, true] {
        let fake = if realtek { Fake::with_rtl8152(0x4c10) } else { Fake::with_axge() };
        let mut mem = memory();
        let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
        x.start().unwrap();
        let w = tree::walk(&mut x, &mut String::new(), &|d| Kind::claims(d.vendor, d.product).is_some()).unwrap();
        let d = w.first().unwrap();
        let (mut a, input, output) = configure_ethernet(&mut x, d, Box::leak(Box::new([0; axge::MAX_AGGREGATE])));
        let mut p = Pipes { x: &mut x, slot: d.slot, input, output };
        let mut now = 0;
        wait_link(&mut a, &mut p, &mut now);
        assert!(!a.derived_mac);
        let mac = a.mac;
        assert_eq!(a.configure_link(LinkConfig { up: true, speed: 1000 }), Err(UsbError::Transaction));
        for (speed, advertisement) in [(10, 0x0441u16), (100, 0x0501), (0, 0x05e1)] {
            a.configure_link(LinkConfig { up: true, speed }).unwrap();
            // Complete the queued PHY changes, then its link poll. No real IO.
            for _ in 0..3000 { a.step(&mut p, now).unwrap(); now += 1000; }
            if realtek {
                let st = fake.st.borrow(); let r = st.rtl8152.as_ref().unwrap();
                assert_eq!(r.get16(0x200, 0xa408), advertisement);
                assert_eq!(r.get16(0x200, 0xa400), 0x1200);
            } else {
                let st = fake.st.borrow();
                assert_eq!(st.axge_registers[&(2,3,4)], advertisement.to_le_bytes());
                assert_eq!(st.axge_registers[&(2,3,9)], (if speed == 0 { 0x0200u16 } else { 0 }).to_le_bytes());
            }
            assert!(a.can_send());
            assert!(matches!(a.link, eth::Link::Up { mbps, .. } if mbps == if speed == 0 { if realtek { 100 } else { 1000 } } else { speed }));
        }
        // A down request must finish an already-pending link poll first.
        now += 2_000_000;
        a.step(&mut p, now).unwrap();
        a.configure_link(LinkConfig { up: false, speed: 0 }).unwrap();
        assert!(!a.can_send());
        for _ in 0..100 { a.step(&mut p, now).unwrap(); now += 1000; }
        assert_eq!(a.link, eth::Link::Down);
        if realtek {
            assert_eq!(fake.st.borrow().rtl8152.as_ref().unwrap().get16(0x200, 0xa400), 0x0800);
        } else { assert_eq!(fake.st.borrow().axge_registers[&(2,3,0)], 0x0800u16.to_le_bytes()); }
        a.configure_link(LinkConfig { up: true, speed: 0 }).unwrap();
        wait_link(&mut a, &mut p, &mut now);
        assert_eq!(a.mac, mac);
    }
}
