//! Protocol regressions from the address/behaviour audit in
//! notes/ic9700-fpga-regs.md. All stimuli are synthetic.
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::board::{Board, CS1_BASE};

#[test]
fn incomplete_registers_report_each_direction_once_per_register() {
    let mut b = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    for off in [0x400, 0x404, 0x500, 0x600, 0xff8, 0xffc] {
        assert_eq!(b.write(&ctx, CS1_BASE + off, 4, 123, &mut ram), Some("fpga-stub-first"));
        assert_eq!(b.write(&ctx, CS1_BASE + off, 4, 456, &mut ram), Some("fpga"));
        if off < 0x738 {
            // Mailbox X is RAM: it reads back the word written (silicon, 5 Dec 2026),
            // a complete read with no warning, though the write's effect stays partial.
            assert_eq!(b.read(&ctx, CS1_BASE + off, 4, &mut ram), Some((456, "fpga")));
            assert_eq!(b.read(&ctx, CS1_BASE + off + 1, 1, &mut ram), Some((1, "fpga")));
        } else {
            assert_eq!(b.read(&ctx, CS1_BASE + off, 4, &mut ram), Some((0, "fpga-stub-first")));
            assert_eq!(b.read(&ctx, CS1_BASE + off + 1, 1, &mut ram), Some((0, "fpga")));
        }
    }
    // Already implemented protocols are counted without generating warnings.
    assert_eq!(b.write(&ctx, CS1_BASE + 0x73c, 4, 5, &mut ram), Some("fpga"));
    assert_eq!(b.read(&ctx, CS1_BASE + 0x7e8, 4, &mut ram), Some((5, "fpga")));
    // Partial meter implementation stays visible as well.
    assert_eq!(b.read(&ctx, CS1_BASE + 0x744, 4, &mut ram), Some((0, "fpga-stub-first")));
    assert_eq!(b.read(&ctx, CS1_BASE + 0x784, 4, &mut ram), Some((0, "fpga-stub-first")));
}

#[test]
fn incomplete_cpld_registers_are_logged_without_changing_readback() {
    use ic9700::board::CS2_BASE;
    let mut b = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    for off in [4, 6, 10, 14] {
        assert_eq!(b.read(&ctx, CS2_BASE + off, 1, &mut ram).unwrap().1, "cpld-stub-first");
        assert_eq!(b.read(&ctx, CS2_BASE + off, 1, &mut ram).unwrap().1, "cpld");
        assert_eq!(b.write(&ctx, CS2_BASE + off, 1, 0x55, &mut ram), Some("cpld-stub-first"));
        assert_eq!(b.write(&ctx, CS2_BASE + off, 1, 0xaa, &mut ram), Some("cpld"));
    }
    assert_eq!(b.read(&ctx, CS2_BASE + 4, 1, &mut ram).unwrap().0, 12, "RTTY decision wires idle at mark");
    assert_eq!(b.read(&ctx, CS2_BASE + 14, 1, &mut ram).unwrap().0, 0xaa);
}

#[cfg(feature = "fpga-trace")]
#[test]
fn optional_counts_include_implemented_and_stubbed_byte_lanes() {
    let mut f = ic9700::fpga::Fpga::new("3.27");
    f.read(0x744, 4);
    f.read(0x745, 1);
    f.write(0x400, 3);
    f.write(0x400, 4);
    f.write(0x73c, 7);
    f.read(0x7e8, 1);
    assert_eq!(f.accesses.counts[0x744 / 4].reads, 2);
    assert_eq!(f.accesses.counts[0x400 / 4].writes, 2);
    assert_eq!(f.accesses.counts[0x73c / 4].writes, 1);
    assert_eq!(f.accesses.counts[0x7e8 / 4].reads, 1);
}

#[test]
fn cpld_dsp_reset_flushes_partial_requests_replies_and_operating_state() {
    use ic9700::{board::CS2_BASE, cpld::DSP_NRESET};
    use rza1::spi::SpiTarget;
    let mut b = Board::new(&[], 0, &[]);
    // These queue assertions specify the frame stub, not native firmware.
    #[cfg(feature = "dsp-c5517")]
    { b.parts.dsp = ic9700::dvdsp::DvDsp::new(ic9700::board::DVDSP_VERSION); b.parts.dsp.set_reset(true); }
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    let write = |b: &mut Board, ram: &mut Ram, value| {
        b.write(&ctx, CS2_BASE, 1, value, ram).unwrap();
    };
    let request = |b: &mut Board, ram: &mut Ram| b.read(&ctx, CS2_BASE + 10, 1, ram).unwrap().0 & !4; // bit 2: static 1
    assert_eq!(request(&mut b, &mut ram), 0);
    assert_eq!(b.parts.dsp.transfer(0, 3), 0xff);
    write(&mut b, &mut ram, DSP_NRESET as u32);
    assert_eq!(request(&mut b, &mut ram), 2);
    // Repeated release writes must not enqueue multiple startup frames.
    write(&mut b, &mut ram, DSP_NRESET as u32 | 8);
    assert_eq!(b.parts.dsp.transfer(0, 0xff), 22);
    for _ in 0..22 { b.parts.dsp.transfer(0, 0xff); }
    assert_eq!(b.parts.dsp.transfer(0, 0xff), 0xff);
    for byte in [8, 1, 0, 0, 0, 0x80, 0, 0, 0xff] { b.parts.dsp.transfer(0, byte); }
    for _ in 0..5 { b.parts.dsp.transfer(0, 0xff); }
    for byte in [2, 0x72, 0xff] { b.parts.dsp.transfer(0, byte); }
    let room: Vec<_> = (0..4).map(|_| b.parts.dsp.transfer(0, 0xff)).collect();
    assert_eq!(room, [3, 0x73, 7, 0xff]);
    // Leave a partial request and an unread reply, then reset the peer.
    for byte in [2, 0x72, 0xff, 8, 1, 0] { b.parts.dsp.transfer(0, byte); }
    write(&mut b, &mut ram, 0);
    assert_eq!(request(&mut b, &mut ram), 0);
    for byte in [0, 0, 0, 0xff] { assert_eq!(b.parts.dsp.transfer(0, byte), 0xff); }
    write(&mut b, &mut ram, DSP_NRESET as u32);
    assert_eq!(b.parts.dsp.transfer(0, 0xff), 22);
    for _ in 0..22 { b.parts.dsp.transfer(0, 0xff); }
    assert_eq!(b.parts.dsp.transfer(0, 0xff), 0xff);
    // A complete request after release is parsed from a clean boundary.
    for byte in [2, 0x72, 0xff] { b.parts.dsp.transfer(0, byte); }
    let reply: Vec<_> = (0..4).map(|_| b.parts.dsp.transfer(0, 0xff)).collect();
    assert_eq!(reply, [3, 0x73, 0, 0xff]);
}

#[test]
fn cpld_configuration_reset_discards_old_rows_meters_gates_and_ack() {
    use ic9700::{board::CS2_BASE, fpga::BINS};
    let mut b = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    b.write(&ctx, CS2_BASE + 2, 1, 1, &mut ram).unwrap();
    b.write(&ctx, CS2_BASE + 12, 1, 64, &mut ram).unwrap();
    for off in [0x800, 0xc00] {
        b.write(&ctx, CS1_BASE + off, 4, 1, &mut ram).unwrap();
    }
    for scope in &mut b.parts.fpga.scopes { scope.publish(&[87; BINS]); }
    b.parts.fpga.set_level(0, -600);
    b.parts.fpga.set_level(1, -700);
    b.write(&ctx, CS1_BASE + 0x738, 4, 0x101, &mut ram).unwrap();
    b.write(&ctx, CS1_BASE + 0x73c, 4, 9, &mut ram).unwrap();
    b.write(&ctx, CS2_BASE + 2, 1, 0, &mut ram).unwrap();
    assert_eq!(b.read(&ctx, CS2_BASE + 8, 1, &mut ram).unwrap().0, 6,
        "configuration flags clear; external jack inputs remain");
    for off in [0x744, 0x784, 0x7e8, 0x840, 0xc40] {
        assert_eq!(b.read(&ctx, CS1_BASE + off, 4, &mut ram).unwrap().0, 0);
    }
    for rx in 0..2 { assert!(!b.parts.audio.gate(rx)); }
    for scope in &b.parts.fpga.scopes {
        assert!(!scope.enabled());
        assert_eq!(scope.status(), 0);
    }
    b.write(&ctx, CS2_BASE + 2, 1, 1, &mut ram).unwrap();
    b.write(&ctx, CS2_BASE + 12, 1, 64, &mut ram).unwrap();
    assert_eq!(b.parts.cpld.configs, 2);
    b.write(&ctx, CS1_BASE + 0x73c, 4, 6, &mut ram).unwrap();
    assert_eq!(b.read(&ctx, CS1_BASE + 0x7e8, 4, &mut ram).unwrap().0, 6);
}

#[test]
fn completed_configuration_acknowledges_each_sequence_nibble() {
    let mut b = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    for tag in (0..32).map(|n| n * 7) {
        // Reserved upper bits must not become receive/status flags.
        b.write(&ctx, CS1_BASE + 0x73c, 4, 0xa5a5_0000 | tag, &mut ram)
            .unwrap();
        assert_eq!(
            b.read(&ctx, CS1_BASE + 0x7e8, 4, &mut ram).unwrap().0,
            tag & 15,
            "configuration acknowledgement must let main refresh its shadows"
        );
        assert_eq!(
            b.read(&ctx, CS1_BASE + 0x7e8, 1, &mut ram).unwrap().0,
            tag & 15
        );
        assert_eq!(b.read(&ctx, CS1_BASE + 0x7e9, 1, &mut ram).unwrap().0, 0);
    }
    b.parts.fpga.rf_off();
    assert_eq!(b.read(&ctx, CS1_BASE + 0x7e8, 4, &mut ram).unwrap().0, 9);
}

#[test]
fn cpld_power_down_is_independent_of_reset_and_preserves_peer_queue() {
    use ic9700::{board::CS2_BASE, cpld::{DSP_NRESET, DSP_PD}};
    let mut b = Board::new(&[], 0, &[]);
    #[cfg(feature = "dsp-c5517")]
    { b.parts.dsp = ic9700::dvdsp::DvDsp::new(ic9700::board::DVDSP_VERSION); b.parts.dsp.set_reset(true); }
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    for control in [DSP_NRESET, DSP_NRESET | DSP_PD, DSP_NRESET] {
        b.write(&ctx, CS2_BASE, 1, control as u32, &mut ram).unwrap();
        assert_eq!(b.parts.dsp.power_down(), control & DSP_PD != 0);
        assert!(b.parts.dsp.request(), "PD must not reset or discard a queued status");
    }
    b.write(&ctx, CS2_BASE, 1, DSP_PD as u32, &mut ram).unwrap();
    assert!(!b.parts.dsp.request());
    assert!(b.parts.dsp.power_down());
}
