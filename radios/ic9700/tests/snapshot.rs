#![cfg(feature = "snapshot")]
use hv_core::{
    mmio::{Ctx, testkit::Ram},
    snapshot::{Result, State, Write},
};
use ic9700::{board::Board, fpga::BINS};
use rza1::{map, spi::SpiTarget};
struct Bytes(Vec<u8>);
impl Write for Bytes {
    fn bytes(&mut self, b: &[u8]) -> Result<()> {
        self.0.extend_from_slice(b);
        Ok(())
    }
}
fn encode(b: &Board) -> Vec<u8> {
    let mut w = Bytes(vec![]);
    b.save(&mut w).unwrap();
    w.0
}
// The hand-written FPGA model answers these registers; under fpga-real
// the private Nios runtime does, and nothing here drives it.
#[cfg(not(feature = "fpga-real"))]
#[test]
fn fm_noise_floor_average_and_startup_hold_resume() {
    let mut a = Box::new(Board::new(&[], 0, &[]));
    a.parts.fpga.write(0x444, 12 << 8);
    a.parts.fpga.write(0x440, 0x8027_0000);
    a.parts.fpga.write(0x73c, 1);
    a.parts.fpga.set_noise_floor(0, -1000);
    a.parts.fpga.set_level(0, -880);
    a.parts.fpga.step(10_000_000);
    let saved = encode(&a);
    let mut b = Box::new(Board::new(&[], 0, &[]));
    b.load(&mut &saved[..]).unwrap();
    assert_eq!(encode(&b), saved);
    for n in 2..=6 {
        for board in [&mut a, &mut b] { board.parts.fpga.step(n * 10_000_000); }
        assert_eq!(a.parts.fpga.read(0x74c, 4), b.parts.fpga.read(0x74c, 4));
    }
    assert_eq!(b.parts.fpga.read(0x74c, 4), 0x320);
}
// The hand-written FPGA model answers these registers; under fpga-real
// the private Nios runtime does, and nothing here drives it.
#[cfg(not(feature = "fpga-real"))]
#[test]
fn dvdsp_duplex_partial_frame_and_fpga_sram_dma_continue() {
    let mut a = Box::new(Board::new(&[], 1_700_000_000, &[]));
    let ns = 2_000_000_000;
    for byte in [3, 0x72] {
        a.parts.dsp.transfer(ns, byte);
    }
    a.parts.sub.request(ns, false);
    a.parts.sub.cpu_byte(0xfe);
    a.parts.fp.cpu_write(ns, 0xfe);
    a.parts.fp.cpu_write(ns, 0xf0);
    a.parts.fpga.scopes[0].write(0, 1);
    a.parts.fpga.scopes[0].write(3, 0x123);
    a.parts.fpga.scopes[0].publish(&core::array::from_fn::<_, BINS, _>(|i| (i * 7) as u8));
    a.civ_feed(&[0xfe, 0xfe]);
    let mut ma = Ram::new(map::RAM_BASE, 4096);
    // A DMA source in FPGA SRAM; the destination remains private guest RAM.
    for (off, v) in [(0, 0x0400_0840), (4, map::RAM_BASE), (8, 476), (0x28, 1)] {
        assert!(
            a.write(&Ctx { now_ns: ns }, map::DMAC_BASE + off, 4, v, &mut ma)
                .is_some()
        );
    }
    a.parts.fpga.set_level(0, -600);
    a.parts.fpga.set_level(1, -300);
    a.parts.fpga.set_receive_detector_result(0, Some(3 | 4 << 10));
    a.parts.fpga.write(0x444, 4 << 8);
    a.parts.fpga.write(0x73c, 0xaabb_0011);
    a.parts.fpga.publish_receive_frequency_result(0, 0xc000_0000 | 500_000);
    a.parts.fpga.set_reference_input(0x2003_0007);
    a.parts.fpga.step(ns);
    // Snapshot mid-word: clock/data/select and partial bits must survive.
    a.parts.cpld.serial.select(2);
    a.parts.cpld.serial.pin(12, false);
    a.parts.cpld.serial.pin(15, false);
    for high in [false, true, false] {
        a.parts.cpld.serial.pin(13, high);
        a.parts.cpld.serial.pin(12, true);
        a.parts.cpld.serial.pin(12, false);
    }
    let saved = encode(&a);
    let mut b = Box::new(Board::new(&[], 0, &[]));
    b.load(&mut &saved[..]).unwrap();
    assert_eq!(encode(&b), saved);
    for board in [&mut a, &mut b] {
        assert_eq!(board.parts.fpga.read(0x748, 4), 0x0302);
        assert_eq!(board.parts.fpga.read(0x73c, 4), 0xaabb_0011);
        assert_eq!(board.parts.fpga.read(0x754, 4), 0x83c7);
        assert_eq!(board.parts.fpga.read(0x7e0, 4), 0x0003_fff9);
        board.parts.fpga.publish_receive_frequency_result(0, 0xc000_0000);
        assert_eq!(board.parts.fpga.read(0x754, 4), 0x83c7, "event history survives restore");
        for high in [true, false, false, true, true] {
            board.parts.cpld.serial.pin(13, high);
            board.parts.cpld.serial.pin(12, true);
            board.parts.cpld.serial.pin(12, false);
        }
        board.parts.cpld.serial.pin(15, true);
        assert_eq!(board.parts.cpld.serial.requested8, 0x53);
        board.parts.fpga.step(ns + 10_000_000);
        assert_eq!(board.parts.fpga.read(0x74c, 4) & 255, 0);
        assert_eq!(board.parts.fpga.read(0x784, 4) >> 31, 1);
    }

    for byte in [0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff] {
        assert_eq!(
            a.parts.dsp.transfer(ns, byte),
            b.parts.dsp.transfer(ns, byte)
        );
        assert_eq!(a.parts.dsp.request(), b.parts.dsp.request());
    }
    let mut mb = Ram::new(map::RAM_BASE, 4096);
    mb.bytes.clone_from(&ma.bytes);
    for dt in [0, 1000, 50_000, 1_000_000, 100_000_000] {
        let ctx = Ctx { now_ns: ns + dt };
        a.run_due(&ctx, &mut ma);
        b.run_due(&ctx, &mut mb);
        assert_eq!(a.next_event_ns(), b.next_event_ns());
        assert_eq!(a.irq_line(), b.irq_line());
    }
    assert_eq!(encode(&a), encode(&b));
    assert_eq!(ma.bytes, mb.bytes);
    assert!(ma.bytes[..BINS].iter().any(|&x| x != 0));
    a.snapshot_ready().unwrap();
    a.parts.fpga.audio_gate |= 2;
    assert!(a.snapshot_ready().is_err());
    for n in [0, 4, saved.len() - 1] {
        assert!(b.load(&mut &saved[..n]).is_err());
    }
}

#[cfg(feature = "frontcpu-real")]
#[test]
fn released_front_adc_allows_snapshot_but_held_inputs_still_refuse() {
    // Front33cf produces the nonzero ADC report; 3006/3031 scan keys,
    // 449d publishes touch XY. Exercise the real firmware/device path.
    let mut b = Box::new(Board::new(&[], 0, &[]));
    let mut now = 0;
    let advance = |b: &mut Board, now: &mut u64, ms: u64| {
        for _ in 0..ms * 4 {
            *now += 250_000;
            b.parts.fp.step(*now);
            while b.parts.fp.take_byte(*now).is_some() {}
        }
        assert!(!b.parts.fp.failed());
    };
    advance(&mut b, &mut now, 50);
    for byte in [0xfe, 0xf0, 0xfd] {
        b.parts.fp.cpu_write(now, byte);
    }
    advance(&mut b, &mut now, 70);
    assert_eq!(b.parts.fp.report()[0x12], 254);
    b.snapshot_ready().unwrap();

    b.parts.fp.key(now, 0x0d, 4, true);
    advance(&mut b, &mut now, 30);
    assert_ne!(b.parts.fp.report()[0x0d] & 16, 0);
    assert_eq!(
        b.snapshot_ready(),
        Err("snapshot requires released panel controls")
    );
    b.parts.fp.key(now, 0x0d, 4, false);
    advance(&mut b, &mut now, 30);
    b.snapshot_ready().unwrap();

    b.parts.fp.touch_raw(now, Some((2200, 1800)));
    advance(&mut b, &mut now, 200);
    assert_ne!(&b.parts.fp.report()[20..24], &[0x27, 0x0f, 0x27, 0x0f]);
    assert_eq!(
        b.snapshot_ready(),
        Err("snapshot requires released panel controls")
    );
    b.parts.fp.touch_raw(now, None);
    advance(&mut b, &mut now, 120);
    b.snapshot_ready().unwrap();

    for byte in [0xfe, 0, 1, 0xfd] {
        b.parts.fp.cpu_write(now, byte);
    }
    advance(&mut b, &mut now, 30);
    assert_eq!(b.parts.fp.report()[0x13], 1);
    assert_eq!(
        b.snapshot_ready(),
        Err("snapshot requires released panel controls")
    );
    for byte in [0xfe, 0, 0, 0xfd] {
        b.parts.fp.cpu_write(now, byte);
    }
    advance(&mut b, &mut now, 30);
    b.snapshot_ready().unwrap();

    b.parts.lines.power = true;
    assert_eq!(
        b.snapshot_ready(),
        Err("snapshot requires released panel controls")
    );
    b.parts.lines.power = false;
    // The existing receive-only snapshot boundary still applies.
    b.parts.fpga.audio_gate |= 2;
    assert_eq!(b.snapshot_ready(), Err("snapshot requires receive state"));
}
