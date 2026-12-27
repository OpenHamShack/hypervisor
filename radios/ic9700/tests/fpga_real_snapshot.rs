#![cfg(all(feature = "fpga-real", feature = "snapshot"))]
//! Continue actual Nios execution across a snapshot, using synthetic inputs.
use hv_core::snapshot::{Result, State, Write};
use ic9700::{fpga::Fpga, receiver_words};

struct Bytes(Vec<u8>);
impl Write for Bytes {
    fn bytes(&mut self, b: &[u8]) -> Result<()> { self.0.extend_from_slice(b); Ok(()) }
}
fn encode(f: &Fpga) -> Vec<u8> {
    let mut w = Bytes(Vec::new());
    f.save(&mut w).unwrap();
    w.0
}
fn row(f: &mut Fpga, unit: u32) -> [u8; 476] {
    let mut row = [0; 476];
    let off = 0x840 + unit * 0x400;
    assert!(f.dma_read(off, &mut row));
    for (i, &v) in row.iter().enumerate() { assert_eq!(f.read(off + i as u32, 1), u32::from(v)); }
    row
}

#[test]
fn staged_mailboxes_pending_timer_and_both_cpus_continue_identically() {
    let mut a = Box::new(Fpga::new("327"));
    a.set_rf_tuned([Some(145_123_457), Some(435_234_567)]);
    for rx in 0..2 {
        a.write(0x440 + rx * 0x100, 0x80270000);
        a.write(0x444 + rx * 0x100, 12 << 8);
    }
    a.write(0x73c, 15);
    // Staged but uncommitted MAIN change, and unacknowledged DSP requests.
    a.write_sized(0x444, 2, 0);
    for unit in 0..2 {
        let off = 0x800 + unit * 0x400;
        a.write(off, 0x28 | (unit << 30));
        a.write(off + 4, [145_000_000, 435_000_000][unit as usize]);
        a.write(off + 8, 200);
    }
    a.write(0x738, 0x101); // separately polled dirty input
    a.real.dsp.hw.timer_pending = true;
    assert!(a.real.system.hw.stream_dropped > 0);
    let saved = encode(&a);
    // fpga.rs's fpga-real schema (default builds use the version below it).
    assert_eq!(u32::from_le_bytes(saved[..4].try_into().unwrap()), 16);
    let mut b = Box::new(Fpga::new("327"));
    b.load(&mut &saved[..]).unwrap();
    assert!(encode(&b) == saved, "restored state differs");
    for f in [&mut a, &mut b] {
        f.write(0x73c, 0); // wrap the staged commit
        assert_eq!(f.read(0x7e8, 4) & 15, 0);
        assert_eq!(receiver_words::mode(f, 0), Some(1));
        assert_eq!(receiver_words::mode(f, 1), Some(5));
        f.write(0x80c, 0x403);
        f.write(0xc0c, 0x503);
        for tick in 1..200 { f.step(tick * 10_000_000); }
        assert_eq!(f.read(0x810, 4) & 0xf0f, 0x403);
        assert_eq!(f.read(0xc10, 4) & 0xf0f, 0x503);
        assert!(f.real.healthy());
    }
    assert!(row(&mut a, 0) == row(&mut b, 0));
    assert!(row(&mut a, 1) == row(&mut b, 1));
    // Compare the complete CPU/RAM/timer/mailbox/fabric/census/stream state.
    // Do not dump private image-bearing state on an assertion failure.
    assert!(encode(&a) == encode(&b), "continued execution diverged");
}

#[test]
fn restoring_a_stopped_cpu_cannot_acknowledge_or_publish_receive_controls() {
    let mut a = Box::new(Fpga::new("327"));
    a.real.system.cpu.fault = Some(nios2::Fault::Trap);
    a.real.dsp.overruns = 1;
    let saved = encode(&a);
    let mut b = Box::new(Fpga::new("327"));
    b.load(&mut &saved[..]).unwrap();
    b.write(0x444, 12 << 8);
    b.write(0x73c, 1);
    assert_eq!(b.real.system.cpu.fault, Some(nios2::Fault::Trap));
    assert_eq!(b.real.dsp.overruns, 1);
    assert_eq!(b.read(0x7e8, 4) & 15, 0);
    assert_eq!((b.real.commits, b.real.timeouts), (0, 1));
    assert_eq!(receiver_words::mode(&b, 0), None);
    assert!(!b.real.healthy());
}
