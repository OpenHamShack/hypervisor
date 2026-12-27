#![cfg(feature = "fpga-real")]
//! Private-image execution tests; vectors themselves are original/synthetic.
use ic9700::{fpga::Fpga, fpga_real::Register, receiver_words};
use tx_guard::GuestTxKind as K;

#[test]
fn frequency_inputs_publish_real_readbacks_without_a_commit_or_clock_tick() {
    let mut f = Fpga::new("327");
    for hz in [[Some(145_123_457), Some(1_296_234_567)],
               [Some(435_012_345), Some(144_987_654)],
               [None, None], [Some(145_000_000), None]] {
        f.set_rf_tuned(hz);
        assert!(f.real.healthy());
        for rx in 0..2 {
            let off = 0x720 + rx as u32 * 4;
            let want = hz[rx].unwrap_or(0) as u32;
            assert_eq!(f.read(off, 4), want);
            assert_eq!(f.read(off + 2, 2), want >> 16);
            assert_eq!(f.read(off + 1, 1), want >> 8 & 255);
        }
        assert_eq!(f.real.commits, 0);
        let before = f.real.system.cpu.instructions;
        f.set_rf_tuned(hz);
        assert_eq!(f.real.system.cpu.instructions, before, "unchanged sources stay idle");
    }
    // Faulted code cannot get a host-written substitute for the readback.
    f.real.system.cpu.fault = Some(nios2::Fault::Trap);
    f.set_rf_tuned([Some(435_000_000), Some(1_296_000_000)]);
    assert_eq!(f.read(0x720, 4), 145_000_000);
    assert_eq!(f.read(0x724, 4), 0);
    assert!(!f.real.healthy());
}

#[test]
fn real_handlers_ack_wrap_demodulate_and_build_passbands_for_both_receivers() {
    let mut f = Fpga::new("327");
    f.set_rf_tuned([Some(145_500_000), Some(435_100_000)]);
    for sequence in 1..=18 {
        let case = if sequence & 1 == 0 { 0 } else { 12 };
        for rx in 0..2 {
            f.write(0x440 + rx * 0x100, if case == 0 { (328 << 16) | 112 } else { 0x80270000 });
            f.write(0x444 + rx * 0x100, case << 8);
            f.write(0x420 + rx * 0x100, sequence);
        }
        f.write(0x73c, sequence & 15);
        assert_eq!(f.read(0x7e8, 4) & 15, sequence & 15);
        assert!(f.real.healthy());
        for rx in 0..2 {
            assert_eq!(receiver_words::mode(&f, rx), Some(if case == 0 { 1 } else { 5 }));
            assert_eq!(receiver_words::if_width(&f, rx), Some(if case == 0 { 2600 } else { 15000 }));
            let r = f.real.system.hw.receive[rx];
            assert!(r.passband_writes > 0 && r.gain_writes > 0);
            assert_ne!(r.tuning, [0; 2]);
        }
    }
    assert_eq!(f.real.commits, 18);
    assert_eq!(f.read(0x720, 4), 145_500_000);
    let before = f.real.system.cpu.instructions;
    f.write(0x73c, 2); // same nibble: no dispatch
    f.write_sized(0x73d, 1, 255); // high byte cannot alter the sequence
    assert_eq!(f.real.system.cpu.instructions, before);
}

#[test]
fn stalled_code_cannot_receive_a_model_ack_or_publish_a_mode() {
    let mut f = Fpga::new("327");
    f.real.system.cpu.fault = Some(nios2::Fault::Trap);
    f.write(0x444, 12 << 8); f.write(0x73c, 1);
    assert_eq!(f.read(0x7e8, 4) & 15, 0);
    assert_eq!(f.real.commits, 0);
    assert!(!f.real.healthy());
    assert_eq!(receiver_words::mode(&f, 0), None);
}

#[test]
fn tx_banks_and_band_consumers_stay_refused_for_every_store_width() {
    let mut f = Fpga::new("327");
    for off in (0x600..=0x648).step_by(4) {
        for n in [1, 2, 4] { f.write_sized(off, n, u32::MAX); }
    }
    f.write(0x404, 0x8000); f.write_sized(0x505, 1, 0x80);
    f.write(0x704, u32::MAX); f.write(0x400, 1 << 23);
    f.write(0x738, 0x303); f.write(0x73c, 1);
    assert!(f.tx.count(K::FpgaCommon) >= 57);
    assert_eq!(f.tx.count(K::FpgaBand), 2);
    assert!(f.tx.count(K::FpgaPower) > 0);
    assert_eq!(&f.real.system.hw.x[0x200..0x24c], &[0; 0x4c]);
    assert_eq!(f.real.system.hw.x[5] & 0x80, 0);
    assert_eq!(f.real.system.hw.x[0x105] & 0x80, 0);
    assert_eq!(f.audio_gate & 0x202, 0);
    assert!(f.real.healthy());
}

#[test]
fn r2_configuration_ack_is_written_by_the_dsp_instructions() {
    let mut f = Fpga::new("327");
    for unit in 0..2 {
        let off = 0x800 + unit * 0x400;
        f.write(off, 0x28); f.write(off + 4, 145_000_000); f.write(off + 8, 200);
        for tag in 1..=3 { f.write(off + 12, tag << 8); assert_eq!(f.read(off + 16, 4) & 0xf00, tag << 8); }
        f.write(off + 12, 0x403);
    }
    for tick in 1..200 { f.step(tick * 10_000_000); }
    assert_eq!(f.read(0x810, 4) & 0xf0f, 0x403);
    assert_eq!(f.read(0xc10, 4) & 0xf0f, 0x403);
    let mut row = [0; 476];
    assert!(f.dma_read(0x840, &mut row));
    for (i, b) in row.iter().enumerate() { assert_eq!(f.read(0x840 + i as u32, 1), u32::from(*b)); }
    assert!(f.real.dsp.cpu.instructions > 0 && f.real.healthy());
    assert!(f.real.system.hw.stream[..f.real.system.hw.stream_n].iter().any(|w| matches!(w.register, Register::PortRefused(_))));
}

/// The basis of the CS1 readback rule (notes/ic9700-fpga-regs.md, "CS1
/// readback from silicon"): run Icom's own system soft CPU over a mailbox
/// where every ARM word holds a marker, force a commit dispatch, and see
/// which words it writes. Only the three frequency copies X+320/+324/+328
/// (CS1 +720/+724/+728) change; it never rewrites the receive words or the
/// +738 gates it polls, so silicon's ARM readback of those is a plain latch.
#[test]
fn the_soft_cpu_rewrites_only_the_frequency_copies_of_the_arm_mailbox() {
    let mut f = Fpga::new("327");
    f.set_rf_tuned([Some(145_300_000), None]);
    let x = &mut f.real.system.hw.x;
    for i in 0..0x340 / 4 {
        x[i * 4..i * 4 + 4].copy_from_slice(&(0x5a5a_0000u32 | i as u32).to_le_bytes());
    }
    x[0x33c] = (x[0x33c] + 1) & 15;
    let before = f.real.system.hw.x;
    for _ in 0..6 { f.real.system.system_tick(); }
    assert!(f.real.healthy());
    let changed: Vec<usize> = (0..0x340 / 4)
        .filter(|i| before[i * 4..i * 4 + 4] != f.real.system.hw.x[i * 4..i * 4 + 4])
        .map(|i| i * 4).collect();
    assert_eq!(changed, [0x320, 0x324, 0x328]);
    // Every gate value, including the mute bits hv refuses to act on.
    for v in [0x200u32, 0x202, 0x203, 0x101, 0x303] {
        f.real.system.hw.x[0x338..0x33c].copy_from_slice(&v.to_le_bytes());
        for _ in 0..3 { f.real.system.system_tick(); }
        assert_eq!(f.real.system.hw.x[0x338..0x33c], v.to_le_bytes());
    }
}
