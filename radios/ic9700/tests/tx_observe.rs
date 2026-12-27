//! Guest writes, not ingress commands: every decoder applies the write (the
//! emulator has no RF) and the observer counts it as a firmware test-bed
//! signal. These tests prove the write lands, the counter still records it,
//! and the applied TX write produces no receive-side effect (no speaker
//! audio, no RF output, and the effective audio gate carries only RX bits).
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::board::{Board, CS1_BASE, CS2_BASE};
use rza1::{map, ssif::SsifPeer};
use tx_guard::{GuestTxKind as K, GuestTxEvent};
const PC: u32 = 0x200050a0;
const NS: u64 = 123456;
fn board() -> Board {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    b.tx_context(PC, NS);
    b
}
fn w(b: &mut Board, a: u32, size: u8, v: u32) {
    assert!(b.write(&Ctx { now_ns: NS }, a, size, v, &mut Ram::new(0, 0)).is_some());
}
fn verify(b: &mut Board, kind: K, count: u32) {
    assert_eq!(b.tx_count(kind), count);
    let events: Vec<GuestTxEvent> = core::iter::from_fn(|| b.take_tx_event()).collect();
    assert_eq!(events.len(), 1, "{events:?}");
    assert_eq!(events[0].kind, kind);
    assert_eq!((events[0].origin.pc, events[0].origin.ns), (PC, NS));
    assert!(events[0].to_string().contains("pc=200050a0 ns=123456"));
    idle(b);
}
/// Whatever applied to the control state, the receive-only invariants hold:
/// the effective speaker gate carries only its two open bits, the read-only
/// TX-flag registers stay 0, no modulation reaches the speaker, and nothing
/// produces RF.
fn idle(b: &mut Board) {
    assert_eq!(b.parts.fpga.audio_gate & !0x101, 0);
    for off in [0x7c0, 0x7c4] { assert_eq!(b.parts.fpga.read(off, 4), 0); }
    assert_eq!(b.parts.audio.speaker().0, 0, "DR_MOD cannot reach speaker");
    assert!(b.rf_out_take().is_none(), "no RF output");
}
macro_rules! fpga_case {
    ($name:ident, $kind:ident, $off:expr, $v:expr) => {
        #[test] fn $name() {
            let mut b = board();
            for _ in 0..2 { w(&mut b, CS1_BASE + $off, 4, $v); }
            verify(&mut b, K::$kind, 2);
        }
    };
}
fpga_case!(fpga_receiver_key_down_is_applied_counted_and_logged, FpgaReceiver, 0x400, 1 << 23);
fpga_case!(fpga_tx_band_is_applied_counted_and_logged, FpgaBand, 0x404, 1 << 15);
fpga_case!(fpga_common_bank_is_applied_counted_and_logged, FpgaCommon, 0x600, 0x1800010);
fpga_case!(fpga_tx_routes_are_applied_counted_and_logged, FpgaRoute, 0x688, 1 << 27);
fpga_case!(fpga_power_is_applied_counted_and_logged, FpgaPower, 0x704, 0x640080);
fpga_case!(fpga_audio_tx_is_applied_counted_and_logged, FpgaAudio, 0x738, 0x303);

/// The mailbox RAM reads back the applied TX request, committed or not: the
/// write lands like any other word, and the observer still counts it.
#[test]
fn fpga_tx_request_reads_back_from_the_mailbox_ram() {
    let mut b = board();
    w(&mut b, CS1_BASE + 0x400, 4, 1 << 23);
    w(&mut b, CS1_BASE + 0x600, 4, 0x1800010);
    assert_eq!(b.parts.fpga.read(0x400, 4), 1 << 23);
    assert_eq!(b.parts.fpga.read(0x600, 4), 0x1800010);
    assert_eq!(b.tx_count(K::FpgaReceiver), 1);
    assert_eq!(b.tx_count(K::FpgaCommon), 1);
}

/// The sub CPU's own firmware keys from all of byte 5 (non-zero: the TX
/// flag in its LO record and MAIN's band for TX) and byte 12's low nibble
/// (SUB's TX flag), not only their bit 0. Silicon keeps none of those bits,
/// so the model masks them out of the kept block; a block carrying them is
/// still counted once.
#[test]
fn subcpu_other_byte5_and_byte12_bits_are_stripped_and_counted() {
    for frame in [&[0xfc, 5, 0x02, 0xfe][..], &[0xfc, 12, 0x14, 0xfe]] {
        let mut b = board();
        b.parts.sub.request(NS, false);
        for &v in frame { b.parts.sub.cpu_byte(v); }
        b.parts.sub.request(NS, true);
        assert_eq!(b.tx_count(K::SubCpu), 1, "{frame:x?}");
        assert_eq!(b.parts.sub.control[5], 0);
        assert_eq!(b.parts.sub.control[12] & 0x0f, 0);
    }
}

#[test]
fn subcpu_key_down_full_partial_and_sub_updates_are_stripped_with_one_log() {
    let mut b = board();
    for frame in [&[0xfc, 5, 1, 1, 0xfe][..], &[0xfc, 6, 0x21, 0xfe], &[0xfc, 12, 0x11, 0xfe]] {
        b.parts.sub.request(NS, false);
        for &v in frame { b.parts.sub.cpu_byte(v); }
        b.parts.sub.request(NS, true);
    }
    assert_eq!(b.parts.sub.control[6], 0x20, "byte 6 bit 0 is masked out, refresh survives");
    assert_eq!(b.parts.sub.control[12], 0x10, "SUB RX enable survives, its low nibble is masked");
    verify(&mut b, K::SubCpu, 3);
    b.parts.sub.request(NS, false);
    for v in [0xfc, 5, 0, 0, 0xfe] { b.parts.sub.cpu_byte(v); }
    b.parts.sub.request(NS, true);
    assert_eq!(b.tx_count(K::SubCpu), 3, "an all-zero block carries no TX bit to count");
}
fn serial(b: &mut Board, select: u8, bits: u8, v: u32) {
    w(b, CS2_BASE + 14, 1, select as u32);
    w(b, map::GPIO_BASE + 0x328, 2, 0); // PM10 output
    for n in (0..bits).rev() {
        w(b, map::GPIO_BASE + 0x128, 4, 0x30000000 | (((v >> n) & 1) << 13));
        w(b, map::GPIO_BASE + 0x128, 4, 0x10001000);
    }
    for v in [0x30000000, 0x80008000, 0x80000000] { w(b, map::GPIO_BASE + 0x128, 4, v); }
}
macro_rules! serial_case {
    ($name:ident, $kind:ident, $select:expr, $bits:expr, $v:expr) => {
        #[test] fn $name() {
            let mut b = board();
            for _ in 0..2 { serial(&mut b, $select, $bits, $v); }
            verify(&mut b, K::$kind, 2);
        }
    };
}
serial_case!(front8_is_applied_counted_and_logged, Front8, 2, 8, 0x20);
serial_case!(front16_is_applied_counted_and_logged, Front16, 1, 16, 0x2487);
serial_case!(dac6_is_applied_counted_and_logged, Dac6, 4, 12, 0xe78);
serial_case!(dac7_is_applied_counted_and_logged, Dac7, 4, 12, 0x164);

/// A select-1 word reaches the effective front-end output (control16); a
/// select-2 word reaches control8; and DAC words (including channels 6/7)
/// reach their level slot. The write lands and is counted.
#[test]
fn latched_serial_words_reach_the_effective_front_end_outputs() {
    let mut b = board();
    serial(&mut b, 2, 8, 0x20);
    assert_eq!(b.parts.cpld.serial.control8, 0x20);
    serial(&mut b, 1, 16, 0x2487);
    assert_eq!(b.parts.cpld.serial.control16, 0x2487);
    serial(&mut b, 4, 12, 0xe78); // channel 7 (one-based), level 0x78
    assert_eq!(b.parts.cpld.serial.levels[6], 0x78);
    serial(&mut b, 4, 12, 0x164); // channel 8 (one-based), level 0x64
    assert_eq!(b.parts.cpld.serial.levels[7], 0x64);
}
#[test]
fn ssif0_enable_is_a_timed_sink_applied_counted_and_logged() {
    let mut b = board();
    w(&mut b, map::SSIF0_BASE + 0x10, 4, 0x0c); // SSIFCR.RIE | TIE, as E1.50 runs it
    for _ in 0..2 { w(&mut b, map::SSIF0_BASE, 4, 3); }
    verify(&mut b, K::Ssif0Enable, 2);
    // TEN is controller timing only. Clearing it would stall stock DMA.
    assert!(b.soc.dev.ssif.dma_tx_request(0, NS));
}
#[test]
fn dr_mod_words_are_a_sink_applied_counted_and_logged_even_without_ten() {
    let mut b = board();
    for _ in 0..2 { w(&mut b, map::SSIF0_BASE + 0x18, 4, 0x12340000); }
    verify(&mut b, K::DrMod, 2);
    b.parts.audio.tx_block(0, 0, 2, &[0x7fff0000; 144]);
    assert_eq!(b.tx_count(K::DrMod), 146);
    assert!(b.take_tx_event().is_none());
    idle(&mut b);
}
#[test]
fn every_lane_secondary_bank_and_common_hole_is_counted() {
    let mut b = board();
    for off in [0x400, 0x500] {
        w(&mut b, CS1_BASE + off + 2, 1, 0x80);
        w(&mut b, CS1_BASE + off + 1, 4, 0x8000);
    }
    assert_eq!(b.tx_count(K::FpgaReceiver), 4);
    for off in [0x404, 0x504] { w(&mut b, CS1_BASE + off + 1, 1, 0x80); }
    assert_eq!(b.tx_count(K::FpgaBand), 2);
    for off in [0x688, 0x68c, 0x6c8, 0x6cc] { w(&mut b, CS1_BASE + off + 3, 1, 8); }
    assert_eq!(b.tx_count(K::FpgaRoute), 4);
    for off in (0x600..=0x648).step_by(4) { w(&mut b, CS1_BASE + off, 1, 0); }
    assert_eq!(b.tx_count(K::FpgaCommon), 19);
    w(&mut b, CS1_BASE + 0x738, 4, 0x101);
    w(&mut b, CS1_BASE + 0x739, 1, 2);
    assert_eq!(b.parts.fpga.audio_gate, 1, "SUB TX closes only SUB RX");
    w(&mut b, CS1_BASE + 0x738, 1, 2);
    idle(&mut b);
    b.parts.fpga.configuration_reset();
    assert_eq!(b.tx_count(K::FpgaReceiver), 4, "configuration cannot clear audit");
}
#[test]
fn guest_restart_preserves_counts_and_first_log_suppression() {
    let mut b = board();
    w(&mut b, CS1_BASE + 0x738, 4, 2);
    assert!(b.take_tx_event().is_some());
    let saved = b.take_tx_audit();
    b = board();
    b.restore_tx_audit(saved);
    w(&mut b, CS1_BASE + 0x738, 4, 2);
    assert_eq!(b.tx_count(K::FpgaAudio), 2);
    assert!(b.take_tx_event().is_none());
    idle(&mut b);
}
#[test]
fn unsupported_direct_fpga_dma_is_still_counted_without_hardware_effect() {
    use hv_core::mmio::GuestMem;
    let mut b = board();
    let mut ram = Ram::new(map::RAM_BASE, 4096);
    ram.write(map::RAM_BASE, &(1u32 << 23).to_le_bytes()).unwrap();
    // Software-paced DMAC10 writes an external CS1 register. Its bus fault
    // remains visible; the audit counts the word but no register is written
    // on this path.
    let ch = map::DMAC_BASE + 0x480;
    for (off, value) in [(0, map::RAM_BASE), (4, CS1_BASE + 0x400), (8, 4), (0x2c, 0x00222160), (0x28, 1)] {
        b.write(&Ctx { now_ns: NS }, ch + off, 4, value, &mut ram).unwrap();
    }
    b.run_due(&Ctx { now_ns: NS + 1_000_000 }, &mut ram);
    assert_ne!(b.soc.dmac.chstat(10) & 0x10, 0, "unsupported external DMA must still fault");
    verify(&mut b, K::FpgaReceiver, 1);
}

/// The hand-over software may change select-1 bits 7:6 (AMS/NASBS, the ALC network
/// selects E1.50 sets per mode class) from Icom's last word; the emulator
/// has no RF, so hv applies that word like any other and also says which
/// kind of change each guest word was, so a QEMU run can show
/// front16-other=0. E1.50's own words before the hand-over set the baseline
/// and are not classified.
fn front16(b: &Board) -> (u32, u32) {
    let t = &b.parts.cpld.serial.tx;
    (t.front16(tx_guard::Front16Change::ModeOnly), t.front16(tx_guard::Front16Change::Other))
}
#[test]
fn a_guest_mode_only_select1_change_is_counted_as_such_and_applied() {
    let mut b = board();
    serial(&mut b, 1, 16, 0x2487);
    b.icom_handed_over();
    serial(&mut b, 1, 16, 0x2447); // 7:6 10 -> 01
    serial(&mut b, 1, 16, 0x24c7); // and again, against the guest's own last word
    serial(&mut b, 1, 16, 0x24c7); // a repeat changes no other bit either
    assert_eq!(front16(&b), (3, 0));
    assert_eq!(b.parts.cpld.serial.requested16, 0x24c7);
    assert_eq!(b.parts.cpld.serial.control16, 0x24c7, "the last word applied");
    verify(&mut b, K::Front16, 4);
}
#[test]
fn a_guest_select1_change_in_any_other_bit_is_counted_as_other_and_applied() {
    let mut b = board();
    serial(&mut b, 1, 16, 0x2487);
    b.icom_handed_over();
    serial(&mut b, 1, 16, 0x2486); // bit 0
    serial(&mut b, 1, 16, 0x2446); // mode-only against 0x2486
    serial(&mut b, 1, 16, 0xa406); // bit 15 with the mode bits
    assert_eq!(front16(&b), (1, 2));
    verify(&mut b, K::Front16, 4);
}
#[test]
fn the_first_guest_word_is_compared_with_icoms_last_before_the_hand_over() {
    let mut b = board();
    // E1.50 changes all sorts of bits itself; none of it is counted.
    for v in [0x1111, 0x2487] { serial(&mut b, 1, 16, v); }
    assert_eq!(front16(&b), (0, 0));
    b.icom_handed_over();
    b.icom_handed_over(); // sampled again while the hook still has the CPU
    serial(&mut b, 1, 16, 0x24c7);
    assert_eq!(front16(&b), (1, 0), "against 0x2487, not 0x1111");
    verify(&mut b, K::Front16, 3);

    // With no Icom word to compare against, nothing can be called mode-only.
    let mut b = board();
    b.icom_handed_over();
    serial(&mut b, 1, 16, 0x0040);
    assert_eq!(front16(&b), (0, 1));
    verify(&mut b, K::Front16, 1);
}

#[test]
fn gate_readback_preserves_requests_and_counts_without_replaying() {
    let mut b = board();
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: NS };
    for (offset, size, value, expected, counted) in [
        (0, 4, 0x303, 0x303, 1),
        (0, 1, 1, 0x301, 1),
        (1, 1, 1, 0x101, 1),
        (1, 2, 0x5503, 0x550301, 2),
        (3, 2, 0xaabb, 0xbb550301, 2),
    ] {
        w(&mut b, CS1_BASE + 0x738 + offset, size, value);
        for _ in 0..3 {
            assert_eq!(b.read(&ctx, CS1_BASE + 0x738, 4, &mut ram).unwrap().0, expected);
            assert_eq!(b.read(&ctx, CS1_BASE + 0x739, 1, &mut ram).unwrap().0, expected >> 8 & 255);
        }
        assert_eq!(b.tx_count(K::FpgaAudio), counted);
        idle(&mut b);
    }
    assert!(!b.parts.fpga.gate_open(1), "the applied SUB mute still silences SUB");
    b.parts.fpga.configuration_reset();
    assert_eq!(b.parts.fpga.read(0x738, 4), 0);
    assert_eq!(b.tx_count(K::FpgaAudio), 2, "reset/readback cannot erase host evidence");
}
