//! hv's view of the hand-over (lib.rs `ohs`): what makes the
//! lock-up check stand down, and what must not.
use ic9700::ohs::{HandOver, HANDOVER_SPACE, MAGIC, Took, sealed};

const SIZE: usize = 0x2a8; // any layout: the block says its own size

fn block(seal: bool) -> Vec<u8> {
    let mut b = vec![0u8; HANDOVER_SPACE];
    b[..8].copy_from_slice(&MAGIC);
    b[8..12].copy_from_slice(&1u32.to_le_bytes());
    b[12..16].copy_from_slice(&(SIZE as u32).to_le_bytes());
    b[40] = 0x5a;
    if seal {
        let crc = hv_core::crc32::update(0, &b[..SIZE - 4]);
        b[SIZE - 4..SIZE].copy_from_slice(&crc.to_le_bytes());
    }
    b
}

const MASKED: u32 = 0x2000_00df; // SYS, I and F set, as the hook runs
const OPEN: u32 = 0x2000_001f;
const IN_GAP: u32 = 0x2040_cf0c; // the 1 December stall, in ohs_stop_masters
const ICOM: u32 = 0x2005_0f40;

#[test]
fn a_seal_needs_magic_size_and_crc() {
    assert!(sealed(&block(true)));
    assert!(!sealed(&block(false)));
    let mut torn = block(true);
    torn[41] ^= 1;
    assert!(!sealed(&torn));
    let mut huge = block(true);
    huge[12..16].copy_from_slice(&0x2000u32.to_le_bytes());
    assert!(!sealed(&huge));
    assert!(!sealed(&[0u8; 8]));
}

#[test]
fn the_hook_in_its_gap_with_irqs_masked_has_the_cpu() {
    let mut h = HandOver::default();
    assert!(h.sample_bool(&block(false), MASKED, IN_GAP));
}

#[test]
fn icom_with_a_leftover_block_still_has_the_cpu() {
    // The hook declined (Icom transmitting) and returned: magic left behind.
    let mut h = HandOver::default();
    assert!(!h.sample_bool(&block(false), OPEN, IN_GAP), "IRQs open: back in Icom's loop");
    assert!(!h.sample_bool(&block(false), MASKED, ICOM), "Icom's own masked section");
    assert!(!h.sample_bool(&[0u8; HANDOVER_SPACE], MASKED, IN_GAP), "no magic, no hook");
}

#[test]
fn a_block_sealed_while_watched_is_a_hand_over_but_a_stale_one_is_not() {
    let mut h = HandOver::default();
    assert!(!h.sample_bool(&block(false), OPEN, ICOM));
    assert!(h.sample_bool(&block(true), OPEN, 0x2000_5000), "sealed since the last look: our image runs");
    // An in-place restart: SDRAM still holds the last run's sealed block.
    let mut restarted = HandOver::default();
    assert!(!restarted.sample_bool(&block(true), OPEN, ICOM));
    assert!(!restarted.sample_bool(&block(true), OPEN, ICOM));
}

trait Bool { fn sample_bool(&mut self, b: &[u8], cpsr: u32, pc: u32) -> bool; }
impl Bool for HandOver {
    fn sample_bool(&mut self, b: &[u8], cpsr: u32, pc: u32) -> bool { self.sample(b, cpsr, pc, 0).away }
}

#[test]
fn the_hand_over_is_timed_from_the_hook_to_the_seal_once() {
    let mut h = HandOver::default();
    assert_eq!(h.sample(&block(false), OPEN, ICOM, 1_000).took, None);
    assert!(h.sample(&block(false), MASKED, IN_GAP, 2_000).away);
    assert!(h.sample(&block(false), MASKED, IN_GAP, 2_100).away, "still the first sighting's time");
    let s = h.sample(&block(true), OPEN, 0x2000_5000, 27_500_000);
    assert_eq!(s.took, Some(Took { hook_us: Some(2_000), sealed_us: 27_500_000 }));
    let mut line = String::new();
    s.took.unwrap().write(&mut line).unwrap();
    assert!(line.starts_with("OHS hand-over took 27498000 us (hook had the CPU from 2000 us, sealed at 27500000 us"), "{line}");
    assert_eq!(h.sample(&block(true), OPEN, 0x2000_5000, 27_600_000).took, None, "reported once");
}

#[test]
fn a_hand_over_quicker_than_a_sample_says_so() {
    let mut h = HandOver::default();
    h.sample(&[0u8; HANDOVER_SPACE], OPEN, ICOM, 0);
    let took = h.sample(&block(true), OPEN, 0x2000_5000, 100_000).took.unwrap();
    assert_eq!(took.hook_us, None);
    let mut line = String::new();
    took.write(&mut line).unwrap();
    assert!(line.contains("within one 100 ms sample"), "{line}");
}

#[test]
fn stock_never_reports_a_hand_over() {
    let mut h = HandOver::default();
    for t in 0..100 {
        let s = h.sample(&[0u8; 16], if t % 2 == 0 { MASKED } else { OPEN }, ICOM + t, t as u64 * 100_000);
        assert_eq!(s, Default::default());
    }
}
