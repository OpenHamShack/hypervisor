// These fixtures drive the synthetic peer directly, without the real SPI handshake.
#![cfg(not(feature = "subcpu-real"))]
//! Link hypotheses for the scenario harness (tools/subcpu_scenario.py) share
//! the production peer: its request discipline and its unconditional TX
//! observer, which masks the TX-only bits out of the kept block and counts it.
use ic9700::subcpu::{Assumptions, OutOfBand, SubCpu, LOOP_NS};

fn peer(a: Assumptions) -> SubCpu { SubCpu::with_assumptions(ic9700::board::SUBCPU_REGION, ic9700::board::SUBCPU_VERSION, a) }

/// One acknowledged request window, then the foreground pass that applies it.
fn exchange(p: &mut SubCpu, now: &mut u64, wire: &[u8]) -> bool {
    *now += 1;
    p.request(*now, false);
    let acked = !p.ready();
    for &b in wire { p.cpu_byte(b); }
    *now += 1;
    p.request(*now, true);
    *now += p.assumptions().loop_ns;
    p.step(*now);
    acked
}

fn main_hz(p: &SubCpu) -> u64 {
    p.applied_control()[..5].iter().fold(0, |hz, &b| hz * 100 + u64::from((b >> 4) * 10 + (b & 15)))
}

const IN_BAND: [u8; 8] = [0xfc, 0, 0x01, 0x45, 0x00, 0x00, 0x00, 0xfe];
const AIRBAND: [u8; 8] = [0xfc, 0, 0x01, 0x21, 0x50, 0x00, 0x00, 0xfe]; // 121.500 MHz
const LATER: [u8; 8] = [0xfc, 0, 0x01, 0x45, 0x20, 0x00, 0x00, 0xfe];

#[test]
fn out_of_band_policies_allow_withhold_or_latch_until_power_cycle() {
    for policy in [OutOfBand::Allow, OutOfBand::Ignore, OutOfBand::Latch] {
        let a = Assumptions { out_of_band: policy, ..Assumptions::default() };
        let (mut p, mut now) = (peer(a), 0);
        assert!(exchange(&mut p, &mut now, &IN_BAND));
        assert_eq!(main_hz(&p), 145_000_000);
        assert!(exchange(&mut p, &mut now, &AIRBAND), "{policy:?}: the request itself is ACKed");
        assert_eq!(main_hz(&p), if policy == OutOfBand::Allow { 121_500_000 } else { 145_000_000 });
        assert_eq!(p.out_of_band, u32::from(policy != OutOfBand::Allow));
        assert_eq!(p.locked(), policy == OutOfBand::Latch);
        let acked = exchange(&mut p, &mut now, &LATER);
        assert_eq!(acked, policy != OutOfBand::Latch, "{policy:?}: a latched peer never ACKs");
        assert_eq!(main_hz(&p), if policy == OutOfBand::Latch { 145_000_000 } else { 145_200_000 });
        if policy == OutOfBand::Latch {
            now += 100 * LOOP_NS;
            p.step(now);
            assert!(p.locked() && p.ready() && p.reply_line(), "time alone does not clear it");
            assert_eq!(p.faults, 0, "not the bootloader");
            let (mut fresh, mut now) = (peer(a), 0);
            assert!(exchange(&mut fresh, &mut now, &LATER), "a new peer (DC cycle) recovers");
            assert_eq!(main_hz(&fresh), 145_200_000);
        }
    }
}

#[test]
fn window_bounds_are_inclusive_and_zero_or_malformed_bcd_is_never_out_of_band() {
    let ranges = [(145_000_000, 145_000_000), (430_000_000, 450_000_000), (1_240_000_000, 1_300_000_000)];
    let a = Assumptions { out_of_band: OutOfBand::Ignore, main_ranges_hz: ranges, ..Assumptions::default() };
    for (wire, withheld) in [
        ([0xfc, 0, 0x01, 0x45, 0x00, 0x00, 0x00, 0xfe], 0),
        ([0xfc, 0, 0x01, 0x45, 0x00, 0x00, 0x01, 0xfe], 1),
        ([0xfc, 0, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfe], 0),
        ([0xfc, 0, 0x01, 0x4a, 0x00, 0x00, 0x00, 0xfe], 0),
    ] {
        let (mut p, mut now) = (peer(a), 0);
        exchange(&mut p, &mut now, &wire);
        assert_eq!(p.out_of_band, withheld, "{wire:02x?}");
    }
}

#[test]
fn every_policy_strips_and_counts_tx_before_withholding() {
    for out_of_band in [OutOfBand::Allow, OutOfBand::Ignore, OutOfBand::Latch] {
        let (mut p, mut now) = (peer(Assumptions { out_of_band, ..Assumptions::default() }), 0);
        // 121.500 MHz with byte 5, byte 6 bit 0 and byte 12's low nibble set.
        exchange(&mut p, &mut now, &[0xfc, 0, 0x01, 0x21, 0x50, 0, 0, 0x71, 0x01,
                                     0, 0, 0, 0, 0, 0x0f, 0xfe]);
        // apply_control masks the TX-only bits (byte 5, byte 6 bit 0, byte 12's
        // low nibble) out of the kept block, as silicon does, and counts the
        // block -- before the out-of-band policy decides. So those bits read
        // zero under every policy; only the policy's own withholding differs.
        for block in [p.control, *p.applied_control()] {
            assert_eq!((block[5], block[6] & 1, block[12] & 15), (0, 0, 0), "{out_of_band:?}");
        }
        assert_eq!(p.tx.count(tx_guard::GuestTxKind::SubCpu), 1, "{out_of_band:?}");
    }
}

#[test]
fn foreground_period_is_an_assumption() {
    let a = Assumptions { loop_ns: 3_000_000, ..Assumptions::default() };
    let mut p = peer(a);
    p.request(1, false);
    for &b in &IN_BAND { p.cpu_byte(b); }
    p.request(2, true);
    p.step(2 + 3_000_000 - 1);
    assert_eq!(main_hz(&p), 0, "not before the pass");
    p.step(2 + 3_000_000);
    assert_eq!(main_hz(&p), 145_000_000);
    assert_eq!(p.next_event_ns(), Some(2 + 6_000_000));
}

#[cfg(feature = "snapshot")]
#[test]
fn assumptions_and_latch_survive_a_snapshot() {
    use hv_core::snapshot::{Result, State, Write};
    struct Bytes(Vec<u8>);
    impl Write for Bytes {
        fn bytes(&mut self, b: &[u8]) -> Result<()> { self.0.extend_from_slice(b); Ok(()) }
    }
    let a = Assumptions { loop_ns: 8_000_000, out_of_band: OutOfBand::Latch, ..Assumptions::default() };
    let (mut p, mut now) = (peer(a), 0);
    exchange(&mut p, &mut now, &AIRBAND);
    assert!(p.locked());
    let mut w = Bytes(Vec::new());
    p.save(&mut w).unwrap();
    let mut other = peer(Assumptions::default());
    other.load(&mut &w.0[..]).unwrap();
    assert!(other.locked());
    assert_eq!(other.assumptions(), a);
    let mut again = Bytes(Vec::new());
    other.save(&mut again).unwrap();
    assert_eq!(w.0, again.0);
}
