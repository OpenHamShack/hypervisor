//! RX210 MTU2a channels 0..4 (R01UH0037EJ0150 section 21) as the Front CPU
//! program uses them: free-running or TGR-cleared counting on an internal
//! PCLK division with compare-match and overflow interrupts, and MTU1/MTU2
//! phase counting fed by the board's encoders. Input capture, PWM and
//! complementary modes, buffer operation, MTU5 and the output pins are not
//! modelled - the program has not been seen to use them, and rx210.rs logs
//! the registers they would need if it starts to.
//!
//! Counting is lazy: each channel remembers the PCLK cycle it was last
//! brought up to date and catches up on any access or deadline.
extern crate std;

/// Per-channel register offsets from the shared MTU3/MTU4 block or each
/// channel's own block (section 21.2, Table 21.36's register list).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Reg {
    Tcr,
    Tmdr,
    Tier,
    Tsr,
    Tcnt,
    Tgr(usize),
}

fn decode(addr: u32) -> Option<(usize, Reg, bool)> {
    use Reg::*;
    // (channel, register, high byte of a 16-bit register)
    let r = match addr {
        0x8_8600 => (3, Tcr, false),
        0x8_8601 => (4, Tcr, false),
        0x8_8602 => (3, Tmdr, false),
        0x8_8603 => (4, Tmdr, false),
        0x8_8608 => (3, Tier, false),
        0x8_8609 => (4, Tier, false),
        0x8_8610..=0x8_8611 => (3, Tcnt, addr & 1 != 0),
        0x8_8612..=0x8_8613 => (4, Tcnt, addr & 1 != 0),
        0x8_8618..=0x8_861b => (3, Tgr(((addr - 0x8_8618) / 2) as usize), addr & 1 != 0),
        0x8_861c..=0x8_861f => (4, Tgr(((addr - 0x8_861c) / 2) as usize), addr & 1 != 0),
        0x8_8624..=0x8_8627 => (3, Tgr(2 + ((addr - 0x8_8624) / 2) as usize), addr & 1 != 0),
        0x8_8628..=0x8_862b => (4, Tgr(2 + ((addr - 0x8_8628) / 2) as usize), addr & 1 != 0),
        0x8_862c => (3, Tsr, false),
        0x8_862d => (4, Tsr, false),
        0x8_8700..=0x8_870f | 0x8_8780..=0x8_878b | 0x8_8800..=0x8_880b => {
            let (ch, o) = match addr {
                0x8_8700..=0x8_870f => (0, addr - 0x8_8700),
                0x8_8780..=0x8_878b => (1, addr - 0x8_8780),
                _ => (2, addr - 0x8_8800),
            };
            match o {
                0 => (ch, Tcr, false),
                1 => (ch, Tmdr, false),
                4 => (ch, Tier, false),
                5 => (ch, Tsr, false),
                6..=7 => (ch, Tcnt, o & 1 != 0),
                8..=0xf => (ch, Tgr(((o - 8) / 2) as usize), o & 1 != 0),
                _ => return None,
            }
        }
        _ => return None,
    };
    Some(r)
}

/// Vector of TGIxA for each channel, then TGIxB.. follow; and TCIV, TCIU.
const TGI: [u8; 5] = [114, 121, 125, 129, 134];
const TCIV: [u8; 5] = [118, 123, 127, 133, 138];
const TCIU: [u8; 5] = [0, 124, 128, 0, 0];

#[derive(Clone, Copy, Default)]
struct Chan {
    tcr: u8,
    tmdr: u8,
    tier: u8,
    tcnt: u16,
    tgr: [u16; 4],
    /// Counting down (phase counting): TSR.TCFD reads 0.
    down: bool,
    /// A clearing compare match happened; the next count goes to zero
    /// rather than up (the counter holds TGR for one count, Figure 21.18).
    clear_next: bool,
    at: u64,
    rem: u64,
}
impl Chan {
    /// Counts until TCNT next equals `v` (1..=65536).
    fn dist(&self, v: u16) -> u64 {
        if self.clear_next {
            1 + v as u64
        } else {
            (v.wrapping_sub(self.tcnt) as u64).wrapping_sub(1) % 65536 + 1
        }
    }
    /// Apply `k` counts known to pass no compare match or overflow.
    fn advance(&mut self, k: u64) {
        if k == 0 {
            return;
        }
        if core::mem::take(&mut self.clear_next) {
            self.tcnt = (k - 1) as u16;
        } else {
            self.tcnt = self.tcnt.wrapping_add(k as u16);
        }
    }
    fn tgrs(ch: usize) -> usize {
        if matches!(ch, 1 | 2) { 2 } else { 4 }
    }
    fn phase(&self, ch: usize) -> bool {
        matches!(ch, 1 | 2) && (4..=7).contains(&(self.tmdr & 15))
    }
    /// PCLK cycles per count for the internal clock, or None for an
    /// external or cascaded source the board does not drive.
    fn divide(&self, ch: usize) -> Option<u64> {
        let tpsc = self.tcr & 7;
        let d = match (ch, tpsc) {
            (_, 0..=3) => 1 << (2 * tpsc),
            (1, 6) => 256,
            (2, 7) => 1024,
            (3 | 4, 4) => 256,
            (3 | 4, 5) => 1024,
            _ => return None,
        };
        Some(d)
    }
    /// Which TGR clears the counter (Tables 21.4 and 21.5).
    fn clear_on(&self, ch: usize) -> Option<usize> {
        let cclr = self.tcr >> 5 & if matches!(ch, 1 | 2) { 3 } else { 7 };
        match cclr {
            1 => Some(0),
            2 => Some(1),
            5 => Some(2),
            6 => Some(3),
            _ => None,
        }
    }
}

pub struct Mtu {
    ch: [Chan; 5],
    tstr: u8,
    /// MTCLKA..D as last seen; encoder rest is both contacts open (high).
    pins: [bool; 4],
}
const CST: [u8; 5] = [1, 2, 4, 0x40, 0x80];

impl Mtu {
    pub fn new() -> Self {
        Self { ch: [Chan::default(); 5], tstr: 0, pins: [true; 4] }
    }
    pub fn describe(&self) -> std::string::String {
        let mut o = std::format!("MTU tstr {:#x}", self.tstr);
        for (n, c) in self.ch.iter().enumerate() {
            if c.tcr | c.tmdr | c.tier != 0 {
                o += &std::format!(
                    "; MTU{n} tcr {:#x} tmdr {:#x} tier {:#x} tcnt {} tgr {:?}",
                    c.tcr, c.tmdr, c.tier, c.tcnt, c.tgr
                );
            }
        }
        o
    }
    pub fn owns(addr: u32) -> bool {
        addr == 0x8_8680 || decode(addr).is_some()
    }
    fn running(&self, n: usize) -> bool {
        self.tstr & CST[n] != 0
    }
    /// Advance channel `n` to PCLK cycle `now`, raising its interrupts.
    fn sync(&mut self, n: usize, now: u64, raise: &mut impl FnMut(u8)) {
        let running = self.running(n);
        let c = &mut self.ch[n];
        let Some(div) = c.divide(n).filter(|_| running && !c.phase(n)) else {
            c.at = now;
            c.rem = 0;
            return;
        };
        let total = now.saturating_sub(c.at) + c.rem;
        c.at = now;
        let mut counts = total / div;
        c.rem = total % div;
        while counts > 0 {
            // The next thing that happens: TCNT equal to a TGR (a compare
            // match), or wrapping 0xffff -> 0 (overflow, a distance to 0).
            let mut step = c.dist(0);
            for i in 0..Chan::tgrs(n) {
                step = step.min(c.dist(c.tgr[i]));
            }
            if counts < step {
                c.advance(counts);
                return;
            }
            let overflow = !c.clear_next && c.dist(0) == step;
            c.advance(step);
            counts -= step;
            if overflow && c.tier & 0x10 != 0 {
                raise(TCIV[n]);
            }
            Self::matched(n, c, raise);
            // Whole periods of a cleared counter all look alike: skip them
            // (their interrupts merge into the one pending IR anyway).
            if let Some(k) = c.clear_on(n).filter(|_| c.clear_next) {
                let period = c.tgr[k] as u64 + 1;
                if counts > period {
                    counts = (counts - 1) % period + 1;
                }
            }
        }
    }
    fn matched(n: usize, c: &mut Chan, raise: &mut impl FnMut(u8)) {
        let v = c.tcnt;
        let mut clear = false;
        for i in 0..Chan::tgrs(n) {
            if c.tgr[i] == v {
                if c.tier & (1 << i) != 0 {
                    raise(TGI[n] + i as u8);
                }
                clear |= c.clear_on(n) == Some(i);
            }
        }
        c.clear_next = clear;
    }
    pub fn sync_all(&mut self, now: u64, raise: &mut impl FnMut(u8)) {
        for n in 0..5 {
            self.sync(n, now, raise);
        }
    }
    /// PCLK cycle of the next interrupt any running channel can raise.
    pub fn deadline(&self) -> Option<u64> {
        (0..5)
            .filter_map(|n| {
                let c = &self.ch[n];
                let div = c.divide(n).filter(|_| self.running(n) && !c.phase(n))?;
                let mut best: Option<u64> = (c.tier & 0x10 != 0).then(|| c.dist(0));
                for i in 0..Chan::tgrs(n) {
                    if c.tier & (1 << i) != 0 {
                        let d = c.dist(c.tgr[i]);
                        best = Some(best.map_or(d, |b| b.min(d)));
                    }
                }
                // A clearing match that raises nothing still bounds the
                // count, so an enabled TGR beyond it is never reached; that
                // only makes this deadline early, which is harmless.
                best.map(|counts| c.at + (counts * div).saturating_sub(c.rem).max(1))
            })
            .min()
    }
    pub fn read(&mut self, addr: u32, now: u64, raise: &mut impl FnMut(u8)) -> u8 {
        if addr == 0x8_8680 {
            return self.tstr;
        }
        let Some((n, reg, hi)) = decode(addr) else { return 0 };
        self.sync(n, now, raise);
        let c = &self.ch[n];
        let w = match reg {
            Reg::Tcr => c.tcr as u16,
            Reg::Tmdr => c.tmdr as u16,
            Reg::Tier => c.tier as u16,
            // TCFD (b7) is 1 while counting up (21.2.6).
            Reg::Tsr => if c.down { 0x40 } else { 0xc0 },
            Reg::Tcnt => c.tcnt,
            Reg::Tgr(i) => c.tgr[i],
        };
        (w >> if hi { 8 } else { 0 }) as u8
    }
    pub fn write(&mut self, addr: u32, v: u8, now: u64, raise: &mut impl FnMut(u8)) {
        if addr == 0x8_8680 {
            self.sync_all(now, raise);
            self.tstr = v & 0xc7;
            for c in &mut self.ch {
                c.at = now;
            }
            return;
        }
        let Some((n, reg, hi)) = decode(addr) else { return };
        self.sync(n, now, raise);
        let c = &mut self.ch[n];
        let set = |w: &mut u16| {
            *w = if hi { *w & 0xff | (v as u16) << 8 } else { *w & 0xff00 | v as u16 }
        };
        match reg {
            Reg::Tcr => c.tcr = v,
            Reg::Tmdr => c.tmdr = v,
            Reg::Tier => c.tier = v,
            Reg::Tsr => {}
            Reg::Tcnt => {
                set(&mut c.tcnt);
                c.rem = 0;
                c.clear_next = false;
            }
            Reg::Tgr(i) => set(&mut c.tgr[i]),
        }
    }
    /// New levels on MTCLKA..D. MTU1 counts phases from A/B and MTU2 from
    /// C/D when their TMDR selects phase counting (21.3.6); modes 1 and 4,
    /// the two the program uses, follow Tables 21.48 and 21.51. Modes 2 and
    /// 3 are not modelled and do not count.
    pub fn clocks(&mut self, now: [bool; 4], raise: &mut impl FnMut(u8)) {
        let old = core::mem::replace(&mut self.pins, now);
        for (n, (a, b)) in [(1usize, (0usize, 1usize)), (2, (2, 3))] {
            if !self.running(n) || !self.ch[n].phase(n) {
                continue;
            }
            let (a0, b0, a1, b1) = (old[a], old[b], now[a], now[b]);
            let mode = self.ch[n].tmdr & 15;
            let mut dir = 0i32;
            // A edge with B steady: rising A counts up while B is low.
            if a0 != a1 && b0 == b1 && mode == 4 {
                dir += if a1 != b1 { 1 } else { -1 };
            }
            // B edge with A steady: rising B counts up while A is high.
            if b0 != b1 && a0 == a1 && matches!(mode, 4 | 7) {
                dir += if a1 == b1 { 1 } else { -1 };
            }
            if dir != 0 {
                self.count(n, dir, raise);
            }
        }
    }
    fn count(&mut self, n: usize, dir: i32, raise: &mut impl FnMut(u8)) {
        let c = &mut self.ch[n];
        c.clear_next = false;
        if dir > 0 {
            c.down = false;
            c.tcnt = c.tcnt.wrapping_add(1);
            if c.tcnt == 0 && c.tier & 0x10 != 0 {
                raise(TCIV[n]);
            }
        } else {
            c.down = true;
            c.tcnt = c.tcnt.wrapping_sub(1);
            if c.tcnt == 0xffff && c.tier & 0x20 != 0 {
                raise(TCIU[n]);
            }
        }
        Self::matched(n, c, raise);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn w(m: &mut Mtu, a: u32, v: u16, now: u64, got: &mut Vec<u8>) {
        m.write(a, v as u8, now, &mut |x| got.push(x));
        m.write(a + 1, (v >> 8) as u8, now, &mut |x| got.push(x));
    }

    fn r16(m: &mut Mtu, a: u32, now: u64) -> u16 {
        m.read(a, now, &mut |_| {}) as u16 | (m.read(a + 1, now, &mut |_| {}) as u16) << 8
    }

    #[test]
    fn compare_match_clears_and_interrupts_each_period() {
        let mut m = Mtu::new();
        let mut got = Vec::new();
        // MTU4: PCLK/4, clear on TGRA; TGRA = 9 -> a match every 40 PCLK.
        m.write(0x8_8601, 0x20 | 1, 0, &mut |x| got.push(x));
        w(&mut m, 0x8_861c, 9, 0, &mut got);
        m.write(0x8_8609, 1, 0, &mut |x| got.push(x));
        m.write(0x8_8680, 0x80, 0, &mut |x| got.push(x));
        // TCNT reaches 9 after nine counts; it then holds 9 for one count
        // and clears, so later matches are ten counts (40 PCLK) apart.
        assert_eq!(m.deadline(), Some(36));
        m.sync_all(35, &mut |x| got.push(x));
        assert!(got.is_empty());
        m.sync_all(36, &mut |x| got.push(x));
        assert_eq!(got, [134]);
        assert_eq!(m.read(0x8_8612, 36, &mut |_| {}), 9);
        assert_eq!(m.deadline(), Some(76));
        for t in [75, 76, 116, 156, 164] {
            m.sync_all(t, &mut |x| got.push(x));
        }
        assert_eq!(got.len(), 4);
        assert_eq!(m.read(0x8_8612, 164, &mut |_| {}), 1);
        // A long jump lands where counting one by one would.
        m.sync_all(164 + 40 * 1000 + 4, &mut |x| got.push(x));
        assert_eq!(m.read(0x8_8612, 40_168, &mut |_| {}), 2);
        // Stopped channels hold their count.
        m.write(0x8_8680, 0, 40_168, &mut |_| {});
        assert_eq!(m.read(0x8_8612, 90_000, &mut |_| {}), 2);
    }

    #[test]
    fn free_running_overflow_and_phase_counting() {
        let mut m = Mtu::new();
        let mut got = Vec::new();
        // MTU0 PCLK/1 from 0xfff0 with the overflow interrupt.
        w(&mut m, 0x8_8706, 0xfff0, 0, &mut got);
        m.write(0x8_8704, 0x10, 0, &mut |x| got.push(x));
        m.write(0x8_8680, 1, 0, &mut |x| got.push(x));
        m.sync_all(0x10, &mut |x| got.push(x));
        assert_eq!(got, [118]);
        assert_eq!(m.read(0x8_8706, 0x10, &mut |_| {}), 0);
        // MTU1 in phase counting mode 1: the clock does nothing, each edge
        // of either input counts, A leading B counts up.
        got.clear();
        m.write(0x8_8781, 4, 0, &mut |_| {});
        m.write(0x8_8784, 0x30, 0, &mut |_| {});
        // MTU2 in mode 4: only B (MTCLKD) edges count.
        m.write(0x8_8801, 7, 0, &mut |_| {});
        m.write(0x8_8680, 6, 0, &mut |_| {});
        m.sync_all(1_000_000, &mut |x| got.push(x));
        // One forward cycle from rest (A,B high): A low, B low, A high, B high.
        let cycle = [(false, true), (false, false), (true, false), (true, true)];
        for (a, b) in cycle {
            m.clocks([a, b, a, b], &mut |x| got.push(x));
        }
        assert_eq!(m.read(0x8_8786, 1_000_000, &mut |_| {}), 4);
        assert_eq!(m.read(0x8_8806, 1_000_000, &mut |_| {}), 2);
        // Backwards past zero: underflow on MTU1 (TCIU1 enabled).
        for (a, b) in cycle.iter().rev().skip(1).chain([&(true, true)]).cycle().take(8) {
            m.clocks([*a, *b, *a, *b], &mut |x| got.push(x));
        }
        assert_eq!(r16(&mut m, 0x8_8786, 1_000_000), 0xfffc);
        assert_eq!(got, [124]);
    }
}
