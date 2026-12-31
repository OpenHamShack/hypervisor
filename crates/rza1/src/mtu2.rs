//! MTU2, the multi-function timer pulse unit: all five channels' counters,
//! compare matches, overflow, counter clear and their 25 interrupt lines.
//!
//! Ported from icom-emu hw/rza1/mtu2.c, which went through two lives. It
//! began as a set of per-event rules fitted to how the IC-7300 happened to
//! program each channel (TGI3A, TGI1A, TGI4A-D, three polled channel-0
//! deadlines), and the IC-705 hung on it: its system tick is TGI4A armed
//! the other way round, and a boot wait times out on TSR_0.TGFB, which the
//! 7300 rules never set. So this models the part, not one firmware:
//!
//! - TCNT counts P0 / TPSC from guest time and reads back live.
//! - Every TGR match sets its TSR flag, and so does overflow (TCFV);
//!   CCLR clears the counter on its chosen TGR.
//! - TSR flags cannot be set by software, and a 0 write clears only a flag
//!   the CPU has read as 1 (R01UH0403EJ0700 10.3.5, notes 1 and 2). A
//!   condition that recurs after that read sets the flag afresh and is
//!   not cleared by the write. Clearing every flag written as 0, which
//!   this model did until 25 Nov 2026, loses a flag set between a
//!   firmware's TSR read and its write-back. Under the hypervisor that
//!   window holds two traps, so how often it happens depends on host
//!   timing. The same race in the QEMU model was found to lose the
//!   IC-705's 250 us audio tick (FT8 phase jumps).
//! - Each interrupt is a level, flag AND enable. The 7300 work read
//!   GICD_ICFGR live and found 154, 159 and 161 configured level.
//!
//! The firmware's main use is the user-interface tick: channel 3 counting
//! P0 (32 MHz) undivided and free-running, TGIEA set, and the TGI3A ISR
//! (GIC 154) clearing TGFA and advancing TGRA_3 by 8000 - a 250 µs tick
//! that also polls the audio DMA streams. Channel 4's TGRA-D are timeouts
//! (the RSPI2 completion callback waits on TGI4D), channel 1 samples RTTY
//! bits (TGI1A), and both radios busy-wait on channel 0 flags they never
//! enable.
//!
//! Cost. icom-emu's first version re-armed a timer per event at 62.5 kHz
//! and made boot 12x slower. Here nothing is ticked: counts come from the
//! guest time each access carries, and `next_event_ns` asks to be woken
//! only for the next match that would raise an enabled, currently clear
//! interrupt. Polled flags (channel 0's timeouts) are computed when TSR
//! or TCNT is read, so a busy-wait costs a trap per poll and no wake-ups.
//!
//! Phase counting (TMDR MD = 4-7 on channels 1 and 2) stops the internal
//! clock and moves the counter only by `phase_step`: the IC-705's main dial
//! is MTU2 channel 1 in that mode, and counting it on P0 "tuned" the radio
//! by a different amount every boot.
//!
//! Register layout is Renesas' iodefine (struct st_mtu2): channel 2 at 0,
//! channels 3 and 4 byte-interleaved from 0x200, TSTR at 0x280 (CST3/CST4
//! are bits 6/7), channel 0 at 0x300, channel 1 at 0x380. TGRC_4 is 0x228;
//! icom-emu once had it at 0x224, which is TGRC_3. TGRE_0/TGRF_0
//! (0x320/0x322) compare like the others and set TSR2_0 (0x325): the
//! IC-9700 spaces its CPLD writes with TGRF_0 and polls TGFF.
//!
//! Not modelled (held as storage): external clocks and cascading (such a
//! channel is stopped), buffer and PWM modes beyond CCLR, synchronous
//! clearing, output pins, A/D triggers.

use crate::map;
use hv_core::mmio::{Ctx, Device, Io};

pub const SIZE: u32 = 0x400;

const TSTR: usize = 0x280;
const TIER2_0: usize = 0x324;
const TSR2_0: usize = 0x325;
/// TCFD (count direction up) and bit 6 read as 1 on the part.
const TSR_RESET: u8 = 0xc0;
/// TSR bits 0-5: TGFA-D, TCFV, TCFU; in a channel's flag word TGFE/TGFF
/// (TSR2_0 bits 0/1) follow at bits 8/9.
const TCFV: u16 = 0x10;
const TCFU: u16 = 0x20;
const TGFE: u16 = 0x100;

const NCH: usize = 5;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Class {
    Ch0,
    Ch1,
    Ch2,
    Ch34,
}

struct ChInfo {
    tcr: usize,
    tier: usize,
    tsr: usize,
    tcnt: usize,
    /// TGRA..D, then E and F (channel 0 only); 0 = absent.
    tgr: [usize; 6],
    cst: u8,
    class: Class,
}

const CH: [ChInfo; NCH] = [
    ChInfo { tcr: 0x300, tier: 0x304, tsr: 0x305, tcnt: 0x306, tgr: [0x308, 0x30a, 0x30c, 0x30e, 0x320, 0x322], cst: 1 << 0, class: Class::Ch0 },
    ChInfo { tcr: 0x380, tier: 0x384, tsr: 0x385, tcnt: 0x386, tgr: [0x388, 0x38a, 0, 0, 0, 0], cst: 1 << 1, class: Class::Ch1 },
    ChInfo { tcr: 0x000, tier: 0x004, tsr: 0x005, tcnt: 0x006, tgr: [0x008, 0x00a, 0, 0, 0, 0], cst: 1 << 2, class: Class::Ch2 },
    ChInfo { tcr: 0x200, tier: 0x208, tsr: 0x22c, tcnt: 0x210, tgr: [0x218, 0x21a, 0x224, 0x226, 0, 0], cst: 1 << 6, class: Class::Ch34 },
    ChInfo { tcr: 0x201, tier: 0x209, tsr: 0x22d, tcnt: 0x212, tgr: [0x21c, 0x21e, 0x228, 0x22a, 0, 0], cst: 1 << 7, class: Class::Ch34 },
];

/// Every interrupt line: (channel, flag bit, GIC ID). The INTC table gives
/// the MTU2 one contiguous block, 139 (TGI0A) to 163 (TCI4V), in this
/// order; every ID the 7300 work saw live (146, 154, 159-162) is where the
/// block puts it.
pub const IRQS: [(u8, u16, u32); 25] = {
    const B: u32 = map::MTU2_TGI0A_IRQ;
    [
        (0, 0x01, B), (0, 0x02, B + 1), (0, 0x04, B + 2), (0, 0x08, B + 3), (0, TCFV, B + 4), (0, TGFE, B + 5), (0, TGFE << 1, B + 6),
        (1, 0x01, B + 7), (1, 0x02, B + 8), (1, TCFV, B + 9), (1, TCFU, B + 10),
        (2, 0x01, B + 11), (2, 0x02, B + 12), (2, TCFV, B + 13), (2, TCFU, B + 14),
        (3, 0x01, B + 15), (3, 0x02, B + 16), (3, 0x04, B + 17), (3, 0x08, B + 18), (3, TCFV, B + 19),
        (4, 0x01, B + 20), (4, 0x02, B + 21), (4, 0x04, B + 22), (4, 0x08, B + 23), (4, TCFV, B + 24),
    ]
};

#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Chan {
    /// Guest time of the last rate or count change.
    origin_ns: u64,
    /// Counts already applied since `origin_ns`.
    consumed: u64,
    /// Counts per second; 0 = not counting.
    rate: u64,
    /// TCNT as of `origin_ns` + `consumed`.
    cnt: u16,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Mtu2 {
    /// Optional model work clocks (guest ns / reference work ns). Defaults
    /// to physical time. Independent per channel: polling timeouts need not
    /// be slowed with a periodic software-service interrupt.
    work_clock: [(u32, u32); NCH],
    p0_hz: u64,
    regs: [u8; SIZE as usize],
    ch: [Chan; NCH],
    /// Bit i: the level `IRQS[i]` was last driven to.
    irq_level: u32,
    /// An access changed flags or enables since the last `update`.
    dirty: bool,
    last_ns: u64,
    /// The next match `update` found, kept until something changes: a
    /// status poll asks for the next event after every access, and
    /// working it out walks every running channel. Valid while !dirty.
    next_match: Option<u64>,
    /// Per channel, the TSR flags last read as 1 that no new condition
    /// has set since: the only flags a 0 write may clear. `seen2`, TSR2_0's.
    seen: [u8; NCH],
    seen2: u8,
}

impl Mtu2 {
    /// Entering module standby initialises every register (manual Table
    /// 58.3, "Multi-function timer pulse unit 2 ... Module Standby:
    /// Initialized"): the counters stop and every request drops at the
    /// next `update`.
    pub fn standby_reset(&mut self) {
        let (p0_hz, irq_level, work_clock) = (self.p0_hz, self.irq_level, self.work_clock);
        *self = Mtu2::new(p0_hz as u32);
        self.irq_level = irq_level;
        self.work_clock = work_clock;
        self.dirty = true;
    }

    /// Select a work clock before starting a channel. `guest_ns` units of
    /// guest time represent `work_ns` units of its reference clock. Counter
    /// readback and IRQ deadlines use the same rational conversion, without
    /// rounding the peripheral frequency. Hardware-time users leave 1:1.
    pub fn set_work_clock(&mut self, channel: usize, guest_ns: u32, work_ns: u32) {
        assert!(guest_ns != 0 && work_ns != 0);
        assert_eq!(self.ch[channel].rate, 0, "configure a stopped timer");
        self.work_clock[channel] = if guest_ns == work_ns { (1, 1) } else { (guest_ns, work_ns) };
        self.dirty = true;
    }

    /// `set_work_clock` for a channel that may already be counting: what a
    /// host needs when its CPU clock changes mid-run (the PC emulator's
    /// speed menu), where the firmware started the timer long ago and
    /// `set_work_clock`'s stopped-timer rule cannot hold. TCNT and the
    /// flags are brought up to `now_ns` at the old ratio and count on from
    /// there at the new one, so the counter never jumps and the next
    /// compare falls where the new clock puts the remaining counts. The
    /// part of a count in progress at the switch is dropped, which no
    /// compare can see. Nothing changes if the ratio is the one in force.
    pub fn retime_work_clock(&mut self, now_ns: u64, channel: usize, guest_ns: u32, work_ns: u32) {
        assert!(guest_ns != 0 && work_ns != 0);
        let ratio = if guest_ns == work_ns { (1, 1) } else { (guest_ns, work_ns) };
        if self.work_clock[channel] == ratio {
            return;
        }
        self.sync(channel, now_ns);
        self.work_clock[channel] = ratio;
        self.ch[channel].origin_ns = now_ns;
        self.ch[channel].consumed = 0;
        self.dirty = true;
        self.last_ns = now_ns;
    }

    /// The configured guest/reference work-time ratio, including standby.
    pub fn work_clock(&self, channel: usize) -> (u32, u32) {
        self.work_clock[channel]
    }

    /// A register as a read gives it, without that read's effects, or None
    /// for TCNT and TSR: reading those syncs the channel and arms TSR's
    /// read-before-clear (hv's f9aleave hook reads only the rest).
    pub fn peek(&self, offset: u32, size: u8) -> Option<u32> {
        let (off, size) = (offset as usize, size as usize);
        if off + size > SIZE as usize
            || (0..NCH).any(|c| overlaps(off, size, CH[c].tsr, 1) || overlaps(off, size, CH[c].tcnt, 2))
            || overlaps(off, size, TSR2_0, 1) {
            return None;
        }
        Some((0..size).fold(0, |v, i| v | (self.regs[off + i] as u32) << (8 * i)))
    }

    /// `p0_hz`: P0φ, the count clock before TPSC (32 MHz on the IC-7300,
    /// `map::P0_HZ`).
    pub const fn new(p0_hz: u32) -> Mtu2 {
        let mut regs = [0u8; SIZE as usize];
        regs[TSR2_0] = TSR_RESET;
        let mut c = 0;
        while c < NCH {
            regs[CH[c].tsr] = TSR_RESET;
            c += 1;
        }
        // The manual's other non-zero initial values (table 11.3): every
        // TGR, TCDR, TDDR, TCBR and TADCOR/TADCOBR_4 H'FFFF, TRWER H'01,
        // TOER H'C0, TGCR H'80, TDER H'01. They were 0 here; the IC-9700's
        // census at the SD hook's hand-over (15 Dec 2026) reads every one
        // stock leaves unwritten at the manual's value. TRWER = 1 is what
        // lets software write channel 3 and 4's registers at all.
        const FFFF: [usize; 24] = [0x308, 0x30a, 0x30c, 0x30e, 0x320, 0x322, 0x388, 0x38a, 0x008, 0x00a,
                                   0x218, 0x21a, 0x224, 0x226, 0x21c, 0x21e, 0x228, 0x22a,
                                   0x244, 0x246, 0x248, 0x24a, 0x214, 0x216];
        let mut k = 0;
        while k < FFFF.len() {
            regs[FFFF[k]] = 0xff;
            regs[FFFF[k] + 1] = 0xff;
            k += 1;
        }
        regs[0x222] = 0xff;
        regs[0x223] = 0xff;
        regs[0x284] = 0x01;
        regs[0x20a] = 0xc0;
        regs[0x20d] = 0x80;
        regs[0x234] = 0x01;
        let z = Chan { origin_ns: 0, consumed: 0, rate: 0, cnt: 0 };
        Mtu2 { work_clock: [(1, 1); NCH], p0_hz: p0_hz as u64, regs, ch: [z; NCH], irq_level: 0, dirty: false, last_ns: 0, next_match: None, seen: [0; NCH], seen2: 0 }
    }

    fn reg16(&self, off: usize) -> u16 {
        u16::from_le_bytes([self.regs[off], self.regs[off + 1]])
    }

    fn prescale(ci: &ChInfo, tcr: u8) -> u64 {
        // The manual's TPSC tables. 0 = external clock or cascade, which is
        // not modelled: the channel is treated as stopped.
        const CH0: [u64; 8] = [1, 4, 16, 64, 0, 0, 0, 0];
        const CH1: [u64; 8] = [1, 4, 16, 64, 0, 0, 256, 0];
        const CH2: [u64; 8] = [1, 4, 16, 64, 0, 0, 0, 1024];
        const CH34: [u64; 8] = [1, 4, 16, 64, 256, 1024, 0, 0];
        let t = (tcr & 7) as usize;
        match ci.class {
            Class::Ch0 => CH0[t],
            Class::Ch1 => CH1[t],
            Class::Ch2 => CH2[t],
            Class::Ch34 => CH34[t],
        }
    }

    /// Index (0-3) of the TGR whose match clears TCNT.
    fn clear_source(ci: &ChInfo, tcr: u8) -> Option<usize> {
        if matches!(ci.class, Class::Ch1 | Class::Ch2) {
            return match (tcr >> 5) & 3 {
                1 => Some(0),
                2 => Some(1),
                _ => None, // none, or synchronous clear
            };
        }
        match tcr >> 5 {
            1 => Some(0),
            2 => Some(1),
            5 => Some(2),
            6 => Some(3),
            _ => None,
        }
    }

    fn phase_counting(&self, c: usize) -> bool {
        matches!(CH[c].class, Class::Ch1 | Class::Ch2) && self.regs[CH[c].tcr + 1] & 0xf >= 4
    }

    /// Advance a counter by `n` counts from `*cnt`, OR-ing the flags that
    /// fire into `*flags`. With a non-zero `stop`, stop at the first event
    /// setting a bit in it and return the counts taken to reach it
    /// (u64::MAX if none within two full cycles); otherwise take all `n`.
    fn step(&self, c: usize, cnt: &mut u16, flags: &mut u16, n: u64, stop: u16) -> u64 {
        let ci = &CH[c];
        let clr = Self::clear_source(ci, self.regs[ci.tcr]);
        let mut tgr = [0u16; 6];
        for (i, t) in tgr.iter_mut().enumerate() {
            if ci.tgr[i] != 0 {
                *t = self.reg16(ci.tgr[i]);
            }
        }
        let mut done = 0u64;
        let mut steady = false;
        // Where the first clear happened: from there on the counter repeats
        // 0..=TGR, so one full cycle after it every flag that can fire has.
        let mut first_clear: Option<u64> = None;
        let clear_cycle = clr.map(|k| tgr[k] as u64 + 1);
        while done < n {
            let at_clear = clr.is_some_and(|k| *cnt == tgr[k]);
            // Counts to the next event: the wrap, a TGR match, or (when
            // TCNT sits on the clearing TGR) the clear one count later.
            let mut best: u32 = 0x1_0000 - *cnt as u32;
            if at_clear {
                best = 1;
            }
            for i in 0..6 {
                if ci.tgr[i] == 0 {
                    continue;
                }
                let mut d = tgr[i].wrapping_sub(*cnt) as u32;
                if d == 0 {
                    d = 0x1_0000;
                }
                best = best.min(d);
            }
            if n - done < best as u64 {
                *cnt = cnt.wrapping_add((n - done) as u16);
                return n;
            }
            done += best as u64;
            let mut hit = 0u16;
            if at_clear && best == 1 {
                *cnt = 0;
                first_clear.get_or_insert(done);
            } else {
                *cnt = cnt.wrapping_add(best as u16);
                if *cnt == 0 {
                    hit |= TCFV;
                }
            }
            for i in 0..6 {
                if ci.tgr[i] != 0 && tgr[i] == *cnt {
                    hit |= if i < 4 { 1 << i } else { TGFE << (i - 4) };
                }
            }
            *flags |= hit;
            if hit & stop != 0 {
                return done;
            }
            // After a full wrap, or a full clear cycle after the first clear,
            // the counter is in its steady cycle and every flag that can fire
            // has fired, so skip whole cycles: a guest that leaves a channel
            // unread for minutes costs one pass. Waiting for a full wrap
            // alone was not enough: a channel cleared every few hundred
            // counts took thousands of passes per sync, and the IC-7300's
            // boot spent 120 us in each MTU2 access on the board.
            let cycled = matches!((first_clear, clear_cycle), (Some(c0), Some(cy)) if done - c0 >= cy);
            if !steady && (done >= 0x1_0000 || cycled) {
                steady = true;
                if stop != 0 {
                    return u64::MAX;
                }
                let cycle = match clr {
                    Some(k) if *cnt <= tgr[k] => tgr[k] as u64 + 1,
                    _ => 0x1_0000,
                };
                done = n - ((n - done) % cycle);
            }
        }
        done
    }

    fn counts_at(&self, c: usize, now: u64) -> u64 {
        let ch = &self.ch[c];
        let (guest_ns, work_ns) = self.work_clock[c];
        let counts = now.saturating_sub(ch.origin_ns) as u128 * ch.rate as u128;
        if guest_ns == work_ns {
            (counts / 1_000_000_000) as u64
        } else {
            (counts * work_ns as u128 / (1_000_000_000u128 * guest_ns as u128)) as u64
        }
    }

    /// Bring channel c's TCNT and flags up to `now`.
    fn sync(&mut self, c: usize, now: u64) {
        if self.ch[c].rate == 0 {
            self.ch[c].origin_ns = now;
            self.ch[c].consumed = 0;
        } else {
            let total = self.counts_at(c, now);
            if total > self.ch[c].consumed {
                let mut cnt = self.ch[c].cnt;
                let mut flags = 0;
                self.step(c, &mut cnt, &mut flags, total - self.ch[c].consumed, 0);
                self.ch[c].cnt = cnt;
                self.ch[c].consumed = total;
                self.regs[CH[c].tsr] |= flags as u8;
                self.seen[c] &= !(flags as u8);
                if c == 0 {
                    self.regs[TSR2_0] |= (flags >> 8) as u8;
                    self.seen2 &= !((flags >> 8) as u8);
                }
            }
        }
        let t = CH[c].tcnt;
        self.regs[t..t + 2].copy_from_slice(&self.ch[c].cnt.to_le_bytes());
    }

    /// Re-derive the counting rate after TSTR, TCR or TMDR changed (synced
    /// first).
    fn set_rate(&mut self, c: usize, now: u64) {
        let ci = &CH[c];
        let mut div = Self::prescale(ci, self.regs[ci.tcr]);
        if self.phase_counting(c) {
            div = 0;
        }
        let ch = &mut self.ch[c];
        ch.rate = if self.regs[TSTR] & ci.cst != 0 && div != 0 { self.p0_hz / div } else { 0 };
        ch.origin_ns = now;
        ch.consumed = 0;
    }

    /// Channel c's flags and enables as flag words (see TCFV/TGFE).
    fn flags(&self, c: usize) -> (u16, u16) {
        let ci = &CH[c];
        let mut f = self.regs[ci.tsr] as u16 & 0x3f;
        let mut e = self.regs[ci.tier] as u16 & 0x3f;
        if c == 0 {
            f |= (self.regs[TSR2_0] as u16 & 3) << 8;
            e |= (self.regs[TIER2_0] as u16 & 3) << 8;
        }
        (f, e)
    }

    /// The guest time at which channel c next raises an enabled flag that
    /// is clear now.
    fn next_match_ns(&self, c: usize) -> Option<u64> {
        let ch = &self.ch[c];
        let (f, e) = self.flags(c);
        let want = e & !f;
        if ch.rate == 0 || want == 0 {
            return None;
        }
        let mut cnt = ch.cnt;
        let mut flags = 0;
        let d = self.step(c, &mut cnt, &mut flags, u64::MAX, want);
        if d == u64::MAX {
            return None;
        }
        // The first nanosecond at which counts_at() reaches the match.
        let counts = (ch.consumed + d) as u128;
        let (guest_ns, work_ns) = self.work_clock[c];
        Some(ch.origin_ns + (counts * 1_000_000_000 * guest_ns as u128)
            .div_ceil(ch.rate as u128 * work_ns as u128) as u64)
    }

    /// Phase-counting input for channel 1 or 2: `steps` counts up (+) or
    /// down (-). Ignored unless the channel is started.
    pub fn phase_step(&mut self, ctx: &Ctx, ch: usize, steps: i32) {
        if !(1..=2).contains(&ch) || steps == 0 || self.regs[TSTR] & CH[ch].cst == 0 {
            return;
        }
        self.sync(ch, ctx.now_ns);
        let tsr = CH[ch].tsr;
        let next = self.ch[ch].cnt as i32 + steps;
        if next > 0xffff {
            self.regs[tsr] |= TCFV as u8;
            self.seen[ch] &= !(TCFV as u8);
        } else if next < 0 {
            self.regs[tsr] |= TCFU as u8;
            self.seen[ch] &= !(TCFU as u8);
        }
        // TCFD (bit 7) shows the last direction.
        self.regs[tsr] = (self.regs[tsr] & !0x80) | if steps > 0 { 0x80 } else { 0 };
        self.ch[ch].cnt = next as u16;
        let t = CH[ch].tcnt;
        self.regs[t..t + 2].copy_from_slice(&self.ch[ch].cnt.to_le_bytes());
        self.dirty = true;
        self.last_ns = ctx.now_ns;
    }
}

fn overlaps(off: usize, size: usize, reg: usize, rsize: usize) -> bool {
    off < reg + rsize && reg < off + size
}

impl Device for Mtu2 {
    fn name(&self) -> &'static str {
        "mtu2"
    }

    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        let (off, size) = (offset as usize, size as usize);
        if off + size > SIZE as usize {
            return 0;
        }
        // Only TCNT and TSR move with time, so only a read of one of them
        // syncs its channel: the busy-waits on TSR_0 run about a million
        // reads a guest second and should not pay for all five channels.
        for c in 0..NCH {
            let ci = &CH[c];
            let tsr = overlaps(off, size, ci.tsr, 1) || (c == 0 && overlaps(off, size, TSR2_0, 1));
            if !tsr && !overlaps(off, size, ci.tcnt, 2) {
                continue;
            }
            let before = self.flags(c).0;
            self.sync(c, ctx.now_ns);
            if self.flags(c).0 != before {
                // A lazily computed flag came up: its line must rise now
                // rather than at the (unscheduled) match time.
                self.dirty = true;
                self.last_ns = ctx.now_ns;
            }
        }
        let mut v = 0u32;
        for i in 0..size {
            v |= (self.regs[off + i] as u32) << (8 * i);
        }
        for c in 0..NCH {
            if overlaps(off, size, CH[c].tsr, 1) {
                self.seen[c] = self.regs[CH[c].tsr] & 0x3f;
            }
        }
        if overlaps(off, size, TSR2_0, 1) {
            self.seen2 = self.regs[TSR2_0] & 0x03;
        }
        v
    }

    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        let (off, size) = (offset as usize, size as usize);
        if off + size > SIZE as usize {
            return;
        }
        let now = ctx.now_ns;
        for c in 0..NCH {
            self.sync(c, now);
        }
        let old_tstr = self.regs[TSTR];
        let old_tsr2 = self.regs[TSR2_0];
        let mut old_tsr = [0u8; NCH];
        for (c, o) in old_tsr.iter_mut().enumerate() {
            *o = self.regs[CH[c].tsr];
        }
        for i in 0..size {
            self.regs[off + i] = (value >> (8 * i)) as u8;
        }
        if overlaps(off, size, TSR2_0, 1) {
            let clear = self.seen2 & !self.regs[TSR2_0] & 0x03;
            self.regs[TSR2_0] = (old_tsr2 & !clear) | TSR_RESET;
            self.seen2 &= !clear;
        }
        for c in 0..NCH {
            let ci = &CH[c];
            if overlaps(off, size, ci.tsr, 1) {
                // A 0 clears only a flag read as 1 since it was last set.
                let clear = self.seen[c] & !self.regs[ci.tsr] & 0x3f;
                self.regs[ci.tsr] = (old_tsr[c] & !clear) | TSR_RESET;
                self.seen[c] &= !clear;
            }
            if overlaps(off, size, ci.tcnt, 2) {
                self.ch[c].cnt = self.reg16(ci.tcnt);
                self.ch[c].origin_ns = now;
                self.ch[c].consumed = 0;
            }
            let tmdr = matches!(ci.class, Class::Ch1 | Class::Ch2) && overlaps(off, size, ci.tcr + 1, 1);
            let cst = overlaps(off, size, TSTR, 1) && (old_tstr ^ self.regs[TSTR]) & ci.cst != 0;
            if overlaps(off, size, ci.tcr, 1) || tmdr || cst {
                self.set_rate(c, now);
            }
        }
        // Any write can move a flag, an enable or the next match.
        self.dirty = true;
        self.last_ns = now;
    }

    fn update(&mut self, ctx: &Ctx, io: &mut Io) {
        // Nothing written, no flag seen to rise, no match due: the lines are
        // as they were. The IC-7300 polls TSR_0 about a million times a
        // second from 3 s on, and each poll used to pay for all of this.
        if !self.dirty && self.next_match.is_none_or(|t| ctx.now_ns < t) {
            return;
        }
        for c in 0..NCH {
            self.sync(c, ctx.now_ns);
        }
        for (i, &(c, bit, gic)) in IRQS.iter().enumerate() {
            let (f, e) = self.flags(c as usize);
            let level = f & e & bit != 0;
            // Only on a change: the GIC would ignore a repeated level, but
            // the call would cost more than the access that caused it.
            if (self.irq_level >> i) & 1 != level as u32 {
                self.irq_level ^= 1 << i;
                io.irq.set_level(gic, level);
            }
        }
        self.dirty = false;
        self.next_match = (0..NCH).filter_map(|c| self.next_match_ns(c)).min();
    }

    fn next_event_ns(&self) -> Option<u64> {
        if self.dirty { Some(self.last_ns) } else { self.next_match }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};

    fn at(ns: u64) -> Ctx {
        Ctx { now_ns: ns }
    }

    struct Rig {
        m: Mtu2,
        irqs: Irqs,
        ram: Ram,
    }

    impl Rig {
        fn new() -> Rig {
            Rig { m: Mtu2::new(map::P0_HZ), irqs: Irqs::default(), ram: Ram::new(0x2000_0000, 16) }
        }
        fn w(&mut self, ns: u64, off: u32, size: u8, v: u32) {
            self.m.write(&at(ns), off, size, v);
            self.run(ns);
        }
        fn r(&mut self, ns: u64, off: u32, size: u8) -> u32 {
            let v = self.m.read(&at(ns), off, size);
            self.run(ns);
            v
        }
        /// What the hypervisor's loop does: update when an access asked
        /// for it or a scheduled event has come.
        fn run(&mut self, ns: u64) {
            if self.m.next_event_ns().is_some_and(|t| t <= ns) {
                let mut io = Io { irq: &mut self.irqs, mem: &mut self.ram };
                self.m.update(&at(ns), &mut io);
            }
        }
    }

    const TCR_3: u32 = 0x200;
    const TIER_3: u32 = 0x208;
    const TCNT_3: u32 = 0x210;
    const TGRA_3: u32 = 0x218;
    const TSR_3: u32 = 0x22c;
    const TGI3A: u32 = 154;

    #[test]
    fn periodic_work_clock_keeps_counter_and_interrupt_deadlines_together() {
        for instruction_ns in [1u32, 2, 3, 4, 6, 7, 8, 12, 16, 24, 32, 64] {
            let mut r = Rig::new();
            let guest = instruction_ns.max(3);
            r.m.set_work_clock(3, guest, 3);
            r.w(0, TCR_3, 1, 0);
            r.w(0, TGRA_3, 2, 8000);
            r.w(0, TIER_3, 1, 1);
            r.w(0, 0x280, 1, 0x40);
            // Include a counter wrap and a non-integral clock ratio (7:3).
            for tick in 1..=10u64 {
                let counts = tick * 8000;
                let due = (tick * 250_000 * guest as u64).div_ceil(3);
                assert_eq!(r.m.next_event_ns(), Some(due));
                assert_eq!(r.r(due - 1, TCNT_3, 2), (counts - 1) as u16 as u32);
                assert_eq!(r.r(due - 1, TSR_3, 1) & 1, 0);
                r.run(due);
                assert!(r.irqs.high(TGI3A));
                assert_eq!(r.r(due, TCNT_3, 2), counts as u16 as u32);
                assert_eq!(r.r(due, TSR_3, 1) & 1, 1);
                r.w(due, TSR_3, 1, 0xfe);
                assert!(!r.irqs.high(TGI3A));
                r.w(due, TGRA_3, 2, (counts + 8000) as u16 as u32);
            }
        }
    }

    #[test]
    fn work_clock_is_per_channel_and_survives_module_standby() {
        let mut r = Rig::new();
        r.m.set_work_clock(3, 32, 3);
        r.m.standby_reset();
        r.run(0);
        r.w(0, TGRA_3, 2, 8000);
        r.w(0, TIER_3, 1, 1);
        r.w(0, 0x308, 2, 8000); // channel 0 retains the physical P0 clock
        r.w(0, 0x304, 1, 1);
        r.w(0, 0x280, 1, 0x41);
        assert_eq!(r.m.next_event_ns(), Some(250_000));
        assert_eq!(r.r(250_000, 0x305, 1) & 1, 1);
        assert_eq!(r.r(250_000, TSR_3, 1) & 1, 0);
        assert_eq!(r.r(250_000, TCNT_3, 2), 750);
        assert_eq!(r.m.work_clock(3), (32, 3));
    }

    /// The PC emulator's speed menu, mid-run: channel 3 already counting at
    /// the physical clock goes to 4:1 part-way to its compare and back.
    /// TCNT carries on from where it was, and each compare is due where
    /// the clock in force at the time puts the remaining counts.
    #[test]
    fn work_clock_retimes_a_running_channel_without_a_jump() {
        let mut r = Rig::new();
        r.w(0, TGRA_3, 2, 8000);
        r.w(0, TIER_3, 1, 1);
        r.w(0, 0x280, 1, 0x40);
        assert_eq!(r.m.next_event_ns(), Some(250_000));
        // 3,200 counts in at 32 MHz; the other 4,800 now take four times
        // as long: 150 us of counting becomes 600 us.
        r.m.retime_work_clock(100_000, 3, 32, 8);
        r.run(100_000);
        assert_eq!(r.r(100_000, TCNT_3, 2), 3200);
        assert_eq!(r.m.next_event_ns(), Some(700_000));
        assert_eq!(r.r(699_999, TCNT_3, 2), 7999);
        assert!(!r.irqs.high(TGI3A));
        r.run(700_000);
        assert!(r.irqs.high(TGI3A));
        assert_eq!(r.r(700_000, TCNT_3, 2), 8000);
        assert_eq!(r.r(700_000, TSR_3, 1) & 1, 1);
        r.w(700_000, TSR_3, 1, 0xfe);
        r.w(700_000, TGRA_3, 2, 16000);
        // The ratio already in force: nothing moves.
        r.m.retime_work_clock(800_000, 3, 32, 8);
        assert_eq!(r.m.next_event_ns(), Some(700_000 + 8000 * 125));
        // Back to the physical clock 1,000 counts later (125 us at 4:1).
        r.m.retime_work_clock(825_000, 3, 8, 8);
        r.run(825_000);
        assert_eq!(r.r(825_000, TCNT_3, 2), 9000);
        assert_eq!(r.m.work_clock(3), (1, 1));
        assert_eq!(r.m.next_event_ns(), Some(825_000 + 7000 * 125 / 4));
    }

    /// A channel cleared every 100 counts (CCLR on TGRA) and left unread
    /// for ten seconds: TCNT is where the cycle puts it, a TGR beyond the
    /// clear never matches, and one inside it is next due within a cycle.
    #[test]
    fn short_clear_cycle_left_unread() {
        const TGRB_3: u32 = 0x21a;
        let mut r = Rig::new();
        r.w(0, TCR_3, 1, 0x20);
        r.w(0, TGRA_3, 2, 99);
        r.w(0, TGRB_3, 2, 200);
        r.w(0, TIER_3, 1, 0x02);
        r.w(0, 0x280, 1, 0x40);
        assert_eq!(r.m.next_event_ns(), None, "TGRB_3 lies beyond the clear");
        let t = 10_000_000_000u64;
        assert_eq!(r.r(t, TCNT_3, 2) as u64, t * 32 / 1000 % 100);
        assert_eq!(r.r(t, TSR_3, 1) & 0x03, 0x01, "TGFA from the clears, never TGFB");
        r.w(t, TGRB_3, 2, 50);
        let due = r.m.next_event_ns().expect("TGRB_3 inside the cycle");
        assert!(due > t && due <= t + 100 * 1000 / 32 + 1, "{due}");
    }

    /// The ISR's read-modify-write (TSR &= ~TGFA) with a match landing
    /// between its read and its write: the flag that came after the read
    /// must survive the write of 0, or its interrupt is lost until the
    /// next match (the QEMU model's FT8 phase jumps, 25 Nov 2026). And a 0
    /// written without a read of 1 clears nothing (R01UH0403EJ0700 10.3.5).
    #[test]
    fn a_flag_set_after_the_read_survives_the_write_back() {
        const TGRB_3: u32 = 0x21a;
        let mut r = Rig::new();
        r.w(0, TCR_3, 1, 0);
        r.w(0, TGRA_3, 2, 8000); // 250 us
        r.w(0, TGRB_3, 2, 8010); // 312.5 ns later
        r.w(0, TIER_3, 1, 0x03);
        r.w(0, 0x280, 1, 0x40);
        let t = 250_100; // TGFA up, TGFB not yet
        let tsr = r.r(t, TSR_3, 1);
        assert_eq!(tsr & 0x03, 0x01, "read sees TGFA only");
        // The write-back comes after TGRB's match: TGFB set since the read.
        r.w(t + 1_000, TSR_3, 1, tsr & !1);
        let after = r.r(t + 1_000, TSR_3, 1);
        assert_eq!(after & 0x01, 0, "TGFA, read as 1, is cleared");
        assert_eq!(after & 0x02, 0x02, "TGFB, set after the read, survives");
        // A blind 0 write after a read that saw TGFB clears it; one with
        // no read in between does not clear a flag set again since.
        r.w(t + 2_000, TSR_3, 1, 0xc0);
        assert_eq!(r.r(t + 2_000, TSR_3, 1) & 0x02, 0, "TGFB read as 1, then 0 written: cleared");
    }

    #[test]
    fn ch3_ui_tick_every_250us() {
        // The IC-7300's tick: TCR_3 = 0 (P0/1), TGRA_3 = 8000, TGIEA, CST3.
        let mut r = Rig::new();
        r.w(0, TCR_3, 1, 0);
        r.w(0, TGRA_3, 2, 8000);
        r.w(0, TIER_3, 1, 0x01);
        r.w(0, 0x280, 1, 0x40);
        assert_eq!(r.m.next_event_ns(), Some(250_000));
        r.run(249_999);
        assert!(!r.irqs.high(TGI3A));
        let mut tgra = 8000u16;
        for tick in 1..=20u64 {
            let t = tick * 250_000;
            assert_eq!(r.m.next_event_ns(), Some(t), "tick {tick}");
            r.run(t);
            assert!(r.irqs.high(TGI3A), "tick {tick}");
            // The ISR, a little later: TSR_3 &= ~TGFA, TGRA_3 += 8000.
            let isr = t + 3_000;
            let tsr = r.r(isr, TSR_3, 1);
            assert_eq!(tsr & 1, 1);
            r.w(isr, TSR_3, 1, tsr & !1);
            tgra = tgra.wrapping_add(8000);
            r.w(isr, TGRA_3, 2, tgra as u32);
            assert!(!r.irqs.high(TGI3A), "tick {tick}: cleared by the ISR");
        }
        // TCNT wrapped (20 x 8000 > 65536) and kept counting.
        assert_eq!(r.r(5_100_000, TCNT_3, 2), (5_100_000u64 * 32 / 1000 % 65536) as u32);
        assert_eq!(r.r(5_100_000, TSR_3, 1) & 0x10, 0x10, "TCFV set by the wraps, not enabled");
        assert!(!r.irqs.levels.contains_key(&158), "TCI3V never raised");
    }

    #[test]
    fn late_isr_still_sees_one_level_not_a_storm() {
        // A guest that is late to its ISR sees the line held, not pulsed.
        let mut r = Rig::new();
        r.w(0, TGRA_3, 2, 8000);
        r.w(0, TIER_3, 1, 1);
        r.w(0, 0x280, 1, 0x40);
        r.run(1_000_000);
        assert!(r.irqs.high(TGI3A));
        assert_eq!(r.m.next_event_ns(), None, "nothing more to wake for while TGFA is set");
    }

    #[test]
    fn ch0_polled_flags_without_interrupts() {
        // Channel 0 at P0/64 with TGRB_0 as a deadline the firmware polls.
        let mut r = Rig::new();
        r.w(0, 0x300, 1, 3); // TCR_0: TPSC = /64 -> 500 kHz
        r.w(0, 0x30a, 2, 500); // TGRB_0: 1 ms
        r.w(0, 0x280, 1, 1);
        assert_eq!(r.m.next_event_ns(), None, "polled only: no wake-ups");
        assert_eq!(r.r(999_000, 0x305, 1) & 2, 0);
        assert_eq!(r.r(1_000_000, 0x305, 1) & 2, 2, "TGFB at the match");
        assert_eq!(r.r(1_000_000, 0x306, 2), 500);
        // TGRF_0 (the IC-9700's CPLD spacing) sets TSR2_0.TGFF.
        r.w(1_000_000, 0x322, 2, 600);
        assert_eq!(r.r(1_199_000, 0x325, 1) & 2, 0);
        assert_eq!(r.r(1_200_000, 0x325, 1) & 2, 2);
        r.w(1_200_000, 0x325, 1, 0xfd);
        assert_eq!(r.r(1_200_000, 0x325, 1), 0xc0);
    }

    #[test]
    fn cclr_clears_on_its_tgr_and_tgi4_lines_map() {
        // Channel 4, TPSC /1, CCLR = TGRA (TCR bits 7:5 = 001): a period.
        let mut r = Rig::new();
        r.w(0, 0x201, 1, 0x20);
        r.w(0, 0x21c, 2, 3199); // TGRA_4: period 3200 counts = 100 us
        r.w(0, 0x22a, 2, 1600); // TGRD_4: half way
        r.w(0, 0x209, 1, 0x09); // TGIEA | TGIED
        r.w(0, 0x280, 1, 0x80);
        assert_eq!(r.m.next_event_ns(), Some(50_000));
        r.run(50_000);
        assert!(r.irqs.high(162) && !r.irqs.high(159), "TGI4D first");
        r.run(r.m.next_event_ns().unwrap());
        assert!(r.irqs.high(159), "then TGI4A");
        assert_eq!(r.r(110_000, 0x212, 2), 320, "cleared at TGRA_4 and counting again");
    }

    #[test]
    fn phase_counting_moves_only_by_steps() {
        // Channel 1, TMDR MD = 4: the IC-705's dial.
        let mut r = Rig::new();
        r.w(0, 0x381, 1, 4);
        r.w(0, 0x280, 1, 2);
        assert_eq!(r.r(10_000_000, 0x386, 2), 0, "P0 does not move it");
        r.m.phase_step(&at(10_000_000), 1, 3);
        assert_eq!(r.r(10_000_000, 0x386, 2), 3);
        r.m.phase_step(&at(10_000_000), 1, -5);
        assert_eq!(r.r(10_000_000, 0x386, 2), 0xfffe);
        let tsr = r.r(10_000_000, 0x385, 1);
        assert_eq!(tsr & 0xa0, 0x20, "TCFU set, TCFD shows down");
    }

    #[test]
    fn stopped_channel_holds_its_count() {
        let mut r = Rig::new();
        r.w(0, 0x280, 1, 0x40);
        assert_eq!(r.r(1_000, TCNT_3, 2), 32);
        r.w(1_000, 0x280, 1, 0);
        assert_eq!(r.r(1_000_000, TCNT_3, 2), 32);
        r.w(1_000_000, TCNT_3, 2, 100);
        r.w(1_000_000, 0x280, 1, 0x40);
        assert_eq!(r.r(1_001_000, TCNT_3, 2), 132);
    }
}

