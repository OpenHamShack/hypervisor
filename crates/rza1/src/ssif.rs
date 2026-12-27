//! SSIF0-5, the serial sound interfaces: the CPU's end of an I2S link, one
//! 0x800 page per channel from `map::SSIF0_BASE`.
//!
//! Ported from icom-emu hw/rza1/ssif.c. The IC-7300 uses SSIF0 (DSP
//! receive audio in, modulation audio out) and SSIF1 (receive audio for
//! the recorder): I2S, two 32-bit slots a frame, 24-bit data left-
//! justified, 96 kHz frames clocked by the FPGA. Every word moves by DMA
//! (DMAC ch3 SSIF0 RX, ch4 SSIF0 TX, ch5 SSIF1 RX, ping-pong buffers of 72
//! frames) and the firmware polls the DMAC from its 250 us tick; it never
//! enables an SSIF interrupt, so none is modelled.
//!
//! **Rate.** The far end clocks the link, so the words a channel can move
//! are a function of time: frame k of a direction is due `k / frame_hz`
//! after that direction was enabled (SSICR.TEN or REN), with 2 (CHNL + 1)
//! words a frame. Receive has as many words ready as frames have passed;
//! transmit takes words up to its 8-word FIFO ahead of the frames sent.
//! `dma_rx_request` / `dma_tx_request` say whether a word may move now,
//! and `rx_ready_at` / `tx_ready_at` when `n` more may, so the DMAC can be
//! woken once per buffer rather than 192,000 times a second. That is the
//! whole of "consuming samples at the right rate": nothing is played, and
//! a DMAC that falls behind is never flagged (no overflow or underflow
//! interrupts), because the hypervisor's DMAC catches up in bursts by design.
//! At a new SETEN, however, TX clocks lost during a DMA gap are discarded:
//! hardware repeats stale data on underflow, it cannot accumulate FIFO room.
//! IC-9700 DX_IF additionally models the overflowing RX FIFO at SETEN.
//!
//! **Words.** Each SSIFRDR read is one word from the far end
//! (`SsifPeer::rx_word`) and each SSIFTDR write one word to it
//! (`tx_word`), with the channel and the slot in its frame (0 = L, 1 = R;
//! up to 7 with SSICR.CHNL). Enabling a direction restarts its slot count
//! at L. Without a peer, receive reads silence and transmit goes nowhere.
//! The DMAC reaches the data registers as ordinary MMIO; with a peer, map
//! `SsifPort { ssif, peer }`: the same model, lending the peer to each
//! access, so the board decides how long the peer lives. A DMA burst of
//! data-register accesses (`Device::read_many`/`write_many`) reaches the
//! peer as one `rx_block`/`tx_block`: the IC-7300's link moves 576,000
//! words a second, and a call through two trait objects per word was a
//! measurable part of what the streams cost the hypervisor.
//!
//! **Status.** SSISR reads IIRQ and IDST (idle) while neither direction
//! is enabled: the IC-7300's stop path waits for them. SSIFSR gives the
//! FIFO levels this timing implies (RDC/RDF, TDC/TDE). Error flags are
//! write-zero-to-clear; DX_IF latches RX overflow at a DMA start, and TX
//! underflow is visible after a DMA gap. Word counters follow serial time.
//! Continuous DMA still uses lazy bursts, rather than FIFO-sized deadlines.
//!
//! **DMA request codes:** `map::dmars(SSIF0_DMA_MID, n, RID)`: 0xe1 SSIF0
//! TX, 0xe2 SSIF0 RX, 0xe6 SSIF1 RX on the IC-7300.
//!
//! The IC-7300 bring-up also counts word-select edges on a GPIO pin (P2_9
//! and P3_5); that clock is the GPIO model's, not this one's.

use crate::map;
use hv_core::mmio::{Ctx, Device, RegFile};

/// The far end of the links.
pub trait SsifPeer {
    /// First word taken from a free-running, possibly overrunning RX FIFO.
    fn rx_start(&mut self, _ch: usize, _phase: u32) {}
    /// An SSICR write requests TEN. The peer may discard every outgoing
    /// word while retaining controller timing/FIFO/DMA completion.
    fn tx_enable(&mut self, _ch: usize, _restarting: bool) {}
    /// The next receive word for `ch`, slot `slot` (0 = L, 1 = R, ...).
    fn rx_word(&mut self, ch: usize, slot: u32) -> u32;
    /// A transmitted word.
    fn tx_word(&mut self, ch: usize, slot: u32, word: u32);
    /// `out.len()` receive words in a row for `ch`, the first in slot
    /// `slot` of frames of `slots` words: the same words as that many
    /// `rx_word`s, which is what it is unless the peer does better.
    fn rx_block(&mut self, ch: usize, slot: u32, slots: u32, out: &mut [u32]) {
        let mut k = slot;
        for w in out {
            *w = self.rx_word(ch, k);
            k = if k + 1 >= slots { 0 } else { k + 1 };
        }
    }
    /// `words.len()` transmitted words in a row, likewise.
    fn tx_block(&mut self, ch: usize, slot: u32, slots: u32, words: &[u32]) {
        let mut k = slot;
        for &w in words {
            self.tx_word(ch, k, w);
            k = if k + 1 >= slots { 0 } else { k + 1 };
        }
    }
}

/// Silence in, nothing out.
pub struct NoPeer;

impl SsifPeer for NoPeer {
    fn rx_word(&mut self, _: usize, _: u32) -> u32 {
        0
    }
    fn tx_word(&mut self, _: usize, _: u32, _: u32) {}
}

pub const CHANNELS: usize = map::SSIF_COUNT as usize;
pub const FIFO_WORDS: u64 = 8;

const SSICR: u32 = 0x00;
const SSISR: u32 = 0x04;
const SSIFCR: u32 = 0x10;
/// SSIFCR RIE / TIE: the receive-full / transmit-empty request, which is
/// also the DMA request; without it the DMAC sees nothing.
const SSIFCR_RIE: u32 = 1 << 2;
const SSIFCR_TIE: u32 = 1 << 3;
/// STBCR11 (CPG +0x440): SSIF channel n's module stop is bit 5 - n
/// (E1.50's audio set-up, 0x200e5a50, clears 0x37: SSIF0, 1, 3, 4 and 5,
/// the five it runs, leaving SSIF2's bit 3 set).
pub const STBCR11: u32 = 0x440;
const SSIFSR: u32 = 0x14;
const SSIFTDR: u32 = 0x18;
const SSIFRDR: u32 = 0x1c;
/// Registers held per channel; the rest of each page reads 0.
const PAGE_REGS: usize = 0x40;

pub const SSICR_REN: u32 = 1 << 0;
pub const SSICR_TEN: u32 = 1 << 1;
pub const SSISR_IDST: u32 = 1 << 0;
pub const SSISR_IIRQ: u32 = 1 << 25;
const SSISR_TUIRQ: u32 = 1 << 29;
const SSISR_ROIRQ: u32 = 1 << 26;
const SSISR_ERRORS: u32 = 0x3c00_0000;
const SSIFSR_RDF: u32 = 1 << 0;
const SSIFSR_TDE: u32 = 1 << 16;

struct FifoPhase {
    seed: u32,
    forced: Option<u8>,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Chan {
    regs: RegFile<PAGE_REGS>,
    tx_start: u64,
    rx_start: u64,
    tx_given: u64,
    /// Serial clocks filled by hardware repeating stale data during a DMA gap.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    tx_lost: u64,
    rx_taken: u64,
    // Board-specific free-running FIFO phase; binding preserves snapshot ABI.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    fifo_phase: Option<FifoPhase>,
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    errors: u32,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Ssif {
    frame_hz: u64,
    ch: [Chan; CHANNELS],
    /// STBCR11 as last written: a stopped channel's clock is off and it
    /// requests no DMA.
    stbcr11: u8,
    /// RIE/TIE and the module clock gate DMA requests (SocParams).
    pub strict: bool,
}

impl Ssif {
    /// A register's value as a guest read would give it, without the read's
    /// side effects (hv's f9aleave hook: one snapshot must not disturb the run).
    /// SSICR as written; SSISR as its latched error bits plus the idle
    /// bits, without latching a new overflow/underflow the way a read does
    /// (the slot-count fields are left 0). Data registers refused.
    pub fn peek(&self, offset: u32) -> Option<u32> {
        let n = (offset / map::SSIF_STRIDE) as usize;
        let off = offset % map::SSIF_STRIDE;
        if n >= CHANNELS { return None; }
        match off {
            SSICR => Some(self.cr(n)),
            SSISR if self.cr(n) & (SSICR_TEN | SSICR_REN) == 0 => Some(SSISR_IIRQ | SSISR_IDST),
            SSISR => Some(self.ch[n].errors),
            SSIFCR => Some(self.ch[n].regs.get(SSIFCR, 4)),
            _ => None,
        }
    }

    /// `frame_hz`: the link's frame (word-select) rate, set by whatever
    /// clocks it: 96 kHz on the IC-7300.
    pub fn new(frame_hz: u32) -> Ssif {
        let ch = core::array::from_fn(|_| Chan { regs: RegFile::new(), tx_start: 0, rx_start: 0, tx_given: 0, tx_lost: 0, rx_taken: 0, fifo_phase: None, errors: 0 });
        Ssif { frame_hz: frame_hz as u64, ch, stbcr11: 0, strict: true }
    }

    /// Opt into a four-word RX FIFO group (IC-9700 DX_IF). The seed
    /// models an unknown serializer/FIFO origin. Force 0..3 for regressions.
    /// Guest time still determines elapsed FIFO phase between starts.
    pub fn set_rx_fifo_phase(&mut self, ch: usize, seed: u32, forced: Option<u8>) {
        assert!(forced.is_none_or(|p| p < 4));
        self.ch[ch].fifo_phase = Some(FifoPhase { seed, forced });
    }

    /// Hardware repeats the last datum on underflow; it cannot bank old
    /// empty FIFO slots as credit for a newly enabled DMA channel. Preserve
    /// actual FIFO occupancy and word order; only discard elapsed empty clocks.
    pub fn tx_dma_start(&mut self, ch: usize, now_ns: u64) {
        let due = self.due(ch, self.ch[ch].tx_start, now_ns);
        let c = &mut self.ch[ch];
        if due > c.tx_given + c.tx_lost {
            c.errors |= SSISR_TUIRQ;
            c.tx_lost = due - c.tx_given;
        }
    }

    fn tx_due(&self, ch: usize, now_ns: u64) -> u64 {
        self.due(ch, self.ch[ch].tx_start, now_ns).saturating_sub(self.ch[ch].tx_lost)
    }

    /// DMA starts from the words still in the FIFO, never all the words
    /// lost while REN was on without DMA. Active streams retain lazy bursts.
    pub fn rx_dma_start(&mut self, ch: usize, now_ns: u64, peer: &mut dyn SsifPeer) {
        if self.ch[ch].fifo_phase.is_none() { return; }
        let due = self.due(ch, self.ch[ch].rx_start, now_ns);
        let c = &mut self.ch[ch];
        if due.saturating_sub(c.rx_taken) > FIFO_WORDS { c.errors |= SSISR_ROIRQ; }
        c.rx_taken = c.rx_taken.max(due.saturating_sub(FIFO_WORDS));
        let f = c.fifo_phase.as_mut().unwrap();
        f.seed = f.seed.wrapping_mul(1664525).wrapping_add(1013904223);
        let phase = f.forced.map(u32::from).unwrap_or(((c.rx_taken + u64::from(f.seed >> 16)) & 3) as u32);
        peer.rx_start(ch, phase);
    }

    /// Lend `peer` to the SSIF for one access.
    pub fn port<'a>(&'a mut self, peer: &'a mut dyn SsifPeer) -> SsifPort<'a> {
        SsifPort { ssif: self, peer }
    }

    fn cr(&self, ch: usize) -> u32 {
        self.ch[ch].regs.get(SSICR, 4)
    }

    /// The CPG's STBCR11 changed (the SoC calls this on every write).
    pub fn set_module_stops(&mut self, stbcr11: u8) {
        self.stbcr11 = stbcr11;
    }

    fn running(&self, ch: usize) -> bool {
        ch < 6 && self.stbcr11 & (1 << (5 - ch)) == 0
    }

    /// Receive DMA requests: REN, SSIFCR.RIE and the module's clock, as on
    /// silicon; before 2 December REN alone sufficed here.
    fn rx_dma(&self, ch: usize) -> bool {
        self.cr(ch) & SSICR_REN != 0 && (!self.strict || self.ch[ch].regs.get(SSIFCR, 4) & SSIFCR_RIE != 0 && self.running(ch))
    }

    /// Transmit DMA requests: TEN, SSIFCR.TIE and the module's clock.
    fn tx_dma(&self, ch: usize) -> bool {
        self.cr(ch) & SSICR_TEN != 0 && (!self.strict || self.ch[ch].regs.get(SSIFCR, 4) & SSIFCR_TIE != 0 && self.running(ch))
    }

    /// Words per frame: 2 (SSICR.CHNL + 1).
    fn slots(&self, ch: usize) -> u64 {
        2 * (((self.cr(ch) >> 22) & 3) as u64 + 1)
    }

    fn words_per_s(&self, ch: usize) -> u64 {
        self.frame_hz * self.slots(ch)
    }

    /// Words due by `now` since `start`. Whole seconds and the rest
    /// apart, in u64: the 128-bit division this was is a library call on
    /// the board, and the DMA glue asks several times a pass.
    fn due(&self, ch: usize, start: u64, now: u64) -> u64 {
        let d = now.saturating_sub(start);
        let r = self.words_per_s(ch);
        d / 1_000_000_000 * r + d % 1_000_000_000 * r / 1_000_000_000
    }

    /// When word count `n` falls due.
    fn due_at(&self, ch: usize, start: u64, n: u64) -> u64 {
        let r = self.words_per_s(ch).max(1);
        start + n / r * 1_000_000_000 + (n % r * 1_000_000_000).div_ceil(r)
    }

    fn rx_avail(&self, ch: usize, now: u64) -> u64 {
        let c = &self.ch[ch];
        self.due(ch, c.rx_start, now).saturating_sub(c.rx_taken)
    }

    fn tx_level(&self, ch: usize, now: u64) -> u64 {
        let c = &self.ch[ch];
        c.tx_given.saturating_sub(self.tx_due(ch, now))
    }

    /// A receive word is waiting on channel `ch`.
    pub fn dma_rx_request(&self, ch: usize, now_ns: u64) -> bool {
        self.rx_dma(ch) && self.rx_avail(ch, now_ns) > 0
    }

    /// The transmit FIFO of channel `ch` has room.
    pub fn dma_tx_request(&self, ch: usize, now_ns: u64) -> bool {
        self.tx_dma(ch) && self.tx_level(ch, now_ns) < FIFO_WORDS
    }

    /// How many receive words are waiting on channel `ch` (0 while off):
    /// the DMAC takes them in one request rather than one request a word.
    pub fn dma_rx_words(&self, ch: usize, now_ns: u64) -> u64 {
        if self.rx_dma(ch) { self.rx_avail(ch, now_ns) } else { 0 }
    }

    /// How many transmit words channel `ch` can take now: the FIFO's room
    /// plus every frame the link has sent since the DMAC last caught up.
    /// The DMAC catches up in bursts by design (a whole register set when
    /// it falls due), so the words the link would have taken while it
    /// waited count as room, rather than the FIFO's 8 and an underrun.
    pub fn dma_tx_words(&self, ch: usize, now_ns: u64) -> u64 {
        if !self.tx_dma(ch) {
            return 0;
        }
        let c = &self.ch[ch];
        (self.tx_due(ch, now_ns) + FIFO_WORDS).saturating_sub(c.tx_given)
    }

    /// When `n` more receive words will have arrived; None while off.
    pub fn rx_ready_at(&self, ch: usize, n: u64) -> Option<u64> {
        let c = &self.ch[ch];
        self.rx_dma(ch).then(|| self.due_at(ch, c.rx_start, c.rx_taken + n))
    }

    /// When the FIFO will have taken `n` more transmit words; None while off.
    pub fn tx_ready_at(&self, ch: usize, n: u64) -> Option<u64> {
        let c = &self.ch[ch];
        self.tx_dma(ch).then(|| self.due_at(ch, c.tx_start, (c.tx_given + c.tx_lost + n).saturating_sub(FIFO_WORDS)))
    }

    fn mmio_read(&mut self, ctx: &Ctx, offset: u32, size: u8, p: &mut dyn SsifPeer) -> u32 {
        let n = (offset / map::SSIF_STRIDE) as usize;
        let off = offset % map::SSIF_STRIDE;
        if n >= CHANNELS {
            return 0;
        }
        match off {
            SSIFRDR => {
                let slot = (self.ch[n].rx_taken % self.slots(n)) as u32;
                self.ch[n].rx_taken += 1;
                p.rx_word(n, slot)
            }
            SSISR => {
                if self.cr(n) & (SSICR_TEN | SSICR_REN) == 0 {
                    SSISR_IIRQ | SSISR_IDST
                } else {
                    let due_rx = self.due(n, self.ch[n].rx_start, ctx.now_ns);
                    let due_tx = self.due(n, self.ch[n].tx_start, ctx.now_ns);
                    if self.ch[n].fifo_phase.is_some() && self.cr(n) & SSICR_REN != 0
                        && self.rx_avail(n, ctx.now_ns) > FIFO_WORDS {
                        self.ch[n].errors |= SSISR_ROIRQ;
                    }
                    if self.cr(n) & SSICR_TEN != 0 && self.tx_due(n, ctx.now_ns) > self.ch[n].tx_given {
                        self.ch[n].errors |= SSISR_TUIRQ;
                    }
                    self.ch[n].errors | (((due_tx % self.slots(n)) as u32) << 4)
                        | (((due_rx % self.slots(n)) as u32) << 1)
                }
            }
            SSIFSR => {
                let rdc = self.rx_avail(n, ctx.now_ns).min(FIFO_WORDS) as u32;
                let tdc = self.tx_level(n, ctx.now_ns).min(FIFO_WORDS) as u32;
                let mut v = rdc << 8 | tdc << 24;
                if rdc > 0 {
                    v |= SSIFSR_RDF;
                }
                if (tdc as u64) < FIFO_WORDS {
                    v |= SSIFSR_TDE;
                }
                v
            }
            o if (o as usize) < PAGE_REGS => self.ch[n].regs.get(o, size),
            _ => 0,
        }
    }

    fn mmio_write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32, p: &mut dyn SsifPeer) {
        let n = (offset / map::SSIF_STRIDE) as usize;
        let off = offset % map::SSIF_STRIDE;
        if n >= CHANNELS {
            return;
        }
        match off {
            SSIFTDR => {
                let slot = (self.ch[n].tx_given % self.slots(n)) as u32;
                self.ch[n].tx_given += 1;
                p.tx_word(n, slot, value);
            }
            SSISR => self.ch[n].errors &= value | !SSISR_ERRORS,
            SSIFCR => {
                self.ch[n].regs.set(SSIFCR, size, value);
                if value & 1 != 0 {
                    self.ch[n].rx_taken = self.due(n, self.ch[n].rx_start, ctx.now_ns);
                }
                if value & 2 != 0 {
                    self.ch[n].tx_start = ctx.now_ns;
                    self.ch[n].tx_given = 0;
                    self.ch[n].tx_lost = 0;
                }
            }
            SSICR => {
                let old = self.cr(n);
                self.ch[n].regs.set(SSICR, size, value);
                let new = self.cr(n);
                if new & SSICR_TEN != 0 { p.tx_enable(n, old & SSICR_TEN == 0); }
                let c = &mut self.ch[n];
                // An enabled direction starts again at L, now.
                if new & SSICR_TEN != 0 && old & SSICR_TEN == 0 {
                    c.tx_start = ctx.now_ns;
                    c.tx_given = 0;
                    c.tx_lost = 0;
                }
                if new & SSICR_REN != 0 && old & SSICR_REN == 0 {
                    c.rx_start = ctx.now_ns;
                    c.rx_taken = 0;
                }
            }
            o if (o as usize) < PAGE_REGS => self.ch[n].regs.set(o, size, value),
            _ => {}
        }
    }
}

impl Ssif {
    /// A DMA burst on SSIFRDR: `out.len()` reads as one block from the peer.
    fn rdr_many(&mut self, n: usize, out: &mut [u32], p: &mut dyn SsifPeer) {
        let slots = self.slots(n);
        let slot = (self.ch[n].rx_taken % slots) as u32;
        self.ch[n].rx_taken += out.len() as u64;
        p.rx_block(n, slot, slots as u32, out);
    }

    /// A DMA burst on SSIFTDR.
    fn tdr_many(&mut self, n: usize, vals: &[u32], p: &mut dyn SsifPeer) {
        let slots = self.slots(n);
        let slot = (self.ch[n].tx_given % slots) as u32;
        self.ch[n].tx_given += vals.len() as u64;
        p.tx_block(n, slot, slots as u32, vals);
    }

    fn many_read(&mut self, ctx: &Ctx, offset: u32, size: u8, out: &mut [u32], p: &mut dyn SsifPeer) {
        let n = (offset / map::SSIF_STRIDE) as usize;
        if n < CHANNELS && offset % map::SSIF_STRIDE == SSIFRDR {
            self.rdr_many(n, out, p);
        } else {
            for v in out {
                *v = self.mmio_read(ctx, offset, size, p);
            }
        }
    }

    fn many_write(&mut self, ctx: &Ctx, offset: u32, size: u8, vals: &[u32], p: &mut dyn SsifPeer) {
        let n = (offset / map::SSIF_STRIDE) as usize;
        if n < CHANNELS && offset % map::SSIF_STRIDE == SSIFTDR {
            self.tdr_many(n, vals, p);
        } else {
            for &v in vals {
                self.mmio_write(ctx, offset, size, v, p);
            }
        }
    }
}

impl Device for Ssif {
    fn name(&self) -> &'static str {
        "ssif"
    }
    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        self.mmio_read(ctx, offset, size, &mut NoPeer)
    }
    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        self.mmio_write(ctx, offset, size, value, &mut NoPeer)
    }
    fn read_many(&mut self, ctx: &Ctx, offset: u32, size: u8, out: &mut [u32]) {
        self.many_read(ctx, offset, size, out, &mut NoPeer)
    }
    fn write_many(&mut self, ctx: &Ctx, offset: u32, size: u8, vals: &[u32]) {
        self.many_write(ctx, offset, size, vals, &mut NoPeer)
    }
}

/// The SSIF with its far end attached, as the bus maps it.
pub struct SsifPort<'a> {
    pub ssif: &'a mut Ssif,
    pub peer: &'a mut dyn SsifPeer,
}

impl Device for SsifPort<'_> {
    fn name(&self) -> &'static str {
        "ssif"
    }
    fn read(&mut self, ctx: &Ctx, offset: u32, size: u8) -> u32 {
        self.ssif.mmio_read(ctx, offset, size, self.peer)
    }
    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        self.ssif.mmio_write(ctx, offset, size, value, self.peer)
    }
    fn read_many(&mut self, ctx: &Ctx, offset: u32, size: u8, out: &mut [u32]) {
        self.ssif.many_read(ctx, offset, size, out, self.peer)
    }
    fn write_many(&mut self, ctx: &Ctx, offset: u32, size: u8, vals: &[u32]) {
        self.ssif.many_write(ctx, offset, size, vals, self.peer)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Dsp {
        sent: Vec<(usize, u32, u32)>,
    }
    impl SsifPeer for Dsp {
        fn rx_word(&mut self, ch: usize, slot: u32) -> u32 {
            // A recognisable word: channel, slot, 24-bit left-justified.
            ((ch as u32) << 28 | slot << 24 | 0x12_3400) & 0xffff_ff00
        }
        fn tx_word(&mut self, ch: usize, slot: u32, word: u32) {
            self.sent.push((ch, slot, word));
        }
    }

    fn at(ns: u64) -> Ctx {
        Ctx { now_ns: ns }
    }

    /// One IC-7300 DMA buffer: 72 frames of 96 kHz.
    const BUF_NS: u64 = 750_000;

    #[test]
    fn seeded_fifo_phase_is_repeatable_and_forceable_per_start() {
        #[derive(Default)]
        struct Peer(Vec<u32>);
        impl SsifPeer for Peer {
            fn rx_start(&mut self, _: usize, phase: u32) { self.0.push(phase); }
            fn rx_word(&mut self, _: usize, _: u32) -> u32 { 0 }
            fn tx_word(&mut self, _: usize, _: u32, _: u32) {}
        }
        let phases = |seed| {
            let mut s = Ssif::new(96_000);
            let mut p = Peer::default();
            s.set_rx_fifo_phase(3, seed, None);
            s.write(&at(0), 3 * map::SSIF_STRIDE, 4, SSICR_REN);
            for n in 1..=32 { s.rx_dma_start(3, n * 1_000_000, &mut p); }
            p.0
        };
        let a = phases(743);
        assert_eq!(a, phases(743));
        assert_ne!(a, phases(744));
        for phase in 0..4 { assert!(a.contains(&phase)); }
        let mut s = Ssif::new(96_000);
        let mut p = Peer::default();
        for phase in 0..4 {
            s.set_rx_fifo_phase(3, 743, Some(phase));
            s.rx_dma_start(3, 10_000_000, &mut p);
        }
        assert_eq!(p.0, [0, 1, 2, 3]);
    }

    #[test]
    fn silicon_status_bits_and_rx_reset_preserve_tx_clock() {
        let mut s = Ssif::new(96_000);
        let mut p = Dsp::default();
        let base = 3 * map::SSIF_STRIDE;
        s.set_rx_fifo_phase(3, 743, Some(0));
        s.write(&at(0), base + SSIFCR, 4, 0xcc);
        s.write(&at(0), base + SSICR, 4, SSICR_TEN);
        // Separate RX/TX clock origins place TX on word 1 and RX on word 0.
        s.write(&at(5_209), base + SSICR, 4, SSICR_TEN | SSICR_REN);
        let ctx = at(2_005_209);
        s.rx_dma_start(3, ctx.now_ns, &mut p);
        for _ in 0..7 { s.port(&mut p).read(&ctx, base + SSIFRDR, 4); }
        assert_eq!(s.read(&ctx, base + SSISR, 4), 0x24000010,
            "TUIRQ bit29, ROIRQ bit26, TSWNO bit4");
        assert_eq!(s.read(&ctx, base + SSIFSR, 4), 0x00010101,
            "TDC=0, TDE bit16, RDC=1 at bit8, RDF bit0");
        let before = s.tx_ready_at(3, 144);
        s.write(&ctx, base + SSIFCR, 4, 0xcd); // RX reset only
        s.write(&ctx, base + SSIFCR, 4, 0xcc);
        s.write(&ctx, base + SSISR, 4, !SSISR_ROIRQ);
        assert_eq!(s.read(&ctx, base + SSISR, 4) & SSISR_ROIRQ, 0);
        assert_eq!(s.tx_ready_at(3, 144), before);
        assert!(s.cr(3) & SSICR_TEN != 0);
    }

    #[test]
    fn dma_codes() {
        assert_eq!(map::dmars(map::SSIF0_DMA_MID, 0, map::DMA_RID_TX), 0xe1);
        assert_eq!(map::dmars(map::SSIF0_DMA_MID, 0, map::DMA_RID_RX), 0xe2);
        assert_eq!(map::dmars(map::SSIF0_DMA_MID, 1, map::DMA_RID_RX), 0xe6);
    }

    #[test]
    fn receive_runs_at_the_frame_rate_one_buffer_per_750us() {
        let mut s = Ssif::new(96_000);
        let mut d = Dsp::default();
        let rdr1 = map::SSIF_STRIDE + SSIFRDR;
        s.write(&at(0), map::SSIF_STRIDE + SSIFCR, 4, SSIFCR_RIE);
        s.port(&mut d).write(&at(1_000), map::SSIF_STRIDE + SSICR, 4, SSICR_REN);
        assert!(!s.dma_rx_request(1, 1_000));
        assert_eq!(s.rx_ready_at(1, 144), Some(1_000 + BUF_NS), "a 0x240-byte buffer");
        assert!(s.dma_rx_request(1, 1_000 + BUF_NS));
        // The DMAC empties the buffer's worth in one burst.
        let mut words = vec![];
        while s.dma_rx_request(1, 1_000 + BUF_NS) {
            words.push(s.port(&mut d).read(&at(1_000 + BUF_NS), rdr1, 4));
        }
        assert_eq!(words.len(), 144);
        assert_eq!(words[0], 0x1012_3400, "SSIF1, slot L");
        assert_eq!(words[1], 0x1112_3400, "SSIF1, slot R");
        assert_eq!(words[143] >> 24, 0x11);
        assert_eq!(s.rx_ready_at(1, 144), Some(1_000 + 2 * BUF_NS));
        assert_eq!(s.read(&at(0), map::SSIF_STRIDE + SSISR, 4), 0, "running");
        assert!(!s.dma_rx_request(0, 1_000 + BUF_NS), "SSIF0 is off");
    }

    #[test]
    fn transmit_takes_a_fifo_ahead_then_the_frame_rate() {
        let mut s = Ssif::new(96_000);
        let mut d = Dsp::default();
        s.write(&at(0), SSIFCR, 4, SSIFCR_TIE | SSIFCR_RIE);
        s.write(&at(0), SSICR, 4, SSICR_TEN | SSICR_REN);
        let mut n = 0;
        while s.dma_tx_request(0, 0) {
            s.port(&mut d).write(&at(0), SSIFTDR, 4, 0xabcd_0000 + n);
            n += 1;
        }
        assert_eq!(n, 8, "the FIFO's depth, before any frame has gone");
        assert_eq!(s.read(&at(0), SSIFSR, 4) >> 24 & 0xf, 8, "TDC");
        assert_eq!(s.read(&at(0), SSIFSR, 4) & SSIFSR_TDE, 0);
        assert_eq!(d.sent[..3], [(0, 0, 0xabcd_0000), (0, 1, 0xabcd_0001), (0, 0, 0xabcd_0002)]);
        assert_eq!(s.tx_ready_at(0, 144), Some(BUF_NS));
        assert_eq!(s.dma_tx_words(0, BUF_NS), 144, "a whole set when it falls due, not one FIFO");
        while s.dma_tx_request(0, BUF_NS) {
            s.port(&mut d).write(&at(BUF_NS), SSIFTDR, 4, 0);
        }
        assert_eq!(d.sent.len(), 8 + 144);
    }

    #[test]
    fn a_dma_burst_is_the_same_words_as_one_read_at_a_time() {
        let (mut a, mut b) = (Ssif::new(96_000), Ssif::new(96_000));
        let (mut da, mut db) = (Dsp::default(), Dsp::default());
        for s in [&mut a, &mut b] {
            s.write(&at(0), map::SSIF_STRIDE + SSICR, 4, SSICR_REN);
            s.write(&at(0), SSICR, 4, SSICR_TEN);
        }
        let t = at(BUF_NS);
        let rdr1 = map::SSIF_STRIDE + SSIFRDR;
        // An odd count first, so the second burst starts on slot R.
        let mut one = vec![];
        for _ in 0..5 + 144 {
            one.push(a.port(&mut da).read(&t, rdr1, 4));
        }
        let (mut x, mut y) = ([0u32; 5], [0u32; 144]);
        b.port(&mut db).read_many(&t, rdr1, 4, &mut x);
        b.port(&mut db).read_many(&t, rdr1, 4, &mut y);
        assert_eq!(one[..5], x);
        assert_eq!(one[5..], y);
        assert_eq!(y[0] >> 24, 0x11, "the second burst begins at R");
        assert_eq!(a.rx_ready_at(1, 1), b.rx_ready_at(1, 1), "the same words counted as taken");
        let words: Vec<u32> = (0..7).collect();
        for &w in &words {
            a.port(&mut da).write(&t, SSIFTDR, 4, w);
        }
        b.port(&mut db).write_many(&t, SSIFTDR, 4, &words);
        assert_eq!(da.sent, db.sent);
    }

    #[test]
    fn dma_needs_the_fifo_request_and_the_module_clock() {
        let mut s = Ssif::new(96_000);
        s.write(&at(0), SSICR, 4, SSICR_TEN | SSICR_REN);
        // ssif_channel_reset's SSIFCR 0xC3: FIFO resets, RIE and TIE clear.
        s.write(&at(0), SSIFCR, 4, 0xc3);
        assert!(!s.dma_tx_request(0, BUF_NS) && !s.dma_rx_request(0, BUF_NS), "no request without RIE/TIE");
        assert_eq!(s.rx_ready_at(0, 1), None);
        s.write(&at(0), SSIFCR, 4, SSIFCR_RIE | SSIFCR_TIE);
        assert!(s.dma_tx_request(0, BUF_NS) && s.dma_rx_request(0, BUF_NS));
        s.set_module_stops(1 << 5);
        assert!(!s.dma_tx_request(0, BUF_NS) && !s.dma_rx_request(0, BUF_NS), "SSIF0's module stopped");
        s.set_module_stops(0x08);
        assert!(s.dma_rx_request(0, BUF_NS), "only SSIF2 stopped, as E1.50 leaves it");
    }

    #[test]
    fn idle_status_and_restart_at_left() {
        let mut s = Ssif::new(96_000);
        let mut d = Dsp::default();
        assert_eq!(s.read(&at(0), SSISR, 4), SSISR_IIRQ | SSISR_IDST);
        s.write(&at(0), SSIFCR, 4, SSIFCR_RIE);
        s.write(&at(0), SSICR, 4, SSICR_REN);
        assert_eq!(s.port(&mut d).read(&at(100_000), SSIFRDR, 4) >> 24, 0x00);
        s.write(&at(100_000), SSICR, 4, 0);
        assert_eq!(s.read(&at(0), SSISR, 4), SSISR_IIRQ | SSISR_IDST, "the stop path's wait ends");
        assert_eq!(s.rx_ready_at(0, 1), None);
        s.write(&at(200_000), SSICR, 4, SSICR_REN);
        assert_eq!(s.port(&mut d).read(&at(300_000), SSIFRDR, 4) >> 24, 0x00, "slot L again");
        // CHNL = 1: four words a frame.
        s.write(&at(0), SSICR, 4, 1 << 22);
        s.write(&at(0), SSICR, 4, 1 << 22 | SSICR_REN);
        assert_eq!(s.rx_ready_at(0, 4), Some(10_417), "one frame of 96 kHz");
    }
}
