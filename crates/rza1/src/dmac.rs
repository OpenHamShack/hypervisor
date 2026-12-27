//! DMAC, the 16-channel direct memory access controller, and DMARS, the
//! registers that choose each channel's request source.
//!
//! Ported from icom-emu hw/rza1/dmac.c, which grew one transfer kind at a
//! time as each radio reached one: channel 0's completion interrupt (the
//! IC-7300's cold-boot init chain waits on DMAINT0, GIC 41), RSPI2 sweep
//! reads for the band scope, SSIF audio streams, SD blocks, SCIF and GPIO
//! waveforms on the IC-9700 and IC-705, a 40000-byte memory copy. Each was
//! recognised by the addresses on either side. This model keeps what those
//! cases taught and makes the request source explicit instead:
//!
//! - A channel moves nothing until CHCTRL.SETEN, and that includes channel
//!   0. icom-emu once started channel 0 on its N0TB write, one instruction
//!   before the firmware's arm routine (FUN_200b5dc0) marks its own struct
//!   busy; when the completion ISR ran in that gap, the late busy write
//!   stuck and the radio hung (first under -icount, later on a loaded host
//!   powering back on from standby). SETEN comes after the busy write in
//!   program order, as on the chip.
//! - CHCTRL is command bits and reads as 0: the DMA-end ISRs do
//!   `CHCTRL |= 0x62` by read-modify-write, and a stored SETEN would start
//!   the transfer again.
//! - Completion sets CHSTAT END (bit 5) and TC (bit 6) together: icom-emu
//!   called bit 6 END for months, the IC-9700 polls bit 5, and the 7300's
//!   pumps clear "END" with CLREND, which therefore clears both.
//! - Continuous channels (CHCFG.REN, the SSIF audio streams) never finish:
//!   each register set completes in turn, alternating N0/N1 with RSW, and
//!   CHSTAT.SR says which set is next (1 = N1, so N0 has just filled).
//!   EN stays 1 while streaming: the 7300's pumps redo the whole SSIF
//!   bring-up if it does not. The firmware polls these from its 250 µs
//!   MTU2 tick and sets DEM, so no DMAINT is raised for them.
//! - DMAINTn (GIC 41 + n) is an edge: GICD_ICFGR configures 41 as edge,
//!   checked live in QEMU. CHCFG.DEM masks it.
//!
//! Software-triggered (CHCTRL.STG), block-mode memory transfers use
//! `MEMORY_BYTE_NS`; peripheral requests keep their original pacing.
//!
//! How a transfer is paced. A channel's DMARS code names the request
//! source (MID << 2 | RID, as the firmware writes it: 0x129/0x12a for
//! RSPI2 TX/RX, 0xe1/0xe2 for SSIF0). The board's glue tells the DMAC
//! which sources it models with `connect`, and then forwards their
//! requests with `request`; a channel whose source is connected moves data
//! only on those requests, so a peripheral paces it exactly as the part's
//! request line would. Every other channel - auto-request memory copies,
//! and sources nothing models yet (the IC-7300's channel 0 streams a
//! buffer into the port-2 set/reset register on an MTU2 trigger) - runs
//! paced by time: the whole register set at `paced_byte_ns` per byte after
//! SETEN, which is what icom-emu did for everything (4 µs a byte, RSPI2's
//! rate). The firmware only ever needed those completions to be
//! asynchronous.
//!
//! Peripherals never know about the DMAC (notes/porting.md, "DMA"): one
//! exposes its request as `dma_request()`, the glue polls it and calls
//! `request` with that peripheral's DMARS code, and the data moves through
//! the peripheral's own registers, so a FIFO behind them sees each access
//! in order exactly as if the CPU had made it.
//!
//! The far side. `GuestMem` reaches only memory, and a DMA transfer has a
//! peripheral register on one side as often as not, so `run` and `request`
//! take a `DmaPort` as well: the glue's view of the bus without the DMAC.
//! Memory is tried first through `GuestMem`, then the port; an address
//! neither answers ends the transfer with CHSTAT.ER, as a bus error does on
//! the part. Because both need more than `Device::update` gets, the DMAC's
//! `Device` side is only its registers, and its schedule is `next_run_ns`
//! rather than `next_event_ns`: the glue calls `run` after any access to
//! the DMAC or DMARS, and when `next_run_ns` comes due.
//!
//! Stopping and suspending (manual §9.7.11, CHSTAT/CHCTRL §9.4.7-9.4.8).
//! A transfer here moves in whole units inside one call, so no bus cycle
//! is ever in flight when the CPU looks; what the guest can still see of
//! the chip's stop sequence is modelled:
//!
//! - CHSTAT.TACT is set while a transaction is under way: from the first
//!   unit a requested channel moves (a time-paced one from SETEN) until its
//!   register sets run out. A streaming SSIF channel therefore shows it
//!   between requests, as the radio did at the hand-over (ch3 0x05, ch4
//!   0x45: EN|TACT), and ch0 armed on a DREQ that never came does not
//!   (0x01).
//! - CLREN clears EN at once (CHCTRL.CLREN, "clears the EN bit"), but the
//!   channel finishes the transfer unit in flight first: "if 0 is set in
//!   REQD, the DMA transfer is stopped when the next read is completed ...
//!   if 1 is set in REQD, ... when the next write is completed", and "TACT
//!   being 0 indicates that the channel has been brought to a complete
//!   stop" (§9.7.11 (2)(a), (c)). So a channel stopped mid-transaction
//!   moves one more unit, to the addresses current at the CLREN, and only
//!   then drops TACT: on its source's next request, or a time-paced one a
//!   unit's time later. A requested channel whose source does not ask
//!   again within one unit at `PACED_BYTE_NS` drops TACT without moving
//!   anything: the manual gives no bound, and nothing was in flight. An
//!   image that reuses the buffer straight after a bare CLREN can see that
//!   unit land in it; one that follows the manual (SETSUS, wait SUS,
//!   CLREN, wait TACT=0, SWRST) cannot.
//! - SETSUS (with EN set) suspends: SUS reads 1 at once, since the bus
//!   cycle it waits for has always ended here; the channel serves no
//!   request and a time-paced set's clock stops until CLRSUS. CLREN while
//!   suspended stops with no further unit and clears SUS and TACT (figure
//!   9.29). DSTAT_SUS summarises SUS.
//!
//! Not modelled: link mode (descriptors), interval (CHITVL), block
//! transfer as distinct from single (a request moves what it offers
//! either way), the buffer sweep (SBE), the error interrupt, priorities
//! between channels.

use crate::map;
use hv_core::mmio::{Ctx, Device, GuestMem, IrqSink, RegFile};

pub const CHANNELS: usize = 16;
pub const SIZE: u32 = map::DMAC_SIZE;

const CH_STRIDE: usize = 0x40;
const N1SA: usize = 0x0c;
const CRSA: usize = 0x18;
const CRDA: usize = 0x1c;
const CRTB: usize = 0x20;
const CHSTAT: usize = 0x24;
const CHCTRL: usize = 0x28;
const CHCFG: usize = 0x2c;
const CHITVL: usize = 0x30;
const CHEXT: usize = 0x34;
const NXLA: usize = 0x38;
const CRLA: usize = 0x3c;
/// From a bank's base (0 or 0x400): DCTRL, then the DSTAT summaries.
const DCTRL: usize = 0x300;
const DSTAT_EN: usize = 0x310;
const DSTAT_ER: usize = 0x314;
const DSTAT_END: usize = 0x318;
const DSTAT_TC: usize = 0x31c;
const DSTAT_SUS: usize = 0x320;

pub const CHSTAT_EN: u32 = 1 << 0;
pub const CHSTAT_TACT: u32 = 1 << 2;
pub const CHSTAT_SUS: u32 = 1 << 3;
pub const CHSTAT_ER: u32 = 1 << 4;
pub const CHSTAT_END: u32 = 1 << 5;
pub const CHSTAT_TC: u32 = 1 << 6;
pub const CHSTAT_SR: u32 = 1 << 7;
pub const CHSTAT_DER: u32 = 1 << 10;

const CHCTRL_SETEN: u32 = 1 << 0;
const CHCTRL_CLREN: u32 = 1 << 1;
const CHCTRL_STG: u32 = 1 << 2;
const CHCTRL_SWRST: u32 = 1 << 3;
const CHCTRL_CLREND: u32 = 1 << 5;
const CHCTRL_CLRTC: u32 = 1 << 6;
const CHCTRL_SETSUS: u32 = 1 << 8;
const CHCTRL_CLRSUS: u32 = 1 << 9;

/// CHCFG LOEN/HIEN: detect the external DREQ pin's low or high level
/// (the channel is driven by DREQ, not an on-chip source).
const CHCFG_LOEN: u32 = 1 << 4;
const CHCFG_HIEN: u32 = 1 << 5;
const CHCFG_SAD: u32 = 1 << 20;
const CHCFG_DAD: u32 = 1 << 21;
const CHCFG_TM: u32 = 1 << 22;
const CHCFG_DEM: u32 = 1 << 24;
const CHCFG_RSEL: u32 = 1 << 28;
const CHCFG_RSW: u32 = 1 << 29;
const CHCFG_REN: u32 = 1 << 30;

/// icom-emu's pace for every peripheral transfer: 4 µs a byte, RSPI2 at
/// about 2 Mbit/s.
pub const PACED_BYTE_NS: u64 = 4_000;
/// Software-started memory block transfers: 50 MB/s, or 2.61 ms for a
/// 480x272 CLUT8 fill. Peripheral requests keep their existing pacing.
pub const MEMORY_BYTE_NS: u64 = 20;
/// Strict REN's hold (`Dmac::strict_ren`): CHSTAT polls of a held channel
/// that release it (E1.50's pump reads it once a 250 us tick), and the
/// longest it holds, past the longest stretch hv keeps the guest off the
/// CPU (10.7 ms measured).
pub const HOLD_READS: u8 = 8;
pub const HOLD_MAX_NS: u64 = 20_000_000;

/// The far side of a transfer when it is not memory: the bus as the glue
/// sees it without the DMAC. `code` is the channel's DMARS value, for a
/// peripheral whose DMA window is not its CPU data register (the IC-7300's
/// SD driver points its channel at SDHI0's base, and every word goes
/// through SD_BUF0).
pub trait DmaPort {
    /// SETEN starts a new request epoch, including a peripheral FIFO's phase.
    fn start(&mut self, _code: u32, _now_ns: u64) {}
    fn read(&mut self, code: u32, addr: u32, size: u8) -> Option<u32>;
    fn write(&mut self, code: u32, addr: u32, size: u8, value: u32) -> bool;
    /// `out.len()` reads of one fixed register, in order: a FIFO drained by
    /// a streaming channel. A port that can find the register once for
    /// all of them should.
    fn read_many(&mut self, code: u32, addr: u32, size: u8, out: &mut [u32]) -> bool {
        for v in out {
            match self.read(code, addr, size) {
                Some(x) => *v = x,
                None => return false,
            }
        }
        true
    }
    /// `vals.len()` writes of one fixed register, in order.
    fn write_many(&mut self, code: u32, addr: u32, size: u8, vals: &[u32]) -> bool {
        vals.iter().all(|&v| self.write(code, addr, size, v))
    }
}

/// No registers reachable: memory only.
pub struct NoPort;

impl DmaPort for NoPort {
    fn read(&mut self, _: u32, _: u32, _: u8) -> Option<u32> {
        None
    }
    fn write(&mut self, _: u32, _: u32, _: u8, _: u32) -> bool {
        false
    }
}

/// DMARS0-7 (map::DMARS_BASE): channel 2k's request source in bits 8:0,
/// channel 2k+1's in bits 24:16. Plain storage; `Dmac` reads it.
///
/// Each channel's code is also kept decoded: the DMA glue asks for it
/// several times a pass, and assembling it from register bytes every time
/// was a visible part of a pass on the board.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Dmars {
    regs: RegFile<0x20>,
    codes: [u16; CHANNELS],
}

impl Dmars {
    pub const fn new() -> Dmars {
        Dmars { regs: RegFile::new(), codes: [0; CHANNELS] }
    }

    /// Channel `ch`'s request source, MID << 2 | RID.
    #[inline]
    pub fn code(&self, ch: usize) -> u32 {
        self.codes[ch] as u32
    }
}

impl Default for Dmars {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for Dmars {
    fn name(&self) -> &'static str {
        "dmars"
    }
    fn read(&mut self, _: &Ctx, offset: u32, size: u8) -> u32 {
        self.regs.get(offset, size)
    }
    fn write(&mut self, _: &Ctx, offset: u32, size: u8, value: u32) {
        self.regs.set(offset, size, value);
        for ch in 0..CHANNELS {
            self.codes[ch] = ((self.regs.get((ch / 2 * 4) as u32, 4) >> (16 * (ch & 1))) & 0x1ff) as u16;
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
enum Mode {
    Idle,
    /// SETEN seen at `armed_ns`; `run` decides how it is paced.
    Armed,
    /// Paced by time: the current set completes at `due_ns`.
    Paced,
    /// Moves only on its source's requests.
    Requested,
    /// CLREN arrived mid-transaction: EN is clear, TACT still set, and one
    /// unit (`stop_sa`/`stop_da`) is still to move: at `stop_by` for a
    /// time-paced channel, or on its source's next request before then for
    /// a requested one.
    Stopping,
}

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
struct Chan {
    /// N0SA, N0DA, N0TB, N1SA, N1DA, N1TB.
    next: [u32; 6],
    chstat: u32,
    chcfg: u32,
    chitvl: u32,
    chext: u32,
    nxla: u32,
    /// The register set in use (0 = N0) and bytes of it moved so far.
    set: usize,
    done: u32,
    mode: Mode,
    armed_ns: u64,
    due_ns: u64,
    software: bool,
    /// Time-paced: guest ns per byte of the current set (`run`).
    rate_ns: u64,
    /// CHSTAT.TACT and SUS, kept apart from `chstat` because SWRST, which
    /// clears CHSTAT, does not stop a bus cycle (see the module comment).
    tact: bool,
    sus: bool,
    /// When SUS was set: a time-paced set's deadline moves by the pause.
    sus_at: u64,
    /// `Mode::Stopping`: the unit still to move, and by when.
    stop_sa: u32,
    stop_da: u32,
    stop_by: u64,
    stop_paced: bool,
}

impl Chan {
    const fn new() -> Chan {
        Chan { next: [0; 6], chstat: 0, chcfg: 0, chitvl: 0, chext: 0, nxla: 0, set: 0, done: 0, mode: Mode::Idle, armed_ns: 0, due_ns: 0, software: false,
               rate_ns: 0, tact: false, sus: false, sus_at: 0, stop_sa: 0, stop_da: 0, stop_by: 0, stop_paced: false }
    }
    /// Waiting on its source: a running requested channel not suspended,
    /// or one stopping that may still take its last unit on a request.
    fn takes_requests(&self) -> bool {
        (self.mode == Mode::Requested && !self.sus) || (self.mode == Mode::Stopping && !self.stop_paced)
    }
    /// Current source and destination addresses (CRSA/CRDA).
    fn cur_sa(&self) -> u32 {
        self.sa().wrapping_add(if self.chcfg & CHCFG_SAD != 0 { 0 } else { self.done })
    }
    fn cur_da(&self) -> u32 {
        self.da().wrapping_add(if self.chcfg & CHCFG_DAD != 0 { 0 } else { self.done })
    }
    fn sa(&self) -> u32 {
        self.next[self.set * 3]
    }
    fn da(&self) -> u32 {
        self.next[self.set * 3 + 1]
    }
    fn tb(&self) -> u32 {
        self.next[self.set * 3 + 2]
    }
    /// Bytes per transfer unit: the fixed (peripheral) side's size, or the
    /// source's for a memory copy. Codes 0-6 are 1 to 64 bytes.
    fn unit(&self) -> u32 {
        let code = if self.chcfg & CHCFG_DAD != 0 { (self.chcfg >> 16) & 0xf } else { (self.chcfg >> 12) & 0xf };
        1 << code.min(6)
    }
    fn writes_periph(&self) -> bool {
        self.chcfg & CHCFG_DAD != 0
    }
    /// Data-register accesses the source may still be asked for: the rest
    /// of the set, or the one unit a stop owes.
    fn accesses_left(&self) -> u32 {
        let width = self.unit().min(4);
        if self.mode == Mode::Stopping { return self.unit().div_ceil(width); }
        (self.tb() - self.done).div_ceil(width).max(1)
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Dmac {
    ch: [Chan; CHANNELS],
    dctrl: [u32; 2],
    /// Request sources the glue models (bit per DMARS code).
    connected: [u32; 16],
    pub paced_byte_ns: u64,
    /// Lines to pulse at the next `run`.
    pending_irq: u16,
    /// Continuous sets completed with the last one's TC still set.
    pub overruns: u32,
    /// Channels that switched register sets (and so lost CHCFG.REN) in the
    /// current `run` or `request`: they move no further until the guest has
    /// had the chance to set REN again, as it would in real time.
    switched: u16,
    /// Continuous channels ended because a set completed with REN clear.
    pub ren_ends: u32,
    /// Strict REN (bit per channel): a set switch cleared REN and the next
    /// set may not complete until the guest has had its chance to set it
    /// again (`HOLD_*`, see `strict_ren`); since when, and the guest's
    /// CHSTAT reads of it meanwhile.
    held: u16,
    held_since: [u64; CHANNELS],
    held_reads: [u8; CHANNELS],
    /// Guest time of the last `run` or register access.
    now: u64,
    /// Clear REN (and DEM) at each set switch, as silicon does
    /// (SocParams). hv's guest time runs on while the guest itself does
    /// not (housekeeping, the LCD copy: up to about 10 ms), and a time-
    /// paced source owed several sets at once would cross a switch with a
    /// guest that never got to re-arm it: E1.50's SSIF channels ended 57
    /// times in 60 s on the Pi 4 that way. So after a switch the channel
    /// takes no further request until the guest writes the channel's CHCFG
    /// (re-arming it or not) or CHCTRL to start, stop or reset it, or has
    /// read its CHSTAT `HOLD_READS` times, or `HOLD_MAX_NS` has passed;
    /// then a set completing with REN clear ends the channel, as on
    /// silicon. A guest that keeps up never meets the hold.
    pub strict_ren: bool,
    /// Nothing drives the board's DREQ0 pin (the radio sets this).
    pub dreq0_idle: bool,
    /// TEST ONLY (test_stimulus.rs): guest time until which each channel's
    /// CHSTAT.TACT stays set after a CLREN.
    #[cfg(feature = "test-dma-slow-stop")]
    held_until: [u64; CHANNELS],
}

/// Observation only (hv's test-dma4-rearm), outside the snapshot state:
/// per channel, register sets completed and the DMAC's time at the last
/// completion; and strict-REN holds that ran out on HOLD_MAX_NS (the guest
/// neither re-armed nor looked), where silicon would have ended the channel.
pub mod obs {
    use core::sync::atomic::{AtomicU32, AtomicU64};
    pub static ENDS: [AtomicU32; super::CHANNELS] = [const { AtomicU32::new(0) }; super::CHANNELS];
    pub static END_NS: [AtomicU64; super::CHANNELS] = [const { AtomicU64::new(0) }; super::CHANNELS];
    pub static HOLD_LAPSES: AtomicU32 = AtomicU32::new(0);
}
use core::sync::atomic::Ordering::Relaxed;

/// Where a register access lands.
enum Reg {
    Chan(usize, usize),
    Bank(usize, usize),
    None,
}

fn decode(offset: u32) -> Reg {
    let off = offset as usize;
    if off >= SIZE as usize {
        return Reg::None;
    }
    let bank = off / 0x400;
    let o = off % 0x400;
    if o < 8 * CH_STRIDE { Reg::Chan(bank * 8 + o / CH_STRIDE, o % CH_STRIDE) } else { Reg::Bank(bank, o) }
}

impl Dmac {
    pub const fn new() -> Dmac {
        Dmac { ch: [Chan::new(); CHANNELS], dctrl: [0; 2], connected: [0; 16], paced_byte_ns: PACED_BYTE_NS, pending_irq: 0, overruns: 0, switched: 0, ren_ends: 0, held: 0, held_since: [0; CHANNELS], held_reads: [0; CHANNELS], now: 0, strict_ren: false, dreq0_idle: false,
               #[cfg(feature = "test-dma-slow-stop")] held_until: [0; CHANNELS] }
    }

    /// The glue models request source `code` and will forward its requests
    /// with `request`; channels selecting it are no longer paced by time.
    pub fn connect(&mut self, code: u32) {
        let c = (code & 0x1ff) as usize;
        self.connected[c / 32] |= 1 << (c % 32);
    }


    /// Each enabled channel, for a report: (channel, CHSTAT, CHCFG, request
    /// source code, how it is paced: 'r' on its source's requests, 'p' by
    /// time, 'a' armed, '-' idle).
    pub fn enabled<'a>(&'a self, dmars: &'a Dmars) -> impl Iterator<Item = (usize, u32, u32, u32, char)> + 'a {
        (0..CHANNELS).filter(|&n| self.ch[n].chstat & CHSTAT_EN != 0).map(move |n| {
            let c = &self.ch[n];
            let m = match c.mode { Mode::Requested => 'r', Mode::Paced => 'p', Mode::Armed => 'a', Mode::Idle => '-', Mode::Stopping => 's' };
            (n, c.chstat, c.chcfg, dmars.code(n), m)
        })
    }

    /// CHSTAT as the guest reads it.
    pub fn chstat(&self, ch: usize) -> u32 {
        self.ch[ch].chstat
    }

    fn chan_reg(&self, n: usize, o: usize) -> u32 {
        let c = &self.ch[n];
        let inc = |fixed: u32| if c.chcfg & fixed != 0 { 0 } else { c.done };
        match o {
            0x00..=0x14 => c.next[o / 4],
            CRSA => c.sa().wrapping_add(inc(CHCFG_SAD)),
            CRDA => c.da().wrapping_add(inc(CHCFG_DAD)),
            CRTB => c.tb().saturating_sub(c.done),
            CHSTAT => c.chstat | if c.set == 1 && c.chcfg & CHCFG_REN == 0 { CHSTAT_SR } else { 0 }
                | if c.tact { CHSTAT_TACT } else { 0 } | if c.sus { CHSTAT_SUS } else { 0 },
            CHCTRL => 0,
            CHCFG => c.chcfg,
            CHITVL => c.chitvl,
            CHEXT => c.chext,
            NXLA => c.nxla,
            CRLA => c.nxla,
            _ => 0,
        }
    }

    fn bank_reg(&self, bank: usize, o: usize) -> u32 {
        let summary = |bit: u32| (0..8).filter(|i| self.ch[bank * 8 + i].chstat & bit != 0).fold(0, |a, i| a | 1 << i);
        match o {
            DCTRL => self.dctrl[bank],
            DSTAT_EN => summary(CHSTAT_EN),
            DSTAT_ER => summary(CHSTAT_ER),
            DSTAT_END => summary(CHSTAT_END),
            DSTAT_TC => summary(CHSTAT_TC),
            DSTAT_SUS => (0..8).filter(|i| self.ch[bank * 8 + i].sus).fold(0, |a, i| a | 1 << i),
            _ => 0,
        }
    }

    fn command(&mut self, n: usize, v: u32, now: u64) {
        #[cfg(feature = "test-dma-slow-stop")]
        if v & CHCTRL_SETEN != 0 {
            self.held_until[n] = 0;
        } else if v & CHCTRL_CLREN != 0 && self.ch[n].chstat & CHSTAT_EN != 0
            && crate::test_stimulus::DMA_STOP_CH.is_none_or(|c| c == n) {
            self.held_until[n] = crate::test_stimulus::until(now, crate::test_stimulus::DMA_STOP_MS);
        }
        let c = &mut self.ch[n];
        if v & CHCTRL_SWRST != 0 {
            // SUS is a CHSTAT bit and goes with it. TACT stays: the manual
            // wants SWRST only once EN and TACT read 0, and a reset of the
            // status does not end a bus cycle that one-line stop routines
            // (CLREN then SWRST at once) leave running.
            c.chstat &= CHSTAT_EN;
            c.sus = false;
        }
        if v & CHCTRL_CLREND != 0 {
            // Both: the firmware clears what it calls END (bit 6, TC) so.
            c.chstat &= !(CHSTAT_END | CHSTAT_TC);
        }
        if v & CHCTRL_CLRTC != 0 {
            c.chstat &= !CHSTAT_TC;
        }
        // CLRSUS before SETSUS and CLREN: "setting this bit to 1 when 1 is
        // set in SUS ... can clear the suspend status".
        if v & CHCTRL_CLRSUS != 0 && c.sus {
            c.sus = false;
            if c.mode == Mode::Paced {
                c.due_ns += now.saturating_sub(c.sus_at);
            }
        }
        if v & CHCTRL_SETSUS != 0 && c.chstat & CHSTAT_EN != 0 && !c.sus {
            c.sus = true;
            c.sus_at = now;
        }
        if v & CHCTRL_CLREN != 0 {
            let was = c.mode;
            c.chstat &= !CHSTAT_EN;
            c.software = false;
            if c.tact && !c.sus && matches!(was, Mode::Paced | Mode::Requested) {
                // The unit in flight still completes (module comment).
                c.mode = Mode::Stopping;
                c.stop_sa = c.cur_sa();
                c.stop_da = c.cur_da();
                c.stop_paced = was == Mode::Paced;
                let rate = if c.stop_paced { c.rate_ns } else { PACED_BYTE_NS };
                c.stop_by = now + c.unit() as u64 * rate.max(1);
            } else if was != Mode::Stopping {
                // Nothing under way, or suspended (figure 9.29: CLREN
                // after SUS moves nothing more).
                c.mode = Mode::Idle;
                c.tact = false;
            }
            c.sus = false;
        }
        if v & CHCTRL_SETEN != 0 {
            c.set = (c.chcfg & CHCFG_RSEL != 0) as usize;
            c.done = 0;
            c.chstat = (c.chstat & !(CHSTAT_ER | CHSTAT_DER)) | CHSTAT_EN;
            c.mode = Mode::Armed;
            c.armed_ns = now;
            c.software = false;
            // A unit still owed by a stop is dropped: the manual has SWRST
            // and a new set-up only after TACT reads 0.
            c.tact = false;
            c.sus = false;
        }
        if v & CHCTRL_STG != 0 && c.chstat & CHSTAT_EN != 0 {
            c.software = true;
            c.mode = Mode::Armed;
            c.armed_ns = now;
        }
    }

    /// Whether any channel is waiting on its source's requests: the glue
    /// need poll its peripherals' request lines only while one is.
    pub fn requesting(&self) -> bool {
        (0..CHANNELS).any(|n| self.takes(n))
    }

    /// Channel n waits on its source now: not while a strict-REN hold
    /// keeps it for the guest (`strict_ren`), or the SoC would find its
    /// source ready, serve nothing and find it ready again, at every
    /// access, for as long as the hold lasted (E1.50's UI tick fell from
    /// 3,990 a second to 435 on the Pi 4 when it did).
    fn takes(&self, n: usize) -> bool {
        self.held & (1 << n) == 0 && self.ch[n].takes_requests()
    }

    /// The accesses left in the current register set of the channel
    /// waiting on request source `code`, if one is: when a source that
    /// comes with time can complete it.
    pub fn waiting_left(&self, dmars: &Dmars, code: u32) -> Option<u32> {
        let n = (0..CHANNELS).find(|&n| self.takes(n) && dmars.code(n) == code)?;
        Some(self.ch[n].accesses_left())
    }

    /// The request codes channels are waiting on now, with each one's
    /// accesses left in its current set (as `waiting_left`), into `out`;
    /// returns how many. A pass looks these up once rather than asking
    /// for every source it knows.
    pub fn waiting(&self, dmars: &Dmars, out: &mut [(u32, u32); CHANNELS]) -> usize {
        let mut k = 0;
        for (n, c) in self.ch.iter().enumerate() {
            if self.takes(n) {
                out[k] = (dmars.code(n), c.accesses_left());
                k += 1;
            }
        }
        k
    }

    /// Whether a channel is waiting on request source `code`.
    pub fn waiting_on(&self, dmars: &Dmars, code: u32) -> bool {
        (0..CHANNELS).any(|n| self.takes(n) && dmars.code(n) == code)
    }

    /// When `run` must next be called, if anything is scheduled.
    pub fn next_run_ns(&self) -> Option<u64> {
        let irq = if self.pending_irq != 0 { Some(0) } else { None };
        let held = self.held;
        let hold_ends = (0..CHANNELS).filter(|n| held & (1 << n) != 0).map(|n| self.held_since[n] + HOLD_MAX_NS);
        self.ch
            .iter()
            .enumerate()
            .filter_map(|(n, c)| match c.mode {
                Mode::Armed => Some(c.armed_ns),
                Mode::Paced if !c.sus && held & (1 << n) == 0 => Some(c.due_ns),
                Mode::Stopping => Some(c.stop_by),
                _ => None,
            })
            .chain(irq)
            .chain(hold_ends)
            .min()
    }

    /// Bring every channel up to `ctx.now_ns`: decide how newly enabled
    /// channels are paced, complete time-paced sets that are due, and
    /// pulse the DMA-end lines.
    pub fn run(&mut self, ctx: &Ctx, irq: &mut dyn IrqSink, mem: &mut dyn GuestMem, dmars: &Dmars, port: &mut dyn DmaPort) {
        self.now = self.now.max(ctx.now_ns);
        self.expire_holds();
        for n in 0..CHANNELS {
            let c = &mut self.ch[n];
            if c.mode == Mode::Armed {
                port.start(dmars.code(n), c.armed_ns);
                // On a board whose DREQ0 pin nothing here drives
                // (`dreq0_idle`), channel 0 on an external request (no
                // on-chip source, a DREQ detector on) waits for the pin, as
                // a real IC-9700's ch0 does: its once-per-power-on FPGA block
                // (0x2006c538, CHCFG 0x00574220) was still enabled after 11 s
                // on the radio (companion firmware project probe 4222749, 2 Dec 2026).
                // Pacing it by time ended it at once. Elsewhere (the
                // IC-7300's port-2 stream on ch0) DREQ0 is paced as before.
                let external = n == 0 && self.dreq0_idle && dmars.code(n) == 0
                    && c.chcfg & (CHCFG_LOEN | CHCFG_HIEN) != 0;
                if external || connected(&self.connected, dmars.code(n)) {
                    c.mode = Mode::Requested;
                } else {
                    // Auto-request or unmodelled source: the transaction
                    // is under way from the start.
                    c.mode = Mode::Paced;
                    c.tact = true;
                    let memory = software_memory(c, dmars.code(n), mem);
                    c.rate_ns = if memory { MEMORY_BYTE_NS } else { self.paced_byte_ns };
                    c.due_ns = c.armed_ns + c.tb().max(1) as u64 * c.rate_ns;
                    if c.sus {
                        c.sus_at = c.armed_ns;
                    }
                }
            }
            // A stop's last unit: a time-paced channel moves it now; a
            // requested one whose source did not ask in time ends with
            // nothing more moved.
            if self.ch[n].mode == Mode::Stopping && self.ch[n].stop_by <= ctx.now_ns {
                if self.ch[n].stop_paced {
                    self.finish_stop(n, dmars.code(n), mem, port);
                } else {
                    let c = &mut self.ch[n];
                    c.mode = Mode::Idle;
                    c.tact = false;
                }
            }
        }
        // Writes to a peripheral before reads from one, among those due
        // together: on an RSPI pair the TX channel's writes clock in the
        // bytes the RX channel collects.
        self.switched = 0;
        loop {
            let blocked = self.switched | self.held;
            let due = (0..CHANNELS)
                .filter(|&n| self.ch[n].mode == Mode::Paced && !self.ch[n].sus && self.ch[n].due_ns <= ctx.now_ns && blocked & (1 << n) == 0)
                .min_by_key(|&n| (self.ch[n].due_ns, !self.ch[n].writes_periph(), n));
            let Some(n) = due else { break };
            let left = self.ch[n].tb() - self.ch[n].done;
            let code = dmars.code(n);
            self.transfer(n, left, code, mem, port);
        }
        for n in 0..CHANNELS {
            if self.pending_irq & (1 << n) != 0 {
                irq.pulse(map::DMAC_DMAINT0_IRQ + n as u32);
            }
        }
        self.pending_irq = 0;
    }

    /// Request source `code` can take or give `accesses` accesses of its
    /// data register now (a FIFO's free or filled entries). The first
    /// enabled channel selecting it moves up to that much; returns the
    /// accesses made. DMA-end lines are pulsed at once.
    pub fn request(&mut self, code: u32, accesses: u32, irq: &mut dyn IrqSink, mem: &mut dyn GuestMem, dmars: &Dmars, port: &mut dyn DmaPort) -> u32 {
        self.expire_holds();
        let Some(n) = (0..CHANNELS).find(|&n| self.takes(n) && dmars.code(n) == code) else { return 0 };
        let unit = self.ch[n].unit();
        let width = unit.min(4);
        if self.ch[n].mode == Mode::Stopping {
            if accesses * width < unit {
                return 0;
            }
            return if self.finish_stop(n, code, mem, port) { unit / width } else { 0 };
        }
        let mut budget = accesses * width;
        let mut moved = 0;
        // Several sets in one request when a continuous channel turns over,
        // but not past a switch: REN is clear until the guest sets it again.
        self.switched = 0;
        while budget >= unit && self.ch[n].mode == Mode::Requested && self.switched & (1 << n) == 0 {
            let left = self.ch[n].tb() - self.ch[n].done;
            let take = left.min(budget - budget % unit);
            if !self.transfer(n, take, code, mem, port) || take == 0 {
                break;
            }
            budget -= take;
            moved += take / width;
        }
        for b in 0..CHANNELS {
            if self.pending_irq & (1 << b) != 0 {
                irq.pulse(map::DMAC_DMAINT0_IRQ + b as u32);
            }
        }
        self.pending_irq = 0;
        moved
    }

    /// Move `bytes` of channel n's current set (whole units), and complete
    /// the set if that finishes it. False on a bus error.
    fn transfer(&mut self, n: usize, bytes: u32, code: u32, mem: &mut dyn GuestMem, port: &mut dyn DmaPort) -> bool {
        let c = self.ch[n];
        let unit = c.unit();
        let bytes = bytes - bytes % unit;
        // Which channel any guest-RAM write below belongs to, for hv's
        // test-only write watch (empty unless hv-core's write-watch is on).
        hv_core::mmio::bus_watch::master(0x100 | n as u32);
        let ok = if c.chcfg & (CHCFG_SAD | CHCFG_DAD) == 0 && bulk_copy(mem, c.sa() + c.done, c.da() + c.done, bytes) {
            true
        } else if let Some(ok) = stream(&c, bytes, code, mem, port) {
            ok
        } else {
            let mut ok = true;
            let mut i = 0;
            while i < bytes && ok {
                let o = c.done + i;
                let sa = c.sa().wrapping_add(if c.chcfg & CHCFG_SAD != 0 { 0 } else { o });
                let da = c.da().wrapping_add(if c.chcfg & CHCFG_DAD != 0 { 0 } else { o });
                ok = move_unit(mem, port, code, sa, da, unit);
                i += unit;
            }
            ok
        };
        hv_core::mmio::bus_watch::master(0);
        let ch = &mut self.ch[n];
        if !ok {
            ch.chstat = (ch.chstat & !CHSTAT_EN) | CHSTAT_ER | CHSTAT_DER;
            ch.mode = Mode::Idle;
            ch.tact = false;
            return false;
        }
        ch.tact |= bytes > 0;
        ch.done += bytes;
        if ch.done < ch.tb() {
            return true;
        }
        // The set is complete.
        obs::ENDS[n].fetch_add(1, Relaxed);
        obs::END_NS[n].store(self.now, Relaxed);
        if !c.chcfg & CHCFG_DEM != 0 {
            self.pending_irq |= 1 << n;
        }
        let ch = &mut self.ch[n];
        if ch.chcfg & CHCFG_REN != 0 {
            if ch.chstat & CHSTAT_TC != 0 {
                self.overruns += 1;
            }
            let finished = ch.set;
            if ch.chcfg & CHCFG_RSW != 0 {
                ch.set ^= 1;
                // RSEL is inverted with it (§9.4.9: "inverted automatically
                // when a DMA transaction is completed"), so software reads
                // the set that runs next. hv kept it at what was written;
                // the IC-9700's census at the hand-over reads RSEL 1 on the
                // SSIF pumps (CHCFG 0x30122263) where hv read 0x20122263.
                ch.chcfg ^= CHCFG_RSEL;
            }
            // Silicon clears REN as it switches sets: a set that then
            // completes without the guest having set REN again ends the
            // channel (below). E1.50's and the IC-7300's SSIF pumps write
            // CHCFG |= 0x41000000 (REN | DEM) each half (E1.50 0x200e6da8
            // and six more; the IC-7300 0x2006065c, 0x200607c0, 0x200608d0).
            // DEM goes the same way ("clear condition: when a DMA
            // transaction is completed with DEM set to 1", §9.4.9), which is
            // why those pumps write both bits back.
            if self.strict_ren {
                ch.chcfg &= !(CHCFG_REN | CHCFG_DEM);
                self.switched |= 1 << n;
                self.held |= 1 << n;
                self.held_since[n] = self.now;
                self.held_reads[n] = 0;
            }
            ch.done = 0;
            ch.chstat = CHSTAT_EN | CHSTAT_END | CHSTAT_TC | if finished == 0 { CHSTAT_SR } else { 0 };
            if ch.mode == Mode::Paced {
                let memory = software_memory(ch, code, mem);
                ch.due_ns += ch.tb().max(1) as u64 * if memory { MEMORY_BYTE_NS } else { self.paced_byte_ns };
            }
        } else {
            if ch.chcfg & CHCFG_RSW != 0 {
                self.ren_ends += 1;
            }
            ch.chstat = (ch.chstat & !CHSTAT_EN) | CHSTAT_END | CHSTAT_TC;
            ch.mode = Mode::Idle;
            ch.tact = false;
            if self.strict_ren {
                ch.chcfg &= !CHCFG_DEM;
            }
        }
        true
    }

    /// Strict REN holds past `HOLD_MAX_NS` end (see `strict_ren`).
    fn expire_holds(&mut self) {
        if self.held == 0 {
            return;
        }
        for n in 0..CHANNELS {
            if self.held & (1 << n) != 0 && self.now.saturating_sub(self.held_since[n]) >= HOLD_MAX_NS {
                self.held &= !(1 << n);
                obs::HOLD_LAPSES.fetch_add(1, Relaxed);
            }
        }
    }

    /// The unit a CLREN left in flight (`Mode::Stopping`): moved to the
    /// addresses current at the CLREN, with no END, TC or DMAINT ("if an
    /// ongoing DMA transfer is stopped before it is completed, the DMA
    /// transfer end interrupt is not asserted", §9.7.11), and then the
    /// channel has stopped. False on a bus error.
    fn finish_stop(&mut self, n: usize, code: u32, mem: &mut dyn GuestMem, port: &mut dyn DmaPort) -> bool {
        let c = self.ch[n];
        hv_core::mmio::bus_watch::master(0x100 | n as u32);
        let ok = move_unit(mem, port, code, c.stop_sa, c.stop_da, c.unit());
        hv_core::mmio::bus_watch::master(0);
        let ch = &mut self.ch[n];
        if ok {
            ch.done = (ch.done + ch.unit()).min(ch.tb());
        } else {
            ch.chstat |= CHSTAT_ER;
        }
        ch.mode = Mode::Idle;
        ch.tact = false;
        ok
    }
}

// GuestMem never reaches peripheral registers, so asking it about both
// endpoints lets fixed-source RAM fills qualify and fixed MMIO streams not.
// Asked, not read: a board may let a device window through `GuestMem::read`
// so the DMAC can stream it in bulk (the IC-9700's FPGA sweep SRAM), and a
// probe read there counted a byte the transfer never moved and paced the
// stream as a RAM fill.
fn software_memory(c: &Chan, code: u32, mem: &mut dyn GuestMem) -> bool {
    if !c.software || c.chcfg & CHCFG_TM == 0 || code != 0
        || c.chcfg & (CHCFG_LOEN | CHCFG_HIEN) != 0 { return false; }
    mem.is_memory(c.sa()) && mem.is_memory(c.da())
}

fn connected(set: &[u32; 16], code: u32) -> bool {
    let c = (code & 0x1ff) as usize;
    set[c / 32] & (1 << (c % 32)) != 0
}

/// A memory-to-memory copy in chunks; false (nothing promised) if either
/// side is not plain memory, so the caller goes unit by unit.
fn bulk_copy(mem: &mut dyn GuestMem, sa: u32, da: u32, bytes: u32) -> bool {
    let mut buf = [0u8; 256];
    let mut i = 0;
    while i < bytes {
        let n = (bytes - i).min(buf.len() as u32) as usize;
        if mem.read(sa + i, &mut buf[..n]).is_err() || mem.write(da + i, &buf[..n]).is_err() {
            return false;
        }
        i += n as u32;
    }
    true
}

/// A register on one side, fixed, and memory on the other, advancing, in
/// units of at most 4 bytes: an audio stream or a UART's FIFO. The memory
/// side moves in blocks and the register side through `read_many` /
/// `write_many`, rather than both sides being tried as memory and then as a
/// register for every unit. On the board that per-unit path cost about
/// 270 ns a word, and the IC-7300's three SSIF streams move 576,000 words a
/// second. None if the channel is not of that shape (the general path then
/// runs).
fn stream(c: &Chan, bytes: u32, code: u32, mem: &mut dyn GuestMem, port: &mut dyn DmaPort) -> Option<bool> {
    let unit = c.unit();
    let (sad, dad) = (c.chcfg & CHCFG_SAD != 0, c.chcfg & CHCFG_DAD != 0);
    if unit > 4 || sad == dad {
        return None;
    }
    let (reg, mem_at) = if sad { (c.sa(), c.da() + c.done) } else { (c.da(), c.sa() + c.done) };
    // GPIO's register side must move one unit at a time: the board's drain
    // of the pin-change queue, direct or mid-burst via
    // `Peers::gpio_dma_change`, needs every intermediate value, not just
    // whatever `write_many`/`read_many` leave behind once a whole chunk is
    // in. GPIO is deliberately absent from `DMA_SOURCES` for the matching
    // reason on the request side (notes/porting.md): nothing here may
    // treat it as a FIFO a burst can be blind to the middle of.
    if reg.wrapping_sub(map::GPIO_BASE) < map::GPIO_SIZE {
        return None;
    }
    let mut probe = [0u8; 4];
    // The fixed side must be a register and the other memory.
    if mem.read(reg, &mut probe[..unit as usize]).is_ok() || mem.read(mem_at, &mut probe[..unit as usize]).is_err() {
        return None;
    }
    // A whole SSIF set (144 words) in one go.
    const CHUNK: usize = 256;
    let mut words = [0u32; CHUNK];
    let mut buf = [0u8; CHUNK * 4];
    let u = unit as usize;
    let total = (bytes / unit) as usize;
    let mut i = 0;
    while i < total {
        let n = (total - i).min(CHUNK);
        let at = mem_at + (i * u) as u32;
        // The Pi's native u32 representation is already the DMA wire
        // representation. Keep the same probes, chunk boundaries and bus
        // call order, but let memory use the word buffer directly.
        #[cfg(target_endian = "little")]
        if u == 4 {
            if sad {
                if !port.read_many(code, reg, 4, &mut words[..n]) {
                    return Some(false);
                }
                // SAFETY: initialized u32s have no padding; bytes may alias
                // any representation. This borrow ends before words is used
                // again, and n * 4 is within the word buffer.
                let data = unsafe { core::slice::from_raw_parts(words.as_ptr().cast::<u8>(), n * 4) };
                if mem.write(at, data).is_err() {
                    return Some(false);
                }
            } else {
                // SAFETY: as above, with exclusive access. Every bit pattern
                // is a valid u32, including partial writes on a failed read.
                let data = unsafe { core::slice::from_raw_parts_mut(words.as_mut_ptr().cast::<u8>(), n * 4) };
                if mem.read(at, data).is_err() || !port.write_many(code, reg, 4, &words[..n]) {
                    return Some(false);
                }
            }
            i += n;
            continue;
        }
        if sad {
            if !port.read_many(code, reg, unit as u8, &mut words[..n]) {
                return Some(false);
            }
            if u == 4 {
                // The audio streams' case, kept free of a variable-length
                // copy per word.
                for (b, w) in buf.chunks_exact_mut(4).zip(&words[..n]) {
                    b.copy_from_slice(&w.to_le_bytes());
                }
            } else {
                for (k, w) in words[..n].iter().enumerate() {
                    buf[k * u..(k + 1) * u].copy_from_slice(&w.to_le_bytes()[..u]);
                }
            }
            if mem.write(at, &buf[..n * u]).is_err() {
                return Some(false);
            }
        } else {
            if mem.read(at, &mut buf[..n * u]).is_err() {
                return Some(false);
            }
            if u == 4 {
                for (b, w) in buf.chunks_exact(4).zip(&mut words[..n]) {
                    *w = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                }
            } else {
                for (k, w) in words[..n].iter_mut().enumerate() {
                    let mut b = [0u8; 4];
                    b[..u].copy_from_slice(&buf[k * u..(k + 1) * u]);
                    *w = u32::from_le_bytes(b);
                }
            }
            if !port.write_many(code, reg, unit as u8, &words[..n]) {
                return Some(false);
            }
        }
        i += n;
    }
    Some(true)
}

/// One unit from `sa` to `da`, each side memory if `GuestMem` has it and
/// otherwise a register through the port, in accesses of up to 4 bytes.
fn move_unit(mem: &mut dyn GuestMem, port: &mut dyn DmaPort, code: u32, sa: u32, da: u32, unit: u32) -> bool {
    let w = unit.min(4);
    let mut k = 0;
    while k < unit {
        let mut b = [0u8; 4];
        let (s, d) = (sa + k, da + k);
        if mem.read(s, &mut b[..w as usize]).is_err() {
            match port.read(code, s, w as u8) {
                Some(v) => b = v.to_le_bytes(),
                None => return false,
            }
        }
        if mem.write(d, &b[..w as usize]).is_err() && !port.write(code, d, w as u8, u32::from_le_bytes(b)) {
            return false;
        }
        k += w;
    }
    true
}

impl Default for Dmac {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for Dmac {
    fn name(&self) -> &'static str {
        "dmac"
    }

    fn read(&mut self, _ctx: &Ctx, offset: u32, size: u8) -> u32 {
        self.now = self.now.max(_ctx.now_ns);
        if let Reg::Chan(n, CHSTAT) = decode(offset & !3)
            && self.held & (1 << n) != 0 {
            self.held_reads[n] += 1;
            if self.held_reads[n] >= HOLD_READS {
                self.held &= !(1 << n);
            }
        }
        let word = match decode(offset & !3) {
            #[cfg(feature = "test-dma-slow-stop")]
            Reg::Chan(n, CHSTAT) if _ctx.now_ns < self.held_until[n] => self.chan_reg(n, CHSTAT) | CHSTAT_TACT,
            Reg::Chan(n, o) => self.chan_reg(n, o),
            Reg::Bank(b, o) => self.bank_reg(b, o),
            Reg::None => 0,
        };
        let v = word >> (8 * (offset & 3));
        if size >= 4 { v } else { v & ((1 << (8 * size as u32)) - 1) }
    }

    fn write(&mut self, ctx: &Ctx, offset: u32, size: u8, value: u32) {
        let shift = 8 * (offset & 3);
        let mask = if size >= 4 { u32::MAX } else { ((1u32 << (8 * size as u32)) - 1) << shift };
        let merge = |old: u32| (old & !mask) | ((value << shift) & mask);
        self.now = self.now.max(ctx.now_ns);
        // The guest has dealt with a held channel (see `strict_ren`). Not
        // CLREND/CLRTC alone: the pumps clear END before they set REN.
        match decode(offset & !3) {
            Reg::Chan(n, CHCFG) => self.held &= !(1 << n),
            Reg::Chan(n, CHCTRL) if (value << shift) & mask & (CHCTRL_SETEN | CHCTRL_CLREN | CHCTRL_SWRST) != 0 => self.held &= !(1 << n),
            _ => {}
        }
        match decode(offset & !3) {
            Reg::Chan(n, CHCTRL) => self.command(n, (value << shift) & mask, ctx.now_ns),
            Reg::Chan(n, o) => {
                let c = &mut self.ch[n];
                match o {
                    0x00..=0x14 => c.next[o / 4] = merge(c.next[o / 4]),
                    CHCFG => c.chcfg = merge(c.chcfg),
                    CHITVL => c.chitvl = merge(c.chitvl),
                    CHEXT => c.chext = merge(c.chext),
                    NXLA => c.nxla = merge(c.nxla),
                    _ => {} // current registers and CHSTAT are read-only
                }
            }
            Reg::Bank(b, DCTRL) => self.dctrl[b] = merge(self.dctrl[b]),
            _ => {}
        }
    }
}

const _: () = assert!(N1SA == 3 * 4);

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::testkit::{Irqs, Ram};
    extern crate std;
    use std::vec::Vec;

    fn at(ns: u64) -> Ctx {
        Ctx { now_ns: ns }
    }

    /// Peripheral registers by address, each a FIFO log of writes and a
    /// queue of bytes to read.
    #[derive(Default)]
    struct Regs {
        written: Vec<(u32, u32)>,
        rx: std::collections::VecDeque<u32>,
    }
    impl DmaPort for Regs {
        fn read(&mut self, _: u32, addr: u32, _: u8) -> Option<u32> {
            (addr >> 28 == 0xe).then(|| self.rx.pop_front().unwrap_or(0xee))
        }
        fn write(&mut self, _: u32, addr: u32, _: u8, v: u32) -> bool {
            self.written.push((addr, v));
            addr >> 28 == 0xe || addr >> 24 == 0xfc
        }
    }

    struct Rig {
        d: Dmac,
        dmars: Dmars,
        irqs: Irqs,
        ram: Ram,
        port: Regs,
    }

    impl Rig {
        fn new() -> Rig {
            Rig { d: Dmac::new(), dmars: Dmars::new(), irqs: Irqs::default(), ram: Ram::new(0x2000_0000, 0x10000), port: Regs::default() }
        }
        fn w(&mut self, t: u64, ch: usize, o: usize, v: u32) {
            let base = (ch / 8 * 0x400 + ch % 8 * CH_STRIDE + o) as u32;
            self.d.write(&at(t), base, 4, v);
            self.run(t);
        }
        fn r(&mut self, ch: usize, o: usize) -> u32 {
            let base = (ch / 8 * 0x400 + ch % 8 * CH_STRIDE + o) as u32;
            self.d.read(&at(0), base, 4)
        }
        fn run(&mut self, t: u64) {
            if self.d.next_run_ns().is_some_and(|d| d <= t) {
                self.d.run(&at(t), &mut self.irqs, &mut self.ram, &self.dmars, &mut self.port);
            }
        }
        fn req(&mut self, code: u32, n: u32) -> u32 {
            self.d.request(code, n, &mut self.irqs, &mut self.ram, &self.dmars, &mut self.port)
        }
    }

    #[test]
    fn software_block_memory_fill_and_copy_take_milliseconds() {
        const BYTES: u32 = 480 * 272;
        for fixed in [false, true] {
            let mut r = Rig::new();
            r.ram = Ram::new(0x2000_0000, 0x60000);
            for (i, b) in r.ram.bytes[..BYTES as usize].iter_mut().enumerate() { *b = i as u8; }
            r.w(0, 6, CHCFG, CHCFG_TM | if fixed { CHCFG_SAD } else { 0 } | 0x0002_2006);
            r.w(0, 6, 0, 0x2000_0000);
            r.w(0, 6, 4, 0x2003_0000);
            r.w(0, 6, 8, BYTES);
            r.w(10, 6, CHCTRL, CHCTRL_SETEN);
            r.w(11, 6, CHCTRL, CHCTRL_STG);
            let due = r.d.next_run_ns().unwrap();
            assert_eq!(due, 11 + BYTES as u64 * MEMORY_BYTE_NS);
            assert!((2_000_000..=4_000_000).contains(&(due-11)));
            r.run(due-1);
            assert_eq!(r.r(6, CRTB), BYTES);
            assert_eq!(r.ram.bytes[0x30001], 0);
            assert!(r.irqs.pulses.is_empty());
            r.run(due);
            for i in 0..BYTES as usize { assert_eq!(r.ram.bytes[0x30000+i], if fixed { (i % 4) as u8 } else { i as u8 }); }
            assert_eq!(r.r(6, CHSTAT), CHSTAT_END | CHSTAT_TC);
            assert_eq!(r.irqs.pulses, [map::DMAC_DMAINT0_IRQ+6]);
        }
    }

    #[test]
    fn software_trigger_does_not_accelerate_single_mode_or_peripheral_channels() {
        for ch in [1, 3, 5, 8, 9, 12, 13, 14, 15] {
            let mut r = Rig::new();
            r.w(0, ch, CHCFG, CHCFG_TM | CHCFG_DAD);
            r.w(0, ch, 0, 0x2000_0000);
            r.w(0, ch, 4, 0xe000_0000);
            r.w(0, ch, 8, 128);
            r.w(10, ch, CHCTRL, CHCTRL_SETEN | CHCTRL_STG);
            assert_eq!(r.d.next_run_ns(), Some(10 + 128 * PACED_BYTE_NS));
        }
        let mut r = Rig::new();
        r.w(0, 6, CHCFG, 6); // TM=0, memory on both sides
        r.w(0, 6, 0, 0x2000_0000);
        r.w(0, 6, 4, 0x2000_8000);
        r.w(0, 6, 8, 128);
        r.w(10, 6, CHCTRL, CHCTRL_SETEN | CHCTRL_STG);
        assert_eq!(r.d.next_run_ns(), Some(10 + 128 * PACED_BYTE_NS));
    }

    /// A board may put a device window behind `GuestMem` so a channel can
    /// stream it in bulk (the IC-9700's scope SRAM, whose every read is
    /// counted as one the firmware made). Classifying such a channel asks
    /// the memory, so the window keeps the peripheral pace and the question
    /// moves nothing: the row's byte count is the transfer's alone.
    #[test]
    fn software_block_from_a_device_window_is_asked_about_not_read() {
        struct Window { ram: Ram, reads: usize }
        impl GuestMem for Window {
            fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()> {
                if addr >> 24 == 0x04 { self.reads += out.len(); out.fill(0x5a); return Ok(()); }
                self.ram.read(addr, out)
            }
            fn write(&mut self, addr: u32, data: &[u8]) -> Result<(), ()> { self.ram.write(addr, data) }
            fn is_memory(&mut self, addr: u32) -> bool { addr >> 24 != 0x04 && self.ram.is_memory(addr) }
        }
        let mut m = Window { ram: Ram::new(0x2000_0000, 0x10000), reads: 0 };
        let mut d = Dmac::new();
        let (dmars, mut irqs, mut port) = (Dmars::new(), Irqs::default(), Regs::default());
        // Channel 1 as the IC-9700 sets it up for a 476-byte sweep row.
        let base = CH_STRIDE as u32;
        for (o, v) in [(CHCFG, 0x0042_2401), (0, 0x0400_0840), (4, 0x2000_1000), (8, 476)] {
            d.write(&at(0), base + o as u32, 4, v);
        }
        d.write(&at(10), base + CHCTRL as u32, 4, CHCTRL_SETEN | CHCTRL_STG);
        d.run(&at(10), &mut irqs, &mut m, &dmars, &mut port);
        assert_eq!(d.next_run_ns(), Some(10 + 476 * PACED_BYTE_NS));
        assert_eq!(m.reads, 0, "classification moved no bytes");
        d.run(&at(10 + 476 * PACED_BYTE_NS), &mut irqs, &mut m, &dmars, &mut port);
        assert_eq!(m.reads, 476);
        assert!(m.ram.bytes[0x1000..0x1000 + 476].iter().all(|&b| b == 0x5a));
        assert_eq!(d.read(&at(0), base + CHSTAT as u32, 4) & (CHSTAT_END | CHSTAT_TC), CHSTAT_END | CHSTAT_TC);
    }

    fn tact_en(r: &mut Rig, ch: usize, t: u64) -> u32 {
        r.d.read(&at(t), (ch / 8 * 0x400 + ch % 8 * CH_STRIDE + CHSTAT) as u32, 4) & (CHSTAT_EN | CHSTAT_TACT | CHSTAT_SUS)
    }

    /// SSIF0 RX on ch3 as E1.50 sets it up (CHCFG 0x61122263, DMARS 0xe2),
    /// N0 at 0x2000_1000 and N1 at 0x2000_2000, 0x240 bytes each.
    fn ssif_rx(r: &mut Rig) {
        const RDR: u32 = 0xe820_b01c;
        r.d.connect(0xe2);
        r.dmars.write(&at(0), 4, 4, 0xe2 << 16);
        r.w(0, 3, CHCFG, 0x6112_2263);
        for (o, v) in [(0x00, RDR), (0x04, 0x2000_1000), (0x08, 0x240), (0x0c, RDR), (0x10, 0x2000_2000), (0x14, 0x240)] {
            r.w(0, 3, o, v);
        }
        r.w(0, 3, CHCTRL, CHCTRL_SETEN);
    }

    #[test]
    fn tact_shows_a_transaction_under_way_as_the_radio_did() {
        // The hand-over: ch0 armed on DREQ0, never served, read 0x01; the
        // SSIF streams 0x05 (EN|TACT) between requests.
        let mut r = Rig::new();
        r.d.dreq0_idle = true;
        r.w(0, 0, CHCFG, 0x0057_4220);
        r.w(0, 0, 0x08, 64);
        r.w(0, 0, CHCTRL, CHCTRL_SETEN);
        assert_eq!(tact_en(&mut r, 0, 0), CHSTAT_EN, "armed, nothing moved");
        ssif_rx(&mut r);
        assert_eq!(tact_en(&mut r, 3, 0), CHSTAT_EN, "no request yet");
        r.port.rx.extend(0..10);
        assert_eq!(r.req(0xe2, 10), 10);
        assert_eq!(tact_en(&mut r, 3, 0), CHSTAT_EN | CHSTAT_TACT);
        // A single set that finishes ends the transaction.
        r.w(0, 6, CHCFG, 0x0000_0006);
        r.w(0, 6, 0x00, 0x2000_0000);
        r.w(0, 6, 0x04, 0x2000_8000);
        r.w(0, 6, 0x08, 16);
        r.w(100, 6, CHCTRL, CHCTRL_SETEN);
        assert_eq!(tact_en(&mut r, 6, 100), CHSTAT_EN | CHSTAT_TACT, "time-paced: under way from SETEN");
        r.run(100 + 16 * PACED_BYTE_NS);
        assert_eq!(tact_en(&mut r, 6, 0), 0);
    }

    // A test-dma-slow-stop build holds TACT past these.
    #[cfg(not(feature = "test-dma-slow-stop"))]
    #[test]
    fn a_bare_clren_lets_the_unit_in_flight_land_before_tact_drops() {
        let mut r = Rig::new();
        ssif_rx(&mut r);
        r.port.rx.extend(0..10);
        assert_eq!(r.req(0xe2, 10), 10);
        r.w(1_000, 3, CHCTRL, CHCTRL_CLREN);
        assert_eq!(tact_en(&mut r, 3, 1_000), CHSTAT_TACT, "EN clears at once, TACT does not");
        // The next request completes the unit in flight: one word more,
        // into the buffer the guest believed it had back.
        r.port.rx.extend([0xabcd, 0xef01]);
        assert_eq!(r.req(0xe2, 2), 1);
        assert_eq!(&r.ram.bytes[0x1028..0x102c], &0xabcdu32.to_le_bytes());
        assert_eq!(&r.ram.bytes[0x102c..0x1030], &[0; 4], "only one unit");
        assert_eq!(tact_en(&mut r, 3, 1_000), 0, "stopped");
        assert_eq!(r.r(3, CHSTAT) & (CHSTAT_END | CHSTAT_TC), 0, "a stopped transfer does not end");
        assert!(r.irqs.pulses.is_empty());
        assert_eq!(r.req(0xe2, 1), 0);
        assert_eq!(r.d.next_run_ns(), None);
    }

    // A test-dma-slow-stop build holds TACT past these.
    #[cfg(not(feature = "test-dma-slow-stop"))]
    #[test]
    fn a_stopped_channel_whose_source_is_silent_drops_tact_after_one_unit() {
        let mut r = Rig::new();
        ssif_rx(&mut r);
        r.port.rx.extend(0..4);
        r.req(0xe2, 4);
        r.w(1_000, 3, CHCTRL, CHCTRL_CLREN);
        let by = 1_000 + 4 * PACED_BYTE_NS;
        assert_eq!(r.d.next_run_ns(), Some(by));
        r.run(by - 1);
        assert_eq!(tact_en(&mut r, 3, by - 1), CHSTAT_TACT);
        r.run(by);
        assert_eq!(tact_en(&mut r, 3, by), 0);
        assert_eq!(&r.ram.bytes[0x1010..0x1014], &[0; 4], "nothing moved");
        assert!(!r.d.requesting());
    }

    // A test-dma-slow-stop build holds TACT past these.
    #[cfg(not(feature = "test-dma-slow-stop"))]
    #[test]
    fn a_time_paced_stop_moves_one_unit_a_unit_later() {
        // ch3 not connected: paced, 32-bit units to a fixed register.
        let mut r = Rig::new();
        r.ram.bytes[..8].copy_from_slice(&[1, 0, 0, 0, 2, 0, 0, 0]);
        r.w(0, 3, CHCFG, 0x0022_2160);
        r.w(0, 3, 0x00, 0x2000_0000);
        r.w(0, 3, 0x04, 0xfcfe_3108);
        r.w(0, 3, 0x08, 1 << 20);
        r.w(10, 3, CHCTRL, CHCTRL_SETEN);
        r.w(20, 3, CHCTRL, CHCTRL_CLREN);
        assert_eq!(tact_en(&mut r, 3, 20), CHSTAT_TACT);
        let by = 20 + 4 * PACED_BYTE_NS;
        r.run(by - 1);
        assert!(r.port.written.is_empty());
        r.run(by);
        assert_eq!(r.port.written, [(0xfcfe_3108, 1)]);
        assert_eq!(tact_en(&mut r, 3, by), 0);
        assert_eq!(r.r(3, CRTB), (1 << 20) - 4);
        assert!(r.irqs.pulses.is_empty());
        // SETEN starts afresh, without waiting for a stop it overtakes.
        r.w(by, 3, CHCTRL, CHCTRL_CLREN);
        r.w(by, 3, CHCTRL, CHCTRL_SETEN);
        r.w(by + 1, 3, CHCTRL, CHCTRL_CLREN);
        r.w(by + 1, 3, CHCTRL, CHCTRL_SETEN);
        assert_eq!(tact_en(&mut r, 3, by + 1), CHSTAT_EN | CHSTAT_TACT);
        assert_eq!(r.r(3, CRTB), 1 << 20);
    }

    // A test-dma-slow-stop build holds TACT past these.
    #[cfg(not(feature = "test-dma-slow-stop"))]
    #[test]
    fn the_manuals_stop_procedure_moves_nothing_after_sus() {
        // §9.7.11 (2)(d): SETSUS, poll SUS, CLREN, poll TACT, SWRST.
        let mut r = Rig::new();
        ssif_rx(&mut r);
        r.port.rx.extend(0..10);
        r.req(0xe2, 10);
        r.w(1_000, 3, CHCTRL, CHCTRL_SETSUS);
        assert_eq!(tact_en(&mut r, 3, 1_000), CHSTAT_EN | CHSTAT_TACT | CHSTAT_SUS, "SUS at once");
        assert_eq!(r.d.read(&at(0), DSTAT_SUS as u32, 4), 1 << 3);
        r.port.rx.extend(100..110);
        assert_eq!(r.req(0xe2, 10), 0, "suspended: no requests served");
        r.w(1_000, 3, CHCTRL, CHCTRL_CLREN);
        assert_eq!(tact_en(&mut r, 3, 1_000), 0, "CLREN after SUS: stopped outright");
        assert_eq!(r.req(0xe2, 10), 0);
        assert_eq!(r.r(3, CRTB), 0x240 - 40);
        r.w(1_000, 3, CHCTRL, CHCTRL_SWRST);
        assert_eq!(r.r(3, CHSTAT), 0);
        assert_eq!(r.d.next_run_ns(), None);
    }

    #[test]
    fn clrsus_resumes_and_a_paced_set_loses_the_pause() {
        let mut r = Rig::new();
        ssif_rx(&mut r);
        r.port.rx.extend(0..20);
        r.req(0xe2, 10);
        r.w(0, 3, CHCTRL, CHCTRL_SETSUS);
        assert_eq!(r.req(0xe2, 10), 0);
        r.w(0, 3, CHCTRL, CHCTRL_CLRSUS);
        assert_eq!(tact_en(&mut r, 3, 0), CHSTAT_EN | CHSTAT_TACT);
        assert_eq!(r.req(0xe2, 10), 10);
        // Time-paced: a 1000-byte copy suspended for 1 ms ends 1 ms late.
        r.w(0, 6, CHCFG, 0x0000_0006);
        r.w(0, 6, 0x00, 0x2000_0000);
        r.w(0, 6, 0x04, 0x2000_8000);
        r.w(0, 6, 0x08, 1000);
        r.w(0, 6, CHCTRL, CHCTRL_SETEN);
        let due = 1000 * PACED_BYTE_NS;
        r.w(10, 6, CHCTRL, CHCTRL_SETSUS);
        assert_eq!(r.d.next_run_ns(), None, "nothing due while suspended");
        r.w(1_000_010, 6, CHCTRL, CHCTRL_CLRSUS);
        assert_eq!(r.d.next_run_ns(), Some(due + 1_000_000));
        // SETSUS on a channel not enabled is ignored.
        r.w(0, 7, CHCTRL, CHCTRL_SETSUS);
        assert_eq!(tact_en(&mut r, 7, 0), 0);
    }

    #[cfg(feature = "test-dma-slow-stop")]
    #[test]
    fn a_test_build_holds_tact_longer() {
        let mut r = Rig::new();
        r.w(0, 3, CHCFG, 0x0022_2160);
        r.w(0, 3, 0x08, 1 << 20);
        r.w(10, 3, CHCTRL, CHCTRL_SETEN);
        r.w(20, 3, CHCTRL, CHCTRL_CLREN);
        r.run(20 + 4 * PACED_BYTE_NS);
        let held = crate::test_stimulus::DMA_STOP_CH.is_none_or(|c| c == 3);
        assert_eq!(tact_en(&mut r, 3, 20 + 4 * PACED_BYTE_NS), if held { CHSTAT_TACT } else { 0 }, "EN clear, TACT held");
        if let Some(ms) = crate::test_stimulus::DMA_STOP_MS {
            assert_eq!(tact_en(&mut r, 3, 20 + ms * 1_000_000), 0, "released on schedule");
        }
    }

    #[test]
    fn ch0_starts_on_seten_not_on_n0tb() {
        // The IC-7300's FUN_200b5dc0: N0SA, N0DA, N0TB, (busy flag), then
        // CHCTRL |= SETEN. Source RAM, destination the port-2 PSR, 32-bit
        // units with the destination fixed (CHCFG 0x00222160).
        let mut r = Rig::new();
        for (i, w) in [0x0001_0001u32, 0x0001_0000, 0x0002_0002].iter().enumerate() {
            r.ram.bytes[0x100 + 4 * i..0x104 + 4 * i].copy_from_slice(&w.to_le_bytes());
        }
        r.w(0, 0, CHCFG, 0x0022_2160);
        r.w(0, 0, 0x00, 0x2000_0100);
        r.w(0, 0, 0x04, 0xfcfe_3108);
        r.w(0, 0, 0x08, 12);
        assert_eq!(r.d.next_run_ns(), None, "N0TB alone starts nothing");
        r.w(10, 0, CHCTRL, CHCTRL_SETEN);
        assert_eq!(r.r(0, CHCTRL), 0, "CHCTRL reads 0");
        assert_eq!(r.r(0, CHSTAT) & CHSTAT_EN, 1);
        let due = r.d.next_run_ns().unwrap();
        assert_eq!(due, 10 + 12 * PACED_BYTE_NS, "paced: nothing models its MTU2 trigger");
        r.run(due - 1);
        assert!(r.port.written.is_empty() && r.irqs.pulses.is_empty(), "asynchronous");
        r.run(due);
        assert_eq!(r.port.written, [(0xfcfe_3108, 0x0001_0001), (0xfcfe_3108, 0x0001_0000), (0xfcfe_3108, 0x0002_0002)], "each word to the one fixed register");
        assert_eq!(r.irqs.pulses, [map::DMAC_DMAINT0_IRQ]);
        assert_eq!(r.r(0, CHSTAT), CHSTAT_END | CHSTAT_TC);
        // The ISR's read-modify-write of CHCTRL clears and does not restart.
        let v = r.r(0, CHCTRL) | 0x62;
        r.w(due, 0, CHCTRL, v);
        assert_eq!(r.r(0, CHSTAT), 0);
        assert_eq!(r.d.next_run_ns(), None);
    }

    #[test]
    fn memory_copy_and_current_registers() {
        let mut r = Rig::new();
        for i in 0..1000 {
            r.ram.bytes[i] = i as u8;
        }
        r.w(0, 6, CHCFG, 0x0000_0006); // 8-bit, both incrementing
        r.w(0, 6, 0x00, 0x2000_0000);
        r.w(0, 6, 0x04, 0x2000_8000);
        r.w(0, 6, 0x08, 1000);
        r.w(0, 6, CHCTRL, CHCTRL_SETEN);
        assert_eq!(r.r(6, CRTB), 1000);
        r.run(1000 * PACED_BYTE_NS);
        assert_eq!(&r.ram.bytes[0x8000..0x8000 + 1000], &r.ram.bytes[..1000].to_vec()[..]);
        assert_eq!(r.r(6, CRTB), 0);
        assert_eq!(r.r(6, CRDA), 0x2000_8000 + 1000);
        assert_eq!(r.irqs.pulses, [map::DMAC_DMAINT0_IRQ + 6]);
        assert_eq!(r.d.read(&at(0), DSTAT_END as u32, 4), 0x40, "DSTAT_END_0_7 bit 6");
    }

    #[test]
    fn requested_rspi_pair_moves_only_on_requests() {
        // The 7300's band-scope sweep: ch2 writes a fixed 0x00 to SPDR2
        // (DMARS 0x129, REQD, both fixed: CHCFG 0x0030026a), ch1 reads
        // SPDR2 into RAM (0x12a, CHCFG 0x00100261).
        const SPDR2: u32 = 0xe800_d804;
        let mut r = Rig::new();
        r.d.connect(0x129);
        r.d.connect(0x12a);
        r.dmars.write(&at(0), 0, 4, 0x012a << 16); // ch1 in DMARS0's high half
        r.dmars.write(&at(0), 4, 4, 0x0129); // ch2 in DMARS1's low half
        assert_eq!((r.dmars.code(1), r.dmars.code(2)), (0x12a, 0x129));
        r.w(0, 1, CHCFG, 0x0010_0261);
        r.w(0, 1, 0x00, SPDR2);
        r.w(0, 1, 0x04, 0x2000_0400);
        r.w(0, 1, 0x08, 4);
        r.w(0, 2, CHCFG, 0x0030_026a);
        r.w(0, 2, 0x00, 0x2000_0000);
        r.w(0, 2, 0x04, SPDR2);
        r.w(0, 2, 0x08, 4);
        r.w(0, 1, CHCTRL, CHCTRL_SETEN);
        r.w(0, 2, CHCTRL, CHCTRL_SETEN);
        assert_eq!(r.d.next_run_ns(), None, "nothing scheduled: the RSPI paces it");
        r.run(1_000_000);
        assert!(r.port.written.is_empty());
        // What the glue does: SPTEF -> one TX byte, which clocks one RX
        // byte in -> SPRF -> one RX read.
        for b in [0x11, 0x22, 0x33, 0x44] {
            assert_eq!(r.req(0x129, 1), 1);
            r.port.rx.push_back(b);
            assert_eq!(r.req(0x12a, 1), 1);
        }
        assert_eq!(r.port.written, [(SPDR2, 0); 4]);
        assert_eq!(&r.ram.bytes[0x400..0x404], &[0x11, 0x22, 0x33, 0x44]);
        assert_eq!(r.irqs.pulses, [map::DMAC_DMAINT0_IRQ + 2, map::DMAC_DMAINT0_IRQ + 1]);
        assert_eq!(r.req(0x129, 1), 0, "finished channels take no more");
    }

    #[test]
    fn a_continuous_channel_not_rearmed_ends_after_the_next_set() {
        const RDR: u32 = 0xe820_b01c;
        let mut r = Rig::new();
        r.d.strict_ren = true;
        r.d.connect(0xe2);
        r.dmars.write(&at(0), 4, 4, 0xe2 << 16);
        r.w(0, 3, CHCFG, 0x6112_2263);
        for (o, v) in [(0x00, RDR), (0x04, 0x2000_1000), (0x08, 0x240), (0x0c, RDR), (0x10, 0x2000_2000), (0x14, 0x240)] {
            r.w(0, 3, o, v);
        }
        r.w(0, 3, CHCTRL, CHCTRL_SETEN);
        r.port.rx.extend(0..288);
        // Two sets' worth at once: the burst stops at the switch, as the
        // guest would have run before the next set filled.
        assert_eq!(r.req(0xe2, 288), 144);
        assert_eq!(r.req(0xe2, 144), 0, "held for the guest");
        assert!(!r.d.requesting(), "not waiting on its source meanwhile");
        // The guest looks and does not re-arm: the hold ends, and so does
        // the channel when N1 completes with REN clear.
        for _ in 0..HOLD_READS {
            assert_ne!(r.r(3, CHSTAT) & CHSTAT_EN, 0);
        }
        assert_eq!(r.req(0xe2, 144), 144);
        assert_eq!(r.r(3, CHSTAT) & CHSTAT_EN, 0, "N1 completed with REN clear: the channel ended");
        assert_eq!(r.d.ren_ends, 1);
        assert_eq!(r.req(0xe2, 144), 0);
        // Nobody looking at all: the hold lapses after HOLD_MAX_NS.
        let mut r = Rig::new();
        r.d.strict_ren = true;
        ssif_rx(&mut r);
        r.port.rx.extend(0..288);
        r.req(0xe2, 144);
        assert_eq!(r.req(0xe2, 144), 0);
        assert_eq!(r.d.next_run_ns(), Some(HOLD_MAX_NS), "the hold's end is a deadline");
        r.run(HOLD_MAX_NS);
        assert_eq!(r.req(0xe2, 144), 144);
        assert_eq!(r.r(3, CHSTAT) & CHSTAT_EN, 0);
    }

    #[test]
    fn a_backlog_after_a_guest_pause_keeps_a_stream_its_pump_rearms() {
        // hv kept the guest off the CPU for 10 ms while guest time ran:
        // thirteen sets of SSIF words wait at once. E1.50's pump re-arms
        // each set as it sees it, and must not find its channel ended.
        let mut r = Rig::new();
        r.d.strict_ren = true;
        ssif_rx(&mut r);
        r.port.rx.extend(0..144 * 13);
        let mut moved = 0;
        for tick in 0..20 {
            moved += r.req(0xe2, 144 * 13);
            // The 250 us tick: CHSTAT, CLREND, CHCFG |= REN | DEM.
            if r.r(3, CHSTAT) & CHSTAT_END != 0 {
                r.w(tick, 3, CHCTRL, CHCTRL_CLREND);
                let cfg = r.r(3, CHCFG) | 0x4100_0000;
                r.w(tick, 3, CHCFG, cfg);
            }
        }
        assert_eq!(moved, 144 * 20, "a set per tick: the port never runs dry");
        assert_ne!(r.r(3, CHSTAT) & CHSTAT_EN, 0, "still streaming");
        assert_eq!(r.d.ren_ends, 0);
    }

    #[test]
    fn continuous_stream_alternates_sets_and_keeps_en() {
        // SSIF0 RX on ch3: REN|RSW|DEM, 32-bit, N0/N1 each 0x240 bytes
        // (CHCFG 0x61122263), DMARS 0xe2; the SSIF offers 144 words per
        // 750 us.
        const RDR: u32 = 0xe820_b01c;
        let mut r = Rig::new();
        r.d.strict_ren = true;
        r.d.connect(0xe2);
        r.dmars.write(&at(0), 4, 4, 0xe2 << 16);
        r.w(0, 3, CHCFG, 0x6112_2263);
        r.w(0, 3, 0x00, RDR);
        r.w(0, 3, 0x04, 0x2000_1000);
        r.w(0, 3, 0x08, 0x240);
        r.w(0, 3, 0x0c, RDR);
        r.w(0, 3, 0x10, 0x2000_2000);
        r.w(0, 3, 0x14, 0x240);
        r.w(0, 3, CHCTRL, CHCTRL_SETEN);
        r.port.rx.extend(0..144);
        assert_eq!(r.req(0xe2, 144), 144);
        assert_eq!(r.r(3, CHSTAT), CHSTAT_EN | CHSTAT_TACT | CHSTAT_END | CHSTAT_TC | CHSTAT_SR, "N0 full, N1 next");
        assert_eq!(&r.ram.bytes[0x1004..0x1008], &1u32.to_le_bytes());
        // The switch cleared REN, and DEM, as on silicon, and turned RSEL
        // to the set next.
        assert_eq!(r.r(3, CHCFG) & (CHCFG_REN | CHCFG_DEM), 0);
        assert_ne!(r.r(3, CHCFG) & CHCFG_RSEL, 0, "N1 next");
        // The 250 us tick's pump takes the buffer, clears END and sets
        // REN | DEM again (0x41000000).
        r.w(0, 3, CHCTRL, CHCTRL_CLREND);
        let cfg = r.r(3, CHCFG) | 0x4100_0000;
        r.w(0, 3, CHCFG, cfg);
        r.port.rx.extend(1000..1144);
        assert_eq!(r.req(0xe2, 144), 144);
        assert_eq!(r.r(3, CHSTAT), CHSTAT_EN | CHSTAT_TACT | CHSTAT_END | CHSTAT_TC, "N1 full, N0 next");
        assert_eq!(r.r(3, CHCFG) & CHCFG_RSEL, 0, "N0 next");
        assert_eq!(&r.ram.bytes[0x2000..0x2004], &1000u32.to_le_bytes());
        assert!(r.irqs.pulses.is_empty(), "DEM: no DMAINT");
        // Not taken in time: an overrun is counted, the stream carries on.
        let cfg = r.r(3, CHCFG) | 0x4100_0000;
        r.w(0, 3, CHCFG, cfg);
        r.port.rx.extend(0..144);
        r.req(0xe2, 144);
        assert_eq!(r.d.overruns, 1);
        r.w(0, 3, CHCTRL, CHCTRL_CLREN);
        assert_eq!(r.r(3, CHSTAT) & CHSTAT_EN, 0);
        assert_eq!(r.req(0xe2, 144), 1, "the unit in flight");
        assert_eq!(r.req(0xe2, 144), 0);
    }

    #[test]
    fn unreachable_address_is_a_bus_error() {
        let mut r = Rig::new();
        r.w(0, 15, CHCFG, 0x0022_2000);
        r.w(0, 15, 0x00, 0x2000_0000);
        r.w(0, 15, 0x04, 0x5000_0000); // nothing there
        r.w(0, 15, 0x08, 4);
        r.w(0, 15, CHCTRL, CHCTRL_SETEN);
        r.run(1_000_000);
        assert_eq!(r.r(15, CHSTAT) & (CHSTAT_EN | CHSTAT_ER), CHSTAT_ER);
        assert!(r.irqs.pulses.is_empty());
        assert_eq!(r.d.read(&at(0), 0x400 + DSTAT_ER as u32, 4), 0x80, "DSTAT_ER_8_15 bit 7");
    }
    // Freeze the pre-optimisation byte conversion as a differential oracle.
    fn reference_stream(c: &Chan, bytes: u32, code: u32, mem: &mut dyn GuestMem, port: &mut dyn DmaPort) -> Option<bool> {
        let unit = c.unit();
        let (sad, dad) = (c.chcfg & CHCFG_SAD != 0, c.chcfg & CHCFG_DAD != 0);
        if unit > 4 || sad == dad {
            return None;
        }
        let (reg, mem_at) = if sad { (c.sa(), c.da() + c.done) } else { (c.da(), c.sa() + c.done) };
        let mut probe = [0u8; 4];
        // The fixed side must be a register and the other memory.
        if mem.read(reg, &mut probe[..unit as usize]).is_ok() || mem.read(mem_at, &mut probe[..unit as usize]).is_err() {
            return None;
        }
        // A whole SSIF set (144 words) in one go.
        const CHUNK: usize = 256;
        let mut words = [0u32; CHUNK];
        let mut buf = [0u8; CHUNK * 4];
        let u = unit as usize;
        let total = (bytes / unit) as usize;
        let mut i = 0;
        while i < total {
            let n = (total - i).min(CHUNK);
            let at = mem_at + (i * u) as u32;
            if sad {
                if !port.read_many(code, reg, unit as u8, &mut words[..n]) {
                    return Some(false);
                }
                if u == 4 {
                    // The audio streams' case, kept free of a variable-length
                    // copy per word.
                    for (b, w) in buf.chunks_exact_mut(4).zip(&words[..n]) {
                        b.copy_from_slice(&w.to_le_bytes());
                    }
                } else {
                    for (k, w) in words[..n].iter().enumerate() {
                        buf[k * u..(k + 1) * u].copy_from_slice(&w.to_le_bytes()[..u]);
                    }
                }
                if mem.write(at, &buf[..n * u]).is_err() {
                    return Some(false);
                }
            } else {
                if mem.read(at, &mut buf[..n * u]).is_err() {
                    return Some(false);
                }
                if u == 4 {
                    for (b, w) in buf.chunks_exact(4).zip(&mut words[..n]) {
                        *w = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                    }
                } else {
                    for (k, w) in words[..n].iter_mut().enumerate() {
                        let mut b = [0u8; 4];
                        b[..u].copy_from_slice(&buf[k * u..(k + 1) * u]);
                        *w = u32::from_le_bytes(b);
                    }
                }
                if !port.write_many(code, reg, unit as u8, &words[..n]) {
                    return Some(false);
                }
            }
            i += n;
        }
        Some(true)
    }

    #[test]
    fn native_word_stream_matches_original_at_chunks_and_bus_errors() {
        struct CheckedMem {
            ram: Ram,
            reads: Vec<(u32, usize)>,
            writes: Vec<(u32, usize)>,
            fail: Option<usize>,
        }
        impl GuestMem for CheckedMem {
            fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()> {
                self.reads.push((addr, out.len()));
                if self.fail == Some(self.reads.len()) { return Err(()) }
                self.ram.read(addr, out)
            }
            fn write(&mut self, addr: u32, data: &[u8]) -> Result<(), ()> {
                self.writes.push((addr, data.len()));
                if self.fail == Some(self.writes.len()) { return Err(()) }
                self.ram.write(addr, data)
            }
        }
        // Includes both directions, narrow fallbacks, a partial last chunk,
        // and failures at the probes, first bulk access and later chunks.
        for width in [1u32, 2, 4] {
            for rx in [false, true] {
                for count in [0u32, 1, 144, 255, 256, 257, 600] {
                    for fail in [None, Some(1), Some(2), Some(3), Some(4)] {
                        let mut c = Chan::new();
                        c.chcfg = if rx { CHCFG_SAD } else { CHCFG_DAD }
                            | (width.trailing_zeros() << 12) | (width.trailing_zeros() << 16);
                        c.next[0] = if rx { 0xe000_0000 } else { 0x2000_0001 };
                        c.next[1] = if rx { 0x2000_0001 } else { 0xe000_0000 };
                        c.done = width; // Also exercise an unaligned memory address.
                        let make_mem = || {
                            let mut ram = Ram::new(0x2000_0000, 4096);
                            for (i, b) in ram.bytes.iter_mut().enumerate() { *b = (i * 37) as u8; }
                            CheckedMem { ram, reads: Vec::new(), writes: Vec::new(), fail }
                        };
                        let make_port = || {
                            let mut port = Regs::default();
                            port.rx.extend((0..count).map(|i| i.wrapping_mul(0x01020305u32).wrapping_add(0x87654321)));
                            port
                        };
                        let (mut a, mut b) = (make_mem(), make_mem());
                        let (mut pa, mut pb) = (make_port(), make_port());
                        let expected = reference_stream(&c, count * width, 0, &mut a, &mut pa);
                        let got = stream(&c, count * width, 0, &mut b, &mut pb);
                        assert_eq!(got, expected, "width={width} rx={rx} count={count} fail={fail:?}");
                        assert_eq!(a.ram.bytes, b.ram.bytes);
                        assert_eq!(a.reads, b.reads);
                        assert_eq!(a.writes, b.writes);
                        assert_eq!(pa.written, pb.written);
                        assert_eq!(pa.rx, pb.rx);
                    }
                }
            }
        }
    }

}
