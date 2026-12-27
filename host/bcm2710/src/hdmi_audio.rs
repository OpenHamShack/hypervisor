//! HDMI audio: the radio's speaker on the TV. The MAI (the HDMI block's
//! audio input) is fed IEC 60958 subframes by a DMA ring, inside the HDMI
//! stream the firmware already runs for the picture; a player on core 2
//! keeps the ring filled from an `hv_core::pcm::Ring` that the guest's
//! core fills.
//!
//! Borrowed from a sibling kernel project (same owner): its HDMI audio
//! driver, DMA ring, packet framing and IEC 60958 helper library,
//! cut down to one fixed stream and without an allocator. It played a
//! 440 Hz tone at 439.9 Hz through the test host's capture stick on this very
//! board (sibling kernel's hardware notes, 5 November). Its register facts -
//! the MAI and packet-RAM addresses, bit fields, the fixed values and the
//! start-up order - come from Linux's vc4 driver (GPL-2.0) as facts only,
//! no code; that project's LICENSES/vc4-hdmi-audio-facts.txt records the
//! audit, and docs/hw/hdmi-audio.md restates them with their sources. The
//! IEC 60958 layout, the InfoFrame and the audio clock regeneration (N,
//! CTS) are from the IEC, HDMI and CEA-861 standards. It needs
//! `hdmi_drive=2` in config.txt: a DVI link carries no audio.
//!
//! **Why core 2.** Everything here would otherwise be core 0's: encoding a
//! 256-frame buffer every 5.3 ms, and polling the DMA. Core 0 is the
//! guest's and core 1 the renderer's; core 2 was idle. The player takes no
//! interrupts (the started core polls, `smp`), and core 0 never waits for
//! it: the ring between them is lock-free and drops on overflow.
//!
//! **Latency.** The DMA ring is 4 buffers of 256 frames (5.3 ms each), so
//! a buffer is filled about 3 buffers (16 ms) before it plays; the player
//! keeps `TARGET` samples (20 ms) in hand in the PCM ring to ride over the
//! guest's bursts (36 samples per 750 us set, and a stall of up to ~13 ms
//! when an OpenVG slice holds EL2), and steers to it by dropping or
//! repeating one sample a buffer, and by re-centring when far off.
//! `Stats` reports the fill it saw, so the latency is measured, not
//! assumed: ring fill + the DMA's queue.
//!
//! Memory: the subframe buffers and control blocks are in hv's .bss
//! (ordinary cacheable RAM below the renderer's GPU memory), cleaned to
//! memory after every write and handed to the DMA by the 0xC000_0000
//! alias, which bypasses the VideoCore's L2.

#[cfg(target_arch = "aarch64")]
use core::sync::atomic::Ordering;
use core::sync::atomic::{AtomicU32, AtomicU64};

/// The rate the MAI is clocked at, and the speaker's.
pub const RATE: u32 = 48_000;
/// Frames per DMA buffer, and buffers in the ring.
pub const PERIOD: usize = 256;
pub const BUFFERS: usize = 4;
/// Samples the player keeps in hand in the PCM ring: 20 ms.
pub const TARGET: usize = 960;
/// The PCM ring the player takes: 85 ms, room for the target and the
/// guest's longest stall with some to spare.
pub const RING: usize = 4096;
pub type SpeakerRing = hv_core::pcm::Ring<RING>;

/// The HDMI state machine clock the firmware runs on the Pi 0-3, which
/// the MAI's sample clock divides.
#[cfg_attr(not(target_arch = "aarch64"), allow(dead_code))]
const HSM_HZ: u64 = 163_682_864;
/// 1080p60's pixel clock (the firmware's mode on the test-host board, where
/// a prior measurement found N 6144, CTS 148500), when the mailbox will not say.
#[cfg_attr(not(target_arch = "aarch64"), allow(dead_code))]
const PIXEL_HZ_DEFAULT: u64 = 148_500_000;

// ---- pure parts, tested on the build host ---------------------------------

/// The MAI's sample clock divider: N / (M + 1) HSM cycles a sample, the
/// pair closest to HSM / rate with N < 2^24 and M + 1 <= 256. Returned as
/// (N, M). Integer arithmetic (EL2 is soft-float): the error of n/d is
/// compared as |n rate - hsm d| / d, cross-multiplied.
pub fn mai_divider(hsm: u64, rate: u64) -> (u32, u32) {
    let mut best: (u64, u64, u64) = (0, 1, u64::MAX); // n, d, |n rate - hsm d|
    for d in 1..=256u64 {
        let n = (hsm * d + rate / 2) / rate;
        if n >= 1 << 24 {
            break;
        }
        let err = (n * rate).abs_diff(hsm * d);
        // err / d < best.err / best.d
        if (err as u128) * (best.1 as u128) < (best.2 as u128) * (d as u128) {
            best = (n, d, err);
        }
    }
    (best.0 as u32, best.1 as u32 - 1)
}

/// Audio clock regeneration (HDMI 1.4, 7.2) for the 8 kHz-multiple rates
/// (the 44.1 kHz family has its own N): N = 128 fs / 1000, and CTS
/// so that 128 fs CTS = f_TMDS N.
pub fn acr(pixel_hz: u64, rate: u64) -> (u32, u32) {
    let n = 128 * rate / 1000;
    let cts = pixel_hz * n / (128 * rate);
    (n as u32, cts as u32)
}

pub const PREAMBLE_Z: u32 = 0x8;
pub const PREAMBLE_X: u32 = 0x2;
pub const PREAMBLE_Y: u32 = 0x4;

/// Channel status (IEC 60958-3): consumer, PCM, copying permitted; byte 3
/// 48 kHz; byte 4 16-bit words. One bit a frame of a 192-frame block.
const STATUS: [u8; 5] = [0x04, 0x00, 0x00, 0x02, 0x02];

/// Encode mono 16-bit `samples` as stereo IEC 60958 subframes (the same
/// sample left and right), in the layout the MAI takes: preamble in bits
/// 0-3, the sample at the top of bits 4-27, validity 28 (0), user 29,
/// channel status 30, even parity over 4-31. `block_pos` is the first
/// frame's place in its 192-frame block; returns the next.
pub fn encode(samples: &[i16], out: &mut [u32], mut block_pos: usize) -> usize {
    for (&s, o) in samples.iter().zip(out.chunks_exact_mut(2)) {
        let byte = block_pos / 8;
        let cs = if byte < STATUS.len() { ((STATUS[byte] >> (block_pos % 8)) & 1) as u32 } else { 0 };
        let word = ((s as u16 as u32) << 12) | cs << 30;
        let parity = (word >> 4).count_ones() & 1;
        let word = word | parity << 31;
        o[0] = word | if block_pos == 0 { PREAMBLE_Z } else { PREAMBLE_X };
        o[1] = word | PREAMBLE_Y;
        block_pos = (block_pos + 1) % 192;
    }
    block_pos
}

/// The audio InfoFrame (CEA-861): type 0x84, version 1, length 10, two
/// channels, everything else "refer to stream header"; as packet-RAM words,
/// each 7-byte subpacket a pair (3 bytes in the first, 4 in the second).
pub fn infoframe_words() -> [u32; 4] {
    let mut f = [0x84u8, 0x01, 0x0A, 0, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    f[3] = 0u8.wrapping_sub(f.iter().fold(0u8, |a, &b| a.wrapping_add(b)));
    let b = |i: usize| f[i] as u32;
    let mut w = [0u32; 4];
    for g in 0..2 {
        let i = g * 7;
        w[2 * g] = b(i) | b(i + 1) << 8 | b(i + 2) << 16;
        w[2 * g + 1] = b(i + 3) | b(i + 4) << 8 | b(i + 5) << 16 | b(i + 6) << 24;
    }
    w
}

/// How the player keeps the PCM ring near `TARGET`: what to take from it
/// for one buffer of `PERIOD` frames, given its fill. `Take(n)` pops n
/// samples and stretches or squeezes them to the period (n = PERIOD +- 1:
/// one sample dropped or repeated, inaudible); `Skip(n)` throws n away
/// first (far too much in hand: re-centre); `Wait` plays silence while the
/// ring fills back up to the target after running dry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plan {
    Take(usize),
    Skip(usize),
    Wait,
}

pub fn plan(fill: usize, running: bool) -> Plan {
    if !running {
        return if fill >= TARGET { Plan::Take(PERIOD) } else { Plan::Wait };
    }
    if fill < PERIOD - 1 {
        Plan::Wait
    } else if fill > 3 * TARGET {
        Plan::Skip(fill - TARGET)
    } else if fill > TARGET + PERIOD {
        Plan::Take(PERIOD + 1)
    } else if fill + PERIOD < TARGET {
        Plan::Take(PERIOD - 1)
    } else {
        Plan::Take(PERIOD)
    }
}

/// `n` samples (PERIOD - 1 ..= PERIOD + 1) fitted to `out` (PERIOD): one
/// dropped or the last repeated.
pub fn fit(src: &[i16], out: &mut [i16; PERIOD]) {
    let n = src.len().min(PERIOD);
    out[..n].copy_from_slice(&src[..n]);
    if n < PERIOD {
        let last = if n > 0 { src[n - 1] } else { 0 };
        out[n..].fill(last);
    }
}

// ---- what the player tells core 0 ------------------------------------------

/// The player's counters, written on core 2 and read by core 0's report.
pub struct Stats {
    pub state: AtomicU32,
    pub buffers: AtomicU64,
    /// Buffers played as silence while waiting for audio.
    pub waits: AtomicU64,
    pub dropped: AtomicU64,
    pub repeated: AtomicU64,
    pub skipped: AtomicU64,
    /// PCM-ring fill at each buffer, summed (for the mean) and the most.
    pub fill_sum: AtomicU64,
    pub fill_max: AtomicU32,
    pub mai_errors: AtomicU32,
    /// The largest sample played since start, and the pixel clock used.
    pub peak: AtomicU32,
    pub pixel_hz: AtomicU32,
}

pub static STATS: Stats = Stats {
    state: AtomicU32::new(0),
    buffers: AtomicU64::new(0),
    waits: AtomicU64::new(0),
    dropped: AtomicU64::new(0),
    repeated: AtomicU64::new(0),
    skipped: AtomicU64::new(0),
    fill_sum: AtomicU64::new(0),
    fill_max: AtomicU32::new(0),
    mai_errors: AtomicU32::new(0),
    peak: AtomicU32::new(0),
    pixel_hz: AtomicU32::new(0),
};

/// `STATS.state`: not started, playing, or why it stopped.
pub const STATE_OFF: u32 = 0;
pub const STATE_PLAYING: u32 = 1;
pub const STATE_NO_INFOFRAME: u32 = 2;
pub const STATE_CORE_FAILED: u32 = 3;

// ---- the hardware ----------------------------------------------------------

#[cfg(target_arch = "aarch64")]
mod hw {
    use super::*;
    use crate::{PERIPH, rd, wr};

    const HD: usize = PERIPH + 0x80_8000;
    const HDMI: usize = PERIPH + 0x90_2000;
    /// The MAI data register as the DMA engine addresses it.
    const MAI_DATA_BUS: u32 = 0x7E80_8020;

    const HD_MAI_CTL: usize = HD + 0x14;
    const HD_MAI_THR: usize = HD + 0x18;
    const HD_MAI_FMT: usize = HD + 0x1C;
    const HD_MAI_SMP: usize = HD + 0x2C;
    const HDMI_MAI_CHANNEL_MAP: usize = HDMI + 0x90;
    const HDMI_MAI_CONFIG: usize = HDMI + 0x94;
    const HDMI_AUDIO_PACKET_CONFIG: usize = HDMI + 0x9C;
    const HDMI_RAM_PACKET_CONFIG: usize = HDMI + 0xA0;
    const HDMI_RAM_PACKET_STATUS: usize = HDMI + 0xA4;
    const HDMI_CRP_CFG: usize = HDMI + 0xA8;
    const HDMI_CTS_0: usize = HDMI + 0xAC;
    const HDMI_CTS_1: usize = HDMI + 0xB0;
    const RAM_PACKET_ENABLE: u32 = 1 << 16;
    /// The audio InfoFrame's packet slot: its type, 0x84, less 0x80.
    const AUDIO_SLOT: usize = 4;

    const MAI_CTL_RESET: u32 = 1 << 0;
    const MAI_CTL_ERRORF: u32 = 1 << 1;
    const MAI_CTL_ERRORE: u32 = 1 << 2;
    const MAI_CTL_ENABLE: u32 = 1 << 3;
    const MAI_CTL_FLUSH: u32 = 1 << 9;
    const MAI_CTL_WHOLSMP: u32 = 1 << 12;
    const MAI_CTL_CHALIGN: u32 = 1 << 13;
    const MAI_CTL_DLATE: u32 = 1 << 15;

    /// DMA channel 2: free of the firmware's (Linux's 0x7f35 mask on this
    /// chip), and the sibling kernel's audio channel. Nothing else here uses DMA.
    const DMA_CH: usize = 2;
    const DMA: usize = PERIPH + 0x7000 + DMA_CH * 0x100;
    const DMA_ENABLE: usize = PERIPH + 0x7FF0;
    const CS: usize = DMA;
    const CONBLK_AD: usize = DMA + 0x04;
    const CS_ACTIVE: u32 = 1 << 0;
    const CS_END: u32 = 1 << 1;
    const CS_INT: u32 = 1 << 2;
    const CS_WAIT_WRITES: u32 = 1 << 28;
    const CS_RESET: u32 = 1 << 31;
    const TI_WAIT_RESP: u32 = 1 << 3;
    const TI_DEST_DREQ: u32 = 1 << 6;
    const TI_SRC_INC: u32 = 1 << 8;
    const DREQ_HDMI: u32 = 17;

    #[repr(C, align(32))]
    #[derive(Clone, Copy)]
    struct ControlBlock {
        ti: u32,
        source: u32,
        dest: u32,
        length: u32,
        stride: u32,
        next: u32,
        _reserved: [u32; 2],
    }

    #[repr(C, align(64))]
    struct Dma {
        cbs: [ControlBlock; BUFFERS],
        bufs: [[u32; 2 * PERIOD]; BUFFERS],
    }

    static mut DMA_MEM: Dma = Dma {
        cbs: [ControlBlock { ti: 0, source: 0, dest: 0, length: 0, stride: 0, next: 0, _reserved: [0; 2] }; BUFFERS],
        bufs: [[0; 2 * PERIOD]; BUFFERS],
    };

    fn bus(p: *const u8) -> u32 {
        crate::memmap::bus(p as usize)
    }

    fn clean(p: *const u8, len: usize) {
        let mut a = p as usize & !63;
        while a < p as usize + len {
            unsafe { core::arch::asm!("dc cvac, {}", in(reg) a) };
            a += 64;
        }
        unsafe { core::arch::asm!("dsb sy") };
    }

    fn ticks() -> u64 {
        hv_core::arch::cntpct_el0()
    }

    fn freq() -> u64 {
        hv_core::arch::cntfrq_el0()
    }

    /// Wait up to 100 ms for the packet slot's status bit to read `set`.
    fn wait_slot(set: bool) -> bool {
        let end = ticks() + freq() / 10;
        while (rd(HDMI_RAM_PACKET_STATUS) & (1 << AUDIO_SLOT) != 0) != set {
            if ticks() > end {
                return false;
            }
        }
        true
    }

    /// Stop the slot, write the InfoFrame once the encoder has let go of
    /// it, start it again. The other slots (the firmware's AVI frame) are
    /// left as they are. False if the encoder never answered: no HDMI
    /// link, or a DVI one.
    fn write_infoframe() -> bool {
        wr(HDMI_RAM_PACKET_CONFIG, rd(HDMI_RAM_PACKET_CONFIG) & !(1 << AUDIO_SLOT));
        if !wait_slot(false) {
            return false;
        }
        for (i, &w) in infoframe_words().iter().enumerate() {
            wr(HDMI + 0x400 + AUDIO_SLOT * 0x24 + 4 * i, w);
        }
        wr(HDMI_RAM_PACKET_CONFIG, rd(HDMI_RAM_PACKET_CONFIG) | RAM_PACKET_ENABLE | 1 << AUDIO_SLOT);
        wait_slot(true)
    }

    /// Which buffer the DMA is on.
    fn position() -> usize {
        let at = rd(CONBLK_AD);
        let d = &raw const DMA_MEM;
        (0..BUFFERS).find(|&k| bus(unsafe { &raw const (*d).cbs[k] } as *const u8) == at).unwrap_or(0)
    }

    /// Set up the MAI and start the ring on silence.
    fn start(pixel_hz: u64) -> bool {
        wr(HD_MAI_CTL, MAI_CTL_RESET | MAI_CTL_FLUSH | MAI_CTL_DLATE | MAI_CTL_ERRORE | MAI_CTL_ERRORF);
        let (n, m) = mai_divider(HSM_HZ, RATE as u64);
        wr(HD_MAI_SMP, n << 8 | m);
        // DREQ and panic thresholds as the firmware sets them for <= 48 kHz.
        wr(HD_MAI_THR, 0x1010_1010);
        // PCM, 48 kHz.
        wr(HD_MAI_FMT, 2 << 16 | 9 << 8);
        // Bit- and format-reversed IEC 60958, channels 0 and 1.
        wr(HDMI_MAI_CONFIG, 1 << 27 | 1 << 26 | 0b11);
        wr(HDMI_MAI_CHANNEL_MAP, 1 << 3);
        // Zero data for flat samples and idle channels, B-frame identifier
        // 8, channels 0 and 1.
        wr(HDMI_AUDIO_PACKET_CONFIG, 1 << 29 | 1 << 24 | 0x8 << 10 | 0b11);
        let (n_acr, cts) = acr(pixel_hz, RATE as u64);
        wr(HDMI_CRP_CFG, 1 << 24 | n_acr);
        wr(HDMI_CTS_0, cts);
        wr(HDMI_CTS_1, cts);
        let info = write_infoframe();
        let d = unsafe { &mut *(&raw mut DMA_MEM) };
        let silence = [0i16; PERIOD];
        let mut pos = 0;
        for k in 0..BUFFERS {
            pos = encode(&silence, &mut d.bufs[k], pos);
        }
        for k in 0..BUFFERS {
            d.cbs[k] = ControlBlock {
                ti: TI_SRC_INC | TI_DEST_DREQ | TI_WAIT_RESP | DREQ_HDMI << 16,
                source: bus(d.bufs[k].as_ptr() as *const u8),
                dest: MAI_DATA_BUS,
                length: (8 * PERIOD) as u32,
                stride: 0,
                next: bus(&d.cbs[(k + 1) % BUFFERS] as *const _ as *const u8),
                _reserved: [0; 2],
            };
        }
        clean(d as *const Dma as *const u8, core::mem::size_of::<Dma>());
        wr(DMA_ENABLE, rd(DMA_ENABLE) | 1 << DMA_CH);
        wr(CS, CS_RESET);
        let end = ticks() + freq() / 100;
        while rd(CS) & CS_RESET != 0 && ticks() < end {}
        wr(CS, CS_END | CS_INT);
        wr(CONBLK_AD, bus(&d.cbs[0] as *const _ as *const u8));
        wr(CS, CS_ACTIVE | CS_WAIT_WRITES | 8 << 16 | 8 << 20);
        wr(HD_MAI_CTL, 2 << 4 | MAI_CTL_WHOLSMP | MAI_CTL_CHALIGN | MAI_CTL_ENABLE);
        crate::uart::print_line(format_args!(
            "audio: HDMI audio started on core 2: MAI clock {n}/{}, N {n_acr}, CTS {cts} (pixel clock {pixel_hz} Hz){}",
            m + 1,
            if info { "" } else { "; the InfoFrame was not taken (no HDMI link, or DVI?)" }
        ));
        info
    }

    pub(super) fn run(ring: &'static SpeakerRing, pixel_hz: u64) -> ! {
        STATS.pixel_hz.store(pixel_hz as u32, Ordering::Relaxed);
        if !start(pixel_hz) {
            STATS.state.store(STATE_NO_INFOFRAME, Ordering::Relaxed);
        } else {
            STATS.state.store(STATE_PLAYING, Ordering::Relaxed);
        }
        let d = &raw mut DMA_MEM;
        let mut next = 0usize;
        let mut block_pos = (BUFFERS * PERIOD) % 192;
        let mut running = false;
        let mut take = [0i16; PERIOD + 1];
        let mut out = [0i16; PERIOD];
        loop {
            if position() == next {
                // The DMA is still on the buffer we would fill: 5.3 ms a
                // buffer, so there is no hurry. Spin quietly.
                for _ in 0..1000 {
                    core::hint::spin_loop();
                }
                continue;
            }
            let _perf = hv_core::perf::Scope::new(hv_core::perf::AUDIO);
            let fill = ring.len();
            STATS.fill_sum.fetch_add(fill as u64, Ordering::Relaxed);
            STATS.fill_max.fetch_max(fill as u32, Ordering::Relaxed);
            match plan(fill, running) {
                Plan::Wait => {
                    running = false;
                    out.fill(0);
                    STATS.waits.fetch_add(1, Ordering::Relaxed);
                }
                Plan::Skip(n) => {
                    ring.skip(n);
                    STATS.skipped.fetch_add(n as u64, Ordering::Relaxed);
                    let got = ring.pop(&mut take[..PERIOD]);
                    fit(&take[..got], &mut out);
                }
                Plan::Take(n) => {
                    running = true;
                    let got = ring.pop(&mut take[..n]);
                    if n > PERIOD {
                        STATS.dropped.fetch_add(1, Ordering::Relaxed);
                    } else if n < PERIOD {
                        STATS.repeated.fetch_add(1, Ordering::Relaxed);
                    }
                    if got > PERIOD {
                        // Drop one from the middle rather than the end.
                        take.copy_within(PERIOD / 2 + 1..got, PERIOD / 2);
                    }
                    fit(&take[..got.min(PERIOD)], &mut out);
                }
            }
            let peak = out.iter().map(|s| s.unsigned_abs() as u32).max().unwrap_or(0);
            STATS.peak.fetch_max(peak, Ordering::Relaxed);
            let buf = unsafe { &mut (*d).bufs[next] };
            block_pos = encode(&out, buf, block_pos);
            clean(buf.as_ptr() as *const u8, 8 * PERIOD);
            next = (next + 1) % BUFFERS;
            STATS.buffers.fetch_add(1, Ordering::Relaxed);
            let e = rd(HD_MAI_CTL) & (MAI_CTL_ERRORE | MAI_CTL_ERRORF);
            if e != 0 {
                STATS.mai_errors.fetch_add(1, Ordering::Relaxed);
                wr(HD_MAI_CTL, rd(HD_MAI_CTL) | e);
            }
        }
    }

    pub(super) extern "C" fn entry(arg: u64) -> ! {
        let ring = unsafe { &*(arg as *const SpeakerRing) };
        // The pixel clock, for CTS: the mailbox's PIXEL clock (9) if it
        // gives a plausible one, else 1080p60's.
        let pixel = crate::mbox::call(0x0003_0002, [9, 0, 0]).map(|v| v[1] as u64).filter(|&hz| (20_000_000..=600_000_000).contains(&hz));
        run(ring, pixel.unwrap_or(PIXEL_HZ_DEFAULT))
    }
}

/// The player core's stack.
#[cfg(target_arch = "aarch64")]
#[repr(C, align(16))]
struct Stack([u8; 64 * 1024]);
#[cfg(target_arch = "aarch64")]
static mut STACK: Stack = Stack([0; 64 * 1024]);

/// Start playing `ring` (48 kHz mono, made on core 0) to HDMI from core 2.
/// Returns at once; the player runs for ever, and `STATS` says how.
#[cfg(target_arch = "aarch64")]
pub fn start(ring: &'static SpeakerRing) -> Result<(), crate::smp::Error> {
    let top = (&raw const STACK) as usize + core::mem::size_of::<Stack>();
    let r = unsafe { crate::smp::start(2, top, hw::entry, ring as *const SpeakerRing as u64) };
    if r.is_err() {
        STATS.state.store(STATE_CORE_FAILED, Ordering::Relaxed);
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sample_clock_is_the_sibling_kernels_proven_pair_and_the_best() {
        let (n, m) = mai_divider(HSM_HZ, 48_000);
        assert_eq!((n, m + 1), (743_393, 218));
        for rate in [32_000u64, 44_100, 48_000] {
            let (n, m) = mai_divider(HSM_HZ, rate);
            assert!(n < 1 << 24 && m < 256);
            let err = |n: u64, d: u64| (n as f64 / d as f64 - HSM_HZ as f64 / rate as f64).abs();
            let e = err(n as u64, m as u64 + 1);
            for d in 1..=256u64 {
                let n2 = (HSM_HZ * d + rate / 2) / rate;
                if n2 < 1 << 24 {
                    assert!(e <= err(n2, d) + 1e-12, "{rate}: {d} is closer");
                }
            }
        }
    }

    #[test]
    fn audio_clock_regeneration_at_148_5_mhz() {
        // 44.1 kHz takes the spec's table value (6272), not 128 fs / 1000:
        // never needed here, the speaker is 48 kHz.
        for (rate, n, cts) in [(32_000, 4096, 148_500), (48_000, 6144, 148_500)] {
            assert_eq!(acr(148_500_000, rate), (n, cts));
            assert_eq!(128 * rate * cts as u64, 148_500_000 * n as u64);
        }
    }

    #[test]
    fn subframes_have_even_parity_preambles_and_the_sample() {
        let s: [i16; 400] = core::array::from_fn(|i| (i as i16).wrapping_mul(97));
        let mut out = [0u32; 800];
        assert_eq!(encode(&s, &mut out, 0), 400 % 192);
        for (i, w) in out.iter().enumerate() {
            assert_eq!((w >> 4).count_ones() % 2, 0, "word {i} parity");
            let f = i / 2;
            let want = if i % 2 == 1 { PREAMBLE_Y } else if f % 192 == 0 { PREAMBLE_Z } else { PREAMBLE_X };
            assert_eq!(w & 0xf, want, "word {i}");
            assert_eq!(((w >> 12) & 0xffff) as u16 as i16, s[f], "word {i} sample");
        }
        // Channel status: byte 3 says 48 kHz, on both subframes.
        let bit = |f: usize| (out[2 * f] >> 30) & 1;
        let byte = |b: usize| (0..8).fold(0u8, |a, k| a | (bit(b * 8 + k) as u8) << k);
        assert_eq!([byte(0), byte(3), byte(4)], [0x04, 0x02, 0x02]);
        assert!((0..400).all(|f| (out[2 * f] >> 30) & 1 == (out[2 * f + 1] >> 30) & 1));
        // Silence is valid subframes, not zero words.
        let mut z = [0u32; 2];
        encode(&[0], &mut z, 1);
        assert_eq!(z, [PREAMBLE_X, PREAMBLE_Y]);
    }

    #[test]
    fn the_infoframe_sums_to_zero_and_packs_three_then_four() {
        let w = infoframe_words();
        assert_eq!(w[0] & 0xff_ffff, 0x0a_01_84);
        let bytes: Vec<u8> = [w[0].to_le_bytes()[..3].to_vec(), w[1].to_le_bytes().to_vec(), w[2].to_le_bytes()[..3].to_vec(), w[3].to_le_bytes().to_vec()].concat();
        assert_eq!(bytes.iter().fold(0u8, |a, &b| a.wrapping_add(b)), 0);
        assert_eq!(bytes[4], 0x01, "two channels");
    }

    #[test]
    fn the_player_holds_the_ring_near_its_target() {
        assert_eq!(plan(0, false), Plan::Wait);
        assert_eq!(plan(TARGET - 1, false), Plan::Wait, "fills to the target first");
        assert_eq!(plan(TARGET, false), Plan::Take(PERIOD));
        assert_eq!(plan(TARGET, true), Plan::Take(PERIOD));
        assert_eq!(plan(TARGET + PERIOD + 1, true), Plan::Take(PERIOD + 1), "a little fast: drop one");
        assert_eq!(plan(TARGET - PERIOD - 1, true), Plan::Take(PERIOD - 1), "a little slow: repeat one");
        assert_eq!(plan(10 * TARGET, true), Plan::Skip(9 * TARGET), "far behind: re-centre");
        assert_eq!(plan(10, true), Plan::Wait, "dry: silence and refill");
        // A producer a hair fast, against the 48 kHz the MAI takes:
        // the fill stays bounded.
        let (mut fill, mut run, mut made) = (0usize, false, 0f64);
        for _ in 0..100_000 {
            made += PERIOD as f64 * 1.001;
            fill += made as usize;
            made -= (made as usize) as f64;
            match plan(fill, run) {
                Plan::Wait => run = false,
                Plan::Skip(n) => fill -= n + PERIOD,
                Plan::Take(n) => {
                    run = true;
                    fill -= n;
                }
            }
            assert!(fill < 2 * TARGET + 2 * PERIOD, "{fill}");
        }
    }
}
