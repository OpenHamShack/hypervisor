//! TEST ONLY (fw_try --test-dsplink-trace, RAM tries): the whole DV DSP link,
//! continuously from reset, on hv's UART as `dl:` lines, with the executing
//! C5517 (dsp-c5517) on the other end rather than the frame stub.
//!
//! Why (11 Dec 2026): the replacement firmware's M1 drives RSPI0 and DMA ch13/14 to the
//! DSP on silicon, the DMA completes, and the DSP never answers - not even
//! `03 00 01 ff`. What stock E1.50 does to bring the DSP to the point of
//! answering had only been seen as the boot-time register set-up
//! (periph_window, which folds repeats into 20 ms epochs and only opens
//! around key-up). The question is a timeline - reset/PD edges, how often
//! the request line is polled, every frame each way, whether stock clocks
//! frames during idle FM - so this records without windows or store folding.
//!
//! Lines (ns is hv's guest time, the same clock the RSPI model stamps wire
//! bytes with):
//!   dl: W ns pc ipa size value   every CPU store to CS2 +0..+f, RSPI0,
//!                                DMAC ch13/ch14 and DMARS6/7 - unfolded.
//!                                A store to SPDR (e800c804) is a PIO byte;
//!                                a wire byte with no SPDR store before it
//!                                was moved by DMA.
//!   dl: R first last n pc ipa size value
//!                                a run of identical CPU reads (same pc,
//!                                address, value) of those registers, closed
//!                                when the value or pc changes or after
//!                                100 ms; n/(last-first) is the poll rate.
//!   dl: X ns mosi miso           every byte clocked on the wire, either way.
//!   dl: I ns c0 r0 m0 c2 r2 m2   the C5517's own I2S0/I2S2 control/rate/
//!                                mask registers (c5517-usage-survey task,
//!                                14 Dec 2026: whether the DSP's firmware
//!                                ever reconfigures either port outside
//!                                DV/DD), printed only when any of the six
//!                                values changes since the last line - this
//!                                is DSP-internal register state the
//!                                executing firmware wrote, not a sampled
//!                                I2S bus/FPGA interconnect (hv has no
//!                                sample-level model of that link; see
//!                                crate c55x's peer.rs "No I2S output is
//!                                connected").
//! Reads are folded and stores are not: a poll loop of +0xa would otherwise
//! print thousands of identical lines a second, and each printed line costs
//! EL2 instructions that a -icount clock charges to the guest.
use super::*;

const EPOCH_NS: u64 = 100_000_000;

#[derive(Clone, Copy)]
struct Run { pc: u32, ipa: u32, size: u8, v: u32, n: u32, first: u64, last: u64 }
const NONE: Run = Run { pc: 0, ipa: 0, size: 0, v: 0, n: 0, first: 0, last: 0 };
// One open run per watched register; the link's registers are few.
const SLOTS: usize = 32;
static mut RUNS: [Run; SLOTS] = [NONE; SLOTS];

fn watched(ipa: u32) -> bool {
    (0x0800_0000..0x0800_0010).contains(&ipa)        // CS2: CPLD (DSP reset/PD, request line)
        || (0xe800_c800..0xe800_c840).contains(&ipa) // RSPI0
        || (0xe820_0540..0xe820_05c0).contains(&ipa) // DMAC ch13, ch14
        || (0xfcfe_1018..0xfcfe_1020).contains(&ipa) // DMARS6, DMARS7
}

fn slot(ipa: u32) -> usize {
    // Distinct for every watched address that is actually polled (CS2 +a,
    // RSPI SPSR/SPDR, CHSTAT13/14); a collision only closes a run early.
    ((ipa ^ (ipa >> 7) ^ (ipa >> 11)) as usize) % SLOTS
}

fn close(r: &Run) {
    if r.n != 0 {
        println!("dl: R {} {} {} {:08x} {:08x} {} {:08x}", r.first, r.last, r.n, r.pc, r.ipa, r.size, r.v);
    }
}

pub fn read(ns: u64, pc: u32, ipa: u32, size: u8, v: u32) {
    if !watched(ipa) { return; }
    let r = unsafe { &mut (*(&raw mut RUNS))[slot(ipa)] };
    if r.n != 0 && r.pc == pc && r.ipa == ipa && r.size == size && r.v == v && ns < r.first + EPOCH_NS {
        r.n += 1; r.last = ns;
        return;
    }
    close(r);
    *r = Run { pc, ipa, size, v, n: 1, first: ns, last: ns };
}

pub fn write(ns: u64, pc: u32, ipa: u32, size: u8, v: u32) {
    if !watched(ipa) { return; }
    // Close a pending read run of the same register first, so the order of
    // lines is the order of events.
    let r = unsafe { &mut (*(&raw mut RUNS))[slot(ipa)] };
    close(r); r.n = 0;
    println!("dl: W {ns} {pc:08x} {ipa:08x} {size} {v:08x}");
}

// Last-printed I2S snapshot, so dl: I lines are emitted only on change (the
// native peer samples this on every RSPI0 wire byte, which would otherwise
// print at the same rate as dl: X).
static mut LAST_I2S: Option<(u16, u16, u16, u16, u16, u16)> = None;

pub fn install(vm: &mut Vm) {
    vm.board.parts.dsp.wire_observer = Some(|ns, mosi, miso| {
        // Reads of SPSR/SPDR that led up to this byte come first.
        for r in unsafe { (*(&raw mut RUNS)).iter_mut() } {
            if (0xe800_c800..0xe800_c840).contains(&r.ipa) { close(r); r.n = 0; }
        }
        println!("dl: X {ns} {mosi:02x} {miso:02x}");
    });
    vm.board.parts.dsp.i2s_observer = Some(|ns, c0, r0, m0, c2, r2, m2| {
        let now = (c0, r0, m0, c2, r2, m2);
        let last = unsafe { &mut *(&raw mut LAST_I2S) };
        if *last != Some(now) {
            *last = Some(now);
            println!("dl: I {ns} {c0:04x} {r0:04x} {m0:04x} {c2:04x} {r2:04x} {m2:04x}");
        }
    });
    println!("dl: armed (continuous; reads folded per {} ms run)", EPOCH_NS / 1_000_000);
}
