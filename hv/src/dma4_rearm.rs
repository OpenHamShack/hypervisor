//! TEST ONLY (fw_try --test-dma4-rearm, QEMU RAM tries): when and from
//! where stock re-arms DMA channel 4, DR_MOD's SSIF0 transmit feed, and how
//! late that is after the set it answers completed. Observes only: no
//! model, guard or refusal changes.
//!
//! Why (15 Dec 2026): the replacement firmware's TX job J2 takes over DMA4/SSIF0 and
//! needs stock's service deadline. Stock's re-arm is two stores in the pump
//! 0x200e6f10 (CHCTRL |= 0x60 at 0x200e6f50, CHCFG |= 0x41000000 at
//! 0x200e6f5c), and a static reading puts that pump in the MTU3 TGIA
//! handler (GIC 154), but a reading is not a measurement. So for each
//! CHCTRL store to channel 4 this records the guest time, the guest mode
//! and SVC LR, how long after hv's DMAC completed the set it was, how long
//! after the tick handler's first store (its TSR_3 flag clear) it was, and
//! whether the radio was keyed (CS1 +0x400 bit 23, operating TX, as
//! periph_window uses). The first few, and any whose call chain differs,
//! also print 12 words of the SVC stack, where the IRQ vector keeps the
//! acknowledged interrupt ID.
//!
//! Volume: one record per set (1,333 a second at 96 kHz frames) is too
//! much for the UART, so records go to a fixed buffer and drain at a paced
//! rate, like periph_window's; a full buffer counts drops rather than
//! blocking.
use super::*;
use core::sync::atomic::Ordering::Relaxed;
use rza1::dmac::obs;

const CS1_400: u32 = 0x0400_0400;
const CHCTRL4: u32 = 0xe820_0128;
const CHCFG4: u32 = 0xe820_012c;
/// MTU2 TSR_3: the tick handler's first store clears TGFA there.
const TSR3: u32 = 0xfcff_022c;
const TICK_ID: u32 = 154;

#[derive(Clone, Copy)]
struct Rec { ns: u64, end: u64, tick: u64, sets: u32, pc: u32, flags: u32 }
const ZERO: Rec = Rec { ns: 0, end: 0, tick: 0, sets: 0, pc: 0, flags: 0 };
const N: usize = 262_144;
static mut BUF: [Rec; N] = [ZERO; N];
static mut LEN: usize = 0;
static mut DRAIN: usize = 0;
static mut DROPPED: u32 = 0;
static mut LAST_DRAIN: u64 = 0;
static mut KEYED: bool = false;
static mut LAST_TICK: u64 = 0;
static mut TICKS: u64 = 0;
static mut MODE: u32 = 0;
static mut LR: u32 = 0;
static mut SP: u32 = 0;
static mut STACKS: u32 = 0;
static mut LAST_SIG: (u32, u32, u32) = (0, 0, 0);
#[cfg(feature = "qemu-sd")] const DRAIN_LINES: usize = 256;
#[cfg(not(feature = "qemu-sd"))] const DRAIN_LINES: usize = 24;

pub fn install() {
    println!("d4: armed buf={N}");
}

/// From mmio_access, before bus_write: the trapping instruction's mode and
/// the SVC bank's SP and LR (the IRQ vector runs handlers in SVC mode).
pub fn frame(f: &Frame, ipa: u32) {
    if ipa != CHCTRL4 { return; }
    unsafe {
        MODE = (f.spsr & 0x1f) as u32;
        let m = f.spsr & 0x1f;
        LR = f.x[hv_core::vcpu::x_index(m, 14)] as u32;
        SP = f.x[hv_core::vcpu::x_index(m, 13)] as u32;
    }
}

pub fn write(vm: &mut Vm, ns: u64, pc: u32, ipa: u32, size: u8, v: u32) {
    unsafe {
        if ipa == CS1_400 && size == 4 {
            let k = v & (1 << 23) != 0;
            if k != KEYED {
                KEYED = k;
                println!("d4: K {ns} keyed={}", k as u8);
            }
        } else if ipa == TSR3 {
            TICKS += 1;
            LAST_TICK = ns;
        } else if ipa == CHCTRL4 {
            let sig = (MODE, LR, pc);
            if STACKS < 6 || sig != LAST_SIG {
                LAST_SIG = sig;
                STACKS += 1;
                let mut w = [0u8; 48];
                let ok = guest_ram().read(SP, &mut w).is_ok();
                let g = &mut vm.board.soc.gic;
                let prio = g.dist_read(0x400 + TICK_ID, 1);
                let cfg = (g.dist_read(0xc00 + (TICK_ID / 16) * 4, 4) >> (2 * (TICK_ID % 16))) & 3;
                let en = (g.dist_read(0x100 + (TICK_ID / 32) * 4, 4) >> (TICK_ID % 32)) & 1;
                let mut k = [0u32; 12];
                if ok { for (i, c) in w.chunks(4).enumerate() { k[i] = u32::from_le_bytes([c[0], c[1], c[2], c[3]]); } }
                let (m, lr, sp) = (MODE, LR, SP);
                println!("d4: C {ns} pc={pc:08x} v={v:08x} mode={m:02x} lr={lr:08x} sp={sp:08x} gic154 prio={prio:#x} cfg={cfg} en={en} stk_ok={} stk {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x}",
                    ok as u8, k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7], k[8], k[9], k[10], k[11]);
            }
            let r = Rec { ns, end: obs::END_NS[4].load(Relaxed), tick: LAST_TICK, sets: obs::ENDS[4].load(Relaxed), pc, flags: KEYED as u32 | MODE << 8 };
            if LEN < N { BUF[LEN] = r; LEN += 1; } else { DROPPED += 1; }
        } else if ipa == CHCFG4 && v & 0x4000_0000 == 0 {
            println!("d4: W {ns} chcfg4={v:08x} pc={pc:08x}");
        }
        poll();
    }
}

/// Paced drain: DRAIN_LINES lines per 50 ms of host time.
pub fn poll() {
    let t = now();
    unsafe {
        if t.wrapping_sub(LAST_DRAIN) < arch::cntfrq_el0() / 20 { return; }
        LAST_DRAIN = t;
        for _ in 0..DRAIN_LINES {
            if DRAIN == LEN { break; }
            let r = BUF[DRAIN];
            DRAIN += 1;
            // ns, keyed, mode, sets completed, ns since the set ended, ns
            // since the tick's TSR_3 store, pc
            println!("d4 {} {} {:x} {} {} {} {:08x}", r.ns, r.flags & 1, r.flags >> 8, r.sets,
                r.ns as i64 - r.end as i64, r.ns as i64 - r.tick as i64, r.pc);
        }
        if DROPPED != 0 { let d = DROPPED; println!("d4-dropped: {d}"); DROPPED = 0; }
    }
}

/// Once a second from housekeeping: the counters that say whether hv's
/// stream ever held or ended a channel for want of a re-arm.
pub fn tenth(vm: &Vm, ns: u64) {
    static mut K: u32 = 0;
    let d = &vm.board.soc.dmac;
    unsafe {
        K = K.wrapping_add(1);
        if K % 10 != 0 { return; }
        let ticks = TICKS;
        println!("d4: S {ns} ticks={ticks} sets4={} overruns={} ren_ends={} hold_lapses={} chstat4={:08x}",
            obs::ENDS[4].load(Relaxed), d.overruns, d.ren_ends, obs::HOLD_LAPSES.load(Relaxed), d.chstat(4));
    }
}
