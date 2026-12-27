//! The second host: a Raspberry Pi 400 (BCM2711, four Cortex-A72s at
//! 1.8 GHz, 4 GB, a GIC-400 with the virtualisation extensions). Only
//! what the hypervisor itself needs - the console UART, the watchdog, the
//! property mailbox, the GIC-400 for EL2's own interrupts and for the
//! guest's list registers, the physical memory map, starting other cores
//! and a framebuffer - with the module names and signatures of
//! `bcm2710`, so hv picks a host with one `use ... as host` and nothing
//! else in it changes.
//!
//! Facts are the sibling kernel's (same owner), all proven on
//! this board: low peripheral mode (config.txt arm_peri_high=0), so the
//! legacy 0x7Ennnnnn window is at 0xFEnnnnnn where the Zero has it at
//! 0x3Fnnnnnn; the ARM-local block at 0xFF80_0000; the GIC-400 at
//! 0xFF84_0000; the PM watchdog, the mailbox and the PL011 at the Zero's
//! offsets in the moved window; the firmware's 0xd8 spin table for cores
//! 1-3; and zboot entering us at EL2 non-secure, with the firmware's Arm
//! stub having put every interrupt in group 1.
//!
//! The UART, watchdog and mailbox code is the Zero's with PERIPH moved.
//! It is repeated here rather than shared with bcm2710 because the two
//! crates are never linked together (each defines the same secondary-core
//! entry symbols) and the Zero's must not change under it; the pieces that
//! are genuinely host-agnostic (the framebuffer copy) live in `hostfb`.
//!
//! Every register access here is from EL2 with our own identity map, so
//! addresses are physical.
#![cfg_attr(not(test), no_std)]



pub mod emmc2;
pub mod emmc;
pub mod fb;
pub mod gic;
pub mod gpio;
pub mod hdmi_audio;
pub mod memmap;
pub mod rng;
pub mod smp;
pub mod touch;

// the same names: the UART, the PM block and the mailbox are the kernel's.

/// The legacy 0x7E00_0000 peripheral window, in low peripheral mode
/// (the sibling kernel's bsp/pi400/src/map.rs says why that mode).
pub const PERIPH: usize = 0xfe00_0000;
/// The whole main-peripheral range (PCIe and GENET sit below PERIPH).
pub const MAIN_PERIPH: usize = 0xfc00_0000;
/// The ARM-local block (BCM2711 datasheet 6.5.2), with the GIC-400 in it.
pub const LOCAL: usize = 0xff80_0000;

#[inline(always)]
fn rd(a: usize) -> u32 {
    unsafe { (a as *const u32).read_volatile() }
}

#[inline(always)]
fn wr(a: usize, v: u32) {
    unsafe { (a as *mut u32).write_volatile(v) }
}

/// The generic counter in microseconds, for the drivers here that wait
/// (emmc.rs). The same arithmetic as genet3.rs's, without a 128-bit divide.
#[cfg(target_arch = "aarch64")]
pub fn micros() -> u64 {
    let (t, f): (u64, u64);
    unsafe {
        // Keep the ISB and timeout sample ordered with polled memory.
        core::arch::asm!("isb", "mrs {}, cntpct_el0", out(reg) t, options(nostack));
        // nomem: fixed counter frequency is independent of memory.
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f, options(nomem, nostack));
    }
    t / f * 1_000_000 + t % f * 1_000_000 / f
}

/// Spin for `us` microseconds.
#[cfg(target_arch = "aarch64")]
pub fn delay_us(us: u64) {
    let end = micros() + us;
    while micros() < end {
        core::hint::spin_loop();
    }
}

// Removed slot-only code; this gap preserves standalone panic locations.
















































































/// The PL011 on GPIO 14/15 (header pins 8 and 10), which the firmware
/// (init_uart_baud=921600, init_uart_clock=48 MHz) and zboot have set up
/// before we run: used as it is, for the reason the Zero's is - the serial
/// bridge on the build host is reading the line, and a re-initialisation would only
/// risk a glitch on it.
pub mod uart {
    use super::*;
    const BASE: usize = PERIPH + 0x20_1000;
    const DR: usize = BASE;
    const FR: usize = BASE + 0x18;
    const FR_BUSY: u32 = 1 << 3;
    const FR_RXFE: u32 = 1 << 4;
    const FR_TXFF: u32 = 1 << 5;

    pub fn putc(c: u8) {
        log::put(c);
        // Besides QEMU+guest-ohs (no simulated cable either), skip the real
        // TX FIFO on fw_try's RAM-only Pi 4 target: it has no serial
        // follower (tools/fw_try's PiLog reads `read log`'s ring instead,
        // never this UART), so nothing drains the FIFO but the real
        // hardware's own baud clock - real wall-clock time this busy-wait
        // then spends on every byte a build with heavier tracing prints
        // (hv/src/txcheck.rs's own volume, even narrowed, still some) until
        // that clock catches up. The stock+hook image's own EXIT-hold gate
        // measures real elapsed time too, so enough of this delay reads to
        // it as the key bouncing, and it never confirms the hold: the
        // guest's own "hook: EXIT: try/gate: wait (quiet 0, since active 0
        // ms)/not yet" never resolving, 7 Dec 2026, is this, not the guest
        // image - a plain --ohs-console hand-over of the same image with
        // no test-txcheck/test-txpath feature active (so without the
        // extra volume) reaches "hook: stopped: handing over" first try
        // (private/fw/runs/20261207-234934-ic9700-fmtx-handover-only2).
        #[cfg(not(any(all(feature = "qemu", feature = "guest-ohs"), feature = "ram-try")))]
        {
        while rd(FR) & FR_TXFF != 0 {
            core::hint::spin_loop();
        }
        wr(DR, c as u32);
        }
    }

    pub fn try_getc() -> Option<u8> {
        #[cfg(all(feature = "qemu", feature = "guest-ohs"))]
        { None }
        #[cfg(not(all(feature = "qemu", feature = "guest-ohs")))]
        if rd(FR) & FR_RXFE != 0 { None } else { Some(rd(DR) as u8) }
    }

    pub fn flush() {
        while rd(FR) & FR_BUSY != 0 {
            core::hint::spin_loop();
        }
    }

    /// Whole lines from any core, under a lock held for one line: the
    /// Zero's reasoning (bcm2710::uart::print_line), unchanged. Before
    /// EL2's MMU is on, exclusives may not work and only core 0 runs, so
    /// the lock is skipped then.
    pub fn print_line(args: core::fmt::Arguments) {
        line(args, &mut Writer);
    }

    /// Periodic guest diagnostics for `read log`, without waiting for the
    /// physical UART FIFO. Use the same lock as serial output so cores
    /// cannot interleave lines in the retained log.
    pub fn log_line(args: core::fmt::Arguments) {
        struct LogWriter;
        impl core::fmt::Write for LogWriter {
            fn write_str(&mut self, s: &str) -> core::fmt::Result {
                for c in s.bytes() { log::put(c); }
                Ok(())
            }
        }
        line(args, &mut LogWriter);
    }

    fn line(args: core::fmt::Arguments, writer: &mut impl core::fmt::Write) {
        use core::sync::atomic::Ordering;
        let lock = mmu_on();
        while lock && LINE.compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed).is_err() {
            core::hint::spin_loop();
        }
        let _ = writer.write_fmt(args);
        let _ = writer.write_str("\n");
        if lock {
            LINE.store(false, Ordering::Release);
        }
    }

    fn mmu_on() -> bool {
        #[cfg(target_arch = "aarch64")]
        {
            let v: u64;
            // The MMU state gates memory-backed locking; keep the read ordered.
            unsafe { core::arch::asm!("mrs {}, sctlr_el2", out(reg) v, options(nostack)) };
            v & 1 != 0
        }
        #[cfg(not(target_arch = "aarch64"))]
        false
    }
    static LINE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

    /// The last [`log::LEN`] bytes written to the UART, for a Pi with no
    /// serial cable: the Pi 4 on the bench (23 Nov) has none, and when its
    /// radio froze there was no way to see why. The control port serves
    /// them (`read log`). Every byte is kept, from any core; two cores
    /// writing at once may interleave here as they would on the wire.
    pub mod log {
        use core::sync::atomic::{AtomicUsize, Ordering::Relaxed};
        /// 1 MiB for hv's qemu-sd profile (feature log-1m): hv's end-of-run report and LCD
        /// dump (200-300 KB) are printed at EL2 in one go, faster than any QMP sampling
        /// interval, and overran 64 KiB in every f12 presign on 8 Dec, losing the final
        /// sub-link line. Everything else keeps 64 KiB: the Pi's `read log` readers and RAM
        /// budget are sized for it.
        #[cfg(feature = "log-1m")]
        pub const LEN: usize = 1 << 20;
        #[cfg(not(feature = "log-1m"))]
        pub const LEN: usize = 64 << 10;
        static mut RING: [u8; LEN] = [0; LEN];
        static mut OUT: [u8; LEN] = [0; LEN];
        static AT: AtomicUsize = AtomicUsize::new(0);

        /// Read-only QMP diagnostics. Return the live cursor's address too:
        /// a fatal stop may log after the last published guest snapshot.
        #[cfg(feature = "qemu")]
        pub fn qemu_view() -> (usize, usize) {
            ((&raw const RING).cast::<u8>() as usize, &AT as *const AtomicUsize as usize)
        }

        /// A plain load and store, not fetch_add: hv prints its first
        /// lines before EL2's MMU is on, when RAM is Device memory and
        /// exclusives never succeed, so an atomic add there spins for
        /// ever. That hung every boot of the first image with this ring
        /// (the Pi 4, 23 Nov) until the watchdog reset it. Two cores
        /// printing at once can lose a byte here; print_line's lock keeps
        /// whole lines apart once the MMU is on.
        pub fn put(c: u8) {
            let i = AT.load(Relaxed);
            AT.store(i.wrapping_add(1), Relaxed);
            unsafe { (&raw mut RING).cast::<u8>().add(i % LEN).write_volatile(c) };
        }

        /// The ring in order, oldest first, as a fixed LEN bytes (NULs
        /// before the first byte while fewer than LEN have been written),
        /// so a reader can always ask for exactly LEN. The copy is made on
        /// the caller's core; bytes written while it copies may be torn.
        // `&raw` on a `static mut` is deliberate: the plain reference clippy
        // suggests is what edition 2024's `static_mut_refs` rejects.
        #[allow(clippy::deref_addrof)]
        pub fn snapshot() -> &'static [u8] {
            let at = AT.load(Relaxed);
            let (ring, out) = unsafe { (&*(&raw const RING), &mut *(&raw mut OUT)) };
            if at < LEN {
                out[..LEN - at].fill(0);
                out[LEN - at..].copy_from_slice(&ring[..at]);
            } else {
                let k = at % LEN;
                out[..LEN - k].copy_from_slice(&ring[k..]);
                out[LEN - k..].copy_from_slice(&ring[..k]);
            }
            out
        }
    }

    pub struct Writer;
    impl core::fmt::Write for Writer {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            for b in s.bytes() {
                if b == b'\n' {
                    putc(b'\r');
                }
                putc(b);
            }
            Ok(())
        }
    }
}

/// The PM watchdog, at the Zero's offsets in the moved window (the sibling kernel
/// proved the address on this board: a hung program comes back). zboot
/// arms it for 15 s before every handover, RAM boots included, so it is
/// already running when we start; hv arms it again as its first act and
/// feeds it from the housekeeping tick. The counter holds just under 16 s.
pub mod watchdog {
    use super::*;
    const PM_RSTC: usize = PERIPH + 0x10_001c;
    const PM_WDOG: usize = PERIPH + 0x10_0024;
    const PASSWORD: u32 = 0x5a00_0000;
    pub const TICKS_PER_SECOND: u32 = 65_536;
    pub const MAX_SECONDS: u32 = 15;

    pub fn arm(seconds: u32) {
        if cfg!(feature = "qemu") {
            return;
        }
        let ticks = seconds.min(MAX_SECONDS) * TICKS_PER_SECOND;
        wr(PM_WDOG, PASSWORD | ticks);
        wr(PM_RSTC, PASSWORD | (rd(PM_RSTC) & !0x30) | 0x20);
    }

    /// Reset now (in a few ticks): a full reset, back to the firmware and
    /// zboot.
    pub fn reset() -> ! {
        wr(PM_WDOG, PASSWORD | 10);
        wr(PM_RSTC, PASSWORD | (rd(PM_RSTC) & !0x30) | 0x20);
        loop {
            #[cfg(target_arch = "aarch64")]
            unsafe { core::arch::asm!("wfe") };
            #[cfg(not(target_arch = "aarch64"))]
            core::hint::spin_loop();
        }
    }
}

/// EL2's own interrupts, behind the same three calls on both hosts. On the
/// Zero the EL2 timer reaches core 0 through the BCM2836 local block; here
/// it is the GIC-400's PPI 26, acknowledged and ended at the physical CPU
/// interface (`gic`), which only EL2 ever touches: the guest's interrupt
/// controller is a model, and its CPU interface the GIC's *virtual* one.
pub mod irq {
    /// What an EL2 IRQ was.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Irq {
        /// The EL2 physical timer: housekeeping and device deadlines.
        Timer,
        /// The GIC's maintenance interrupt: the list registers want
        /// attention (hardware vGIC only).
        Maintenance,
        /// Nothing pending any more (the timer was re-armed past it while
        /// the guest ran): GICC_IAR's 1023.
        Spurious,
        /// Anything else, by its GIC ID.
        Other(u32),
    }

    /// The EL2 timer's and the maintenance interrupt's PPIs on, the
    /// physical CPU interface open. Core 0, once.
    pub fn init() {
        crate::gic::init_host();
    }

    /// Acknowledge the interrupt EL2 was entered for. The value goes back
    /// to [`done`].
    pub fn take() -> (Irq, u32) {
        let iar = crate::gic::ack();
        let irq = match iar & 0x3ff {
            crate::gic::PPI_HYP_TIMER => Irq::Timer,
            crate::gic::PPI_MAINTENANCE => Irq::Maintenance,
            1023 => Irq::Spurious,
            id => Irq::Other(id),
        };
        (irq, iar)
    }

    /// End it, once it has been handled (its source quietened: the timer
    /// re-armed, the list registers serviced), so a level interrupt that
    /// is still asserted comes straight back rather than being lost.
    pub fn done(iar: u32) {
        if iar & 0x3ff != 1023 {
            crate::gic::eoi(iar);
        }
    }
}

/// The VideoCore's property mailbox, at the Zero's offset (legacy
/// 0x7E00_B880) and with the same property interface; the sibling kernel's
/// bsp/pi400/src/mbox.rs proved both. The buffer goes to the firmware by
/// its legacy bus address, the 0xC000_0000 alias - which on the BCM2711
/// reaches only the first gigabyte of RAM (datasheet 1.2.4), so the buffer
/// must live there; ours is in .bss, at 16 MB.
#[cfg(target_arch = "aarch64")]
pub mod mbox {
    use super::*;
    const READ: usize = PERIPH + 0xb880;
    const STATUS: usize = PERIPH + 0xb898;
    const WRITE: usize = PERIPH + 0xb8a0;
    const FULL: u32 = 0x8000_0000;
    const EMPTY: u32 = 0x4000_0000;

    /// Words in the one message buffer: enough for the framebuffer's
    /// allocation (35 words), the largest message we send.
    pub const WORDS: usize = 40;

    #[repr(C, align(64))]
    struct Buf([u32; WORDS]);
    static mut BUF: Buf = Buf([0; WORDS]);

    fn maintain(a: usize, len: usize, invalidate: bool) {
        let mut l = a & !63;
        while l < a + len {
            unsafe {
                if invalidate {
                    core::arch::asm!("dc civac, {}", in(reg) l);
                } else {
                    core::arch::asm!("dc cvac, {}", in(reg) l);
                }
            }
            l += 64;
        }
        unsafe { core::arch::asm!("dsb sy") };
    }

    fn lock() -> impl Drop {
        use core::sync::atomic::{AtomicBool, Ordering};
        static LOCK: AtomicBool = AtomicBool::new(false);
        while LOCK.compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed).is_err() {
            core::hint::spin_loop();
        }
        struct Guard;
        impl Drop for Guard {
            fn drop(&mut self) {
                LOCK.store(false, core::sync::atomic::Ordering::Release);
            }
        }
        Guard
    }

    /// Send a whole property message (`msg[0]` its size in bytes, `msg[1]`
    /// 0, then tags and the end tag) and give back the firmware's answer
    /// in `msg`, or None if it did not answer or refused. One buffer, one
    /// mailbox, and every core may call this: a call holds a lock for the
    /// whole exchange, as the Zero's does.
    pub fn message(msg: &mut [u32]) -> Option<()> {
        if msg.len() > WORDS {
            return None;
        }
        let _guard = lock();
        let p = &raw mut BUF;
        let a = p as usize;
        unsafe {
            (&mut (*p).0)[..msg.len()].copy_from_slice(msg);
        }
        maintain(a, WORDS * 4, false);
        let bus = crate::memmap::vc_bus(a)?;
        let m = bus & !15 | 8;
        let mut spins = 10_000_000u32;
        while rd(STATUS) & FULL != 0 {
            spins = spins.checked_sub(1)?;
        }
        wr(WRITE, m);
        loop {
            spins = spins.checked_sub(1)?;
            if rd(STATUS) & EMPTY == 0 && rd(READ) == m {
                break;
            }
        }
        maintain(a, WORDS * 4, true);
        let b = unsafe { core::ptr::read_volatile(&raw const (*p).0) };
        msg.copy_from_slice(&b[..msg.len()]);
        (msg[1] == 0x8000_0000).then_some(())
    }

    /// One property tag with three u32s of value buffer: the first two
    /// words of the answer (the Zero's `call`).
    pub fn call(tag: u32, args: [u32; 3]) -> Option<[u32; 2]> {
        let mut m = [36, 0, tag, 12, 0, args[0], args[1], args[2], 0];
        message(&mut m)?;
        Some([m[5], m[6]])
    }

    pub fn get_u32(tag: u32, arg: u32) -> Option<u32> {
        call(tag, [arg, 0, 0]).map(|v| v[0])
    }

    const ARM_CLOCK: u32 = 3;

    /// Ask for the ARM's maximum clock and keep it there: the Zero's
    /// reason (the firmware lowers an unasked-for ARM clock some seconds
    /// after boot, and the guest, which runs natively, slows with it)
    /// applies to every Pi. The rate it ends up at, in Hz; 1.8 GHz on a
    /// Pi 400.
    pub fn arm_clock_max() -> Option<u32> {
        let max = call(0x0003_0004, [ARM_CLOCK, 0, 0])?[1];
        call(0x0003_8002, [ARM_CLOCK, max, 0]).map(|v| v[1])
    }

    /// GET_THROTTLED, as on the Zero.
    pub fn throttled() -> Option<u32> {
        call(0x0003_0046, [0, 0, 0]).map(|v| v[0])
    }

    /// GET_TEMPERATURE of the SoC, in thousandths of a degree C.
    pub fn temperature_mc() -> Option<u32> {
        call(0x0003_0006, [0, 0, 0]).map(|v| v[1])
    }

    /// GET_ARM_MEMORY: the ARM's part of the first gigabyte, as (base,
    /// size). hv checks memmap's regions fit below it before writing any.
    pub fn arm_memory() -> Option<(u32, u32)> {
        call(0x0001_0005, [0, 0, 0]).map(|v| (v[0], v[1]))
    }
}
