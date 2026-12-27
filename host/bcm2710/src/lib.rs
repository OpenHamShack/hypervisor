//! The host board: a Raspberry Pi Zero 2 W (BCM2710A1). Only what the
//! hypervisor itself needs - the console UART, the watchdog, routing the
//! EL2 timer's interrupt, the physical memory map and starting the
//! renderer's core - with addresses from the sibling kernel's board crate
//! (same owner) and the BCM2836 local peripherals
//! document (QA7). The renderer itself is bcm2710-gfx.
//!
//! Every register access here is from EL2 with our own identity map, so
//! addresses are physical.
#![cfg_attr(not(test), no_std)]

pub mod fb;
pub mod hdmi_audio;
pub mod memmap;
pub mod sdhost;
pub mod smp;

pub const PERIPH: usize = 0x3f00_0000;
pub const LOCAL: usize = 0x4000_0000;

#[inline(always)]
fn rd(a: usize) -> u32 {
    unsafe { (a as *const u32).read_volatile() }
}

#[inline(always)]
fn wr(a: usize, v: u32) {
    unsafe { (a as *mut u32).write_volatile(v) }
}

/// The PL011 on GPIO 14/15, which zboot has already set up at 921600 baud
/// before it jumps to us: we use it as it is. Re-initialising would only
/// risk a glitch on the line the serial bridge is reading.
pub mod uart {
    use super::*;
    const BASE: usize = PERIPH + 0x20_1000;
    const DR: usize = BASE;
    const FR: usize = BASE + 0x18;
    const FR_BUSY: u32 = 1 << 3;
    const FR_RXFE: u32 = 1 << 4;
    const FR_TXFF: u32 = 1 << 5;

    pub fn putc(c: u8) {
        while rd(FR) & FR_TXFF != 0 {
            core::hint::spin_loop();
        }
        wr(DR, c as u32);
    }

    pub fn try_getc() -> Option<u8> {
        if rd(FR) & FR_RXFE != 0 { None } else { Some(rd(DR) as u8) }
    }

    pub fn flush() {
        while rd(FR) & FR_BUSY != 0 {
            core::hint::spin_loop();
        }
    }

    /// Whole lines from either core: the hypervisor on core 0 and the
    /// renderer on core 1 share this one UART, and without a lock their
    /// lines interleave character by character - which also breaks the
    /// markers tools/send.sh waits for. The lock is held for one line
    /// (about a millisecond at 921600 baud); the renderer prints only a
    /// handful, so core 0 almost never waits on it.
    ///
    /// Before EL2's MMU is on, every access is Device memory, where an
    /// exclusive (the lock's compare-and-swap) is not guaranteed to work;
    /// only core 0 runs then, so the lock is skipped.
    pub fn print_line(args: core::fmt::Arguments) {
        use core::sync::atomic::Ordering;
        let lock = mmu_on();
        while lock && LINE.compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed).is_err() {
            core::hint::spin_loop();
        }
        let _ = core::fmt::Write::write_fmt(&mut Writer, args);
        let _ = core::fmt::Write::write_str(&mut Writer, "\n");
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

/// The PM watchdog. Armed, it resets the board when the count runs out;
/// petting re-arms it. Its counter holds at most 0xfffff ticks of 16 us,
/// a little under 16 s.
///
/// Why the hypervisor owns one even though zboot arms its own: zboot
/// disarms it before jumping to a serially loaded image, and the test
/// host's board has no remote power switch. Every way our image can stop - a
/// guest that spins without trapping, a fault in EL2, a finished run -
/// has to end in a reset back to zboot, which then boots the card's
/// sibling kernel as before.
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

    /// Reset now (well, in a few ticks): a full reset, as zboot's own.
    pub fn reset() -> ! {
        wr(PM_WDOG, PASSWORD | 10);
        wr(PM_RSTC, PASSWORD | (rd(PM_RSTC) & !0x30) | 0x20);
        loop {
            // (A host build, for the tests, has neither the instruction
            // nor the watchdog: it never gets here.)
            #[cfg(target_arch = "aarch64")]
            unsafe { core::arch::asm!("wfe") };
            #[cfg(not(target_arch = "aarch64"))]
            core::hint::spin_loop();
        }
    }
}

/// The BCM2836 local interrupt block: the per-core timer routing.
pub mod local {
    use super::*;
    const CORE0_TIMER_IRQCNTL: usize = LOCAL + 0x40;
    const CORE0_IRQ_SOURCE: usize = LOCAL + 0x60;
    /// nCNTHPIRQ: the EL2 physical timer.
    pub const CNTHP: u32 = 1 << 2;

    /// Route the EL2 physical timer to core 0's IRQ line (not FIQ).
    pub fn route_hyp_timer() {
        wr(CORE0_TIMER_IRQCNTL, CNTHP);
    }

    pub fn core0_irq_source() -> u32 {
        rd(CORE0_IRQ_SOURCE)
    }
}

/// EL2's own interrupts behind the three calls hv makes on either host
/// (bcm2711::irq has the GIC-400's). Here the only one is the EL2 timer,
/// routed to core 0's IRQ line by the BCM2836 local block; nothing is
/// acknowledged and nothing ended, as before the Pi 400 existed.
pub mod irq {
    /// What an EL2 IRQ was.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Irq {
        Timer,
        /// The GIC-400's list-register maintenance: never on this host.
        Maintenance,
        Spurious,
        /// Not our timer: the local block's IRQ source word.
        Other(u32),
    }

    pub fn init() {
        crate::local::route_hyp_timer();
    }

    pub fn take() -> (Irq, u32) {
        let src = crate::local::core0_irq_source();
        (if src & crate::local::CNTHP != 0 { Irq::Timer } else { Irq::Other(src) }, src)
    }

    pub fn done(_: u32) {}
}

/// The VideoCore's property mailbox, for the few things only the firmware
/// knows: here, why the ARM's clock is lower than it was. The sibling kernel's
/// board/src/mbox.rs and bootfb.rs (same owner) are the reference: the
/// buffer goes to the GPU by its bus address (the uncached alias at
/// 0xC000_0000), so EL2's cached copy is cleaned before and invalidated
/// after.
#[cfg(target_arch = "aarch64")]
pub mod mbox {
    use super::*;
    const READ: usize = PERIPH + 0xb880;
    const STATUS: usize = PERIPH + 0xb898;
    const WRITE: usize = PERIPH + 0xb8a0;
    const FULL: u32 = 0x8000_0000;
    const EMPTY: u32 = 0x4000_0000;

    #[repr(C, align(64))]
    struct Buf([u32; 16]);
    static mut BUF: Buf = Buf([0; 16]);

    fn maintain(a: usize, invalidate: bool) {
        unsafe {
            if invalidate {
                core::arch::asm!("dc civac, {}", "dsb sy", in(reg) a);
            } else {
                core::arch::asm!("dc cvac, {}", "dsb sy", in(reg) a);
            }
        }
    }

    /// One property tag with a single u32 in and out: the answer, or None
    /// if the firmware did not give one within ~`spins` polls.
    pub fn get_u32(tag: u32, arg: u32) -> Option<u32> {
        call(tag, [arg, 0, 0]).map(|v| v[0])
    }

    /// One property tag with three u32s of value buffer (enough for every
    /// clock tag): the first two words of the answer.
    ///
    /// Both cores use it - the hypervisor for the ARM clock, the renderer
    /// on core 1 to power and clock the 3D block - and there is one buffer
    /// and one mailbox, so a call holds a lock for its whole exchange.
    pub fn call(tag: u32, args: [u32; 3]) -> Option<[u32; 2]> {
        use core::sync::atomic::{AtomicBool, Ordering};
        static LOCK: AtomicBool = AtomicBool::new(false);
        while LOCK.compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed).is_err() {
            core::hint::spin_loop();
        }
        let r = exchange(tag, args);
        LOCK.store(false, Ordering::Release);
        r
    }

    fn exchange(tag: u32, args: [u32; 3]) -> Option<[u32; 2]> {
        let p = &raw mut BUF;
        let a = p as usize;
        unsafe {
            (*p).0 = [40, 0, tag, 12, 0, args[0], args[1], args[2], 0, 0, 0, 0, 0, 0, 0, 0];
        }
        maintain(a, false);
        let msg = (a as u32 | 0xc000_0000) & !15 | 8;
        let mut spins = 10_000_000u32;
        while rd(STATUS) & FULL != 0 {
            spins = spins.checked_sub(1)?;
        }
        wr(WRITE, msg);
        loop {
            spins = spins.checked_sub(1)?;
            if rd(STATUS) & EMPTY == 0 && rd(READ) == msg {
                break;
            }
        }
        maintain(a, true);
        let b = unsafe { core::ptr::read_volatile(&raw const (*p).0) };
        (b[1] == 0x8000_0000).then_some([b[5], b[6]])
    }

    const ARM_CLOCK: u32 = 3;

    /// Ask for the ARM's maximum clock and keep it there. Without an OS
    /// asking, the firmware drops the ARM from 1000 to 600 MHz about 20 s
    /// after boot (not for heat or voltage: GET_THROTTLED reads 0 then, at
    /// 37 C), and the guest, which runs natively, slows down with it. The
    /// rate it ends up at, in Hz.
    pub fn arm_clock_max() -> Option<u32> {
        let max = call(0x0003_0004, [ARM_CLOCK, 0, 0])?[1];
        call(0x0003_8002, [ARM_CLOCK, max, 0]).map(|v| v[1])
    }

    /// GET_THROTTLED: bit 0 under-voltage now, 1 frequency capped now, 2
    /// throttled now, 3 soft temperature limit now; bits 16-19 the same
    /// "since boot".
    pub fn throttled() -> Option<u32> {
        call(0x0003_0046, [0, 0, 0]).map(|v| v[0])
    }

    /// GET_TEMPERATURE of the SoC, in thousandths of a degree C.
    pub fn temperature_mc() -> Option<u32> {
        call(0x0003_0006, [0, 0, 0]).map(|v| v[1])
    }
}
