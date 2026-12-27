//! QEMU-only harness for validating a returning RAM patch (the replacement
//! firmware's E1.50 sub-link "observer") against stock firmware, without any change
//! to the device models or TX refusals.
//!
//! Why a park-and-call harness rather than a firmware patch of our own:
//! the observer is entered from a loader's hook with BLX and must hand back
//! every register it was given. The only way to check that against real
//! E1.50 state is to stop the guest at an ordinary main-thread instruction,
//! let the host take a RAM image (QMP pmemsave while EL2 spins here), run
//! the image's entry from a two-word stand-in for the loader, stop again
//! at the loader's continuation, and compare. On `resume` the interrupted
//! frame and EL1 registers are restored exactly, which is what the loader
//! does after its call.
//!
//! What it adds, all behind `observer-hv` (a QEMU sat-test console image):
//! - `obs regs`, `obs ostm`: the guest's live CP15 translation registers and
//!   the OSTM/STBCR5 registers as the guest would read them.
//! - `obs park`: at the next timer exit taken from main-thread code (SYS/SVC,
//!   IRQ enabled, ARM state, PC in on-chip RAM) EL2 holds the guest and
//!   serves the park commands below until `resume`.
//! - `obs watch LO HI`: report every MMIO store whose PC is in [LO, HI).
//!   Observer code must make none, so any line is a failure.
//! - HVC #0x4f4f from the stand-in loader re-parks after the call.
//!
//! Park commands: `w ADDR HEX` (write guest RAM), `r ADDR N` (read), `sys
//! NAME HEX` (set an EL1 translation register until resume), `ovr ADDR HEX`
//! / `ovr clear` (make a guest MMIO read of ADDR return HEX until resume,
//! without touching the device's state), `tlbi`, `ctx`, `call SHIM ENTRY
//! [irq]`, `restore` (back to the parked context, still parked), `resume`.
//!
//! The guest clock stands still while parked (as with GDB halts), so no
//! guest deadline sees the host's time. Nothing here writes a device
//! register, and an `ovr` changes only what one read returns.
use super::*;

const HVC_RETURN: u16 = 0x4f4f;

/// One console line built in pieces (println! here takes whole lines).
struct Line { b: [u8; 1024], n: usize }
impl Line {
    const fn new() -> Self { Self { b: [0; 1024], n: 0 } }
    fn as_str(&self) -> &str { core::str::from_utf8(&self.b[..self.n]).unwrap_or("?") }
}
impl core::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let room = self.b.len() - self.n;
        let k = s.len().min(room);
        self.b[self.n..self.n + k].copy_from_slice(&s.as_bytes()[..k]);
        self.n += k;
        Ok(())
    }
}
const RAM: (u32, u32) = (0x2000_0000, 0x20a0_0000);
const MAX_WATCH: usize = 4;
const MAX_OVR: usize = 8;

#[derive(Clone, Copy)]
struct El1 {
    sctlr: u64,
    ttbr0: u64,
    ttbr1: u64,
    tcr: u64,
    dacr: u64,
    vbar: u64,
}
impl El1 {
    fn capture() -> Self {
        Self {
            sctlr: arch::sctlr_el1(),
            ttbr0: arch::ttbr0_el1(),
            ttbr1: arch::ttbr1_el1(),
            tcr: arch::tcr_el1(),
            dacr: arch::dacr32_el2(),
            vbar: arch::vbar_el1(),
        }
    }
    fn install(&self) {
        arch::set_sctlr_el1(self.sctlr);
        arch::set_ttbr0_el1(self.ttbr0);
        arch::set_ttbr1_el1(self.ttbr1);
        arch::set_tcr_el1(self.tcr);
        arch::set_dacr32_el2(self.dacr);
        arch::set_vbar_el1(self.vbar);
        arch::isb();
        arch::tlbi_guest_all();
        arch::ic_iallu();
    }
}

pub struct State {
    park: bool,
    calling: bool,
    saved: Option<(Frame, El1)>,
    watch: [(u32, u32); MAX_WATCH],
    nwatch: usize,
    ovr: [(u32, u32); MAX_OVR],
    novr: usize,
    pub mmio_hits: u32,
}
impl State {
    pub const fn new() -> Self {
        Self { park: false, calling: false, saved: None, watch: [(0, 0); MAX_WATCH], nwatch: 0,
               ovr: [(0, 0); MAX_OVR], novr: 0, mmio_hits: 0 }
    }
}

fn hex32(s: &[u8]) -> Option<u32> {
    let s = core::str::from_utf8(s).ok()?;
    u32::from_str_radix(s.trim_start_matches("0x"), 16).ok()
}

fn words(line: &[u8]) -> impl Iterator<Item = &[u8]> {
    line.split(|&c| c == b' ').filter(|w| !w.is_empty())
}

/// Console commands outside a park. Returns false for a line it does not own.
pub fn command(vm: &mut Vm, line: &[u8], t: u64) -> bool {
    let Some(rest) = line.strip_prefix(b"obs ") else { return false };
    let mut w = words(rest);
    match w.next() {
        Some(b"regs") => regs(),
        Some(b"ostm") => {
            let ctx = Ctx { now_ns: guest_ns(vm, t) };
            let mut v = [0u32; 7];
            for (i, a) in [0xfcfe_c000u32, 0xfcfe_c004, 0xfcfe_c010, 0xfcfe_c020,
                           0xfcfe_c400, 0xfcfe_c404, 0xfcfe_c410].iter().enumerate() {
                v[i] = vm.board.read(&ctx, *a, 4, &mut guest_ram()).map_or(0xdead_dead, |r| r.0);
            }
            let ctl1 = vm.board.read(&ctx, 0xfcfe_c420, 1, &mut guest_ram()).map_or(0xdead, |r| r.0);
            let stbcr5 = vm.board.read(&ctx, 0xfcfe_0428, 1, &mut guest_ram()).map_or(0xdead, |r| r.0);
            println!("obs: ostm ns={} cmp0={:08x} cnt0={:08x} te0={:x} ctl0={:x} cmp1={:08x} cnt1={:08x} te1={:x} ctl1={:x} stbcr5={:02x}",
                     ctx.now_ns, v[0], v[1], v[2], v[3], v[4], v[5], v[6], ctl1, stbcr5);
        }
        Some(b"park") => { vm.observer.park = true; println!("obs: park armed"); }
        Some(b"watch") => {
            match (w.next().and_then(hex32), w.next().and_then(hex32)) {
                (Some(lo), Some(hi)) if vm.observer.nwatch < MAX_WATCH && lo < hi => {
                    let n = vm.observer.nwatch;
                    vm.observer.watch[n] = (lo, hi);
                    vm.observer.nwatch += 1;
                    println!("obs: watch {lo:08x} {hi:08x}");
                }
                _ => println!("obs: refused"),
            }
        }
        Some(b"hits") => println!("obs: hits mmio={}", vm.observer.mmio_hits),
        _ => println!("obs: refused"),
    }
    true
}

fn regs() {
    println!("obs: regs sctlr={:08x} ttbr0={:08x} ttbr1={:08x} ttbcr={:08x} dacr={:08x} vbar={:08x} mair={:016x} contextidr={:08x} cpacr={:08x} fpexc={:08x}",
             arch::sctlr_el1(), arch::ttbr0_el1(), arch::ttbr1_el1(), arch::tcr_el1(),
             arch::dacr32_el2(), arch::vbar_el1(), arch::mair_el1(), arch::contextidr_el1(),
             arch::cpacr_el1(), arch::fpexc32_el2());
}

/// Every guest-visible register that a returning call must preserve, on one
/// line: all 31 X registers hold every AArch32 mode's banked r8-r14, so a
/// changed banked register shows up without naming each mode.
fn context(tag: &str, f: &Frame) {
    let mut fp = [0u128; 16];
    arch::fp_save(&mut fp);
    let bytes = unsafe { core::slice::from_raw_parts(fp.as_ptr() as *const u8, 256) };
    let mut l = Line::new();
    let _ = write!(l, "obs: ctx {tag} elr={:08x} spsr={:08x}", f.elr, f.spsr);
    for (i, x) in f.x.iter().enumerate() {
        let _ = write!(l, " x{i}={:08x}", *x as u32);
    }
    println!("{} spsr_svc={:08x} spsr_irq={:08x} spsr_fiq={:08x} spsr_abt={:08x} spsr_und={:08x} fpexc={:08x} fpsr={:08x} fpcr={:08x} vfp={:08x} sctlr={:08x} ttbr0={:08x} ttbr1={:08x} ttbcr={:08x} dacr={:08x} vbar={:08x} mair={:016x}",
             l.as_str(), arch::spsr_el1(), arch::spsr_irq(), arch::spsr_fiq(), arch::spsr_abt(), arch::spsr_und(),
             arch::fpexc32_el2(), arch::fpsr(), arch::fpcr(), hv_core::crc32::update(0, bytes),
             arch::sctlr_el1(), arch::ttbr0_el1(), arch::ttbr1_el1(), arch::tcr_el1(),
             arch::dacr32_el2(), arch::vbar_el1(), arch::mair_el1());
}

/// A guest MMIO read the harness is overriding, if any.
pub fn read_override(vm: &Vm, ipa: u32) -> Option<u32> {
    let s = &vm.observer;
    s.ovr[..s.novr].iter().find(|o| o.0 == ipa & !3).map(|o| o.1 >> ((ipa & 3) * 8))
}

/// Every guest MMIO store passes here (slow and fast paths alike).
pub fn mmio(vm: &mut Vm, pc: u32, ipa: u32, size: u8, v: u32, write: bool) {
    let s = &mut vm.observer;
    if write && (s.calling || s.watch[..s.nwatch].iter().any(|&(lo, hi)| (lo..hi).contains(&pc))) {
        s.mmio_hits += 1;
        println!("obs: mmio-store pc={pc:08x} ipa={ipa:08x} size={size} v={v:08x} calling={}", s.calling as u8);
    }
}

fn eligible(f: &Frame) -> bool {
    let m = f.spsr & 0x1f;
    // SYS only: E1.50's tasks run in SYS mode, and its IRQ handlers drop to
    // SVC with IRQs re-enabled, so an SVC-mode exit can be an interrupt in
    // progress (on the Pi an install from one, inside the SUB receive
    // callback, ended executing the SVC stack).
    m == vcpu::mode::SYS && f.spsr & (1 << 7) == 0
        && f.spsr & vcpu::SPSR_T == 0 && (RAM.0..RAM.1).contains(&f.pc())
}

/// End of every exit, with the frame the guest will resume from.
pub fn exit(vm: &mut Vm, f: &mut Frame, irq: bool) {
    if vm.observer.park && irq && eligible(f) {
        vm.observer.park = false;
        park(vm, f, "pre");
    }
}

/// HVC from guest code. True when it was the stand-in loader returning.
pub fn hvc(vm: &mut Vm, f: &mut Frame, imm: u16) -> bool {
    if imm != HVC_RETURN || !vm.observer.calling {
        return false;
    }
    vm.observer.calling = false;
    park(vm, f, "post");
    true
}

fn guest_word(ipa: u32, len: usize) -> Option<*mut u8> {
    if ipa < RAM.0 || ipa as u64 + len as u64 > RAM.1 as u64 { return None; }
    guest_ram().pa(ipa, len, true).ok().map(|pa| pa as *mut u8)
}

fn park(vm: &mut Vm, f: &mut Frame, tag: &str) {
    let t0 = now();
    if vm.observer.saved.is_none() {
        vm.observer.saved = Some((*f, El1::capture()));
    }
    println!("obs: parked {tag} pc={:08x} cpsr={:08x}", f.pc(), f.spsr as u32);
    context(tag, f);
    let mut line = [0u8; 600];
    let mut n = 0;
    loop {
        watchdog::arm(15);
        let Some(c) = uart::try_getc() else { core::hint::spin_loop(); continue };
        if c == b'\r' { continue; }
        if c != b'\n' {
            if n < line.len() { line[n] = c; n += 1; }
            continue;
        }
        let cmd = &line[..n];
        let mut w = words(cmd);
        let verb = w.next().unwrap_or(b"");
        let mut ok = true;
        match verb {
            b"w" => {
                let addr = w.next().and_then(hex32);
                let data = w.next().unwrap_or(b"");
                let len = data.len() / 2;
                match (addr, guest_word(addr.unwrap_or(0), len.max(1))) {
                    (Some(_), Some(p)) if data.len() % 2 == 0 && len > 0 => {
                        for i in 0..len {
                            match hex32(&data[2 * i..2 * i + 2]) {
                                Some(b) => unsafe { p.add(i).write_volatile(b as u8) },
                                None => { ok = false; break; }
                            }
                        }
                        arch::ic_iallu();
                    }
                    _ => ok = false,
                }
            }
            b"r" => {
                let addr = w.next().and_then(hex32).unwrap_or(0);
                let len = w.next().and_then(hex32).unwrap_or(4).min(64) as usize;
                match guest_word(addr, len) {
                    Some(p) => {
                        let mut l = Line::new();
                        for i in 0..len { let _ = write!(l, "{:02x}", unsafe { p.add(i).read_volatile() }); }
                        println!("obs: mem {addr:08x} {}", l.as_str());
                    }
                    None => ok = false,
                }
            }
            b"sys" => {
                let name = w.next().unwrap_or(b"");
                match w.next().and_then(hex32) {
                    Some(v) => {
                        let v = v as u64;
                        match name {
                            b"sctlr" => arch::set_sctlr_el1(v),
                            b"ttbr0" => arch::set_ttbr0_el1(v),
                            b"ttbr1" => arch::set_ttbr1_el1(v),
                            b"ttbcr" => arch::set_tcr_el1(v),
                            b"dacr" => arch::set_dacr32_el2(v),
                            b"vbar" => arch::set_vbar_el1(v),
                            _ => ok = false,
                        }
                        arch::isb();
                        arch::tlbi_guest_all();
                    }
                    None => ok = false,
                }
            }
            b"ovr" => {
                let a = w.next().unwrap_or(b"");
                let s = &mut vm.observer;
                if a == b"clear" { s.novr = 0; }
                else {
                    match (hex32(a), w.next().and_then(hex32)) {
                        (Some(a), Some(v)) if s.novr < MAX_OVR => { s.ovr[s.novr] = (a & !3, v); s.novr += 1; }
                        _ => ok = false,
                    }
                }
            }
            b"tlbi" => { arch::tlbi_guest_all(); arch::ic_iallu(); }
            // Back to the parked frame and EL1 registers, still parked: the
            // next `call` starts from exactly the interrupted context again.
            b"restore" => match vm.observer.saved {
                Some((frame, el1)) => { *f = frame; el1.install(); }
                None => ok = false,
            },
            b"ctx" => context(tag, f),
            b"call" => {
                let shim = w.next().and_then(hex32);
                let entry = w.next().and_then(hex32);
                let irq = w.next() == Some(b"irq");
                match (shim, entry, shim.and_then(|s| guest_word(s, 8))) {
                    (Some(s), Some(e), Some(p)) if s & 3 == 0 && e & 3 == 0 => {
                        // The loader's call: BL entry, then HVC back to us.
                        let delta = (e as i64 - s as i64 - 8) >> 2;
                        let bl = 0xeb00_0000 | (delta as u32 & 0x00ff_ffff);
                        let hvc = 0xe140_0070 | ((HVC_RETURN as u32 >> 4) << 8) | (HVC_RETURN as u32 & 15);
                        unsafe {
                            (p as *mut u32).write_volatile(bl);
                            (p as *mut u32).add(1).write_volatile(hvc);
                        }
                        arch::ic_iallu();
                        f.elr = s as u64;
                        // ARM state, IT cleared; flags and mode kept. Masked
                        // unless asked, so a RAM image taken around the call
                        // holds only the call's own stores.
                        f.spsr &= !(vcpu::SPSR_T | 0x0600_fc00);
                        if !irq { f.spsr |= 0xc0; }
                        vm.observer.calling = true;
                        println!("obs: calling shim={s:08x} entry={e:08x} irq={}", irq as u8);
                        break;
                    }
                    _ => ok = false,
                }
            }
            b"resume" => {
                if let Some((frame, el1)) = vm.observer.saved.take() {
                    *f = frame;
                    el1.install();
                }
                vm.observer.novr = 0;
                vm.observer.calling = false;
                println!("obs: resumed");
                break;
            }
            b"" => {}
            _ => ok = false,
        }
        if !ok { println!("obs: refused {}", core::str::from_utf8(cmd).unwrap_or("?")); }
        else if verb != b"r" && verb != b"ctx" && !verb.is_empty() { println!("obs: ok {}", core::str::from_utf8(verb).unwrap_or("?")); }
        n = 0;
    }
    // As for a debugger halt: no guest deadline sees the host's time here.
    let pause = now() - t0;
    vm.clock.t_entry += pause;
    vm.t_entry += pause;
    vm.t_main += pause;
    vm.crash_watch.pause(pause);
    vm.next_tick = now() + vm.freq / crate::TICK_HZ;
    crate::sync_vi(vm);
    crate::arm_timer(vm);
}
