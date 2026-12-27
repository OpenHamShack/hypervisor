//! Stopped radio state. The paired 7610 rendezvous releases every peer
//! model borrow before Main reads it; no CPU or DMA runs during card I/O.
use crate::context;
#[cfg(not(feature = "pi400"))]
use crate::host::sdhost;
use crate::host::uart;
#[cfg(not(feature = "pi400"))]
use crate::host::watchdog;
use crate::{Frame, Phase, Vm, arch, guest_ns, now, radio};
#[cfg(not(feature = "pi400"))]
use cardstore::ops::Disk;
use cardstore::snapshot::Area;
use core::sync::atomic::{AtomicBool, Ordering};
use hv_core::snapshot::{Digest, Read, Result, Sha256, State, Write};

static REQUEST: AtomicBool = AtomicBool::new(false);
static IDENTITY: crate::Global<([u8; 32], [u8; 32])> = crate::Global::new();

pub fn identity(image: &[u8], flash: &[u8]) {
    unsafe { IDENTITY.init((Sha256::digest(image).into(), Sha256::digest(flash).into())) };
}
#[cfg(not(feature = "pi400"))]
struct Sd(sdhost::Card);
#[cfg(not(feature = "pi400"))]
impl Disk for Sd {
    fn sectors(&self) -> u64 {
        self.0.sectors
    }
    fn read(&mut self, s: u64, b: &mut [u8]) -> Result<()> {
        self.0.read(s, b)
    }
    fn write(&mut self, s: u64, b: &[u8]) -> Result<()> {
        self.0.write(s, b)
    }
    fn pet(&mut self) {
        watchdog::arm(15);
    }
}
#[cfg(not(feature = "pi400"))]
fn open_card() -> Result<Sd> {
    sdhost::open().map(Sd)
}
#[cfg(feature = "pi400")]
mod pi_card;
#[cfg(feature = "pi400")]
use pi_card::open as open_card;
fn flash() -> &'static [u8] {
    let (.., len, pa) = context::guest().memory.map.flash;
    unsafe { core::slice::from_raw_parts(pa as *const u8, len as usize) }
}

// Native EL1/AArch32 state which CP15 emulation and Frame do not own.
// EL2's stage-2 tables, host interrupt controller and timer are rebuilt.
macro_rules! native {
    ($($get:ident => $set:ident),* $(,)?) => {
        #[derive(Default, hv_core::snapshot::State)]
        #[snapshot(version = 1)]
        struct Native { $($get:u64,)* fp:[u128;16] }
        impl Native {
            fn capture()->Self {let mut n=Self {$($get:arch::$get(),)* fp:[0;16]};arch::fp_save(&mut n.fp);n}
            fn install(&self) {$(arch::$set(self.$get);)* arch::fp_load(&self.fp);}
        }
    };
}
native! {
    sctlr_el1=>set_sctlr_el1, tcr_el1=>set_tcr_el1,
    ttbr0_el1=>set_ttbr0_el1, ttbr1_el1=>set_ttbr1_el1,
    mair_el1=>set_mair_el1, amair_el1=>set_amair_el1,
    cpacr_el1=>set_cpacr_el1, vbar_el1=>set_vbar_el1,
    contextidr_el1=>set_contextidr_el1, par_el1=>set_par_el1,
    dacr32_el2=>set_dacr32_el2, ifsr32_el2=>set_ifsr32_el2,
    esr_el1=>set_esr_el1, far_el1=>set_far_el1,
    afsr0_el1=>set_afsr0_el1, afsr1_el1=>set_afsr1_el1,
    tpidr_el0=>set_tpidr_el0, tpidrro_el0=>set_tpidrro_el0,
    tpidr_el1=>set_tpidr_el1, spsr_el1=>set_spsr_el1,
    spsr_irq=>set_spsr_irq, spsr_fiq=>set_spsr_fiq,
    spsr_abt=>set_spsr_abt, spsr_und=>set_spsr_und,
    fpexc32_el2=>set_fpexc32_el2, fpsr=>set_fpsr, fpcr=>set_fpcr,
}

#[derive(Default, State)]
#[snapshot(version = 1)]
struct Registers {
    cpacr: u64,
    frame: Frame,
    native: Native,
}
impl Registers {
    fn capture(frame: &Frame) -> Self {
        Self {
            cpacr: unsafe { (*context::current().fast.get()).cpacr },
            frame: *frame,
            native: Native::capture(),
        }
    }
    fn install(&self) {
        unsafe {
            (*context::current().fast.get()).cpacr = self.cpacr;
        }
        self.native.install();
    }
}

#[cfg(feature = "ic7610-dual")]
static PEERS: hv_core::snapshot::Rendezvous = hv_core::snapshot::Rendezvous::new();
#[cfg(feature = "ic7610-dual")]
static PEER_CPU: crate::Global<Registers> = crate::Global::new();
#[cfg(feature = "ic7610-dual")]
static PEER_FLASH: crate::Global<[u8; 32]> = crate::Global::new();
#[cfg(feature = "ic7610-dual")]
static RESTORED: AtomicBool = AtomicBool::new(false);

#[cfg(feature = "ic7610-dual")]
pub fn bind_peer_flash() {
    unsafe {
        PEER_FLASH.init(Sha256::digest(flash()).into());
    }
}
#[cfg(feature = "ic7610-dual")]
pub fn peer_requested() -> bool {
    PEERS.requested().is_some()
}

/// Only called after display::trap returns: its &mut Vm and all bus
/// borrows have ended. While parked, this core owns only its CPU copy.
#[cfg(feature = "ic7610-dual")]
pub fn peer_exit(f: &Frame) {
    let Some(ticket) = PEERS.requested() else {
        return;
    };
    let t = now();
    arch::set_cnthp_ctl_el2(0);
    unsafe {
        PEER_CPU.init(Registers::capture(f));
    }
    PEERS.acknowledge(ticket);
    while PEERS.waiting(ticket) {
        core::hint::spin_loop();
    }
    // Release/acquire above publishes Main's new common epoch. Main has
    // dropped all peer references before releasing this core.
    let vm = unsafe { context::guest().vm.get() };
    resume(vm, now() - t);
    arch::set_cnthp_ctl_el2(1);
}

/// Fresh-process SUB startup, after reset_cpu/HCR/stage 2 initialization.
#[cfg(feature = "ic7610-dual")]
pub fn start_peer(vm: &mut Vm) {
    if RESTORED.load(Ordering::Acquire) {
        unsafe { PEER_CPU.shared() }.install();
        vm.clock =
            hv_core::guestclock::GuestClock::from_epoch(unsafe { *context::EPOCH.shared() }, 0);
        vm.t_entry = now();
        vm.t_main = now();
        vm.next_tick = now() + vm.freq / crate::TICK_HZ;
        vm.vg_charged = vm.board.soc.dev.openvg.spent;
        vm.crash_watch = hv_core::crash::Watch::default();
        arch::tlbi_guest_all();
        arch::ic_iallu();
        crate::sync_vi(vm);
        println!("snapshot: SUB restored before first instruction");
    }
}

pub fn command(word: u32) {
    if word == u32::from_be_bytes(*b"SNAP") {
        REQUEST.store(true, Ordering::Relaxed);
    }
}

fn resume(vm: &mut Vm, pause: u64) {
    vm.clock.t_entry += pause;
    vm.t_entry += pause;
    vm.t_main += pause;
    vm.crash_watch.pause(pause);
    vm.next_tick = now() + vm.freq / crate::TICK_HZ;
    crate::sync_vi(vm);
    crate::arm_timer(vm);
}

fn stopped<T>(vm: &mut Vm, action: impl FnOnce(&mut Vm, u64) -> Result<T>) -> Result<T> {
    #[cfg(feature = "ic7610-dual")]
    let ticket = {
        let ticket = PEERS.begin();
        let deadline = now() + vm.freq * 2;
        while !PEERS.parked(ticket) {
            if now() >= deadline {
                PEERS.release(ticket);
                return Err("snapshot SUB pause timed out");
            }
            core::hint::spin_loop();
        }
        ticket
    };
    let t = now();
    let ns = guest_ns(vm, t);
    let result = action(vm, ns);
    #[cfg(feature = "ic7610-dual")]
    unsafe {
        *context::EPOCH.get() = hv_core::guestclock::HostEpoch::restored(now(), vm.freq, ns);
    }
    resume(vm, now() - t);
    #[cfg(feature = "ic7610-dual")]
    PEERS.release(ticket);
    result
}

/// Both runtime paths call this only while the peer is stopped (or has
/// never entered). Restoring the binding even on error is essential.
#[cfg(feature = "ic7610-dual")]
fn on_peer<T>(action: impl FnOnce(&mut Vm) -> Result<T>) -> Result<T> {
    unsafe {
        context::install(&context::CORE1);
    }
    let result = action(unsafe { context::guest().vm.get() });
    unsafe {
        context::install(&context::CORE0);
    }
    result
}

// Describe each private extent explicitly. Neither the rounded stage-2
// padding nor a shared alias is streamed as private RAM. CS2 follows once.
fn regions() -> impl Iterator<Item = (u32, u32)> {
    let m = context::guest().memory.map;
    core::iter::once((m.ram.0, m.ram.1)).chain(m.ext.iter().copied())
}
fn memory(addr: u32, len: u32) -> Result<&'static mut [u8]> {
    let pa = context::guest()
        .memory
        .pa(addr, len as usize, true)
        .map_err(|_| "snapshot private memory map differs")?;
    Ok(unsafe { core::slice::from_raw_parts_mut(pa as *mut u8, len as usize) })
}
fn save_guest(vm: &Vm, cpu: &Registers, w: &mut dyn Write) -> Result<()> {
    context::guest().id.0.save(w)?;
    cpu.save(w)?;
    vm.cp15.save(w)?;
    vm.fpctl.save(w)?;
    vm.board.save(w)?;
    (regions().count() as u32).save(w)?;
    for (addr, len) in regions() {
        addr.save(w)?;
        len.save(w)?;
        w.bytes(memory(addr, len)?)?;
    }
    Ok(())
}
fn load_guest(vm: &mut Vm, r: &mut dyn Read) -> Result<Registers> {
    if u8::read(r)? != context::guest().id.0 {
        return Err("snapshot guest identity differs");
    }
    // Loaded into a blank, not `read`: `Frame` keeps its vector-reserved
    // pad as a binding, and the codec refuses to construct any object
    // with one from the stream. Every restore since the codec landed
    // (2d462f15) was refused here, before the board was reached.
    let mut cpu = Registers::default();
    cpu.load(r)?;
    vm.cp15.load(r)?;
    vm.fpctl.load(r)?;
    vm.board.load(r)?;
    vm.board.snapshot_ready()?;
    if u32::read(r)? != regions().count() as u32 {
        return Err("snapshot memory extent count differs");
    }
    for (addr, len) in regions() {
        if u32::read(r)? != addr || u32::read(r)? != len {
            return Err("snapshot memory extent differs");
        }
        r.bytes(memory(addr, len)?)?;
        let pa = context::guest()
            .memory
            .pa(addr, len as usize, true)
            .unwrap();
        arch::dc_civac_range(pa, len as u64);
    }
    #[cfg(feature = "ic705")]
    crate::ic705_observation_probes(vm, memory(radio::MAIN_ENTRY, 0x80)?);
    vm.phase = Phase::Main;
    Ok(cpu)
}

fn save(vm: &Vm, f: &Frame, ns: u64) -> Result<u64> {
    vm.board.snapshot_ready()?;
    let id = unsafe { IDENTITY.shared() };
    if <[u8; 32]>::from(Sha256::digest(flash())) != id.1 {
        return Err("snapshot refuses modified flash");
    }
    #[cfg(feature = "ic7610-dual")]
    on_peer(|peer| {
        peer.board.snapshot_ready()?;
        if peer.phase != Phase::Main {
            return Err("snapshot SUB not running");
        }
        if <[u8; 32]>::from(Sha256::digest(flash())) != unsafe { *PEER_FLASH.shared() } {
            return Err("snapshot refuses modified SUB flash");
        }
        Ok(())
    })?;
    let mut disk = open_card()?;
    let area = Area::locate(&mut disk)?.ok_or("snapshot needs a dedicated type-DA partition")?;
    let cpu = Registers::capture(f);
    #[cfg(feature = "ic9700")]
    let cpu = { let mut cpu = cpu; cpu.native.sctlr_el1 = vm.uncached.sctlr(); cpu };
    let record = area.save(&mut disk, id.0, |w| {
        2u32.save(w)?;
        vm.freq.save(w)?;
        arch::midr_el1().save(w)?;
        ns.save(w)?;
        (if cfg!(feature = "ic7610-dual") {
            2u8
        } else {
            1u8
        })
        .save(w)?;
        save_guest(vm, &cpu, w)?;
        #[cfg(feature = "ic7610-dual")]
        {
            on_peer(|peer| save_guest(peer, unsafe { PEER_CPU.shared() }, w))?;
            (radio::board::CS2_SIZE as u32).save(w)?;
            w.bytes(crate::display::snapshot_cs2())?;
        }
        Ok(())
    })?;
    Ok(record.generation)
}

pub fn exit(vm: &mut Vm, f: &Frame) {
    #[cfg(feature = "snapshot-test")]
    test_exit(vm);
    if !REQUEST.swap(false, Ordering::Relaxed) {
        return;
    }
    if vm.phase != Phase::Main {
        println!("snapshot: refused: main image not running");
        return;
    }
    let result = stopped(vm, |vm, ns| save(vm, f, ns).map(|g| (g, ns)));
    match result {
        Ok((g, ns)) => println!("snapshot: saved generation={g} guest_ns={ns}"),
        Err(e) => println!("snapshot: refused: {e}"),
    }
}

/// Validate identity and the whole body before mutation. Any later decode
/// error halts before either guest starts. Model callbacks remain fresh.
pub fn restore(vm: &mut Vm, f: &mut Frame) -> Result<bool> {
    let mut disk = match open_card() {
        Ok(d) => d,
        Err(e) => {
            println!("snapshot: no card ({e}); cold boot");
            return Ok(false);
        }
    };
    let Some(area) = Area::locate(&mut disk)? else {
        return Ok(false);
    };
    let Some(record) = area.latest(&mut disk)? else {
        println!("snapshot: empty; cold boot");
        return Ok(false);
    };
    let mut r = area.open(&mut disk, record, unsafe { IDENTITY.shared().0 })?;
    hv_core::snapshot::version(&mut r, 2)?;
    if u64::read(&mut r)? != vm.freq || u64::read(&mut r)? != arch::midr_el1() {
        return Err("snapshot host CPU or counter frequency differs");
    }
    let ns = u64::read(&mut r)?;
    if u8::read(&mut r)? != if cfg!(feature = "ic7610-dual") { 2 } else { 1 } {
        return Err("snapshot guest count differs");
    }
    let cpu = load_guest(vm, &mut r)?;
    #[cfg(feature = "ic7610-dual")]
    {
        on_peer(|peer| {
            let cpu = load_guest(peer, &mut r)?;
            unsafe {
                *context::guest().entry.get() = cpu.frame;
                PEER_CPU.init(cpu);
            }
            Ok(())
        })?;
        if u32::read(&mut r)? != radio::board::CS2_SIZE as u32 {
            return Err("snapshot shared CS2 size differs");
        }
        r.bytes(crate::display::snapshot_cs2())?;
        crate::display::snapshot_clean_cs2();
    }
    r.finish()?;
    *f = cpu.frame;
    crate::ram_code(vm);
    cpu.install();
    arch::tlbi_guest_all();
    arch::ic_iallu();
    vm.t_entry = now();
    vm.t_main = vm.t_entry;
    vm.next_tick = vm.t_entry + vm.freq / crate::TICK_HZ;
    vm.clock.restore_at(vm.t_entry, ns);
    #[cfg(feature = "ic9700")]
    {
        vm.uncached = hv_core::uncached::UncachedCost::new();
        vm.uncached.write_sctlr(cpu.native.sctlr_el1);
        vm.uncached.sample(unsafe { (*context::current().timing.get()).guest }, vm.freq, 0);
        vm.hcr = if hv_core::uncached::UncachedCost::caches_off(vm.uncached.sctlr()) {
            vm.hcr | hv_core::arch::hcr::TPU
        } else { vm.hcr & !hv_core::arch::hcr::TPU };
        arch::set_hcr_el2(vm.hcr);
        // ram_code() above made all of RAM executable and writable; the
        // restored SCTLR decides (fetchcoh). RAM was just published whole.
        crate::fetch_policy(vm, true);
    }
    #[cfg(feature = "ic7610-dual")]
    unsafe {
        *context::EPOCH.get() = hv_core::guestclock::HostEpoch::restored(vm.t_entry, vm.freq, ns);
        RESTORED.store(true, Ordering::Release);
    }
    vm.vg_charged = vm.board.soc.dev.openvg.spent;
    vm.crash_watch = hv_core::crash::Watch::default();
    crate::sync_vi(vm);
    crate::arm_timer(vm);
    println!(
        "snapshot: restored generation={} guest_ns={ns}",
        record.generation
    );
    Ok(true)
}

// Fixed receive-only probes. No arbitrary CI-V, transmit opcode, key or
// panel tap is exposed. 7610's front panel has no dial adapter, so its
// receive VFO uses the same documented CI-V tune command as a real radio.
#[cfg(feature = "snapshot-test")]
static TEST_COMMAND: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
#[cfg(feature = "snapshot-test")]
pub fn test_command(word: u32) {
    if [*b"CIV?", *b"TUN1", *b"TUN2", *b"VIEW"].contains(&word.to_be_bytes()) {
        TEST_COMMAND.store(word, Ordering::Relaxed);
    }
}
#[cfg(feature = "snapshot-test")]
fn screen(vm: &Vm) -> Result<u32> {
    use hv_core::mmio::GuestMem;
    use rza1::vdc5::PixelFormat::*;
    let scanout = vm.board.soc.dev.vdc5.scanout();
    let mut crc = 0;
    let mut planes = 0;
    for l in scanout.layers.iter().flatten() {
        let bits = match l.format {
            Rgb565 | Argb1555 | Argb4444 | YCbCr422 | Rgba5551 => 16,
            Rgb888 | Argb8888 | YCbCr444 | Rgba8888 => 32,
            Clut8 => 8,
            Clut4 => 4,
            Clut1 => 1,
            Reserved(_) => return Err("snapshot-test unsupported LCD format"),
        };
        let bytes = (l.width as usize * bits).div_ceil(8);
        if bytes == 0 || l.height == 0 {
            continue;
        }
        if bytes > l.stride as usize {
            return Err("snapshot-test invalid LCD stride");
        }
        let mut buf = [0u8; 4096];
        for y in 0..l.height {
            let row = l
                .addr
                .checked_add(y.checked_mul(l.stride).ok_or("LCD overflow")?)
                .ok_or("LCD overflow")?;
            for off in (0..bytes).step_by(buf.len()) {
                let n = (bytes - off).min(buf.len());
                crate::guest_ram()
                    .read(
                        row.checked_add(off as u32).ok_or("LCD overflow")?,
                        &mut buf[..n],
                    )
                    .map_err(|_| "snapshot-test unmapped LCD")?;
                crc = hv_core::crc32::update(crc, &buf[..n]);
            }
        }
        #[cfg(feature = "ic7610-dual")]
        for color in vm.board.soc.dev.vdc5_clut.colors(
            l.plane,
            vm.board.soc.dev.vdc5.clut_banks()[l.plane as usize],
        ) {
            crc = hv_core::crc32::update(crc, &color.to_le_bytes());
        }
        planes += 1;
    }
    if planes == 0 {
        return Err("snapshot-test no LCD plane");
    }
    Ok(crc)
}
#[cfg(feature = "snapshot-test")]
fn test_exit(vm: &mut Vm) {
    let address = if cfg!(feature = "ic705") {
        0xa4
    } else if cfg!(feature = "ic9700") {
        0xa2
    } else if cfg!(feature = "ic7610") {
        0x98
    } else {
        0x94
    };
    match TEST_COMMAND.swap(0, Ordering::Relaxed).to_be_bytes() {
        [b'C', b'I', b'V', b'?'] => {
            vm.board.civ_feed(&[0xfe, 0xfe, address, 0xe0, 0x03, 0xfd]);
        }
        word @ ([b'T', b'U', b'N', b'1'] | [b'T', b'U', b'N', b'2']) => {
            let second = if word[3] == b'2' { 0x10 } else { 0 };
            let tail = if cfg!(feature = "ic9700") {
                [0x50, 0x45, 0x01]
            } else {
                [0x10, 0x07, 0]
            };
            vm.board.civ_feed(&[
                0xfe, 0xfe, address, 0xe0, 0x05, 0, second, tail[0], tail[1], tail[2], 0xfd,
            ]);
            println!("snapshot-test: tune");
        }
        [b'V', b'I', b'E', b'W'] => {
            let result = stopped(vm, |vm, _| {
                #[cfg(feature = "ic7610-dual")]
                {
                    let _ = vm;
                    on_peer(|peer| screen(peer))
                }
                #[cfg(not(feature = "ic7610-dual"))]
                {
                    screen(vm)
                }
            });
            match result {
                Ok(crc) => println!("snapshot-test: screen={crc:08x}"),
                Err(e) => println!("snapshot-test: screen unavailable: {e}"),
            }
        }
        _ => {}
    }
    while let Some(b) = vm.board.civ_take() {
        println!("snapshot-test: civ={b:02x}");
    }
}
