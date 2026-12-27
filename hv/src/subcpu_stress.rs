//! Optional QEMU SUB deadline-stress hooks, isolated from production builds.
use super::*;
static SUB_FAILURE_LR: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
pub fn init(vm: &mut Vm, extras: &Extras) {
        let seed = extras.tag.iter().fold(0xcbf29ce484222325u64, |h, &b| (h ^ b as u64).wrapping_mul(0x100000001b3));
        vm.board.parts.sub.set_stress(seed);
        println!("icom-hv: sub CPU stress seed {seed}");
}
pub fn probe(vm: &Vm, f: &Frame) {
    if vm.n_probes == 6 && f.pc() == vm.probes[3].addr { SUB_FAILURE_LR.store(f.reg(14) as u64, core::sync::atomic::Ordering::Relaxed); }
}
/// Fixed receive-only bench controls. The POWER line is the same pin used
/// by the production panel; no firmware memory or instruction is changed.
pub fn command(vm: &mut Vm) {
    match vm.zrst.to_be_bytes() {
        [b'S', b'O', b'F', b'F'] | [b'S', b'O', b'N', b'!'] => {
            vm.board.parts.lines.power = true;
            println!("subboot: power down ns={}", guest_ns(vm, now()));
        }
        [b'S', b'R', b'E', b'L'] => {
            vm.board.parts.lines.power = false;
            println!("subboot: power released ns={}", guest_ns(vm, now()));
        }
        [b'S', b'A', b'R', b'M'] => {
            for p in &mut vm.probes[..2] {
                p.first = 0;
                p.last = 0;
                p.hits = 0;
            }
            vm.lcd_changes = 0;
            println!("subboot: armed ns={}", guest_ns(vm, now()));
        }
        [b'S', b'C', b'H', b'K'] => {
            let versions = vm.n_probes == 6 && vm.probes[1].first != 0;
            let mut enabled = [0];
            let enabled = guest_ram().read(0x203e_1da0, &mut enabled).is_ok() && enabled[0] != 0;
            let mut mirror = [0; ic705::subcpu::LEN];
            let mirror = guest_ram().read(0x2049_9553, &mut mirror).is_ok()
                && mirror == vm.board.parts.sub.status;
            let lcd = lcd_plane(vm).is_some_and(|(_, p)| p.chunks_exact(2).any(|b| b != &p[..2]));
            let rx = vm.board.parts.ifdsp.frequency.is_some_and(|hz| hz > 0)
                && vm.board.parts.ifdsp.state_word & (1 << 23) == 0;
            let failure = vm.probes[..vm.n_probes].iter().skip(2).any(|p| p.first != 0);
            let stress = vm.board.parts.sub.stress_stats().is_some_and(|(n, maxima)|
                n > 100 && maxima.iter().all(|&v| v > 0));
            println!("subboot: check ns={} versions={} enabled={} mirror={} lcd={} changes={} rx={} failure={} power={:?} stress={}",
                guest_ns(vm, now()), versions, enabled, mirror, lcd,
                vm.lcd_changes, rx, failure, vm.board.parts.sub.power_state, stress);
        }
        [b'S', b'V', b'I', b'E'] => dump_lcd(vm, guest_ns(vm, now()) / 1_000_000),
        _ => {}
    }
}
pub fn finish(vm: &mut Vm, crash: bool) {
        let versions = vm.n_probes == 6 && vm.probes[1].first != 0;
        let failure = vm.probes[..vm.n_probes].iter().skip(2).any(|p| p.first != 0);
        let mut enabled = [0];
        let enabled = guest_ram().read(0x203e_1da0, &mut enabled).is_ok() && enabled[0] != 0;
        let mut mirror = [0; ic705::subcpu::LEN];
        let mirror_ok = guest_ram().read(0x2049_9553, &mut mirror).is_ok()
            && mirror == vm.board.parts.sub.status;
        let exercised = vm.board.parts.sub.stress_stats().is_some_and(|(n, maxima)| n > 100 && maxima.iter().all(|&v| v > 0));
        let ok = !crash && enabled && mirror_ok && exercised && versions && !failure
            && vm.lcd_changes > 0 && vm.board.parts.sub.first_pass_ns.is_some();
        println!("icom-hv: sub CPU stress boot {} {:?}, failure LR {:08x}", if ok { "PASS" } else { "FAIL" }, vm.board.parts.sub.stress_stats(), SUB_FAILURE_LR.load(core::sync::atomic::Ordering::Relaxed));
}
