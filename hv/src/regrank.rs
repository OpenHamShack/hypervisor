//! Diagnostic owner adapter. Never reads a guest register payload.
use super::*;
#[cfg(feature = "ic9700-regrank")]
use core::sync::atomic::Ordering;
#[cfg(feature = "ic9700-regrank")]
use bcm2710_net::regrank::{PHASE, EXCHANGE};

fn phase(vm: &Vm) -> u8 {
    #[cfg(feature = "ic9700-regrank")]
    { let selected = PHASE.load(Ordering::Acquire); if selected != 0 { return selected; } }
    if vm.phase == Phase::Main { boottimes::regrank_phase() }
    else { 0 }
}

pub fn context(vm: &mut Vm, pc: u32, ipa: u32, width: u8, write: bool) {
    if !(radio::board::CS1_BASE..radio::board::CS1_BASE + 0x1000).contains(&ipa)
        && !(radio::board::CS2_BASE..radio::board::CS2_BASE + 0x10).contains(&ipa) { return; }
    let phase = phase(vm);
    radio::regrank::context(&mut vm.board, pc, ipa, width, write, phase);
}

#[cfg(feature = "ic9700-regrank")]
pub fn service(vm: &Vm, t: u64) {
    EXCHANGE.service(|out| dump(vm, t, out));
}

pub fn dump(vm: &Vm, t: u64, out: &mut [u8]) -> usize {
    radio::regrank::dump(&vm.board, guest_ns(vm, t), boottimes::regrank_boot(), phase(vm), out)
}
