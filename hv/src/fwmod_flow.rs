//! Local acceptance instrumentation, using the production Board CI-V path.
use super::*;
#[path = "fwmod_flow_plan.rs"]
mod plan;

pub fn tick(vm: &mut Vm, f: &Frame, t: u64) {
    if vm.phase != Phase::Main { return; }
    let ms = us(t - vm.t_main, vm.freq) / 1000;
    #[cfg(feature = "ic7300-release-test")]
    {
        // Guest-time scheduling avoids host stdio buffering delaying inputs
        // until the final dump. No arbitrary key/CI-V or driver write exists.
        // The original single-wire firmware can leave an isolated read
        // unanswered. Like an ordinary client, retry only that fixed query,
        // at most three times, and stop when its actual reply was observed.
        if vm.release_step < 3 && ms >= 9000 + vm.release_step as u64 * 1000 {
            if !vm.release_identified {
                println!("RELEASE-ID-ATTEMPT {} {ms}", vm.release_step + 1);
                for b in b"IHV read 19\n" { qemu_civ::byte(vm, *b); }
            }
            vm.release_step += 1;
        }
        if vm.release_step == 3 && ms >= 12000 {
            dump_lcd(vm, ms);
            vm.release_step = 4;
        }
        if vm.release_step == 4 && ms >= 13000 {
            println!("RELEASE-SCOPE {ms}");
            for b in b"IHV press M_SCOPE\n" { qemu_civ::byte(vm, *b); }
            vm.release_step = 5;
        }
    }
    // Full bounded main-run sampling, including the scripted queries. This is
    // timer sampling, not instruction coverage or a count of function calls.
    println!("FWMOD-PC {ms} {:08x} {:08x}", f.pc(), f.spsr as u32);
    // 1.42/1.43 share these runtime mirrors (notes/ic7300-v143.md).
    // The private runner checks the exact release identity before packing.
    // Observe the firmware's input mirror and TX state; never replace them.
    let mut send = [0; 4];
    let mut inputs = [0; 11];
    let mut flags = [0; 1];
    if guest_ram().read(0x2039077f, &mut send).is_ok()
        && guest_ram().read(0x203def4e, &mut inputs).is_ok()
        && guest_ram().read(0x203def5a, &mut flags).is_ok()
    {
        println!("FWMOD-STATE {ms} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {} {} {:02x}",
            send[1], send[3], flags[0], inputs[0], inputs[1], inputs[2], inputs[10],
            vm.board.parts.dsp.p(0x00) >> 23 & 1,
            vm.board.parts.dsp.ptt() as u8, vm.board.parts.dsp.transmitting() as u8,
            vm.board.parts.fp.leds().on);
    }
    for line in plan::SCRIPT.lines().filter(|l| !l.starts_with('#') && !l.is_empty()).skip(vm.flow_step) {
        let (at, command) = plan::parse(line).expect("invalid built-in receive-only script");
        if ms < at { break; }
        println!("FWMOD-STEP {} {at} {command}", vm.flow_step);
        for b in b"IHV ".iter().chain(command.as_bytes()).chain(b"\n") {
            qemu_civ::byte(vm, *b);
        }
        vm.flow_step += 1;
    }
}

pub fn finish(vm: &Vm) {
    // Private harness evidence, emitted only with this QEMU-only feature.
    // Read the production EEPROM and scope endpoint without modifying them.
    for (n, row) in vm.board.parts.eeprom.contents().chunks(32).enumerate() {
        let mut text = parts::fpctl::Reply::new();
        for b in row { let _ = write!(text, "{b:02x}"); }
        println!("FWMOD-EEPROM {:04x} {}", n * 32, text.as_str());
    }
    println!("FWMOD-SCOPE reads={}", vm.board.parts.fpga.reads);
}
