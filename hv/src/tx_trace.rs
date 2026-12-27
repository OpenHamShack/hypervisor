//! Emulation-only stock TX stimulus, clocked by guest time, never host sleeps.
use super::*;

#[cfg(not(feature = "qemu"))]
compile_error!("tx-trace requires QEMU");
// All physical networking/USB/card/debug and rendering profiles enter one
// of these roots. pi400/bcm2710 select the emulated SoC and are necessary
// for QEMU too; they do not by themselves start radio-facing I/O here.
#[cfg(any(feature = "net", feature = "rendering", feature = "card",
    feature = "picked", feature = "picker", feature = "sd-image",
    feature = "netboot", feature = "guest-ohs", feature = "snapshot",
    feature = "observer-pi", feature = "dsp-c5517", feature = "ic7610", feature = "ic705",
    feature = "ic7300"))]
compile_error!("tx-trace cannot be combined with physical I/O or Pi radio profiles");

#[derive(Clone, Copy)]
pub struct Run { kind: u8, stage: u8, due: u64, hold_ns: u64, last: u8 }

pub fn command(vm: &mut Vm, line: &[u8], t: u64) -> bool {
    if line == b"tx-info" {
        println!("sat-test: tx-trace v1 emulation-only");
        return true;
    }
    let Some(spec) = line.strip_prefix(b"tx-run ") else { return false; };
    let mut words = core::str::from_utf8(spec).unwrap_or("").split_ascii_whitespace();
    let kind = match words.next() { Some("civ") => 0, Some("send") => 1, Some("cw") => 2, _ => 255 };
    let hold = words.next().and_then(|s| s.parse::<u64>().ok()).filter(|v| (100..=2000).contains(v));
    if kind == 255 || hold.is_none() || words.next().is_some() || vm.sat_test.tx_run.is_some() {
        println!("sat-test: refused"); return true;
    }
    vm.sat_test.tx_run = Some(Run { kind, stage: 0, due: guest_ns(vm, t) + 500_000_000,
        hold_ns: hold.unwrap() * 1_000_000, last: 255 });
    println!("sat-test: tx-armed");
    true
}

pub fn tick(vm: &mut Vm, t: u64) {
    let Some(mut run) = vm.sat_test.tx_run else { return; };
    let ns = guest_ns(vm, t);
    modechange_trace::context(ns);
    let mut state = [0u8];
    if guest_ram().read(0x204105fa, &mut state).is_ok() && state[0] != run.last {
        radio::control_trace::emit("tx-state", &state);
        run.last = state[0];
    }
    if ns >= run.due {
        if run.stage == 2 {
            vm.sat_test.tx_run = None;
            println!("sat-test: tx-done ns={ns}");
            return;
        }
        let down = run.stage == 0;
        // Timestamp describes request injection. CI-V acceptance and the
        // firmware's sequencer state are separate evidence, not this edge.
        radio::control_trace::emit("tx-edge", &[run.kind, down as u8]);
        match run.kind {
            0 => assert!(vm.board.trace_civ(&[0x1c, 0, down as u8])),
            1 => vm.board.parts.cpld.trace_send = down,
            // Sub reply bit1 = straight key/paddle; bit0 stays released.
            2 => vm.board.parts.sub.set_inputs(if down { 1 } else { 3 }),
            _ => unreachable!(),
        }
        run.stage += 1;
        run.due = ns + if down { run.hold_ns } else { 1_000_000_000 };
    }
    vm.sat_test.tx_run = Some(run);
}
