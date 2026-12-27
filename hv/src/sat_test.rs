//! Standalone QEMU UI harness with bounded command grammars.
//! The default grammar admits receive controls. The txprotect-test feature
//! adds MODEL sensor and fixed stock TX/power/timer experiment inputs.
use super::*;
#[path = "sat_protocol.rs"]
mod protocol;
#[cfg(feature = "ic9700-dxfmt-test")]
#[path = "dxfmt_test.rs"]
mod dxfmt;
// Each console must own the UART input and CI-V output alone.
#[cfg(any(feature = "net", feature = "rendering", feature = "qemu-civ"))]
compile_error!("ic9700-sat-test needs a standalone QEMU image without another console/network/rendering");
#[cfg(all(feature = "ic9700-thermal-test", feature = "subcpu-real"))]
compile_error!("ic9700-thermal-test injects the MODEL backend only");
#[cfg(all(feature = "ic9700-txprotect-test", any(feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot", feature = "guest-ohs")))]
compile_error!("ic9700-txprotect-test is a standalone stock QEMU experiment");
#[cfg(all(feature = "ic9700-txfixtures", any(feature = "picked", feature = "card", feature = "picker", feature = "sd-image", feature = "netboot", feature = "snapshot", feature = "tx-trace", feature = "gdb")))]
compile_error!("ic9700-txfixtures requires standalone emulation with refusing sinks and no restore/debugger");

pub struct State {
    #[cfg(feature = "ic9700-txfixtures")]
    pub clock: radio::board::txfixtures::Clock,
    #[cfg(all(feature = "ic9700-txfixtures", feature = "guest-ohs"))]
    guest_line: [u8; 512],
    #[cfg(all(feature = "ic9700-txfixtures", feature = "guest-ohs"))]
    guest_len: usize,
    #[cfg(feature = "ic9700-lan-test")]
    lan: lan_test::State,
    #[cfg(feature = "tx-trace")]
    pub tx_run: Option<crate::tx_trace::Run>,
    line: [u8; 96],
    len: usize,
    overflow: bool,
    reply: [u8; 128],
    rlen: usize,
    monitored: bool,
    gate_seen: u32,
    wait_until: Option<u64>,
    #[cfg(feature = "ic9700-dxfmt-test")]
    dxfmt: dxfmt::Source,
    #[cfg(feature = "ic9700-fpga-trace")]
    parameter_commit: u64,
}
impl State {
    pub const fn new() -> Self { Self { #[cfg(feature = "ic9700-txfixtures")] clock: radio::board::txfixtures::Clock::new(), #[cfg(all(feature = "ic9700-txfixtures", feature = "guest-ohs"))] guest_line: [0;512], #[cfg(all(feature = "ic9700-txfixtures", feature = "guest-ohs"))] guest_len: 0, #[cfg(feature = "ic9700-lan-test")] lan: lan_test::State::new(), #[cfg(feature = "tx-trace")] tx_run: None, line: [0;96], len: 0, overflow: false, reply: [0;128], rlen: 0, monitored: false, gate_seen: 0, wait_until: None, #[cfg(feature = "ic9700-dxfmt-test")] dxfmt: dxfmt::Source::new(), #[cfg(feature = "ic9700-fpga-trace")] parameter_commit: 0 } }
}

#[cfg(feature = "ic9700-lan-test")]
#[path = "lan_test.rs"]
mod lan_test;

// This observer belongs to the standalone console, outside device sinks.
#[cfg(any(feature = "ic9700-fpga-trace", feature = "subcpu-trace", feature = "ic9700-i2c-trace", feature = "subcpu-wire"))]
static WIRE_EVENTS: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
#[cfg(any(feature = "ic9700-fpga-trace", feature = "subcpu-trace", feature = "ic9700-i2c-trace", feature = "subcpu-wire"))]
pub fn install() {
    #[cfg(feature = "ic9700-i2c-trace")]
    rza1::riic::trace::install(|ch, ns, kind, byte, ack| {
        println!("i2c: {ns} {ch} {} {byte:02x} {}", kind as char, ack as u8);
    });
    radio::control_trace::install(wire);
}

#[cfg(any(feature = "ic9700-fpga-trace", feature = "subcpu-trace", feature = "ic9700-i2c-trace", feature = "subcpu-wire"))]
fn wire_row(kind: &str, bytes: &[u8]) {
    use core::sync::atomic::Ordering;
    let id = WIRE_EVENTS.fetch_add(1, Ordering::Relaxed) + 1;
    #[cfg(feature = "ic9700-stockdiff")]
    stockdiff::wire(id);
    #[cfg(feature = "ic9700-modechange-trace")]
    modechange_trace::wire(id);
    let mut hex = [0u8; 256];
    assert!(bytes.len() * 2 <= hex.len());
    for (i, b) in bytes.iter().enumerate() {
        hex[i*2] = b"0123456789abcdef"[(b >> 4) as usize];
        hex[i*2+1] = b"0123456789abcdef"[(b & 15) as usize];
    }
    println!("wire: {id} {kind} {}", core::str::from_utf8(&hex[..bytes.len()*2]).unwrap());
}

#[cfg(any(feature = "ic9700-fpga-trace", feature = "subcpu-trace", feature = "ic9700-i2c-trace", feature = "subcpu-wire"))]
fn wire(kind: &str, bytes: &[u8]) {
    #[cfg(feature = "tx-trace")]
    if matches!(kind, "dma-store" | "tx-read") && !modechange_trace::enabled() { return; }
    // One standalone UART/VM owner. Batch EEPROM read bytes to avoid one
    // UART line per byte during the 150 KiB GPIO boot read. Preserve every
    // byte and its ACK; flush before any other event (including STOP).
    #[cfg(feature = "ic9700-i2c-trace")]
    unsafe {
        static mut READ: [u8; 128] = [0; 128];
        static mut LEN: usize = 0;
        let buf = &mut *(&raw mut READ);
        if kind == "eeprom-r" {
            buf[LEN..LEN + bytes.len()].copy_from_slice(bytes);
            LEN += bytes.len();
            if LEN == buf.len() { wire_row(kind, buf); LEN = 0; }
            return;
        }
        if LEN != 0 { wire_row("eeprom-r", &buf[..LEN]); LEN = 0; }
    }
    wire_row(kind, bytes);
}

/// Preserve configuration gate transitions between console commands.
/// Startup/reconfiguration can use these bits: CI-V 1C 00 supplies the
/// actual firmware keying state. Arm after the operating LCD appears.
pub fn observe(vm: &mut Vm) {
    if vm.sat_test.monitored { vm.sat_test.gate_seen |= vm.board.parts.fpga.audio_gate & 0x202; }
    #[cfg(feature = "ic9700-fpga-trace")]
    {
        let p = &vm.board.parts.fpga.parameters;
        if p.commits != vm.sat_test.parameter_commit {
            vm.sat_test.parameter_commit = p.commits;
            println!("params: begin {} {}", p.commits, p.sequence());
            for (chunk, words) in p.words().chunks(8).enumerate() {
                let mut row = [b' '; 72];
                for (n, word) in words.iter().enumerate() {
                    for digit in 0..8 {
                        row[n * 9 + digit + 1] = b"0123456789abcdef"[
                            ((word >> (28 - digit * 4)) & 15) as usize];
                    }
                }
                println!("params: words {:03x}{}", 0x400 + chunk * 32,
                    core::str::from_utf8(&row[..words.len() * 9]).unwrap());
            }
            println!("params: end {}", p.commits);
        }
    }
}

fn nibble(c: u8) -> Option<u8> {
    match c { b'0'..=b'9' => Some(c-b'0'), b'a'..=b'f' => Some(c-b'a'+10), _ => None }
}
pub fn byte(vm: &mut Vm, c: u8, t: u64) {
    #[cfg(feature = "ic9700-lan-test")]
    if lan_test::byte(vm, c) { return; }
    if c == b'\r' { return; }
    if c != b'\n' {
        if let Some(v) = vm.sat_test.line.get_mut(vm.sat_test.len) { *v = c; vm.sat_test.len += 1; }
        else { vm.sat_test.overflow = true; }
        return;
    }
    let overflow = core::mem::take(&mut vm.sat_test.overflow);
    let line = vm.sat_test.line;
    let n = vm.sat_test.len;
    vm.sat_test.len = 0;
    if overflow { println!("sat-test: refused"); return; }
    let line = &line[..n];
    #[cfg(feature = "ic9700-stockdiff")]
    if line == b"census" { stockdiff::dump(vm); return; }
    #[cfg(feature = "ic9700-lan-test")]
    if line == b"lan-status" { lan_test::status(vm); return; }
    #[cfg(feature = "ic9700-lan-test")]
    if line == b"lan-link on" || line == b"lan-link off" {
        lan_test::link(vm, line == b"lan-link on"); return;
    }
    if line == b"hello" { println!("sat-test: ready"); return; }
    // The receive front end as stock left it: CPLD +0/+2 as last written and
    // the port-10 words hv last latched (requested, before any refusal) and
    // applied. The band-profile capture (tools/ic9700_band_profile.py) reads
    // these beside stock's own RAM shadows, so a profile row is checked
    // against what actually reached the bus, not only what stock intended.
    // Read-only: no device access is recorded or changed.
    if line == b"front-state" {
        let c = &vm.board.parts.cpld;
        let s = &c.serial;
        println!("front-state: ns={} c0={:02x} c2={:02x} req8={:02x} req16={:04x} control8={:02x} control16={:04x}",
            guest_ns(vm, t), c.ctrl(), c.config(), s.requested8, s.requested16, s.control8, s.control16);
        return;
    }
    #[cfg(feature = "ic9700-graphics-test")]
    if line == b"graphics on" || line == b"graphics off" {
        graphics_trace::enable(vm, line == b"graphics on");
        return;
    }
    // Read-only inventory, including accesses before the operating screen.
    // These are the same counters that finish() reports; no device is read.
    if line == b"release-status" {
        println!("release-status: ns={} unknown={} pages={}",
            guest_ns(vm, t), vm.stats.mmio_unknown, vm.n_unknown);
        for u in &vm.unknown[..vm.n_unknown] {
            println!("release-mmio: page={:08x} reads={} writes={} first={:08x} pc={:08x} last={:08x} last_pc={:08x}",
                u.page, u.reads, u.writes, u.first, u.first_pc, u.last, u.last_pc);
        }
        println!("release-status: end");
        return;
    }
    #[cfg(feature = "observer-hv")]
    if observer_hv::command(vm, line, t) { return; }
    #[cfg(feature = "ic9700-txfixtures")]
    if let Some(input) = line.strip_prefix(b"txfixture ") {
        use radio::board::txfixtures::{Input, parse, sensors};
        if input == b"status" {
            struct Guards;
            impl core::fmt::Display for Guards {
                fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result { tx_guard::log(f) }
            }
            println!("txfixture: ns={} rate={} guards{}", guest_ns(vm, t), vm.sat_test.clock.rate(), Guards);
            return;
        }
        // OHS commands go through its ordinary console. Arming must arrive
        // through fp touch/press; there is deliberately no console arm verb.
        #[cfg(feature = "guest-ohs")]
        if let Some(command) = input.strip_prefix(b"guest ") {
            if matches!(command, b"tx.key on" | b"tx.key off" | b"tx.status")
                && vm.board.console_room() >= command.len()+1 {
                let ok = vm.board.console_feed(command) == command.len()
                    && vm.board.console_feed(b"\n") == 1;
                println!("{}", if ok { "txfixture: sent" } else { "sat-test: busy" });
            } else { println!("sat-test: refused"); }
            return;
        }
        let ok = match core::str::from_utf8(input).ok().and_then(parse) {
            Some(Input::Rate(rate)) => {
                let base = base_guest_ns(vm, t);
                vm.sat_test.clock.set_rate(base, rate)
            }
            Some(input) => sensors(&mut vm.board, input),
            None => false,
        };
        println!("{}", if ok { "txfixture: set" } else { "sat-test: refused" });
        return;
    }
    #[cfg(feature = "ic9700-txprotect-test")]
    if let Some(input) = line.strip_prefix(b"txprotect ") {
        use radio::board::txprotect_probe::{parse, inject};
        let ok = core::str::from_utf8(input).ok().and_then(parse)
            .is_some_and(|input| inject(&mut vm.board, input));
        println!("{}", if ok { "txprotect: set" } else { "sat-test: refused" });
        return;
    }
    #[cfg(feature = "ic9700-thermal-test")]
    if let Some(values) = line.strip_prefix(b"thermal ") {
        let parsed = core::str::from_utf8(values).ok().and_then(|s| {
            let mut fields = s.split_ascii_whitespace();
            let mut values = [0u16; 3];
            for v in &mut values { *v = fields.next()?.parse().ok()?; }
            fields.next().is_none().then_some(values)
        });
        if let Some(v) = parsed.filter(|v| vm.board.parts.sub.set_pa_temperatures(*v)) {
            println!("thermal: set {} {} {}", v[0], v[1], v[2]);
        } else { println!("sat-test: refused"); }
        return;
    }
    #[cfg(feature = "ic9700-thermal-test")]
    if line == b"thermal" {
        let s = &vm.board.parts.cpld.serial;
        println!("thermal: ns={} fan_dac9={} front8={} front16={} replies={}",
            guest_ns(vm, t), s.levels[9], s.requested8, s.requested16,
            vm.board.parts.sub.replies);
        for (ch, value) in s.levels.iter().enumerate() {
            println!("thermal-dac: ch={ch} value={value}");
        }
        println!("thermal: end");
        return;
    }
    #[cfg(feature = "subcpu-real")]
    if line == b"subcpu" {
        let s = &vm.board.parts.sub;
        let m = &s.machine;
        let unknown = m.hw.accesses[..m.hw.accesses_n].iter().filter(|a| !a.modelled).count();
        println!("subcpu: main={} sub={} lo={} pf0={} spi={} frames={} replies={} polls={} gap_ns={} instructions={} ticks={} skipped={} unknown={} fault={} pc={} exception={} pb={} inputs={}",
            s.rf_hz(0).unwrap_or(0), s.rf_hz(1).unwrap_or(0), m.hw.lo_records, m.hw.pf0_high,
            m.hw.spi_clocks, s.frames, s.replies, s.polls, s.poll_gap_ns, m.cpu.instructions, m.hw.ticks,
            m.skipped, unknown, (m.cpu.fault.is_some() || m.hw.bad_memory.is_some()) as u32,
            m.cpu.r[15], m.cpu.exception(), m.hw.gpio[1][5], m.hw.inputs[1]);
        let feed = core::array::from_fn::<_, 2, _>(|rx|
            radio::receiver_words::tuning(&vm.board.parts, rx).map_or(0, |t| t.0));
        println!("subcpu-feed: main={} sub={} tx_lo={} tx_ingress={}", feed[0], feed[1],
            s.tx.count(tx_guard::GuestTxKind::SubCpuLo), s.tx.count(tx_guard::GuestTxKind::SubCpu));
        return;
    }
    #[cfg(feature = "ic9700-modechange-trace")]
    if line == b"mode-trace on" || line == b"mode-trace off" {
        modechange_trace::enable(vm, line == b"mode-trace on");
        return;
    }
    #[cfg(feature = "fpga-real")]
    if line == b"fpga-real" {
        let r = &vm.board.parts.fpga.real;
        println!("fpga-real: commits={} ack={} healthy={} timeouts={} system_steps={} dsp_steps={} system_pc={} dsp_pc={} fabric={} tx_refused={} ports_refused={} mode_main={} mode_sub={} passband_main={} passband_sub={}",
            r.commits, r.ack(), r.healthy() as u32, r.timeouts,
            r.system.cpu.instructions, r.dsp.cpu.instructions, r.system.cpu.pc, r.dsp.cpu.pc,
            r.system.hw.writes, r.system.hw.tx_refused, r.system.hw.ports_refused,
            r.system.hw.receive[0].demod, r.system.hw.receive[1].demod,
            r.system.hw.receive[0].passband_writes, r.system.hw.receive[1].passband_writes);
        return;
    }
    #[cfg(feature = "tx-trace")]
    if crate::tx_trace::command(vm, line, t) { return; }
    #[cfg(feature = "tx-path")]
    if crate::tx_path::command(vm, line, t) { return; }
    if let Some(ms) = protocol::wait_ms(line) {
        vm.sat_test.wait_until = Some(guest_ns(vm, t) + ms * 1_000_000);
        return;
    }
    if line == b"monitor" || line == b"status" {
        if line == b"monitor" { vm.sat_test.monitored = true; }
        observe(vm);
        let tx_refusals = tx_guard::GUEST_TX_KINDS.iter()
            .fold(0u64, |sum, &kind| sum + u64::from(vm.board.tx_count(kind)));
        println!("sat-test: status ns={} gate={} gate_seen={} civ_in={} civ_out={} tx_refusals={}",
            guest_ns(vm, t), vm.board.parts.fpga.audio_gate, vm.sat_test.gate_seen,
            vm.board.stats.civ_to_cpu, vm.board.stats.civ_from_cpu, tx_refusals);
        println!("sat-test: gic {}", vm.board.soc.gic.state());
        #[cfg(feature = "dsp-c5517")]
        {
            let dsp = &vm.board.parts.dsp;
            let (calls, total, max) = dsp.native_timing();
            println!("sat-test: C5517 state={:?} calls={} host_us={} max_callback_us={}",
                dsp.native_state(), calls, us(total, vm.freq), us(max, vm.freq));
        }
        return;
    }
    #[cfg(feature = "ic9700-fpga-trace")]
    if line == b"rx-state" {
        observe(vm);
        let ns = guest_ns(vm, now());
        #[cfg(feature = "ic9700-modechange-trace")]
        modechange_trace::flush(vm);
        #[cfg(feature = "ic9700-modechange-trace")]
        modechange_trace::streams(vm);
        let ack = vm.board.parts.fpga.read(0x7e8, 4) & 15;
        let p = &vm.board.parts.fpga.parameters;
        println!("rx-state: ns={} commit={} sequence={} ack={} events={}",
            ns, p.commits, p.sequence(),
            ack,
            WIRE_EVENTS.load(core::sync::atomic::Ordering::Relaxed));
        return;
    }
    #[cfg(feature = "ic9700-fpga-trace")]
    if line == b"rx-eeprom" {
        // Private, read-only diagnostic save for a subsequent cold boot.
        // Updating the serialization cache does not change any EEPROM byte.
        vm.board.parts.eeprom.take_dirty();
        let bytes = vm.board.parts.eeprom.contents();
        let n = u32::from_le_bytes(bytes[8..12].try_into().unwrap()) as usize;
        println!("rx-eeprom: begin {n}");
        for chunk in bytes[..n].chunks(32) {
            let mut hex = [0; 64];
            for (i, b) in chunk.iter().enumerate() {
                hex[2*i] = b"0123456789abcdef"[(b >> 4) as usize];
                hex[2*i+1] = b"0123456789abcdef"[(b & 15) as usize];
            }
            println!("rx-eeprom: data {}", core::str::from_utf8(&hex[..chunk.len()*2]).unwrap());
        }
        println!("rx-eeprom: end");
        return;
    }
    #[cfg(feature = "ic9700-fpga-trace")]
    if line == b"reg-census" {
        // Only this QEMU UART owner can use this buffer.
        static mut CENSUS: [u8; radio::regrank::BYTES] = [0; radio::regrank::BYTES];
        let out = unsafe { &mut *(&raw mut CENSUS) };
        let len = regrank::dump(vm, t, out);
        println!("reg-census: begin {len}");
        for (index, chunk) in out[..len].chunks(32).enumerate() {
            let mut hex = [0; 64];
            for (i, b) in chunk.iter().enumerate() {
                hex[i*2] = b"0123456789abcdef"[(b >> 4) as usize];
                hex[i*2+1] = b"0123456789abcdef"[(b & 15) as usize];
            }
            println!("reg-census: chunk {} {}", index * 32,
                core::str::from_utf8(&hex[..chunk.len()*2]).unwrap());
        }
        println!("reg-census: end {:08x}", hv_core::crc32::update(0, &out[..len]));
        return;
    }
    #[cfg(feature = "ic9700-fpga-trace")]
    if line == b"fpga-counts" {
        println!("fpga-counts: begin ns={}", guest_ns(vm, t));
        for (bank, counts, stride) in [
            ("CS1", vm.board.parts.fpga.accesses.counts.as_slice(), 4),
            ("CS2", vm.board.parts.cpld.accesses.counts.as_slice(), 2),
        ] {
            for (n, c) in counts.iter().enumerate() {
                if c.reads != 0 || c.writes != 0 {
                    println!("fpga-counts: {bank} {:03x} {} {}", n * stride, c.reads, c.writes);
                }
            }
        }
        println!("fpga-counts: end");
        return;
    }
    #[cfg(feature = "ic9700-dxfmt-test")]
    if let Some(name) = line.strip_prefix(b"rx-fixture ") {
        if name == b"status" {
            let (active,samples,stalls)=vm.sat_test.dxfmt.status();
            let (calls,mean,max,slow,work)=vm.sat_test.dxfmt.rtd_timing();
            let (underruns,jumps)=vm.board.parts.audio.rf_glitches();
            println!("sat-test: fixture-status active={} samples={} stalls={} underruns={} jumps={} rtd_calls={} mean_ns={} max_ns={} slow={} work_max_ns={}",active as u8,samples,stalls,underruns,jumps,calls,mean,max,slow,work);
            return;
        }
        let now = guest_ns(vm, t);
        let ok = vm.sat_test.dxfmt.start(name, now, &mut vm.board.parts.audio, &mut vm.board.parts.fpga);
        println!("sat-test: {}", if ok { "fixture" } else { "refused" });
        return;
    }
    // Inject a receive level through the same FPGA detector model used
    // by the host RF stream. No TX state, bias or output control is set.
    if let Some(level) = line.strip_prefix(b"rx-level ").and_then(|v|
        core::str::from_utf8(v).ok()).and_then(|v| v.parse::<i16>().ok()) {
        if (-1400..=-300).contains(&level) {
            vm.board.parts.fpga.set_level(0, level.into());
            println!("sat-test: rx-level");
            return;
        }
    }
    if let Some(hex) = line.strip_prefix(b"civ ") {
        let mut body = [0; 16];
        let mut k = 0;
        let mut high = None;
        for &c in hex {
            if c == b' ' { continue; }
            let Some(v) = nibble(c) else { println!("sat-test: refused"); return; };
            if let Some(h) = high.take() {
                if k == body.len() { println!("sat-test: refused"); return; }
                body[k] = h * 16 + v; k += 1;
            } else { high = Some(v); }
        }
        if high.is_some() || !(protocol::allowed(&body[..k])
            || cfg!(feature = "tx-trace") && crate::sat_test::trace_allowed(&body[..k])) { println!("sat-test: refused"); return; }
        let mut frame = [0; 21];
        frame[..4].copy_from_slice(&[0xfe,0xfe,0xa2,0xe0]);
        frame[4..4+k].copy_from_slice(&body[..k]);
        frame[4+k] = 0xfd;
        if vm.board.civ_room() < k+5 { println!("sat-test: busy"); return; }
        // Board has its own receive guard. Its input count includes refused
        // frames, so check policy explicitly before reporting "sent".
        #[cfg(feature = "tx-trace")]
        if trace_allowed(&body[..k]) {
            println!("sat-test: {}", if vm.board.trace_civ(&body[..k]) { "sent" } else { "busy" });
            return;
        }
        if !tx_guard::civ(&frame[..k+5], 0xa2) { println!("sat-test: refused"); return; }
        vm.board.civ_feed(&frame[..k+5]);
        println!("sat-test: sent");
        return;
    }
    if let Some(control) = line.strip_prefix(b"fp ") {
        if !protocol::panel(control) {
            println!("sat-test: refused"); return;
        }
        let now_ns = guest_ns(vm, t);
        let mut panel = vm.board.panel();
        let mut refused = false;
        vm.fpctl.input(now_ns, &mut panel, control, &mut |r| refused |= r.starts_with("err"));
        vm.fpctl.input(now_ns, &mut panel, b"\n", &mut |r| refused |= r.starts_with("err"));
        println!("sat-test: {}", if refused { "refused" } else { "fp" });
        return;
    }
    println!("sat-test: refused");
}

#[cfg(feature = "ic9700-dxfmt-test")]
pub fn rtd_sample(vm:&mut Vm,pc:u32,now:u64,work_ns:u64) { vm.sat_test.dxfmt.rtd_sample(pc,now,work_ns); }

pub fn tick(vm: &mut Vm, t: u64) {
    #[cfg(all(feature = "ic9700-txfixtures", feature = "guest-ohs"))]
    while let Some(c) = vm.board.console_take() {
        let s = &mut vm.sat_test;
        if c == b'\r' { continue; }
        if c == b'\n' {
            if let Ok(line) = core::str::from_utf8(&s.guest_line[..s.guest_len]) {
                println!("txfixture-guest: {line}");
            } else { println!("txfixture-guest: invalid UTF8"); }
            s.guest_len = 0;
        } else if s.guest_len < s.guest_line.len() {
            s.guest_line[s.guest_len] = c;
            s.guest_len += 1;
        } else {
            // A truncated status is never silently accepted by the runner.
            println!("txfixture-guest: overflow");
            s.guest_len = 0;
        }
    }
    #[cfg(feature = "tx-trace")] crate::tx_trace::tick(vm, t);
    #[cfg(feature = "ic9700-dxfmt-test")]
    {
        let now = guest_ns(vm, t);
        vm.sat_test.dxfmt.step(now, &mut vm.board.parts.audio, &mut vm.board.parts.fpga);
    }
    #[cfg(feature = "ic9700-lan-test")]
    lan_test::tick(vm);
    if vm.sat_test.wait_until.is_some_and(|end| guest_ns(vm, t) >= end) {
        vm.sat_test.wait_until = None;
        println!("sat-test: settled");
    }
    while let Some(c) = vm.board.civ_take() {
        let state = &mut vm.sat_test;
        if state.rlen == state.reply.len() { state.rlen = 0; }
        if state.rlen == 0 && c != 0xfe { continue; }
        state.reply[state.rlen] = c; state.rlen += 1;
        if c == 0xfd {
            let r = &state.reply[..state.rlen];
            if r.len() >= 5 && r[2..4] == [0xe0, 0xa2] {
                let mut hex = [b' '; 384];
                let mut n = 0;
                for &b in &r[4..r.len()-1] {
                    hex[n+1] = b"0123456789abcdef"[(b >> 4) as usize];
                    hex[n+2] = b"0123456789abcdef"[(b & 15) as usize];
                    n += 3;
                }
                println!("sat-test: reply{}", core::str::from_utf8(&hex[..n]).unwrap_or("invalid"));
            }
            state.rlen = 0;
        }
    }
}

fn trace_allowed(body: &[u8]) -> bool {
    #[cfg(feature = "tx-trace")]
    { radio::board::trace_body_allowed(body) }
    #[cfg(not(feature = "tx-trace"))]
    { let _ = body; false }
}
