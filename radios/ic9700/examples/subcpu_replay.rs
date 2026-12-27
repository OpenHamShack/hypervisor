//! Private native runner for tools/ic9700_subcpu_replay.py. No device I/O.
use ic9700::subcpu::SubCpu;
use std::io::{self, BufRead};
#[path = "subcpu_replay/replystall.rs"]
mod replystall;
#[path = "subcpu_replay/adcchange.rs"]
mod adcchange;
#[path = "subcpu_replay/auxtoggle.rs"]
mod auxtoggle;
#[cfg(feature = "regcat")]
#[path = "common/regcat_sink.rs"]
mod regcat_sink;

struct Link {
    sub: SubCpu,
    now: u64,
    lines: (bool, bool),
    last_records: u64,
    gap: Option<(String, u64)>,
    trace_until: u64,
    trace_last: Option<(u8, u8, u8, bool, u32)>,
    receive: Option<(usize, u64)>,
    adc_trace_until: u64,
    wave: Option<auxtoggle::Wave>,
}
impl Link {
    fn pin_recovery(&mut self) {
        let mut unused = [0; 108];
        self.sub.request(self.now, true);
        self.sub.send_now(self.now, true, &mut unused);
        self.wait(20_000_000);
        self.diagnostic("recovery_both_high");
        self.sub.send_now(self.now, false, &mut unused);
        self.wait(1_000_000);
        self.sub.send_now(self.now, true, &mut unused);
        self.wait(1_000_000);
        self.diagnostic("recovery_send_now_pulse");
        self.sub.request(self.now, false);
        self.wait(10_000_000);
        self.sub.request(self.now, true);
        self.wait(10_000_000);
        if !self.sub.reply_line() { self.collect(2_000_000, &None); }
        self.diagnostic("recovery_request_pulse");
    }
    fn diagnostic(&self, phase: &str) {
        let m = &self.sub.machine;
        let (spi, dma, tim14) = m.hw.link_diagnostics();
        let (fifo, memory) = m.hw.link_buffers();
        let base = memory[0].wrapping_sub(0x20000000) as usize;
        let rx = m.hw.ram.get(base..base.saturating_add(22)).unwrap_or(&[]);
        println!("{{\"event\":\"link_state\",\"phase\":\"{}\",\"ns\":{},\"pc\":{},\"lr\":{},\"spi_state\":{},\"request_pending\":{},\"release_pending\":{},\"exception\":{},\"spi\":{:?},\"dma\":{:?},\"tim14\":{:?},\"rx_fifo\":{:?},\"dma_memory\":{:?},\"rx_buffer\":{:?}}}",
            phase, self.now, m.cpu.r[15], m.cpu.r[14], m.hw.ram[0xff], m.hw.ram[0x168], m.hw.ram[0x169], m.cpu.exception(), spi, dma, tim14, &fifo[..spi[2] as usize], memory, rx);
    }
    fn delay(&mut self, gap: &Option<(String, u64)>, point: &str) {
        if let Some((at, ns)) = gap {
            if at == point {
                self.diagnostic("gap_begin");
                println!("{{\"event\":\"gap\",\"point\":\"{}\",\"delay_ns\":{},\"ns\":{}}}", point, ns, self.now);
                self.wait(*ns);
                self.diagnostic("gap_end");
            }
        }
    }
    fn handover_fixture(&mut self) {
        // Explicit synthetic precondition, NOT a wire command or recovery
        // experiment. Execute the real USART initialization branch once to
        // stand in for E1.50's pre-handover setup, without sending bit 2.
        // No flash patch; all subsequent actions use only pins and SPI.
        let m = &mut self.sub.machine;
        assert_eq!(m.cpu.exception(), 0);
        assert_eq!(m.hw.ram[0x161], 0, "fixture is boot-only");
        let saved = m.cpu.clone();
        m.cpu.sleeping = false;
        m.cpu.r[15] = 0x08003cb2;
        let bound = m.hw.ticks + 100_000;
        while m.cpu.r[15] != 0x08003cd2 && m.hw.ticks < bound {
            if let Some(e) = m.hw.interrupt(m.cpu.exception(), m.cpu.primask) { m.cpu.enter(&mut m.hw, e); }
            ic9700::regcat::instruction(ic9700::regcat::Chip::Sub, m.cpu.r[15]);
            m.cpu.step(&mut m.hw);
            m.hw.advance(m.hw.ticks + 1);
            assert_eq!(m.cpu.fault, None);
        }
        assert_eq!(m.cpu.r[15], 0x08003cd2);
        assert_eq!(m.hw.ram[0x161], 1);
        m.cpu = saved;
        self.now = (m.hw.ticks * 1_000_000_000).div_ceil(48_000_000);
        println!("{{\"event\":\"synthetic_handover_fixture\",\"ns\":{},\"entry\":134233266,\"stop\":134233298}}", self.now);
        self.observe();
    }
    fn observe(&mut self) {
        #[cfg(feature = "regcat")]
        regcat_sink::NOW.store(self.now, std::sync::atomic::Ordering::Relaxed);
        let hw = &mut self.sub.machine.hw;
        assert_eq!(hw.lo_records - self.last_records, hw.lo_log_n as u64, "LO evidence overflow");
        self.last_records = hw.lo_records;
        for raw in &hw.lo_log[..hw.lo_log_n] {
            println!("{{\"event\":\"lo\",\"ns\":{},\"raw\":{:?},\"hz\":{},\"flags\":{},\"receiver\":{},\"pf_requested\":{},\"pb_odr\":{},\"pc\":{}}}",
                self.now, raw, u32::from_be_bytes(raw[1..].try_into().unwrap()), raw[0], (raw[0] >> 6) & 1,
                hw.pf_requested, hw.gpio[1][5], self.sub.machine.cpu.r[15]);
        }
        hw.lo_log_n = 0; // drain diagnostic storage only
        let lines = (self.sub.ready(), self.sub.reply_line());
        if lines != self.lines {
            println!("{{\"event\":\"pins\",\"ns\":{},\"ack_high\":{},\"offer_high\":{}}}", self.now, lines.0, lines.1);
            self.lines = lines;
        }
        assert_eq!(self.sub.machine.cpu.fault, None);
        assert_eq!(self.sub.machine.hw.bad_memory, None);
        assert_eq!(self.sub.machine.hw.pf0_high, 0);
        assert_eq!(self.sub.machine.hw.accesses_overflow, 0);
    }
    fn wait(&mut self, ns: u64) {
        let end = self.now.checked_add(ns).unwrap();
        while self.now < end {
            self.now = (self.now + if self.now < self.trace_until { 21 } else { 10_000 }).min(end);
            self.sub.step(self.now);
            self.observe();
            if self.now < self.trace_until {
                let m = &self.sub.machine;
                let key = (m.hw.ram[0xff], m.hw.ram[0x168], m.hw.ram[0x169], self.sub.ready(), m.cpu.exception());
                if self.trace_last != Some(key) {
                    self.diagnostic("instruction_window");
                    self.trace_last = Some(key);
                }
            }
        }
    }
    fn clock(&mut self, byte: Option<u8>) -> u8 {
        self.wait(4_000);
        self.sub.clock(self.now, byte)
    }
    fn collect(&mut self, window: u64, gap: &Option<(String, u64)>) {
        let end = self.now + window;
        while self.sub.reply_line() && self.now < end { self.wait(10_000.min(end - self.now)); }
        if self.sub.reply_line() {
            println!("{{\"event\":\"no_reply\",\"ns\":{}}}", self.now);
            return;
        }
        self.delay(gap, "offer_send");
        let mut unused = [0; 108];
        self.sub.send_now(self.now, false, &mut unused);
        let low = self.now;
        self.wait(10_000);
        self.diagnostic("reply_clock_start");
        self.delay(gap, "send_clock");
        let mut raw = Vec::new();
        for i in 0..108 {
            // Four physical clocks, including any startup FF prefix.
            if i == 4 { self.delay(gap, "reply_mid"); }
            if i > 0 { if let Some((_, ns)) = self.receive { self.wait(ns); } }
            let b = self.clock(None); raw.push(b); if b == 0xfe { break; }
        }
        if let Some((extra, byte_gap)) = self.receive {
            self.diagnostic("final_fe");
            let fe = self.now;
            let mut trailing = Vec::new();
            let mut dma_exhausted_clocks = 0;
            for _ in 0..extra {
                let (spi, dma, _) = self.sub.machine.hw.link_diagnostics();
                if spi[0] & 64 != 0 && spi[1] & 2 != 0 && dma[4] == 0 { dma_exhausted_clocks += 1; }
                trailing.push(self.clock(None));
                self.diagnostic("extra_clock");
            }
            // End of the last whole clock byte is RE-off. No more clocks
            // occur before PB5 rises, nor during the following idle period.
            self.diagnostic("re_off");
            self.sub.send_now(self.now, true, &mut unused);
            println!("{{\"event\":\"receive_end\",\"ns\":{},\"pb5_low_ns\":{},\"fe_ns\":{},\"extra\":{:?},\"dma_exhausted_clocks\":{},\"byte_gap_ns\":{}}}", self.now, self.now-low, fe, trailing, dma_exhausted_clocks, byte_gap);
            self.diagnostic("pb5_high");
        } else {
            self.sub.send_now(self.now, true, &mut unused);
        }
        println!("{{\"event\":\"reply\",\"ns\":{},\"raw\":{:?}}}", self.now, raw);
        self.wait(10_000);
    }
    fn frame(&mut self, bytes: &[u8], overrun: bool, settle: u64, collect: Option<u64>) {
        let gap = self.gap.take();
        if gap.as_ref().is_some_and(|(p, _)| p == "pending_request") {
            // The test frame is the second request. Seed a genuine outstanding
            // status reply, and deliberately leave PB5 high/no reply clocks.
            self.frame(&[0xfc, 6, 0x20, 0xfe], false, 100_000, None);
            assert!(!self.sub.reply_line(), "seed must offer a reply");
            self.delay(&gap, "pending_request");
        }
        let begin = self.now;
        println!("{{\"event\":\"request\",\"ns\":{},\"ack_high_at_request\":{},\"raw\":{:?}}}", begin, self.sub.ready(), bytes);
        if overrun { for _ in 0..8 { self.clock(None); } }
        self.sub.request(self.now, false);
        if gap.as_ref().is_some_and(|(p, _)| p == "early_release") {
            self.wait(1_000); // shorter than the observed earliest ACK
            assert!(self.sub.ready(), "release must precede ACK");
            self.sub.request(self.now, true);
            self.delay(&gap, "early_release");
            self.sub.request(self.now, false);
        }
        let request = self.now;
        // Request stays low: model a guest descheduled before sampling ACK.
        self.delay(&gap, "request_ack");
        while self.sub.ready() && self.now - request < 1_000_000 { self.wait(1_000); }
        let ack = (!self.sub.ready()).then_some(self.now - request);
        if overrun { for _ in 0..8 { self.clock(None); } }
        if ack.is_some() {
            if self.receive.is_some() { self.diagnostic("next_rx_armed"); }
            self.delay(&gap, "ack_clock");
            for (i, &b) in bytes.iter().enumerate() {
                if i == 1 { self.delay(&gap, "after_1"); }
                if i == 4 { self.delay(&gap, "after_4"); }
                if i == bytes.len() - 1 { self.delay(&gap, "before_fe"); }
                self.clock(Some(b));
            }
            // The poll is only four bytes: after byte 4 means after FE.
            if bytes.len() == 4 { self.delay(&gap, "after_4"); }
        }
        self.wait(4_000);
        self.delay(&gap, "last_release");
        self.sub.request(self.now, true);
        if self.receive.is_some() { self.diagnostic("request_received"); }
        println!("{{\"event\":\"sent\",\"ns\":{},\"ack_ns\":{}}}", self.now,
            ack.map_or("null".to_string(), |v| v.to_string()));
        self.wait(settle);
        if let Some(window) = collect { self.collect(window, &gap); }
        let m = &self.sub.machine;
        println!("{{\"event\":\"frame_end\",\"ns\":{},\"pc\":{},\"lr\":{},\"band_index\":{},\"band_source_hz\":{},\"pf_requested\":{},\"pending_flags\":{},\"reply_busy\":{},\"usart_initialized\":{},\"lo_records\":{}}}",
            self.now, m.cpu.r[15], m.cpu.r[14], m.hw.ram[0x16e],
            u32::from_le_bytes(m.hw.ram[0x148..0x14c].try_into().unwrap()),
            m.hw.pf_requested, m.hw.ram[0x16c], m.hw.ram[0xe8 + 0x17],
            m.hw.ram[0x161], m.hw.lo_records);
        self.diagnostic("frame_end");
    }
    fn trailclk(&mut self, size: usize, extra: usize, byte_gap: u64, count: usize, cadence: u64) {
        assert!(matches!(size, 4 | 52) && extra <= 16 && count > 0);
        assert!(cadence >= 10_000_000 && byte_gap <= 100_000);
        // Safe one-shot report requests: key/status byte 0x33, or all
        // 52 status payload bytes (FC + offset + payload + FE, escaped).
        let request = [0xfc, 6, if size == 4 { 8 } else { 0x78 }, 0xfe];
        self.receive = Some((extra, byte_gap));
        let origin = self.now + cadence;
        for i in 0..count {
            let target = origin + i as u64 * cadence;
            assert!(self.now <= target);
            self.wait(target - self.now);
            println!("{{\"event\":\"mark\",\"ns\":{},\"id\":\"trial-{:04}\"}}", self.now, i);
            self.frame(&request, false, 0, Some(2_000_000));
            // A changed frequency every 25 polls tests application as well
            // as ACK/reply liveness. No reply-request bits are added.
            if i % 25 == 24 {
                self.wait(2_000_000);
                println!("{{\"event\":\"mark\",\"ns\":{},\"id\":\"tune-{:04}\"}}", self.now, i);
                let bcd = if (i / 25) % 2 == 0 { 0x47 } else { 0x48 };
                self.frame(&[0xfc, 0, 1, 0x44, bcd, 0x60, 0, 0xfe], false, 2_000_000, None);
                println!("{{\"event\":\"mark\",\"ns\":{},\"id\":\"normal-poll-{:04}\"}}", self.now, i);
                self.frame(&[0xfc, 6, 0x20, 0xfe], false, 0, Some(2_000_000));
            }
            if i % 100 == 99 { eprintln!("trailclk size={size} k={extra} gap={byte_gap} completed={}", i+1); }
        }
        // Explicit next-request probe after the last injected collection.
        self.wait(5_000_000);
        println!("{{\"event\":\"mark\",\"ns\":{},\"id\":\"final-probe\"}}", self.now);
        self.receive = Some((0, 0));
        self.frame(&[0xfc, 6, 8, 0xfe], false, 0, Some(2_000_000));
        self.wait(1_000_000);
        self.state();
        let m = &self.sub.machine;
        println!("{{\"event\":\"train_end\",\"ticks\":{},\"instructions\":{},\"skipped\":{}}}", m.hw.ticks, m.cpu.instructions, m.skipped);
        self.receive = None;
    }
    fn state(&mut self) {
        // Samples establish progress through the main loop or a wait; they
        // never redirect the PC or alter firmware RAM/peripherals.
        let mut pcs = std::collections::BTreeMap::<u32, usize>::new();
        for _ in 0..256 {
            self.wait(1_000);
            *pcs.entry(self.sub.machine.cpu.r[15]).or_default() += 1;
        }
        let m = &self.sub.machine;
        let unknown: Vec<_> = m.hw.accesses[..m.hw.accesses_n].iter().filter(|a| !a.modelled).map(|a| a.address).collect();
        assert!(unknown.is_empty(), "unmodelled MMIO {unknown:x?}");
        let ram: String = m.hw.ram.iter().map(|b| format!("{b:02x}")).collect();
        let pcs: Vec<_> = pcs.into_iter().map(|(pc, n)| vec![pc, n as u32]).collect();
        println!("{{\"event\":\"state\",\"ns\":{},\"pc\":{},\"lr\":{},\"exception\":{},\"pcs\":{:?},\"ram_hex\":\"{}\",\"pf_requested\":{},\"gpio_odr\":{:?},\"lo_records\":{},\"bad_lo\":{},\"unknown_mmio\":{:?},\"pf0_high\":{}}}",
            self.now, m.cpu.r[15], m.cpu.r[14], m.cpu.exception(), pcs, ram, m.hw.pf_requested,
            m.hw.gpio.map(|p| p[5]), m.hw.lo_records, m.hw.bad_lo, unknown, m.hw.pf0_high);
        self.diagnostic("sampled_state");
    }
}
fn main() {
    // REGCAT_DIR (feature regcat): every SUB register access to a private
    // capture, step-marked by the scenario's action ids (tools/regcat.py).
    #[cfg(feature = "regcat")]
    let regcat = std::env::var_os("REGCAT_DIR").map(|d| regcat_sink::start(std::path::Path::new(&d)).unwrap());
    let mut link = Link { sub: SubCpu::new("unused", "unused"), now: 0, lines: (false, false), last_records: 0, gap: None, trace_until: 0, trace_last: None, receive: None, adc_trace_until: 0, wave: None };
    for line in io::stdin().lock().lines() {
        let line = line.unwrap();
        let mut words = line.split_whitespace();
        match words.next().unwrap() {
            "adcchange" => link.adcchange(words.collect()),
            "soak" => link.replystall(words.collect()),
            "auxtoggle" => link.auxtoggle(words.collect()),
            "handover_fixture" => link.handover_fixture(),
            "wait" => link.wait(words.next().unwrap().parse().unwrap()),
            "state" => link.state(),
            "input_reads" => {
                let hw = &link.sub.machine.hw;
                let reads: Vec<_> = hw.accesses[..hw.accesses_n].iter()
                    .filter(|a| (0..6).any(|p| a.address == 0x48000010 + p * 0x400))
                    .map(|a| vec![a.address, a.reads]).collect();
                println!("{{\"event\":\"input_reads\",\"ns\":{},\"reads\":{reads:?}}}", link.now);
            }
            "pin_recovery" => link.pin_recovery(),
            "trace" => { link.trace_until = link.now + words.next().unwrap().parse::<u64>().unwrap(); link.trace_last = None; }
            "trailclk" => {
                let size = words.next().unwrap().parse().unwrap();
                let extra = words.next().unwrap().parse().unwrap();
                let byte_gap = words.next().unwrap().parse().unwrap();
                let count = words.next().unwrap().parse().unwrap();
                let cadence = words.next().unwrap().parse().unwrap();
                link.trailclk(size, extra, byte_gap, count, cadence);
            }
            "gap" => {
                assert!(link.gap.is_none());
                link.gap = Some((words.next().unwrap().to_string(), words.next().unwrap().parse().unwrap()));
            }
            "mark" => {
                let id = words.next().unwrap();
                #[cfg(feature = "regcat")]
                regcat_sink::mark(id);
                println!("{{\"event\":\"mark\",\"ns\":{},\"id\":\"{}\"}}", link.now, id)
            }
            "frame" => {
                let settle = words.next().unwrap().parse().unwrap();
                let collect = words.next().unwrap();
                let collect = (collect != "-").then(|| collect.parse().unwrap());
                let overrun = words.next().unwrap() == "1";
                let bytes: Vec<_> = words.map(|w| u8::from_str_radix(w, 16).unwrap()).collect();
                link.frame(&bytes, overrun, settle, collect);
            }
            _ => panic!("invalid runner command"),
        }
    }
    #[cfg(feature = "regcat")]
    if regcat.is_some() { regcat_sink::finish(); }
}
