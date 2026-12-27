//! Native carry/publication experiment. Redirect output and builds to private/.
//! Only external ADC inputs, PB5/PB6 and SPI clocks change; ROM/RAM/IRQ state
//! is never patched. Timing units are interpreter instructions, not CPU cycles.
use ic9700::subcpu::SubCpu;
use std::collections::BTreeMap;

struct Run {
    sub: SubCpu,
    boundary: u16,
    mask: u8,
    scans: u64,
    publications: u64,
    detailed: bool,
    sites: BTreeMap<u32, u64>,
    interrupted: u32,
    values: BTreeMap<u16, u64>,
    torn: u64,
    acks: u64,
    offers: u64,
    replies: u64,
    frozen: Option<Vec<u8>>,
    source_changes_after_offer: u64,
}
impl Run {
    fn ns(&self) -> u64 { (self.sub.machine.hw.ticks * 125).div_ceil(6) }
    fn fail(&self, why: &str) -> ! {
        let m = &self.sub.machine;
        eprintln!("{{\"failure\":\"{why}\",\"ticks\":{},\"pc\":{},\"lr\":{},\"exception\":{},\"state\":{},\"selection\":{},\"work\":{},\"startup\":{},\"pending\":{:?},\"gpio_b\":{:?},\"link\":{:?},\"irq\":{:?}}}",
            m.hw.ticks, m.cpu.r[15], m.cpu.r[14], m.cpu.exception(), m.hw.ram[0xff],
            m.hw.ram[0x105], m.hw.ram[0x16c], m.hw.ram[0x16a], &m.hw.ram[0x168..0x16a],
            m.hw.gpio[1], m.hw.link_diagnostics(), m.hw.irq_diagnostics());
        panic!("{why}");
    }
    fn advance(&mut self, target: u64) {
        while self.sub.machine.hw.ticks < target {
            let m = &self.sub.machine;
            let t = m.hw.ticks;
            let (enabled, pending, ..) = m.hw.irq_diagnostics();
            // TIM/EXTI levels are latched into NVIC pending by run_until,
            // not by irq_diagnostics. Even with no pending IRQ here, that
            // call can enter TIM17 and start a previously unscheduled scan.
            // The model completes a scan 64 ticks after ADSTART: cap blind
            // runs at 63 so its deadline is always visible before completion.
            // Step active/pending IRQs individually to observe publication.
            let one = self.detailed || m.cpu.exception() != 0 || enabled & pending != 0;
            let end = if one { t + 1 } else {
                m.hw.next_tick().unwrap_or(target).min(target).min(t + 63).max(t + 1)
            };
            if m.cpu.exception() == 0 { self.interrupted = m.cpu.r[15]; }
            let publishing = m.cpu.r[15] == 0x08004ca0;
            let exception = m.cpu.exception();
            if m.hw.adc_diagnostics().1[0].is_some_and(|due| due <= end) {
                let v = self.boundary - 1 + (self.scans & 1) as u16;
                for ch in 0..6 {
                    if self.mask & (1 << ch) != 0 { self.sub.machine.hw.adc_values[ch] = v; }
                }
                self.scans += 1;
            }
            self.sub.step((end * 125).div_ceil(6));
            let m = &self.sub.machine;
            // A higher-priority EXTI can preempt at the callback's entry:
            // count the PUSH only when that instruction actually executes.
            if publishing && m.cpu.exception() == exception {
                self.publications += 1;
                if self.detailed { *self.sites.entry(self.interrupted).or_default() += 1; }
            }
            if m.cpu.fault.is_some() || m.hw.bad_memory.is_some() { self.fail("CPU/memory fault"); }
            if let Some(frame) = &self.frozen {
                if m.hw.ram[8..8 + frame.len()] != **frame { self.fail("offered DMA buffer changed"); }
            }
        }
    }
    fn wait(&mut self, ticks: u64) { self.advance(self.sub.machine.hw.ticks + ticks); }
    fn send(&mut self, frame: &[u8]) {
        assert!(frame == [0xfb, 1, 0xfe] || frame == [0xfc, 6, 0x20, 0xfe]
            || (frame.len() == 8 && frame[..2] == [0xfc, 0] && frame[7] == 0xfe
                && frame[2..7].iter().all(|b| b & 15 <= 9 && b >> 4 <= 9)));
        if !self.sub.ready() { self.fail("ACK not idle before request"); }
        self.sub.request(self.ns(), false);
        let limit = self.sub.machine.hw.ticks + 48_000;
        while self.sub.ready() && self.sub.machine.hw.ticks < limit { self.wait(1); }
        if self.sub.ready() { self.fail("no fresh ACK"); }
        self.acks += 1;
        for &b in frame { self.wait(192); self.sub.clock(self.ns(), Some(b)); }
        self.wait(192);
        self.sub.request(self.ns(), true);
    }
    fn collect(&mut self, delay: u64, byte_ticks: u64) -> Vec<u8> {
        let limit = self.sub.machine.hw.ticks + 48_000;
        while self.sub.reply_line() && self.sub.machine.hw.ticks < limit { self.wait(1); }
        if self.sub.reply_line() { self.fail("fresh ACK but no offer"); }
        self.offers += 1;
        let n = self.sub.machine.hw.link_diagnostics().1[4] as usize;
        assert!((4..=108).contains(&n));
        let source = self.sub.machine.hw.ram[0x84..0x90].to_vec();
        self.frozen = Some(self.sub.machine.hw.ram[8..8 + n].to_vec());
        self.wait(delay);
        self.sub.send_now(self.ns(), false, &mut []);
        let low = self.sub.machine.hw.ticks;
        self.wait(2400); // measured stock 50 us setup wait
        let mut raw = Vec::new();
        for _ in 0..108 {
            self.wait(byte_ticks);
            raw.push(self.sub.clock(self.ns(), None));
            if raw.last() == Some(&0xfe) { break; }
        }
        if raw != *self.frozen.as_ref().unwrap() { self.fail("wire differs from offered snapshot"); }
        self.source_changes_after_offer += (source != self.sub.machine.hw.ram[0x84..0x90]) as u64;
        self.advance((low + 4800).max(self.sub.machine.hw.ticks + 48));
        self.sub.send_now(self.ns(), true, &mut []);
        self.frozen = None;
        self.wait(2400); // allow TIM14 cleanup before another request
        self.replies += 1;
        raw
    }
    fn check_reply(&mut self, raw: &[u8]) {
        // A pre-existing unsolicited status bit may extend the thermal span.
        if ![9, 10].contains(&raw.len()) || raw[..2] != [0xfc, 0x2d]
            || raw[2..8].iter().any(|&b| b >= 0x80) { self.fail("bad thermal frame"); }
        for ch in 0..3 {
            let v = (raw[2 + 2 * ch] as u16) * 128 + raw[3 + 2 * ch] as u16;
            *self.values.entry(v).or_default() += 1;
            if self.mask & (1 << (ch + 3)) != 0 && v != self.boundary - 1 && v != self.boundary {
                // A carry can tear to boundary-128 or boundary+127 when an
                // EOC preempts between the foreground's byte copies.
                assert!([self.boundary - 128, self.boundary + 127].contains(&v));
                self.torn += 1;
            }
        }
        let m = &self.sub.machine;
        if !self.sub.ready() || m.hw.ram[0xff] != 0 || m.hw.ram[0x105] & 0x78 != 0
            || m.hw.ram[0x16c] & 0x10 != 0 { self.fail("reply bookkeeping not retired"); }
    }
}
fn arg(i: usize, default: u64) -> u64 {
    std::env::args().nth(i).map(|s| s.parse().unwrap()).unwrap_or(default)
}
fn main() {
    // count/phase, number of phases, first phase (ticks), boundary, channel
    // mask, period (ticks), offer-to-send delay, byte time, detailed stepping.
    let (count, phases, phase, boundary, mask, period, delay, byte_ticks, detailed) =
        (arg(1, 1), arg(2, 1), arg(3, 0), arg(4, 128), arg(5, 0x38),
         arg(6, 24_001), arg(7, 0), arg(8, 240), arg(9, 0));
    assert!(count > 0 && phases > 0 && phase + phases <= 12_000);
    assert!((128..=896).contains(&boundary) && boundary % 128 == 0 && mask <= 63);
    assert!(period >= 24_000 && byte_ticks >= 192);
    let wall = std::time::Instant::now();
    let mut r = Run { sub: SubCpu::new("unused", "unused"), boundary: boundary as u16,
        mask: mask as u8, scans: 0, publications: 0, detailed: false,
        sites: BTreeMap::new(), interrupted: 0, values: BTreeMap::new(), torn: 0,
        acks: 0, offers: 0, replies: 0, frozen: None, source_changes_after_offer: 0 };
    // Cold boot, then the ordinary boot-only FB01. No LO-init, threshold,
    // TX-tag, status/identity request or downloader frame is sent.
    r.wait(480_000);
    r.send(&[0xfb, 1, 0xfe]);
    r.wait(480_000);
    if !r.sub.reply_line() { r.collect(0, 240); }
    r.send(&[0xfc, 6, 0x20, 0xfe]); r.collect(0, 240);
    r.wait(48_000);
    let before = (r.acks, r.offers, r.replies, r.scans, r.publications);
    r.detailed = detailed != 0;
    for p in phase..phase + phases {
        // Start relative to the actual next TIM17 event, with every one of
        // its 12,000 instruction phases available for an exhaustive sweep.
        let timer = r.sub.machine.hw.adc_diagnostics().1[1].unwrap();
        let first = timer + 24_000 + p;
        for i in 0..count {
            r.advance(first + i * period);
            r.send(&[0xfc, 6, 0x20, 0xfe]);
            let raw = r.collect(delay, byte_ticks);
            r.check_reply(&raw);
        }
    }
    let hw = &r.sub.machine.hw;
    assert_eq!(hw.pf0_high, 0);
    assert_eq!(hw.accesses_overflow, 0);
    assert!(hw.accesses[..hw.accesses_n].iter().all(|a| a.modelled));
    println!("{{\"count\":{},\"phases\":{phases},\"phase\":{phase},\"boundary\":{boundary},\"mask\":{mask},\"period_ticks\":{period},\"delay_ticks\":{delay},\"byte_ticks\":{byte_ticks},\"detailed\":{detailed},\"acks\":{},\"offers\":{},\"replies\":{},\"scans\":{},\"publications\":{},\"torn_pairs\":{},\"source_changes_after_offer\":{},\"ticks\":{},\"instructions\":{},\"wall_seconds\":{:.3}}}",
        count * phases, r.acks - before.0, r.offers - before.1, r.replies - before.2,
        r.scans - before.3, r.publications - before.4, r.torn, r.source_changes_after_offer,
        hw.ticks, r.sub.machine.cpu.instructions, wall.elapsed().as_secs_f64());
    // Address/value histograms are firmware-derived evidence; keep private.
    println!("sites={:?}\nvalues={:?}", r.sites, r.values);
}
