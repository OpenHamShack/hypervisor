//! Private-firmware boot/receive benchmark. Run with stdout redirected to private/out/.
use ic9700::subcpu::SubCpu;

struct Link { sub: SubCpu, now: u64 }
impl Link {
    fn wait(&mut self, ns: u64) { self.now += ns; self.sub.step(self.now); }
    fn send(&mut self, bytes: &[u8]) {
        self.sub.request(self.now, false);
        self.wait(100_000);
        assert!(!self.sub.ready());
        for &b in bytes { self.now += 4_000; self.sub.clock(self.now, Some(b)); }
        self.wait(4_000); self.sub.request(self.now, true); self.wait(2_000_000);
    }
    fn collect(&mut self) {
        if self.sub.reply_line() { return; }
        let mut unused = [0; 108];
        self.sub.send_now(self.now, false, &mut unused); self.wait(20_000);
        let mut ended = false;
        for _ in 0..108 { self.now += 4_000; if self.sub.clock(self.now, None) == 0xfe { ended = true; break; } }
        self.sub.send_now(self.now, true, &mut unused); self.wait(1_000_000);
        assert!(ended);
    }
}
fn main() {
    let start = std::time::Instant::now();
    let mut l = Link { sub: SubCpu::new("unused", "unused"), now: 0 };
    l.wait(200_000_000);
    l.send(&[0xfb, 1, 0xfe]); l.collect();
    l.send(&[0xfc, 0, 1, 0x45, 0x30, 0, 0, 0, 0x24, 4, 0x35, 0, 0, 0, 0x10, 0, 0, 0, 0, 0, 0, 0xfe]);
    l.collect();
    for _ in 0..6 { l.wait(520_000_000); l.send(&[0xfc, 6, 0x20, 0xfe]); l.collect(); }
    let seconds = start.elapsed().as_secs_f64();
    let m = &l.sub.machine;
    assert_eq!(m.cpu.fault, None); assert_eq!(m.hw.bad_memory, None);
    assert_eq!(m.hw.pf0_high, 0);
    println!("seconds={seconds:.6} ticks={} instructions={} skipped={} cycles_per_second={:.0} instructions_per_second={:.0} spi={} frames={} replies={} lo={} MAIN={:?} SUB={:?} PF0={}",
        m.hw.ticks, m.cpu.instructions, m.skipped, m.hw.ticks as f64 / seconds,
        m.cpu.instructions as f64 / seconds, m.hw.spi_clocks, l.sub.frames, l.sub.replies,
        m.hw.lo_records, l.sub.rf_hz(0), l.sub.rf_hz(1), m.hw.pf0_high);
    for a in &m.hw.accesses[..m.hw.accesses_n] {
        println!("register={:08x} reads={} writes={} last={:08x} modelled={}", a.address, a.reads, a.writes, a.last, a.modelled);
    }
    for &(tick, value) in &m.hw.latch_log[..m.hw.latch_n] { println!("latch tick={tick} PB={value:04x}"); }
}
