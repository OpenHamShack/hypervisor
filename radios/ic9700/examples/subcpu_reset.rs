//! Cold, wire-only receive reset matrix. All output/artifacts belong in
//! ignored private/. No synthetic firmware entry, RAM edit or FB 02.
use ic9700::subcpu::SubCpu;
use tx_guard::GuestTxKind as K;

struct Link { sub: SubCpu, now: u64, case: String, records: u64 }
impl Link {
    fn wait(&mut self, ns: u64) { self.now += ns; self.sub.step(self.now); self.safe(); }
    fn safe(&self) {
        let hw = &self.sub.machine.hw;
        assert_eq!(self.sub.machine.cpu.fault, None);
        assert_eq!(hw.bad_memory, None);
        assert_eq!(hw.accesses_overflow, 0);
        assert_eq!(hw.bad_lo, 0);
        assert!(hw.accesses[..hw.accesses_n].iter().all(|a| a.modelled));
        assert_eq!(hw.pf_requested_high & 0xc3, 0, "a requested PF TX pulse");
        assert_eq!(hw.gpio[5][5] & 0xc3, 0);
        for k in [K::SubCpu, K::SubCpuEnable, K::SubCpuBand, K::SubCpuLo] {
            assert_eq!(self.sub.tx.count(k), 0, "receive-only matrix hit {k:?}");
        }
    }
    fn new(case: &str) -> Self {
        let mut l = Self { sub: SubCpu::new("unused", "unused"), now: 0, case: case.into(), records: 0 };
        l.sub.reset_line(0, false);
        l.wait(10_000_000);
        assert_eq!(l.sub.machine.cpu.instructions, 0);
        l.sub.reset_line(l.now, true);
        l.wait(30_000_000);
        l.state("reset_only");
        l
    }
    fn collect(&mut self) -> Vec<u8> {
        let mut scratch = [0; 108];
        let mut raw = Vec::new();
        if self.sub.reply_line() { return raw; }
        self.sub.send_now(self.now, false, &mut scratch);
        self.wait(10_000);
        for _ in 0..108 {
            self.wait(4_000);
            let b = self.sub.clock(self.now, None);
            raw.push(b);
            if b == 0xfe { break; }
        }
        self.sub.send_now(self.now, true, &mut scratch);
        assert!(raw.contains(&0xfc) && raw.last() == Some(&0xfe), "{raw:02x?}");
        self.wait(1_000_000);
        raw
    }
    fn send(&mut self, label: &str, frame: &[u8]) -> Vec<u8> {
        // Defense at the harness ingress; FC data are raw, never escaped.
        assert!(frame == [0xfb, 1, 0xfe] || {
            assert!(frame.len() >= 4 && frame[0] == 0xfc && frame.last() == Some(&0xfe));
            let at = frame[1] as usize;
            assert!(at < 14 && at + frame.len() - 3 <= 19);
            frame[2..frame.len()-1].iter().enumerate().all(|(i, &b)|
                match at+i { 5 => b == 0, 6 => b & 1 == 0, 12 => b & 15 == 0, _ => true })
        }, "prohibited frame");
        self.collect();
        assert!(self.sub.ready(), "must start from idle ACK high");
        self.sub.request(self.now, false);
        let start = self.now;
        while self.sub.ready() && self.now - start < 32_000_000 { self.wait(1_000); }
        assert!(!self.sub.ready(), "no fresh ACK");
        let ack = self.now - start;
        for &b in frame { self.wait(4_000); self.sub.clock(self.now, Some(b)); }
        self.wait(4_000);
        self.sub.request(self.now, true);
        self.wait(2_000_000);
        let mut raw = self.collect();
        // Capture all successive changed ranges, with no unoffered clocks.
        for _ in 0..8 {
            self.wait(100_000);
            if self.sub.reply_line() { break; }
            raw.extend(self.collect());
        }
        println!("{{\"case\":\"{}\",\"event\":\"frame\",\"label\":\"{}\",\"ns\":{},\"ack_ns\":{},\"frame\":{:?},\"reply\":{:?}}}", self.case, label, self.now, ack, frame, raw);
        self.state(label);
        raw
    }
    fn state(&mut self, label: &str) {
        self.safe();
        let m = &self.sub.machine;
        assert_eq!(m.hw.lo_records - self.records, m.hw.lo_log_n as u64, "LO evidence overflow");
        self.records = m.hw.lo_records;
        println!("{{\"case\":\"{}\",\"event\":\"state\",\"label\":\"{}\",\"ns\":{},\"pc\":{},\"usart_ready\":{},\"usart\":{:?},\"pa\":{:?},\"records\":{},\"new_lo\":{:?},\"pf_ever\":{},\"pf_effective\":{},\"ack_high\":{},\"offer_high\":{}}}",
            self.case, label, self.now, m.cpu.r[15], m.hw.ram[0x161], m.hw.usart_diagnostics(),
            m.hw.gpio[0], m.hw.lo_records, &m.hw.lo_log[..m.hw.lo_log_n], m.hw.pf_requested_high,
            m.hw.gpio[5][5], self.sub.ready(), self.sub.reply_line());
        self.sub.machine.hw.lo_log_n = 0; // drain host evidence only
    }
    fn control(&mut self, label: &str, byte6: u8, sub_enabled: bool, setpoints: bool) {
        let mut block = [0; 19];
        block[..5].copy_from_slice(&[1, 0x45, 0, 0, 0]);
        block[7..12].copy_from_slice(&[4, 0x35, 0, 0, 0]);
        block[6] = byte6;
        block[12] = if sub_enabled { 0x10 } else { 0 };
        if setpoints { block[13..].copy_from_slice(&[4, 0x40, 4, 0x40, 4, 0x40]); }
        let mut frame = vec![0xfc, 0]; frame.extend(block); frame.push(0xfe);
        self.send(label, &frame);
    }
    fn changed_tune_and_poll(&mut self, lo_enabled: bool, sub_enabled: bool, replies: bool) {
        let before = self.sub.machine.hw.lo_records;
        self.send("main_change", &[0xfc, 2, 0x30, 0xfe]);
        assert_eq!(self.sub.rf_hz(0), lo_enabled.then_some(145_300_000));
        self.send("sub_change", &[0xfc, 9, 0x55, 0xfe]);
        assert_eq!(self.sub.rf_hz(1), (lo_enabled && sub_enabled).then_some(435_550_000));
        assert_eq!(self.sub.machine.hw.lo_records - before,
            if lo_enabled { 1 + sub_enabled as u64 } else { 0 });
        let reply = self.send("poll", &[0xfc, 6, 0x20, 0xfe]);
        assert_eq!(!reply.is_empty(), replies, "poll reply requires an initialized link");
    }
}

fn matrix() {
    // Distinguish no reinit from the FB-only link reset. Neither sets up LO.
    for fb in [false, true] {
        let mut l = Link::new(if fb { "fb_only" } else { "no_reinit" });
        assert_eq!(l.sub.machine.hw.usart_diagnostics()[..4], [0; 4]);
        assert_eq!(l.sub.machine.hw.lo_records, 0);
        if fb { l.send("fb01", &[0xfb, 1, 0xfe]); }
        let reply = l.send("poll", &[0xfc, 6, 0x20, 0xfe]);
        assert_eq!(!reply.is_empty(), fb);
        assert_eq!(l.sub.machine.hw.lo_records, 0);
    }
    for fb in [false, true] {
        for byte6 in [0, 2, 4, 8, 0x10, 0x20, 0x24, 0x40, 0x78, 0x7c, 0x80] {
            let mut l = Link::new(&format!("fb{}_b6_{byte6:02x}", fb as u8));
            if fb { l.send("fb01", &[0xfb, 1, 0xfe]); }
            l.control("full", byte6, true, false);
            let enabled = fb && byte6 & 4 != 0;
            assert_eq!(l.sub.machine.hw.ram[0x161], enabled as u8);
            assert_eq!(l.sub.machine.hw.usart_diagnostics()[..4],
                if enabled { [0x89, 0x900, 0, 16] } else { [0; 4] });
            if enabled {
                assert_eq!(l.sub.machine.hw.gpio[0][0] >> 16 & 15, 10);
                assert_eq!(l.sub.machine.hw.gpio[0][9] & 255, 0x11);
            }
            assert_eq!(l.sub.rf_hz(0), enabled.then_some(145_000_000));
            assert_eq!(l.sub.rf_hz(1), enabled.then_some(435_000_000));
            l.changed_tune_and_poll(enabled, true, fb);
        }
    }
    // Zero set-points already worked above; retain stock RX set-points too.
    let mut l = Link::new("stock_setpoints");
    l.send("fb01", &[0xfb, 1, 0xfe]);
    l.control("full", 4, true, true);
    l.changed_tune_and_poll(true, true, true);
    let mut l = Link::new("main_only");
    l.send("fb01", &[0xfb, 1, 0xfe]);
    l.control("full", 4, false, false);
    l.changed_tune_and_poll(true, false, true);
    let mut l = Link::new("init_without_frequencies");
    l.send("fb01", &[0xfb, 1, 0xfe]);
    l.send("partial_init", &[0xfc, 6, 4, 0xfe]);
    assert_eq!(l.sub.machine.hw.ram[0x161], 1);
    l.state("init_settled");
    // An ordinary zero-Hz MAIN record is not a downstream reset command.
    assert_eq!(l.sub.machine.hw.lo_records, 1);
    assert_eq!(l.sub.rf_hz(0), None);
    // A late USART enable emits the previously unprocessed frequencies;
    // repeating it on an initialized link does not resend cached values.
    let mut l = Link::new("late_init");
    l.send("fb01", &[0xfb, 1, 0xfe]);
    l.control("before_init", 0, true, false);
    l.send("partial_init", &[0xfc, 6, 4, 0xfe]);
    assert_eq!(l.sub.machine.hw.lo_records, 2);
    l.send("repeat_init", &[0xfc, 6, 4, 0xfe]);
    assert_eq!(l.sub.machine.hw.lo_records, 2);
    l.changed_tune_and_poll(true, true, true);
    // Reset both known persistent SPI waits. The malformed pin/clock
    // sequences below contain no TX control; only the recovery is proposed.
    for overrun in [true, false] {
        let mut l = Link::new(if overrun { "overrun_reset" } else { "early_request_reset" });
        l.send("fb01", &[0xfb, 1, 0xfe]);
        l.control("full", 4, true, false);
        l.sub.request(l.now, false);
        if overrun {
            let start = l.now;
            while l.sub.ready() { assert!(l.now - start < 32_000_000); l.wait(1_000); }
            for _ in 0..40 { l.wait(4_000); l.sub.clock(l.now, None); }
        } else {
            l.wait(1_000);
            l.sub.request(l.now, true);
            l.wait(10_000);
            l.sub.request(l.now, false);
            let start = l.now;
            while l.sub.ready() { assert!(l.now - start < 32_000_000); l.wait(1_000); }
            for b in [0xfc, 6, 0x20, 0xfe] { l.wait(4_000); l.sub.clock(l.now, Some(b)); }
            l.wait(4_000);
        }
        l.sub.request(l.now, true);
        l.wait(2_000_000);
        l.sub.request(l.now, false);
        l.wait(1_000_000);
        assert_eq!(l.sub.ready(), overrun, "stale ACK level");
        assert_eq!(l.sub.machine.hw.ram[0xff], if overrun { 3 } else { 1 });
        l.state("wedged");
        l.sub.reset_line(l.now, false);
        l.sub.request(l.now, true);
        l.wait(10_000_000);
        l.sub.reset_line(l.now, true);
        l.wait(30_000_000);
        l.send("recovery_fb01", &[0xfb, 1, 0xfe]);
        l.control("recovery_full", 4, true, false);
        l.changed_tune_and_poll(true, true, true);
    }
}

fn main() { matrix(); }

#[cfg(test)]
#[test]
fn cold_wire_reset_receive_matrix() { matrix(); }
