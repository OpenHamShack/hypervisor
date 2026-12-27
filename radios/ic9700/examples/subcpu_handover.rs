//! Host-only H6 experiments. No device/network I/O, firmware entry shortcuts,
//! RAM edits, reset recovery, or production-model changes. All state is private.
use hv_core::snapshot::{State, Write};
use ic9700::subcpu::SubCpu;
use std::{
    fs,
    io::{self, BufRead},
    path::PathBuf,
};

const POLL: &[u8] = &[0xfc, 6, 0x20, 0xfe];
const PERIOD: u64 = 521_500_000;
struct Bytes(Vec<u8>);
impl Write for Bytes {
    fn bytes(&mut self, b: &[u8]) -> hv_core::snapshot::Result<()> {
        self.0.extend_from_slice(b);
        Ok(())
    }
}
struct Saved {
    sub: Vec<u8>,
    now: u64,
}
#[derive(Clone, Copy)]
struct Event {
    ns: u64,
    kind: u8,
    value: u8,
}
struct Link {
    sub: SubCpu,
    now: u64,
    out: PathBuf,
    id: String,
    record: bool,
    events: Vec<Event>,
}
impl Link {
    fn new(out: PathBuf) -> Self {
        Self {
            sub: SubCpu::new("unused", "unused"),
            now: 0,
            out,
            id: "seed".into(),
            record: false,
            events: Vec::new(),
        }
    }
    fn safe(&self) {
        let m = &self.sub.machine;
        assert_eq!(m.cpu.fault, None);
        assert_eq!(m.hw.bad_memory, None);
        assert_eq!(m.hw.accesses_overflow, 0);
        assert!(m.hw.accesses[..m.hw.accesses_n].iter().all(|a| a.modelled));
        assert_eq!(m.hw.pf_requested_high & 0xc3, 0, "requested a TX GPIO");
        assert_eq!(m.hw.gpio[5][5] & 0xc3, 0);
        for k in [
            tx_guard::GuestTxKind::SubCpu,
            tx_guard::GuestTxKind::SubCpuEnable,
            tx_guard::GuestTxKind::SubCpuBand,
            tx_guard::GuestTxKind::SubCpuLo,
        ] {
            assert_eq!(self.sub.tx.count(k), 0, "receive precondition hit {k:?}");
        }
    }
    fn wait(&mut self, ns: u64) {
        self.now += ns;
        self.sub.step(self.now);
        self.safe();
        // Host diagnostic ring only; do not let evidence storage limit a soak.
        self.sub.machine.hw.lo_log_n = 0;
    }
    fn note(&mut self, kind: u8, value: u8) {
        if self.record {
            self.events.push(Event {
                ns: self.now,
                kind,
                value,
            });
        }
    }
    fn send(&mut self, high: bool) {
        self.note(3, high as u8);
        self.sub.send_now(self.now, high, &mut [0; 108]);
    }
    fn request(&mut self, high: bool) {
        self.note(1, high as u8);
        self.sub.request(self.now, high);
    }
    fn clock(&mut self, b: Option<u8>) -> u8 {
        self.wait(4_000);
        self.note(if b.is_some() { 0 } else { 2 }, b.unwrap_or(0));
        self.sub.clock(self.now, b)
    }
    fn save(&self) -> Saved {
        let mut b = Bytes(Vec::new());
        self.sub.save(&mut b).unwrap();
        Saved {
            sub: b.0,
            now: self.now,
        }
    }
    fn restore(&mut self, s: &Saved, id: String) {
        self.sub.load(&mut s.sub.as_slice()).unwrap();
        self.now = s.now;
        self.id = id;
    }
    fn state(&self, phase: &str) {
        let m = &self.sub.machine;
        let (spi, dma, tim) = m.hw.link_diagnostics();
        let (en, pend, exti, pri, due) = m.hw.irq_diagnostics();
        let (fifo, mem) = m.hw.link_buffers();
        println!("{{\"event\":\"state\",\"case\":\"{}\",\"phase\":\"{phase}\",\"ns\":{},\"pc\":{},\"lr\":{},\"exception\":{},\"primask\":{},\"link\":{},\"flags\":{:?},\"work\":{},\"selection\":{},\"startup\":{},\"pending_ram\":{:?},\"pb_inputs\":{},\"pb_mode\":{},\"pb_afrl\":{},\"pb_odr\":{},\"ack_high\":{},\"offer_high\":{},\"spi\":{spi:?},\"dma\":{dma:?},\"tim14\":{tim:?},\"nvic_enable\":{en},\"nvic_pending\":{pend},\"exti\":{exti:?},\"priorities\":{pri:?},\"tim14_due\":{},\"fifo\":{fifo:?},\"dma_memory\":{mem:?},\"usart\":{:?},\"adc\":{:?}}}",
            self.id, self.now, m.cpu.r[15], m.cpu.r[14], m.cpu.exception(), m.cpu.primask,
            m.hw.ram[0xff], &m.hw.ram[0x168..0x16a], m.hw.ram[0x16c], m.hw.ram[0x105],
            m.hw.ram[0x16a], &m.hw.ram[0xd0..0x180], m.hw.inputs[1], m.hw.gpio[1][0],
            m.hw.gpio[1][8], m.hw.gpio[1][5], self.sub.ready(), self.sub.reply_line(),
            due.map_or("null".into(), |n| n.to_string()), m.hw.usart_diagnostics(), m.hw.adc_diagnostics().0);
        let mut b = Bytes(Vec::new());
        self.sub.save(&mut b).unwrap();
        fs::write(self.out.join(format!("{}-{phase}.state", self.id)), b.0).unwrap();
    }
    fn ack(&mut self) -> bool {
        let fresh = self.sub.ready();
        self.request(false);
        let end = self.now + 1_000_000;
        while self.sub.ready() && self.now < end {
            self.wait(1_000);
        }
        fresh && !self.sub.ready()
    }
    fn frame(&mut self, bytes: &[u8]) -> bool {
        // FB01/bit2 are stock initialization ONLY. Post-handover callers use
        // permitted(), which accepts precisely the two authorized frame types.
        assert!(
            bytes == [0xfb, 1, 0xfe]
                || (bytes.len() >= 4 && bytes[0] == 0xfc && bytes.last() == Some(&0xfe))
        );
        if bytes[0] == 0xfc {
            for (i, &b) in bytes[2..bytes.len() - 1].iter().enumerate() {
                match bytes[1] as usize + i {
                    5 => assert_eq!(b, 0),
                    6 => assert_eq!(b & 1, 0),
                    12 => assert_eq!(b & 15, 0),
                    _ => (),
                }
            }
        }
        let ok = self.ack();
        if ok {
            for &b in bytes {
                self.clock(Some(b));
            }
            self.wait(4_000);
        }
        self.request(true);
        ok
    }
    fn permitted(&mut self, bytes: &[u8]) -> bool {
        assert!(
            bytes == POLL
                || (bytes.len() == 8
                    && bytes[..2] == [0xfc, 0]
                    && bytes[7] == 0xfe
                    && bytes[2..7].iter().all(|b| b & 15 <= 9 && b >> 4 <= 9))
        );
        self.frame(bytes)
    }
    fn offer(&mut self, timeout: u64) -> bool {
        let end = self.now + timeout;
        while self.sub.reply_line() && self.now < end {
            self.wait(1_000);
        }
        !self.sub.reply_line()
    }
    fn collect(&mut self, setup: u64, k: usize, gap: u64) -> Vec<u8> {
        let mut raw = Vec::new();
        if self.sub.reply_line() {
            return raw;
        }
        self.send(false);
        self.wait(setup);
        for _ in 0..k {
            let b = self.clock(None);
            raw.push(b);
            if b == 0xfe {
                break;
            }
            self.wait(gap);
        }
        self.send(true);
        raw
    }
    fn drain(&mut self) {
        for _ in 0..8 {
            self.wait(200_000);
            if self.sub.reply_line() {
                break;
            }
            let raw = self.collect(50_000, 108, 0);
            assert_eq!(raw.last(), Some(&0xfe), "seed collection {raw:?}");
        }
    }
    fn boot(&mut self) -> Vec<Saved> {
        self.wait(30_000_000);
        let cold = self.save();
        self.wait(970_000_000);
        assert!(self.frame(&[0xfb, 1, 0xfe]));
        let mid = self.save();
        self.wait(3_000_000);
        self.drain();
        // Synthetic RX control values, not copied firmware tables. Real wire
        // init, USART path and foreground execute without PC/RAM shortcuts.
        let mut b = vec![
            0xfc, 0, 1, 0x45, 0, 0, 0, 0, 0x7c, 4, 0x35, 0, 0, 0, 0x10, 4, 0x40, 4, 0x40, 4, 0x40,
            0xfe,
        ];
        assert!(self.frame(&b));
        let init = self.save();
        self.wait(3_000_000);
        self.drain();
        b[8] = 0x78;
        assert!(self.frame(&b));
        self.drain();
        for _ in 0..24 {
            self.wait(PERIOD);
            assert!(self.frame(POLL));
            self.drain();
        }
        vec![cold, mid, init, self.save()]
    }
    fn follow(&mut self, polls: usize, first_delay: u64, repair: u8) -> (usize, usize, usize) {
        // Incoming stock transfer may have been abandoned at either pin level.
        if repair == 2 {
            self.send(true);
            if self.sub.machine.hw.inputs[1] & (1 << 6) == 0 {
                // Preserve an inherited request until the SUB has really ACKed.
                // Raising it during the falling-edge EXTI callback can turn
                // that callback into a completion without receive-arm.
                let deadline = self.now + 1_000_000;
                while self.sub.ready() && self.now < deadline {
                    self.wait(1_000);
                }
                self.request(true);
            }
            self.wait(2_000_000);
            if self.sub.ready() {
                self.drain();
            }
            self.wait(2_000_000);
        } else {
            self.request(true);
            self.send(true);
        }
        if repair == 1 {
            // Candidate line-only handover: settle, service outstanding offers,
            // wait out TIM14; never clocks when PB4 is high.
            self.wait(2_000_000);
            self.drain();
            self.wait(2_000_000);
        }
        self.wait(first_delay);
        let (mut acks, mut offers, mut complete) = (0, 0, 0);
        for i in 0..polls {
            if i != 0 {
                self.wait(PERIOD);
            }
            if !self.sub.reply_line() {
                self.collect(50_000, 108, 0);
                self.wait(200_000);
            }
            let ok = self.permitted(POLL);
            acks += ok as usize;
            if ok && self.offer(2_000_000) {
                offers += 1;
                let raw = self.collect(50_000, 108, 0);
                complete += (raw.contains(&0xfc) && raw.last() == Some(&0xfe)) as usize;
            }
            self.wait(200_000);
        }
        (acks, offers, complete)
    }
    fn result(&self, kind: &str, expected: usize, counts: (usize, usize, usize)) {
        let (acks, offers, complete) = counts;
        println!("{{\"event\":\"result\",\"case\":\"{}\",\"kind\":\"{kind}\",\"ns\":{},\"polls\":{expected},\"acks\":{acks},\"offers\":{offers},\"complete\":{complete},\"ack_alive_no_offer\":{},\"link\":{},\"pc\":{}}}", self.id, self.now,
            acks == expected && offers == 0, self.sub.machine.hw.ram[0xff], self.sub.machine.cpu.r[15]);
    }
}

fn main() {
    let args: Vec<_> = std::env::args().collect();
    assert!(
        args.len() >= 3,
        "subcpu_handover OUT abort|phase|late [count]"
    );
    let out = PathBuf::from(&args[1]);
    fs::create_dir_all(&out).unwrap();
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../private")
        .canonicalize()
        .unwrap();
    assert!(
        out.canonicalize().unwrap().starts_with(root),
        "private output required"
    );
    let mut l = Link::new(out);
    let seeds = l.boot();
    match args[2].as_str() {
        "abort" => {
            let start = args.get(3).map_or(0, |s| s.parse::<usize>().unwrap());
            let end = args.get(4).map_or(210, |s| s.parse::<usize>().unwrap());
            let mut index = 0;
            for setup in [0, 50_000] {
                for k in 0..=9 {
                    for repeats in 1..=10 {
                        let selected = (start..end).contains(&index);
                        index += 1;
                        if !selected {
                            continue;
                        }
                        l.restore(&seeds[3], format!("abort-s{setup}-k{k}-n{repeats}"));
                        let (mut offered, mut clocked) = (0, Vec::new());
                        for _ in 0..repeats {
                            l.wait(PERIOD);
                            if l.permitted(POLL) && l.offer(2_000_000) {
                                offered += 1;
                                clocked.extend(l.collect(setup, k, 0));
                            }
                        }
                        println!("{{\"event\":\"aborted\",\"case\":\"{}\",\"offered\":{offered},\"raw\":{clocked:?}}}", l.id);
                        l.state("abandoned");
                        l.wait(2_000_000);
                        l.state("cleanup");
                        let counts = l.follow(10, 0, 0);
                        l.result("abort", 10, counts);
                        l.state("final");
                    }
                }
            }
            // PB5 remains low across TIM14 expiry: then release and probe.
            for k in 0..=9 {
                let selected = (start..end).contains(&index);
                index += 1;
                if !selected {
                    continue;
                }
                l.restore(&seeds[3], format!("timeout-k{k}"));
                assert!(l.permitted(POLL) && l.offer(2_000_000));
                l.send(false);
                l.wait(50_000);
                for _ in 0..k {
                    l.clock(None);
                }
                l.wait(2_000_000);
                l.state("held_low");
                l.send(true);
                l.wait(200_000);
                l.state("released");
                let counts = l.follow(10, 0, 0);
                l.result("timeout", 10, counts);
                l.state("final");
            }
        }
        "phase" => {
            let n = args.get(3).map_or(512, |s| s.parse::<usize>().unwrap());
            let shard = args.get(4).map_or(0, |s| s.parse::<usize>().unwrap());
            let shards = args.get(5).map_or(1, |s| s.parse::<usize>().unwrap());
            let repairs = args.get(6).map_or(3, |s| s.parse::<u8>().unwrap());
            let mut rng = 0x9700_150_u64 ^ ((shard as u64 + 1) * 0x555555);
            for seed in 0..4 {
                for sample in 0..n {
                    rng ^= rng << 13;
                    rng ^= rng >> 7;
                    rng ^= rng << 17;
                    // Stratify rare transfer phases; uniform 520ms samples alone
                    // would almost all land idle. Also include whole idle periods.
                    let sample = sample * shards + shard;
                    let phase = sample % 8;
                    let offset = if phase == 7 {
                        rng % PERIOD
                    } else {
                        rng % 250_001
                    };
                    l.restore(
                        &seeds[seed],
                        format!("phase-b{seed}-i{sample}-p{phase}-o{offset}"),
                    );
                    let mut events: Vec<(u64, u8, u8)> = Vec::new();
                    // Stock-like next transaction. Phase 0 stops before request;
                    // 1/2 within request; 3 offer; 4/5 transfer; 6 cleanup; 7 idle.
                    if phase != 0 && phase != 7 {
                        if l.ack() {
                            let start = l.now;
                            if phase == 1 || phase == 2 {
                                for (i, &b) in POLL.iter().enumerate() {
                                    events.push((start + 4_000 * (i as u64 + 1), 0, b));
                                }
                                events.push((start + 20_000, 1, 1));
                            } else {
                                for &b in POLL {
                                    l.clock(Some(b));
                                }
                                l.wait(4_000);
                                l.request(true);
                                l.offer(2_000_000);
                                if phase >= 4 {
                                    l.send(false);
                                    let start = l.now;
                                    for i in 0..9 {
                                        events.push((start + 50_000 + (i + 1) * 4_000, 2, 0));
                                    }
                                    events.push((start + 90_000, 3, 1));
                                }
                            }
                        } else {
                            l.request(true);
                        }
                    }
                    let stop = l.now + offset;
                    for &(t, kind, v) in &events {
                        if t > stop {
                            break;
                        }
                        l.wait(t - l.now);
                        match kind {
                            0 => {
                                l.sub.clock(l.now, Some(v));
                            }
                            1 => l.request(true),
                            2 => {
                                l.sub.clock(l.now, None);
                            }
                            3 => l.send(true),
                            _ => unreachable!(),
                        }
                    }
                    l.wait(stop - l.now);
                    l.state("handover");
                    let checkpoint = l.save();
                    for repair in (0..=2).filter(|r| repairs & (1 << r) != 0) {
                        l.restore(
                            &checkpoint,
                            format!("phase-b{seed}-i{sample}-p{phase}-o{offset}-r{repair}"),
                        );
                        // Timeline first observed transactions are OHS uptime,
                        // usually not the actual first request. Sweep the unknown
                        // 0..520ms first-delay too; never claim missing edges known.
                        let delay = [0, 50_000, 1_000_000, 20_000_000, 520_000_000][sample % 5];
                        let counts = l.follow(8, delay, repair);
                        l.result("phase", 8, counts);
                        l.state("final");
                    }
                }
            }
        }
        "late" => {
            let n = args.get(3).map_or(3000, |s| s.parse().unwrap());
            l.restore(&seeds[3], "late-control".into());
            let counts = l.follow(n, 0, 0);
            l.result("late", n, counts);
            l.state("final");
        }
        "silicon" => {
            for setup in [3_000, 53_000] {
                for repeats in 1..=10 {
                    l.restore(&seeds[3], format!("silicon-s{setup}-n{repeats}"));
                    let mut offered = 0;
                    let mut raw = Vec::new();
                    for i in 0..repeats {
                        l.wait(1_022_000_000);
                        if l.permitted(POLL) && l.offer(2_000_000) {
                            offered += 1;
                            // Ring in b0277e8-B: offer-to-send 1015..1275 us;
                            // PB5 low for 7 us, of which 4 us is the wire byte.
                            l.wait([1_015_000, 1_243_000, 1_275_000][i % 3]);
                            l.send(false);
                            l.wait(setup);
                            raw.push(l.clock(None));
                            l.send(true);
                            l.state(&format!("abort{i}"));
                        }
                    }
                    println!("{{\"event\":\"aborted\",\"case\":\"{}\",\"offered\":{offered},\"raw\":{raw:?}}}",l.id);
                    l.wait(2_000_000);
                    l.state("cleanup");
                    let counts = l.follow(10, 0, 0);
                    l.result("silicon", 10, counts);
                    l.state("final");
                }
            }
            for delay in [0, 1_000, 10_000, 50_000, 100_000, 1_000_000, 10_000_000] {
                l.restore(&seeds[3], format!("pending-request-d{delay}"));
                assert!(l.permitted(POLL) && l.offer(2_000_000));
                l.wait(delay);
                l.state("pending_offer");
                let ack = l.permitted(POLL);
                l.state("new_request");
                println!(
                    "{{\"event\":\"collision\",\"case\":\"{}\",\"fresh_ack\":{ack}}}",
                    l.id
                );
                l.drain();
                let counts = l.follow(10, 0, 0);
                l.result("pending", 10, counts);
                l.state("final");
            }
        }
        "boot" => {
            let n = args.get(3).map_or(128, |s| s.parse::<usize>().unwrap());
            let shard = args.get(4).map_or(0, |s| s.parse::<usize>().unwrap());
            let repairs = args.get(5).map_or(3, |s| s.parse::<u8>().unwrap());
            let mut rng = 0x1509700u64 ^ ((shard as u64 + 1) * 0x555555);
            let mut stock = Link::new(l.out.clone());
            stock.record = true;
            let cold = stock.save();
            // Completion stamps from this task's shift=0 stock MAIN capture.
            // Request/byte timing below is a stock-like 4us native transport,
            // not a replay of missing per-byte QEMU/physical edge timestamps.
            stock.wait(328_340_000);
            assert!(stock.frame(&[0xfb, 1, 0xfe]));
            let fb = stock.now;
            stock.wait(2_000_000);
            stock.drain();
            stock.wait(2_750_400_000 - stock.now);
            let mut b = vec![
                0xfc, 0, 0, 0, 0, 0, 0, 0, 0x7c, 0, 0, 0, 0, 0, 0x10, 4, 0x40, 4, 0x40, 4, 0x40,
                0xfe,
            ];
            assert!(stock.frame(&b));
            let full1 = stock.now;
            stock.drain();
            stock.wait(2_751_400_000 - stock.now);
            // Stock's unconditional byte5 TX tag is stripped in this RX-only
            // native prelude. No TX path is executed or guard weakened.
            b[8] = 0;
            assert!(stock.frame(&b));
            let full2 = stock.now;
            stock.drain();
            // Fill the remaining interval with explicit stock-like receive
            // service. These ticks are a fixture, not measured MAIN execution.
            let mut next = 3_300_000_000;
            while next < 15_600_000_000 {
                stock.wait(next - stock.now);
                assert!(stock.frame(POLL));
                stock.drain();
                next += 520_000_000;
            }
            stock.record = false;
            let mut stops = Vec::new();
            for i in 0..n {
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                let (age, ns) = match i % 6 {
                    0 => ("pre_fb", fb.saturating_sub(100_000) + rng % 150_001),
                    1 => ("full1", full1.saturating_sub(200_000) + rng % 500_001),
                    2 => ("full2", full2.saturating_sub(200_000) + rng % 500_001),
                    3 => ("early_1_3s", 1_000_000_000 + rng % 2_000_000_001),
                    4 => ("middle_3_12s", 3_000_000_000 + rng % 9_000_000_001),
                    _ => ("late_12_14s", 12_000_000_000 + rng % 2_000_000_001),
                };
                stops.push((ns, i, age));
            }
            stops.sort_by_key(|x| x.0);
            l.restore(&cold, "boot-start".into());
            let mut at = 0;
            for (ns, i, age) in stops {
                while at < stock.events.len() && stock.events[at].ns <= ns {
                    let e = stock.events[at];
                    l.wait(e.ns - l.now);
                    match e.kind {
                        0 => {
                            l.sub.clock(l.now, Some(e.value));
                        }
                        1 => l.request(e.value != 0),
                        2 => {
                            l.sub.clock(l.now, None);
                        }
                        3 => l.send(e.value != 0),
                        _ => unreachable!(),
                    }
                    at += 1;
                }
                l.wait(ns - l.now);
                l.id = format!("boot-{age}-s{shard}-i{i}");
                l.state("handover");
                let checkpoint = l.save();
                for repair in (0..=2).filter(|r| repairs & (1 << r) != 0) {
                    l.restore(&checkpoint, format!("boot-{age}-s{shard}-i{i}-r{repair}"));
                    let counts =
                        l.follow(8, [0, 1_000_000, 20_000_000, 520_000_000][i % 4], repair);
                    l.result("boot", 8, counts);
                    l.state("final");
                }
                l.restore(&checkpoint, format!("boot-{age}-s{shard}-i{i}"));
            }
        }
        "manual" => {
            // Exact available *relative* request/TEND/release edges from T.
            // Absolute takeover and individual byte timestamps are absent.
            for (i, line) in io::stdin().lock().lines().enumerate() {
                let line = line.unwrap();
                let parts: Vec<_> = line.split_whitespace().collect();
                assert!(parts.len() >= 8);
                let times: Vec<u64> = parts[..4].iter().map(|s| s.parse().unwrap()).collect();
                let frame: Vec<u8> = parts[4..]
                    .iter()
                    .map(|s| u8::from_str_radix(s, 16).unwrap())
                    .collect();
                assert!(
                    frame == POLL
                        || (frame.len() == 8
                            && frame[..2] == [0xfc, 0]
                            && frame[7] == 0xfe
                            && frame[2..7].iter().all(|b| b & 15 <= 9 && b >> 4 <= 9))
                );
                l.restore(&seeds[3], format!("manual-{i}"));
                let origin = l.now;
                l.wait(times[0]);
                let idle = l.sub.ready();
                l.request(false);
                l.wait(times[1] - times[0]);
                assert!(idle && !l.sub.ready(), "no fresh ACK by recorded sample");
                let first = times[2] - 4_000 * frame.len() as u64;
                assert!(first >= times[1]);
                l.wait(origin + first - l.now);
                for b in frame {
                    l.clock(Some(b));
                }
                l.wait(origin + times[3] - l.now);
                l.request(true);
                l.state("recorded_release");
                let counts = l.follow(10, 0, 2);
                l.result("manual", 10, counts);
                l.state("final");
            }
        }
        _ => panic!("unknown mode"),
    }
}
