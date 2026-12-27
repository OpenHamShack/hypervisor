//! TEST ONLY soak knobs (src/subcpu_knobs.rs) against the real private
//! sub firmware: the scripted ADC reaches reply values 4-6, and a late
//! send-now delays the SUB's reply set-up by exactly the delay.
#![cfg(feature = "test-subcpu-knobs")]
use ic9700::{subcpu::SubCpu, subcpu_knobs::{parse, Adc, Soak, BUILT, STALL_POLLS}};

struct Link { sub: SubCpu, now: u64, values: [u16; 6], raw: [Option<u8>; 64] }
impl Link {
    fn wait(&mut self, ns: u64) { self.now += ns; self.sub.step(self.now); }
    fn new(knobs: &str) -> Self {
        let mut l = Self { sub: SubCpu::new("unused", "unused"), now: 0, values: [0; 6], raw: [None; 64] };
        l.sub.knobs = parse(knobs.as_bytes());
        l.wait(200_000_000);
        assert!(l.sub.ready());
        l.send(&[0xfb, 1, 0xfe]);
        l.wait(2_000_000);
        if !l.sub.reply_line() { l.reply(50_000); }
        l
    }
    fn send(&mut self, bytes: &[u8]) {
        self.sub.request(self.now, false);
        for _ in 0..100 { self.wait(1_000); if !self.sub.ready() { break; } }
        assert!(!self.sub.ready(), "no ACK at PC {:x}", self.sub.machine.cpu.r[15]);
        for &b in bytes { self.now += 4_000; self.sub.clock(self.now, Some(b)); }
        self.wait(4_000);
        self.sub.request(self.now, true);
        self.wait(100_000);
    }
    /// Collect an offer as the hand-over software does: send-now low, `setup_ns`,
    /// then a byte every 4 us. Returns the raw bytes, filler included.
    fn reply(&mut self, setup_ns: u64) -> Vec<u8> {
        let mut unused = [0; 108];
        self.sub.send_now(self.now, false, &mut unused);
        self.wait(setup_ns);
        let mut raw = Vec::new();
        for _ in 0..108 { self.now += 4_000; let b = self.sub.clock(self.now, None); raw.push(b); if b == 0xfe { break; } }
        self.sub.send_now(self.now, true, &mut unused);
        self.wait(1_000_000);
        // Decode FC off data.. FE frames (0xff escapes the next byte + 0xf0).
        if let Some(start) = raw.iter().position(|&b| b == 0xfc) {
            let mut d = Vec::new(); let mut esc = false;
            for &b in &raw[start..] { if esc { d.push(b + 0xf0); esc = false; } else if b == 0xff { esc = true; } else { d.push(b); } }
            let off = d[1] as usize;
            for (i, &b) in d[2..d.len() - 1].iter().enumerate() { if off + i < 64 { self.raw[off + i] = Some(b); } }
            for v in 0..6 {
                if let (Some(h), Some(lo)) = (self.raw[0x27 + 2 * v], self.raw[0x28 + 2 * v]) { self.values[v] = (h as u16) << 7 | lo as u16; }
            }
        }
        raw
    }
    fn poll(&mut self) -> bool {
        self.send(&[0xfc, 6, 0x20, 0xfe]);
        self.wait(2_000_000);
        if self.sub.reply_line() { return false; }
        self.reply(50_000);
        true
    }
}

#[test]
fn adc_drift_reaches_reply_values_4_to_6() {
    let mut l = Link::new("start=1;drift=112-140/1@500;offs=0/1/2");
    let mut seen = std::collections::BTreeSet::new();
    let mut prev = None;
    for _ in 0..70 {
        l.wait(518_000_000);
        l.poll();
        let want = l.sub.knobs.channels(l.now / 1_000_000).unwrap();
        // The SUB samples its ADC on its own schedule: a poll may report the
        // previous step, never anything else.
        let got = [l.values[3], l.values[4], l.values[5]];
        let before = l.sub.knobs.channels((l.now / 1_000_000).saturating_sub(500)).unwrap();
        assert!(got == want || got == before, "at {} ms: reply {got:?}, script {want:?}", l.now / 1_000_000);
        assert_eq!(got[1], got[0] + 1);
        // Steps are 500 ms and polls slightly longer apart: at most two steps.
        if let Some(p) = prev { assert!(got[0].abs_diff(p) <= 2); }
        prev = Some(got[0]);
        seen.insert(got[0]);
    }
    assert!(seen.contains(&112) && seen.contains(&140) && seen.contains(&127) && seen.contains(&128), "{seen:?}");
    // The poll counters: each poll after a change is answered.
    assert!(l.sub.soak.polls >= 70 && l.sub.soak.polls_answered >= 60, "{:?}", l.sub.soak);
    assert_eq!(l.sub.soak.no_ack, 0);
    assert_eq!(l.sub.soak.stalls, 0);
}

#[test]
fn hold_mode_moves_within_its_band() {
    let mut l = Link::new("start=1;hold=127/1@1000");
    let mut seen = std::collections::BTreeSet::new();
    for _ in 0..60 { l.wait(518_000_000); l.poll(); seen.insert(l.values[3]); }
    assert!(seen.iter().all(|v| (126..=128).contains(v)), "{seen:?}");
    assert!(seen.len() >= 2, "{seen:?}");
}

/// Microseconds from send-now falling to the SUB enabling TX DMA (SPI CR2
/// bit 1), at 1 us resolution, for the next offer.
fn setup_us(knobs: &str) -> u64 {
    let mut l = Link::new(&format!("start=0;{knobs}"));
    l.sub.machine.hw.adc_values[3] = 300; // something to offer
    l.wait(600_000_000);
    l.send(&[0xfc, 6, 0x20, 0xfe]);
    l.wait(2_000_000);
    assert!(!l.sub.reply_line(), "no offer");
    let mut unused = [0; 108];
    l.sub.send_now(l.now, false, &mut unused);
    for us in 1..=200 {
        l.wait(1_000);
        if l.sub.machine.hw.link_diagnostics().0[1] & 2 != 0 {
            assert_eq!(l.sub.soak.delay_us, l.sub.knobs.delay_us(l.now / 1_000_000));
            return us;
        }
    }
    panic!("TX DMA never enabled");
}

#[test]
fn send_now_delay_postpones_reply_setup() {
    let base = setup_us("delay=0");
    for d in [10u64, 20, 30, 40] {
        let late = setup_us(&format!("delay={d}"));
        assert!(late.abs_diff(base + d) <= 1, "delay {d}: set-up {late} us, undelayed {base} us");
    }
    println!("undelayed TX-DMA set-up: {base} us after send-now");
}

#[test]
fn delayed_setup_still_collects_when_main_waits_long_enough() {
    let mut l = Link::new("start=0;delay=40");
    l.sub.machine.hw.adc_values[3] = 321;
    l.wait(600_000_000);
    l.send(&[0xfc, 6, 0x20, 0xfe]);
    l.wait(2_000_000);
    assert!(!l.sub.reply_line());
    let raw = l.reply(150_000);
    assert_eq!(l.values[3], 321, "{raw:02x?}");
    assert!(l.sub.soak.delayed >= 1);
    // Send-now released before the delay expires: the SUB never sees it.
    let mut unused = [0; 108];
    l.sub.machine.hw.adc_values[3] = 322;
    l.wait(600_000_000);
    l.send(&[0xfc, 6, 0x20, 0xfe]);
    l.wait(2_000_000);
    l.sub.send_now(l.now, false, &mut unused);
    l.wait(10_000);
    l.sub.send_now(l.now, true, &mut unused);
    l.wait(100_000);
    assert_eq!(l.sub.machine.hw.inputs[1] & (1 << 5), 1 << 5);
    assert!(!l.sub.reply_line(), "the offer stands");
}

// --- the schedule and counters alone ---


#[test]
fn parses_every_key() {
    let k = parse(b"start=5;drift=112-140/1@3000;offs=0/-2/3;delay=0/10/20/30/40@900");
    assert_eq!(k.start_ms, 5000);
    assert_eq!(k.adc, Adc::Drift { lo: 112, hi: 140, step: 1, ms: 3000 });
    assert_eq!(k.offs, [0, -2, 3]);
    assert_eq!(&k.delays[..k.n_delays], &[0, 10, 20, 30, 40]);
    assert_eq!(k.delay_ms, 900_000);
    assert_eq!(parse(b"hold=127/1@2500").adc, Adc::Hold { n: 127, j: 1, ms: 2500 });
    assert!(!parse(b"").active());
    assert!(parse(b"delay=20").active());
    assert_eq!(BUILT, BUILT); // the build's own schedule is a valid constant
}

#[test]
fn flip_toggles_selected_inputs_either_side_of_the_comparator() {
    let k = parse(b"start=2;flip=9@250"); // PA0 and PB0
    assert!(k.active());
    assert_eq!(k.flip(0), Some(false)); // below threshold until start
    assert_eq!(k.flip(2_249), Some(false));
    assert_eq!(k.flip(2_250), Some(true));
    assert_eq!(k.flip(2_500), Some(false));
    assert_eq!(parse(b"").flip(5_000), None);
    let mut l = Link::new("start=0;flip=9@250");
    l.wait(250_000_000);
    assert_eq!(l.sub.machine.hw.adc_values[0], 466);
    assert_eq!(l.sub.machine.hw.adc_values[1], 512, "unselected PA1 is untouched");
    assert_eq!(l.sub.machine.hw.inputs[1] & 1, 0, "PB0 pressed in the high phase");
    // The panel's refresh of the other contacts keeps the scripted PB0.
    l.sub.inputs(l.now, Default::default());
    assert_eq!(l.sub.machine.hw.inputs[1] & 1, 0);
    l.wait(250_000_000);
    assert_eq!(l.sub.machine.hw.adc_values[0], 464);
    assert_eq!(l.sub.machine.hw.inputs[1] & 1, 1);
}
#[test]
#[should_panic(expected = "flip=")]
fn refuses_output_flip_mask() { parse(b"flip=32@100"); }

#[test]
fn the_first_unanswered_poll_is_captured_once() {
    let mut s = Soak::default();
    for answered in [true, false, false] {
        s.request(false); s.ack(); s.poll_frame(); s.request(true);
        if answered { s.offer(1); }
        s.request(false); s.request(true); // the next request settles the poll
        if answered { assert!(!s.capture_first); }
    }
    assert!(s.capture_first && s.polls_unanswered >= 1);
    s.capture_first = false;
    s.request(false); s.ack(); s.poll_frame(); s.request(true);
    s.request(false);
    assert!(!s.capture_first, "only the first of the run");
}

#[test]
#[should_panic(expected = "0-40 us")]
fn refuses_long_delay() { parse(b"delay=41"); }
#[test]
#[should_panic(expected = "exclusive")]
fn refuses_two_adc_modes() { parse(b"drift=112-140/1@3000;hold=127/1@100"); }
#[test]
#[should_panic(expected = "unknown key")]
fn refuses_unknown_key() { parse(b"speed=3"); }
#[test]
#[should_panic(expected = "drift=")]
fn refuses_inverted_drift() { parse(b"drift=140-112/1@3000"); }

#[test]
fn drift_is_a_triangle_through_both_ends() {
    let k = parse(b"start=10;drift=112-140/1@3000");
    assert_eq!(k.value(0), Some(112)); // before start: the first value
    assert_eq!(k.value(10_000 + 2_999), Some(112));
    assert_eq!(k.value(10_000 + 3_000), Some(113));
    assert_eq!(k.value(10_000 + 28 * 3_000), Some(140));
    assert_eq!(k.value(10_000 + 29 * 3_000), Some(139));
    assert_eq!(k.value(10_000 + 56 * 3_000), Some(112));
    assert_eq!(k.value(10_000 + 57 * 3_000), Some(113));
    let mut last = 112;
    for s in 0..400 {
        let v = k.value(10_000 + s * 3_000).unwrap();
        assert!((112..=140).contains(&v) && v.abs_diff(last) <= 1, "{s}: {last} -> {v}");
        last = v;
    }
    assert_eq!(parse(b"start=10;drift=112-140/1@3000;offs=0/-2/50").channels(10_000 + 28 * 3_000), Some([140, 138, 190]));
}

#[test]
fn hold_stays_in_its_band_and_changes() {
    let k = parse(b"start=0;hold=127/1@2000");
    let vals: Vec<u16> = (0..200).map(|s| k.value(s * 2_000).unwrap()).collect();
    assert!(vals.iter().all(|v| (126..=128).contains(v)));
    for v in 126..=128 { assert!(vals.contains(&v), "{v} never held"); }
    assert_eq!(k.value(1_999), k.value(0)); // one value per period
}

#[test]
fn delays_cycle_after_start() {
    let k = parse(b"start=60;delay=0/10/20/30/40@900");
    assert_eq!(k.delay_us(0), 0);
    assert_eq!(k.delay_us(60_000 + 899_999), 0);
    assert_eq!(k.delay_us(60_000 + 900_000), 10);
    assert_eq!(k.delay_us(60_000 + 4 * 900_000), 40);
    assert_eq!(k.delay_us(60_000 + 5 * 900_000), 0);
    assert_eq!(parse(b"delay=25").delay_us(1 << 40), 25);
}

#[test]
fn counts_unanswered_polls_and_stalls() {
    let mut s = Soak::default();
    let poll = |s: &mut Soak, acked: bool, offered: bool, t: u64| {
        s.request(false); if acked { s.ack(); } s.poll_frame(); s.request(true);
        if offered { s.offer(t); }
    };
    poll(&mut s, true, true, 1);
    for i in 0..STALL_POLLS + 2 { poll(&mut s, true, false, 2 + i as u64); }
    s.request(false); // the next request settles the last poll
    assert_eq!((s.polls, s.polls_answered, s.polls_unanswered), (STALL_POLLS + 3, 1, STALL_POLLS + 2));
    assert_eq!((s.stalls, s.max_run_unanswered, s.capture), (1, STALL_POLLS + 2, true));
    let mut s = Soak::default();
    poll(&mut s, false, false, 0);
    s.request(false);
    assert_eq!((s.no_ack, s.polls_unanswered), (1, 0)); // an unACKed poll is a no-ACK, not a no-offer
}

#[test]
fn parses_reset_fb01_and_every() {
    let k = parse(b"reset=150/2;fb01=40;every=10");
    assert_eq!((k.reset, k.fb01_ms, k.every_s), (Some((150_000, 2)), Some(40), 10));
    assert!(k.active());
    assert_eq!(parse(b"").every_s, 30);
}

#[test]
#[should_panic(expected = "fb01 needs reset")]
fn refuses_fb01_without_reset() { parse(b"fb01=40"); }

#[test]
#[should_panic(expected = "reset=S/MS")]
fn refuses_zero_length_reset() { parse(b"reset=10/0"); }

/// Is the SUB parked in its startup gate, waiting for FB 01? The gate
/// loop (0x08004682..0x080046bc) calls the request dispatcher, so the PC
/// at any instant may be in a callee; its flag at 0x2000016a stays set
/// until FB 01 (notes/ic9700-subcpu-unrequested.md).
fn in_startup_gate(l: &Link) -> bool { l.sub.machine.hw.ram[0x16a] != 0 }

/// The silent-SUB state the hand-over software leaves silicon in: after the `reset`
/// knob's pulse an initialised SUB still ACKs every poll (freshly: ACK
/// rises between requests) but offers nothing, and sits in its startup
/// gate; no LO record follows. MAIN's P5_10 was never touched.
#[test]
fn reset_knob_leaves_an_acking_silent_sub() {
    let mut l = Link::new("start=0;reset=1/2");
    assert!(!in_startup_gate(&l));
    l.sub.machine.hw.adc_values[3] = 300; // something to offer
    assert!(l.poll(), "healthy before the pulse");
    let (lo, frames) = (l.sub.machine.hw.lo_records, l.sub.soak.fb01_frames);
    l.wait(1_000_000_000 - l.now % 1_000_000_000 + 1_000_000); // inside the 2 ms pulse
    assert_eq!(l.sub.soak.reset_state, 1);
    assert!(l.sub.ready() && l.sub.reply_line(), "held reset releases both lines high");
    l.wait(40_000_000);
    assert_eq!(l.sub.soak.reset_state, 2);
    assert_eq!(l.sub.soak.reset_high_ns - l.sub.soak.reset_low_ns, 2_000_000);
    for n in 0..10 {
        l.sub.machine.hw.adc_values[3] = 310 + n;
        assert!(l.sub.ready(), "ACK idle high before poll {n}");
        assert!(!l.poll(), "poll {n} after the reset was offered a reply");
        assert!(l.sub.reply_line());
        l.wait(500_000_000);
        assert!(in_startup_gate(&l), "gate flag clear, pc {:#x}", l.sub.machine.cpu.r[15]);
    }
    let s = &l.sub.soak;
    assert_eq!((s.after_requests, s.after_acks, s.after_offers), (10, 10, 0));
    assert_eq!(s.fb01_frames, frames);
    assert_eq!(l.sub.machine.hw.lo_records, lo);
    // FB 01 by hand ends it, as on silicon: replies, but no LO (USART1 off).
    l.send(&[0xfb, 1, 0xfe]);
    l.wait(2_000_000);
    if !l.sub.reply_line() { l.reply(50_000); }
    assert!(l.poll(), "FB 01 restores replies");
    assert_eq!(l.sub.machine.hw.lo_records, lo);
}

/// `fb01` injects FB 01 between Main's transactions: the SUB offers its
/// identity, later polls are answered again, and still no LO record.
#[test]
fn fb01_knob_restores_replies_but_not_lo() {
    let mut l = Link::new("start=0;reset=1/2;fb01=40");
    let lo = l.sub.machine.hw.lo_records;
    l.wait(1_000_000_000 - l.now % 1_000_000_000 + 10_000_000);
    assert_eq!(l.sub.soak.reset_state, 2);
    l.wait(30_000_000);
    assert_eq!(l.sub.soak.fb01_done, 0, "not before 40 ms");
    l.wait(20_000_000);
    assert_eq!(l.sub.soak.fb01_done, 1, "injected once the link was idle");
    assert!(!l.sub.reply_line(), "the identity reply is offered to Main");
    l.reply(50_000);
    assert!(!in_startup_gate(&l));
    l.sub.machine.hw.adc_values[3] = 333;
    l.wait(600_000_000);
    assert!(l.poll(), "polls answered after the injected FB 01");
    assert_eq!(l.values[3], 333);
    assert_eq!(l.sub.machine.hw.lo_records, lo);
}
