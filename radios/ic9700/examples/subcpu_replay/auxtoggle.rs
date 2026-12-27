//! Receive-path link reliability under externally scheduled contact edges.
use super::Link;
use ic9700::stm32f030::Hardware;

const PINS: [(usize, u32); 5] = [(1, 0), (1, 1), (2, 13), (2, 14), (2, 15)];

pub(super) struct Wave {
    due: [u64; 5],
    high: [bool; 5],
    half: u64,
    jitter: bool,
    rng: u64,
    edges: [u64; 5],
}
impl Wave {
    fn new(now: u64, mask: u64, hz: u64, jitter: bool, seed: u64) -> Self {
        let half = 1_000_000_000 / (2 * hz);
        let mut n = 0;
        let due = std::array::from_fn(|i| if mask & (1 << i) != 0 {
            // Pairs are staggered by a quarter period, avoiding correlated
            // edges that would hide single-contact interleavings.
            let t = now + half + n * half / 2;
            n += 1;
            t
        } else { u64::MAX });
        Self { due, high: [true; 5], half, jitter, rng: seed, edges: [0; 5] }
    }
    pub(super) fn next(&self, until: u64) -> Option<u64> {
        self.due.iter().copied().min().filter(|&t| t <= until)
    }
    pub(super) fn apply(&mut self, now: u64, hw: &mut Hardware) {
        for (i, &(port, pin)) in PINS.iter().enumerate() {
            if self.due[i] != now { continue; }
            self.high[i] = !self.high[i];
            hw.pin(port, pin, self.high[i]);
            self.edges[i] += 1;
            let interval = if self.jitter {
                self.rng ^= self.rng << 13; self.rng ^= self.rng >> 7; self.rng ^= self.rng << 17;
                self.half / 2 + self.rng % (self.half + 1)
            } else { self.half };
            self.due[i] += interval;
        }
        assert_eq!(hw.inputs[1] & 4, 0, "external permit must remain low");
    }
}

impl Link {
    fn toggle_collect(&mut self) -> Option<Vec<u8>> {
        if self.sub.reply_line() { return None; }
        self.soak_send(false);
        self.soak_step(self.now + 50_000); // stock MTU4 startup before RE
        let mut raw = Vec::new();
        for _ in 0..108 {
            self.soak_step(self.now + 4_000); // 2 MHz, byte atomic
            let b = self.sub.clock(self.now, None);
            raw.push(b);
            if b == 0xfe { break; }
            self.soak_step(self.now + 2_000); // explicit IRQ/MMIO allowance
        }
        self.soak_step(self.now + 4_000);
        self.soak_send(true);
        Some(raw)
    }
    pub(super) fn auxtoggle(&mut self, words: Vec<&str>) {
        assert_eq!(words.len(), 5);
        let v: Vec<u64> = words.iter().map(|s| s.parse().unwrap()).collect();
        let (count, mask, hz, jitter, seed) = (v[0], v[1], v[2], v[3], v[4]);
        assert!(count > 0 && count <= 100_000 && mask < 32 && hz > 0 && hz <= 1000 && jitter <= 1 && seed != 0);
        self.wave = Some(Wave::new(self.now, mask, hz, jitter != 0, seed));
        let begin = self.now;
        self.soak_state("toggle_begin");
        let (mut acks, mut offers, mut status, mut inputs, mut bad, mut idle_inputs) = (0u64, 0u64, 0u64, 0u64, 0u64, 0u64);
        let (mut ready_restored, mut ack_no_offer, mut longest, mut run) = (0u64, 0u64, 0u64, 0u64);
        let mut first_missing = None;
        let mut samples = 0;
        let mut input_values = [0u64; 128];
        for i in 0..count {
            let start = begin + i * 521_000_000;
            // Main also services unsolicited offers between its status polls.
            // Check at a fixed 10 ms foreground cadence; do not sample only
            // at the status cadence or alias away the changing inputs.
            while self.now < start {
                self.soak_step((self.now + 10_000_000).min(start));
                if self.now + 1_000_000 < start && !self.sub.reply_line() {
                    if let Some(raw) = self.toggle_collect() {
                        let (valid, has_status, input) = decode(&raw);
                        if !valid { bad += 1; }
                        if has_status { status += 1; }
                        if let Some(b) = input { idle_inputs += 1; input_values[b as usize] += 1; }
                        if samples < 3 { println!("{{\"event\":\"input_sample\",\"poll\":{i},\"raw\":{raw:?}}}"); samples += 1; }
                    }
                }
            }
            let ack = self.soak_request();
            acks += ack as u64;
            if ack { self.soak_command(); } else { self.sub.request(self.now, true); }
            let deadline = self.now + 2_000_000;
            while self.sub.reply_line() && self.now < deadline { self.soak_step(self.now + 1000); }
            let offered = !self.sub.reply_line();
            offers += offered as u64;
            if offered {
                self.soak_step(self.now + 10_000_000);
                if let Some(raw) = self.toggle_collect() {
                    let (valid, has_status, input) = decode(&raw);
                    if !valid { bad += 1; }
                    if has_status { status += 1; }
                    if let Some(b) = input { inputs += 1; input_values[b as usize] += 1; }
                    if i == 0 { println!("{{\"event\":\"first_poll_reply\",\"raw\":{raw:?}}}"); }
                }
            }
            self.soak_step(self.now + 100_000);
            let restored = self.sub.ready();
            ready_restored += restored as u64;
            let missing = ack && restored && !offered;
            ack_no_offer += missing as u64;
            if missing {
                run += 1; longest = longest.max(run);
                if first_missing.is_none() { first_missing = Some(i); self.soak_state("first_ack_no_offer"); }
            } else { run = 0; }
            if (i + 1) % 1000 == 0 {
                println!("{{\"event\":\"toggle_progress\",\"polls\":{},\"acks\":{acks},\"offers\":{offers}}}", i + 1);
            }
        }
        self.soak_step(self.now + 20_000_000);
        let edges = self.wave.take().unwrap().edges;
        self.soak_step(self.now + 20_000_000);
        self.soak_state("toggle_end");
        self.state();
        self.observe();
        let m = &self.sub.machine;
        assert_eq!(m.hw.bad_lo, 0);
        assert_eq!(m.hw.pf_requested & 0xc3, 0);
        assert!(m.hw.accesses[..m.hw.accesses_n].iter().all(|a| a.modelled));
        println!("{{\"event\":\"toggle_summary\",\"count\":{count},\"mask\":{mask},\"hz\":{hz},\"jitter\":{jitter},\"seed\":{seed},\"acks\":{acks},\"offers\":{offers},\"status_replies\":{status},\"input_replies\":{inputs},\"idle_input_replies\":{idle_inputs},\"bad_reply\":{bad},\"ready_restored\":{ready_restored},\"ack_no_offer\":{ack_no_offer},\"longest_missing_run\":{longest},\"terminal_missing_run\":{run},\"first_missing\":{},\"edges\":{edges:?},\"input_values\":{input_values:?},\"pc\":{},\"lr\":{},\"exception\":{},\"spi_state\":{},\"pending_flags\":{},\"request_pending\":{},\"release_pending\":{},\"ack_high\":{},\"offer_high\":{},\"instructions\":{},\"skipped\":{}}}",
            first_missing.map_or("null".to_string(), |i| i.to_string()), m.cpu.r[15], m.cpu.r[14], m.cpu.exception(), m.hw.ram[0xff], m.hw.ram[0x16c], m.hw.ram[0x168], m.hw.ram[0x169], self.sub.ready(), self.sub.reply_line(), m.cpu.instructions, m.skipped);
    }
}

fn decode(raw: &[u8]) -> (bool, bool, Option<u8>) {
    let mut decoded = Vec::new();
    let mut escaped = false;
    for &b in raw {
        if escaped { decoded.push(b.wrapping_add(240)); escaped = false; }
        else if b == 255 { escaped = true; }
        else { decoded.push(b); }
    }
    if escaped || decoded.len() < 4 || decoded[0] != 0xfc || decoded.last() != Some(&0xfe) { return (false, false, None); }
    let offset = decoded[1] as usize;
    let end = offset + decoded.len() - 3;
    (true, offset <= 0x2d && end > 0x32,
     (offset <= 0x33 && end > 0x33).then(|| decoded[2 + 0x33 - offset]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_edges_keep_handshake_and_permit_levels() {
        let mut hw = Hardware::new(&[]);
        let before = hw.inputs;
        let mut wave = Wave::new(0, 1 | 16, 1000, false, 1);
        assert_eq!(wave.next(499_999), None);
        assert_eq!(wave.next(500_000), Some(500_000));
        wave.apply(500_000, &mut hw);
        assert_eq!(hw.inputs[1], before[1] & !1);
        assert_eq!(hw.inputs[2], before[2]);
        assert_eq!(wave.next(750_000), Some(750_000));
        wave.apply(750_000, &mut hw);
        assert_eq!(hw.inputs[2], before[2] & !(1 << 15));
        for t in [1_000_000, 1_250_000] { wave.apply(t, &mut hw); }
        assert_eq!(hw.inputs, before);
        assert_eq!(wave.edges, [2, 0, 0, 0, 2]);
    }

    #[test]
    fn jitter_is_seeded_and_edges_remain_inside_declared_bounds() {
        let mut hw = Hardware::new(&[]);
        let mut a = Wave::new(0, 3, 300, true, 0xa0710001);
        let mut b = Wave::new(0, 3, 300, true, 0xa0710001);
        for _ in 0..1000 {
            assert_eq!(a.due, b.due);
            let t = a.next(u64::MAX - 1).unwrap();
            let pin = a.due.iter().position(|&d| d == t).unwrap();
            a.apply(t, &mut hw);
            b.apply(t, &mut hw);
            let gap = a.due[pin] - t;
            assert!((a.half / 2..=a.half * 3 / 2).contains(&gap));
        }
    }

    #[test]
    fn distinguish_unsolicited_contact_status_and_malformed_reads() {
        assert_eq!(decode(&[0xfc, 0x33, 0x72, 0xfe]), (true, false, Some(0x72)));
        assert_eq!(decode(&[0xfc, 0x2d, 4, 0, 4, 0, 4, 0, 0xfe]), (true, true, None));
        assert_eq!(decode(&[0xfc, 0x2d, 4, 0, 4, 0, 4, 0, 0x73, 0xfe]), (true, true, Some(0x73)));
        assert_eq!(decode(&[0xff, 0xfc, 0x33, 0x73, 0xfe]).0, false);
        assert_eq!(decode(&[0xfc, 0x33, 0x73]).0, false);
    }
}
