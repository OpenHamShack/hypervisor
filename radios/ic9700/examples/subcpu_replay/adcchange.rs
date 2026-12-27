//! External ADC/contact stimuli and stock-timed collections of the private ROM.
//! No RAM patch, force-pended IRQ, extra SPI clock, or output device is used.
use super::Link;
use ic9700::subcpu::Inputs;

#[derive(Default)]
struct Replies {
    bad: u64,
    changed: [u64; 6],
    rollovers: [u64; 6],
    last: [Option<(u8, u8)>; 6],
    values: [std::collections::BTreeMap<u16, u64>; 6],
    digital_changes: u64,
    digital_seen: u64,
    last_digital: Option<u8>,
}
impl Replies {
    fn record(&mut self, raw: &[u8]) -> bool {
        // Metadata can contain escaped FB..FF even though ADC pairs cannot.
        if raw.first() != Some(&0xfc) || raw.last() != Some(&0xfe) {
            self.bad += 1; return false;
        }
        let mut decoded = vec![0xfc];
        let mut escape = false;
        for &b in &raw[1..raw.len() - 1] {
            if escape {
                if !(0x0b..=0x0f).contains(&b) { self.bad += 1; return false; }
                decoded.push(b + 0xf0); escape = false;
            } else if b == 0xff { escape = true; }
            else { decoded.push(b); }
        }
        if escape { self.bad += 1; return false; }
        decoded.push(0xfe);
        let raw = decoded.as_slice();
        let Some(offset) = raw.get(1).copied() else { self.bad += 1; return false; };
        let clean = raw.first() == Some(&0xfc) && raw.last() == Some(&0xfe)
            && raw.len() >= 4 && offset as usize + raw.len() - 3 <= 52;
        if !clean { self.bad += 1; return false; }
        let offset = offset as usize;
        for ch in 0..6 {
            let at = 0x27 + 2 * ch;
            if at >= offset && at + 1 < offset + raw.len() - 3 {
                let pair = (raw[2 + at - offset], raw[3 + at - offset]);
                *self.values[ch].entry(((pair.0 as u16) << 7) | pair.1 as u16).or_default() += 1;
                if let Some(old) = self.last[ch] {
                    self.changed[ch] += (old != pair) as u64;
                    self.rollovers[ch] += (old.0 != pair.0 && old.1 != pair.1) as u64;
                }
                self.last[ch] = Some(pair);
            }
        }
        if offset <= 0x33 && offset + raw.len() - 3 > 0x33 {
            let b = raw[2 + 0x33 - offset];
            self.digital_seen |= 1u64 << ((b & 3) | ((b >> 2) & 0x1c));
            self.digital_changes += self.last_digital.is_some_and(|old| old != b) as u64;
            self.last_digital = Some(b);
        }
        true
    }
}

impl Link {
    fn ac_step(&mut self, until: u64) {
        assert!(until >= self.now);
        while self.now < until {
            let trace = self.now < self.adc_trace_until;
            let old = self.sub.machine.hw.ram;
            self.now = if trace { (self.now + 21).min(until) } else { until };
            self.sub.step(self.now);
            let m = &self.sub.machine;
            if trace && (old[0x128..0x134] != m.hw.ram[0x128..0x134]
                || old[0x84..0x90] != m.hw.ram[0x84..0x90]) {
                println!("{{\"event\":\"adc_transfer\",\"ns\":{},\"pc\":{},\"exception\":{},\"dma_changed\":{},\"slots\":{:?},\"reply_pairs\":{:?}}}",
                    self.now, m.cpu.r[15], m.cpu.exception(), old[0x128..0x134] != m.hw.ram[0x128..0x134], &m.hw.ram[0x128..0x134], &m.hw.ram[0x84..0x90]);
            }
        }
        assert_eq!(self.sub.machine.cpu.fault, None);
        assert_eq!(self.sub.machine.hw.bad_memory, None);
    }
    fn ac_state(&self, label: &str, i: u64) {
        self.diagnostic(label);
        let m = &self.sub.machine;
        let (adc, due) = m.hw.adc_diagnostics();
        println!("{{\"event\":\"adc_peripherals\",\"phase\":\"{label}\",\"poll\":{i},\"registers\":{adc:?},\"due_ticks\":{:?}}}", due.map(|d| d.unwrap_or(0)));
        println!("{{\"event\":\"adc_state\",\"phase\":\"{label}\",\"poll\":{i},\"ns\":{},\"registers\":{:?},\"adc_inputs\":{:?},\"dma_slots\":{:?},\"current\":{:?},\"shadow\":{:?},\"flags\":{:?},\"control_flags\":{}}}",
            self.now, m.cpu.r, &m.hw.adc_values[..6], &m.hw.ram[0x128..0x134],
            &m.hw.ram[0x5c..0x91], &m.hw.ram[0x94..0xc9], &m.hw.ram[0x160..0x173], m.hw.ram[0x105]);
    }
    fn ac_stimulus(&mut self, i: u64, group: u64, pattern: u64) {
        let value = match pattern {
            0 => 127 + (i & 1) as u16,
            1 => 255 + (i & 1) as u16,
            // One count every eight polls: 4.168 s/count, 114..145..114.
            2 => { let p = (i / 8 % 62) as u16; 114 + if p <= 31 { p } else { 62 - p } },
            // All seven representable 10-bit high/low rollover boundaries.
            3 => 128 * (1 + (i / 2 % 7) as u16) - 1 + (i & 1) as u16,
            _ => 512,
        };
        match group {
            0 | 1 => {
                let first = if group == 0 { 0 } else { 3 };
                // Channels vary together here. An independent walking-channel
                // mapping diagnostic below establishes the permutation.
                self.sub.machine.hw.adc_values[first..first + 3].fill(value);
            }
            2 => {
                // Reply 0x33: raw active-low key bits, and three ADC threshold
                // comparators against the safe setup's 0x0240 (576) counts (threshold >= ADC).
                let bits = (i / 8 % 32) as u8;
                self.sub.inputs(self.now, Inputs {
                    key_down: [bits & 1 != 0, bits & 2 != 0], auxiliary_down: [false; 3],
                });
                for ch in 0..3 { self.sub.machine.hw.adc_values[ch] = 576 + ((bits >> (ch + 2)) & 1) as u16; }
            }
            3 => {
                let bits = (i / 8 % 8) as u8;
                self.sub.inputs(self.now, Inputs { key_down: [false; 2],
                    auxiliary_down: std::array::from_fn(|ch| bits & (1 << ch) != 0) });
            }
            4 => {
                self.sub.machine.hw.adc_values[3..6].copy_from_slice(&[132, 130, if i < 3 { 127 } else { 128 }]);
            }
            5 => {
                // Independent realistic drifts: different phases and one
                // count per 8..13 polls (4.168..6.773 s), all within 114..145.
                for ch in 0..6 {
                    let p = ((i / (8 + ch as u64) + 7 * ch as u64) % 62) as u16;
                    self.sub.machine.hw.adc_values[ch] = 114 + if p <= 31 { p } else { 62 - p };
                }
            }
            _ => panic!("unknown input group"),
        }
        if i < 4 { self.ac_state("stimulus", i); }
    }
    fn ac_send(&mut self, frame: &[u8]) -> bool {
        let idle = self.sub.ready();
        self.sub.request(self.now, false);
        let deadline = self.now + 1_000_000;
        while self.sub.ready() && self.now < deadline { self.ac_step(self.now + 1_000); }
        let fresh = idle && !self.sub.ready();
        if fresh {
            for &b in frame { self.ac_step(self.now + 4_000); self.sub.clock(self.now, Some(b)); }
            self.ac_step(self.now + 4_000);
        }
        self.sub.request(self.now, true);
        fresh
    }
    fn ac_collect(&mut self, injection: Option<(u64, u64, u64, u64)>, log: bool) -> (bool, Vec<u8>, u64) {
        let deadline = self.now + 2_000_000;
        while self.sub.reply_line() && self.now < deadline { self.ac_step(self.now + 1_000); }
        if self.sub.reply_line() { return (false, Vec::new(), 0); }
        self.sub.send_now(self.now, false, &mut [0; 108]);
        let low = self.now;
        // Stock 50 us startup, a new RE clock for each byte, 1 us gaps.
        // Normal nine/ten-byte frames finish within PB5's 100 us window.
        // Explicit large-range diagnostics get a length-appropriate budget.
        let mut raw = Vec::new();
        let mut injected = false;
        for n in 0..108 {
            let t = low + 54_000 + n * 5_000;
            if let Some((offset, i, group, pattern)) = injection {
                if !injected && low + offset <= t {
                    self.ac_step(low + offset);
                    self.ac_stimulus(i, group, pattern);
                    injected = true;
                }
            }
            self.ac_step(t);
            raw.push(self.sub.clock(self.now, None));
            if raw.last() == Some(&0xfe) { break; }
        }
        if let Some((offset, i, group, pattern)) = injection {
            if !injected {
                self.ac_step(low + offset);
                self.ac_stimulus(i, group, pattern);
            }
        }
        let rise = (low + 100_000).max(self.now + 1_000);
        self.ac_step(rise);
        self.sub.send_now(self.now, true, &mut [0; 108]);
        if log {
            println!("{{\"event\":\"adc_reply\",\"low_ns\":{low},\"rise_ns\":{rise},\"raw\":{raw:?}}}");
            self.ac_state("collect_end", 0);
        }
        (true, raw, rise - low)
    }
    pub(super) fn adcchange(&mut self, words: Vec<&str>) {
        let v: Vec<u64> = words.iter().map(|w| w.parse().unwrap()).collect();
        assert_eq!(v.len(), 7);
        let (count, group, pattern, phase, request, initial_phase, diagnostic) = (v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
        assert!((1..=100_000).contains(&count) && group <= 5 && pattern <= 3 && phase <= 4);
        assert!([0x20, 0x40, 0x60, 0x10, 0x08, 0x78, 0].contains(&request));
        assert!(initial_phase < 250_000 && diagnostic <= 3);
        self.ac_collect(None, true); // stock-timed collection of setup's offer
        self.ac_step(self.now + 1_000_000);
        if group == 4 { self.ac_stimulus(0, group, pattern); self.ac_step(self.now + 1_000_000); }
        // An allowed group request seeds the consumer before input changes.
        // This is also independent verification of every ADC/DMA/reply lane.
        if diagnostic == 1 {
            for ch in 0..6 {
                self.sub.machine.hw.adc_values[ch] = 100 + 17 * ch as u16;
                self.ac_step(self.now + 1_000_000);
                assert!(self.ac_send(&[0xfc, 6, 0x60, 0xfe]));
                let (_, raw, _) = self.ac_collect(None, true);
                assert_eq!(raw.len(), 15);
                assert_eq!(raw[1], 0x27);
                for lane in 0..6 {
                    let value = ((raw[2 + lane * 2] as u16) << 7) | raw[3 + lane * 2] as u16;
                    assert_eq!(value, self.sub.machine.hw.adc_values[lane]);
                }
                println!("{{\"event\":\"mapping\",\"channel\":{ch},\"raw\":{raw:?}}}");
                self.ac_step(self.now + 1_000_000);
            }
        }
        self.ac_step(self.now + initial_phase);
        let begin = self.now + 1_000;
        let (mut acks, mut offers, mut valid, mut missing, mut extra, mut restored) = (0u64, 0u64, 0u64, 0u64, 0u64, 0u64);
        let mut first_missing = None;
        let mut max_low = 0;
        let mut records = Replies::default();
        for i in 0..count {
            let start = begin + i * 521_000_000;
            self.adc_trace_until = if i < 4 { start + 3_000_000 } else { 0 };
            self.ac_step(start - 1_000);
            if phase == 0 { self.ac_stimulus(i, group, pattern); }
            self.ac_step(start);
            if i < 4 { self.ac_state("request_start", i); }
            // Keep PB6 low through the fresh ACK and entire FC..FE request.
            let idle = self.sub.ready();
            self.sub.request(self.now, false);
            let deadline = self.now + 1_000_000;
            while self.sub.ready() && self.now < deadline { self.ac_step(self.now + 1_000); }
            let ack = idle && !self.sub.ready();
            acks += ack as u64;
            if i < 4 { self.ac_state("fresh_ack", i); }
            if phase == 1 { self.ac_stimulus(i, group, pattern); }
            if diagnostic == 3 && phase == 1 {
                // Explicit phase diagnostic: retain PB6 low and postpone the
                // first command clock until this changed input reaches DMA.
                // This changes the ACK-to-frame gap, not reply collect timing.
                let deadline = self.now + 300_000;
                while self.now < deadline {
                    let hw = &self.sub.machine.hw;
                    let sampled = (0..6).all(|ch| u16::from_le_bytes(hw.ram[0x128 + 2 * ch..0x12a + 2 * ch].try_into().unwrap()) == hw.adc_values[ch]);
                    if sampled { break; }
                    self.ac_step(self.now + 21);
                }
                assert!(self.now < deadline, "ADC sample did not reach DMA");
            }
            if ack {
                for b in [0xfc, 6, request as u8, 0xfe] {
                    self.ac_step(self.now + 4_000); self.sub.clock(self.now, Some(b));
                }
                self.ac_step(self.now + 4_000);
            }
            self.sub.request(self.now, true);
            if i < 4 { self.ac_state("request_released", i); }
            let injection = match phase { 2 => Some((10_000, i, group, pattern)), 3 => Some((70_000, i, group, pattern)), _ => None };
            let (offered, raw, low) = self.ac_collect(injection, i < 4);
            offers += offered as u64;
            max_low = max_low.max(low);
            // Request=0 deliberately has no solicited reply: wait through a
            // quiet 2 ms window, then apply the otherwise missing stimulus.
            if !offered && (phase == 2 || phase == 3) { self.ac_stimulus(i, group, pattern); }
            if phase == 4 { self.ac_step(self.now + 1_000); self.ac_stimulus(i, group, pattern); }
            if offered {
                valid += records.record(&raw) as u64;
            } else if request != 0 {
                missing += 1;
                if first_missing.is_none() { first_missing = Some(i); self.ac_state("first_missing_offer", i); self.state(); }
            }
            // Stock services PB4 between polls too. Collect unsolicited frames
            // promptly, including digital changes that land during a reply.
            let until = start + 3_000_000;
            while self.now < until {
                self.ac_step((self.now + 10_000).min(until));
                if !self.sub.reply_line() {
                    let (_, r, d) = self.ac_collect(None, i < 4);
                    extra += 1; max_low = max_low.max(d);
                    records.record(&r);
                }
            }
            if (group == 0 || group == 5) && request == 0x20 {
                assert!(self.ac_send(&[0xfc, 6, 0x40, 0xfe]));
                let (offered, r, _) = self.ac_collect(None, i < 4);
                assert!(offered);
                records.record(&r);
            }
            restored += self.sub.ready() as u64;
            // A post-failure protocol probe uses only allowed requests. It
            // never alters firmware RAM and never sends FB 02 or bit 2.
            if diagnostic == 2 && i == count / 2 {
                for bits in [0x40, 0x10, 0x08, 0x60, 0x20] {
                    assert!(self.ac_send(&[0xfc, 6, bits, 0xfe]));
                    self.ac_collect(None, true);
                    self.ac_step(self.now + 1_000_000);
                }
                // Same receive-only full control block as setup; byte 6=20.
                let frame = [0xfc, 0, 1, 0x44, 0x48, 0x10, 0, 0, 0x20, 4, 0x33, 0, 0, 0, 0x10, 4, 0x40, 4, 0x40, 4, 0x40, 0xfe];
                assert!(self.ac_send(&frame)); self.ac_collect(None, true);
            }
        }
        self.ac_step(self.now + 1_000_000);
        self.ac_state("end", count);
        self.state(); self.observe();
        assert!(self.sub.machine.hw.accesses[..self.sub.machine.hw.accesses_n].iter().all(|a| a.modelled));
        let histogram: Vec<Vec<_>> = records.values.iter().map(|h| h.iter().map(|(v, n)| [*v as u64, *n]).collect()).collect();
        println!("{{\"event\":\"value_histograms\",\"values\":{histogram:?}}}");
        let Replies { bad, changed: changed_pairs, rollovers, digital_changes, digital_seen, .. } = records;
        println!("{{\"event\":\"adc_summary\",\"count\":{count},\"group\":{group},\"pattern\":{pattern},\"phase\":{phase},\"request\":{request},\"initial_phase_ns\":{initial_phase},\"acks\":{acks},\"offers\":{offers},\"valid\":{valid},\"missing\":{missing},\"bad\":{bad},\"unsolicited\":{extra},\"ready_restored\":{restored},\"max_low_ns\":{max_low},\"changed_pairs\":{changed_pairs:?},\"rollovers\":{rollovers:?},\"digital_changes\":{digital_changes},\"digital_seen\":{digital_seen},\"first_missing\":{}}}", first_missing.map_or("null".to_string(), |v| v.to_string()));
    }
}
