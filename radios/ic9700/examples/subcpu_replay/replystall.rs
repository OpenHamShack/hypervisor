//! Native timed status-only experiments. No firmware patch or recovery entry.
use super::Link;
use ic9700::armv6m::Bus;

impl Link {
    pub(super) fn soak_step(&mut self, until: u64) {
        assert!(until >= self.now);
        // Input edges are applied at their timestamps, including inside a
        // long idle skip. Hardware::pin invalidates the exact-state cache.
        while let Some(edge) = self.wave.as_ref().and_then(|w| w.next(until)) {
            self.sub.step(edge);
            self.wave.as_mut().unwrap().apply(edge, &mut self.sub.machine.hw);
        }
        self.now = until;
        self.sub.step(until);
    }
    pub(super) fn soak_send(&mut self, high: bool) {
        self.sub.send_now(self.now, high, &mut [0; 108]);
    }
    pub(super) fn soak_request(&mut self) -> bool {
        // A stuck-low PB7 is never counted as a new ACK.
        let idle = self.sub.ready();
        self.sub.request(self.now, false);
        let end = self.now + 1_000_000;
        while self.sub.ready() && self.now < end { self.soak_step(self.now + 1_000); }
        idle && !self.sub.ready()
    }
    pub(super) fn soak_command(&mut self) {
        for b in [0xfc, 6, 0x20, 0xfe] {
            self.soak_step(self.now + 4_000);
            self.sub.clock(self.now, Some(b));
        }
        self.soak_step(self.now + 4_000);
        self.sub.request(self.now, true);
    }
    pub(super) fn soak_state(&self, phase: &str) {
        self.diagnostic(phase);
        let m = &self.sub.machine;
        let (enable, pending, exti, priorities, due) = m.hw.irq_diagnostics();
        println!("{{\"event\":\"irq_state\",\"phase\":\"{phase}\",\"ns\":{},\"primask\":{},\"sp\":{},\"nvic_enable\":{enable},\"nvic_pending\":{pending},\"exti\":{exti:?},\"priorities\":{priorities:?},\"tim14_due_tick\":{},\"stack\":{:?}}}",
            self.now, m.cpu.primask, m.cpu.r[13], due.map_or("null".to_string(), |t| t.to_string()),
            &m.hw.ram[(m.cpu.r[13].wrapping_sub(0x20000000) as usize).min(4096)..]);
    }
    pub(super) fn replystall(&mut self, words: Vec<&str>) {
        assert!((9..=11).contains(&words.len()));
        let v: Vec<i64> = words.iter().map(|w| w.parse().unwrap()).collect();
        let (count, period, delay, duration) = (v[0] as u64, v[1] as u64, v[2] as u64, v[3] as u64);
        let (anchor, offset, profile, phase, scan) = (v[4], v[5], v[6], v[7] as u64, v[8] as u64);
        let shape = v.get(9).copied().unwrap_or(0);
        let startup = v.get(10).copied().unwrap_or(10_000) as u64;
        assert!(count > 0 && period >= 20_000_000 && delay <= 500_000_000);
        assert!((60_000..=500_000_000).contains(&duration) && (0..=2).contains(&anchor));
        assert!((0..=4).contains(&profile) && (21..=1000).contains(&scan));
        assert!((0..=4).contains(&shape));
        assert!(startup <= duration - 40_000);
        // Explicit synthetic sensitivity profiles. Profile zero retains every
        // priority installed by the real firmware; no IRQ is force-pended.
        if profile != 0 {
            let priorities = match profile {
                1 => [0, 2, 1], // EXTI preempts timer/DMA
                2 => [2, 0, 1], // timer preempts EXTI/DMA
                3 => [2, 1, 0], // DMA preempts EXTI/timer
                _ => [1, 1, 1],
            };
            for (irq, p) in [7, 19, 10].into_iter().zip(priorities) {
                self.sub.machine.hw.write(0xe000e400 + irq, 1, p << 6);
            }
        }
        self.soak_step(self.now + phase);
        self.soak_state("soak_begin");
        let mut acks = 0u64;
        let mut offers = 0u64;
        let mut replies = 0u64;
        let mut secondary_acks = 0u64;
        let mut secondary_offers = 0u64;
        let mut no_offer = 0u64;
        let mut bad_reply = 0u64;
        let mut expiry_low = 0u64;
        let mut nested = 0u64;
        let mut exceptions = [0u64; 48];
        let mut first_failure = None;
        let mut min_release_gap = u64::MAX;
        let mut last_release = self.now;
        let mut max_timer_start = 0;
        let begin = self.now;
        let mut rng = 0xd1ce0001u64;
        for i in 0..count {
            let start = begin + i * period;
            self.soak_step(start.max(self.now));
            if i != 0 { min_release_gap = min_release_gap.min(self.now - last_release); }
            let ack = self.soak_request();
            acks += ack as u64;
            if ack { self.soak_command(); } else { self.sub.request(self.now, true); }
            last_release = self.now;
            let deadline = self.now + 2_000_000;
            // Detect PB4 at instruction resolution, then apply the explicit
            // offer-to-service delay, rather than adding a polling artefact.
            while self.sub.reply_line() && self.now < deadline { self.soak_step(self.now + 21); }
            if self.sub.reply_line() {
                no_offer += 1;
                if first_failure.is_none() {
                    first_failure = Some(i);
                    self.soak_state("first_no_offer");
                }
                continue;
            }
            offers += 1;
            self.soak_step(self.now + delay);
            self.soak_send(false);
            let low = self.now;
            let rise = low + duration;
            let mut events = Vec::new();
            // 4 us physical clocks, RE disabled between bytes. The explicit
            // startup and >=4 us tail leave the rest as software/MMIO gaps.
            let weights: [u64; 8] = match shape {
                1 => [8, 7, 6, 5, 4, 3, 2, 1],
                2 => [1, 2, 3, 4, 5, 6, 7, 8],
                3 => [1, 4, 1, 4, 1, 4, 1, 4],
                4 => std::array::from_fn(|_| {
                    rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                    1 + rng % 16
                }),
                _ => [1; 8],
            };
            let total: u64 = weights.iter().sum();
            let mut cumulative = 0;
            for b in 0..9 {
                events.push((low + startup + 4_000 + 4_000 * b + (duration - startup - 40_000) * cumulative / total, 0));
                if b < 8 { cumulative += weights[b as usize]; }
            }
            events.push((rise, 1));
            if anchor == 2 { events.push(((rise as i64 + offset) as u64, 2)); }
            events.sort(); // byte completion, PB5 rise, PB6 fall at equal times
            let mut raw = Vec::new();
            let mut injected_ack = false;
            let mut request_started = None;
            let mut expiring = false;
            let mut last_exception = self.sub.machine.cpu.exception();
            let mut due = None;
            while !events.is_empty() {
                let (t, kind) = events[0];
                while self.now < t {
                    self.soak_step((self.now + scan).min(t));
                    let m = &self.sub.machine;
                    if due.is_none() {
                        due = m.hw.irq_diagnostics().4.map(|d| (d * 1_000_000_000).div_ceil(48_000_000));
                        if let Some(d) = due {
                            max_timer_start = max_timer_start.max(d.saturating_sub(low + 122_000));
                            if anchor == 1 { events.push(((d as i64 + offset) as u64, 2)); events.sort(); }
                            if i == 0 {
                                println!("{{\"event\":\"first_timing\",\"low_ns\":{low},\"rise_ns\":{rise},\"due_ns\":{d}}}");
                                self.soak_state("timer_armed");
                            }
                        }
                    }
                    let e = m.cpu.exception();
                    exceptions[e as usize] += 1;
                    if e != last_exception {
                        if e != 0 && last_exception != 0 && m.cpu.r[14] == 0xfffffff1 { nested += 1; }
                        if i == 0 {
                            println!("{{\"event\":\"exception_edge\",\"ns\":{},\"from\":{last_exception},\"to\":{e},\"pc\":{},\"lr\":{}}}", self.now, m.cpu.r[15], m.cpu.r[14]);
                        }
                        last_exception = e;
                    }
                    if e == 35 && self.now < rise { expiring = true; }
                    if request_started.is_some() && !self.sub.ready() { injected_ack = true; }
                    if events[0] != (t, kind) { break; }
                }
                // A just-discovered deadline may precede the former next
                // event. Re-select before advancing or executing either edge.
                if events[0] != (t, kind) { continue; }
                events.remove(0);
                match kind {
                    0 => {
                        if i == 0 && raw.is_empty() { self.soak_state("first_byte"); }
                        raw.push(self.sub.clock(self.now, None));
                    }
                    1 => self.soak_send(true),
                    _ => {
                        let idle = self.sub.ready();
                        self.sub.request(self.now, false);
                        request_started = Some((self.now, idle));
                    }
                }
            }
            assert!(due.is_some(), "reply setup never started TIM14");
            expiry_low += expiring as u64;
            let valid = raw.len() == 9 && raw[0] == 0xfc && raw[8] == 0xfe;
            replies += valid as u64;
            bad_reply += (!valid) as u64;
            if !valid && first_failure.is_none() { first_failure = Some(i); self.soak_state("first_bad_reply"); }
            if let Some((t, idle)) = request_started {
                let end = t + 1_000_000;
                while self.sub.ready() && self.now < end { self.soak_step(self.now + 1_000); }
                let fresh = idle && (injected_ack || !self.sub.ready());
                secondary_acks += fresh as u64;
                if fresh { self.soak_command(); } else { self.sub.request(self.now, true); }
                last_release = self.now;
                // Service the overlapping poll's reply normally, so an old
                // outstanding offer cannot be confused with permanent loss.
                let end = self.now + 2_000_000;
                while self.sub.reply_line() && self.now < end { self.soak_step(self.now + 1_000); }
                if !self.sub.reply_line() {
                    secondary_offers += 1;
                    self.soak_send(false);
                    self.soak_step(self.now + 10_000);
                    for _ in 0..9 { self.soak_step(self.now + 4_000); self.sub.clock(self.now, None); }
                    self.soak_send(true);
                }
            }
            if i == 0 {
                println!("{{\"event\":\"first_reply\",\"raw\":{raw:?}}}");
                self.soak_state("first_collect_end");
            }
            if (i + 1) % 1000 == 0 {
                println!("{{\"event\":\"progress\",\"transactions\":{},\"ns\":{},\"acks\":{acks},\"offers\":{offers}}}", i + 1, self.now);
            }
        }
        self.soak_step(self.now + 20_000_000);
        self.soak_state("soak_end");
        self.state();
        self.observe();
        let m = &self.sub.machine;
        assert_eq!(m.hw.bad_lo, 0);
        assert_eq!(m.hw.pf_requested & 0xc3, 0);
        assert!(m.hw.accesses[..m.hw.accesses_n].iter().all(|a| a.modelled));
        println!("{{\"event\":\"soak_summary\",\"count\":{count},\"period_ns\":{period},\"offer_delay_ns\":{delay},\"duration_ns\":{duration},\"anchor\":{anchor},\"offset_ns\":{offset},\"profile\":{profile},\"acks\":{acks},\"offers\":{offers},\"replies\":{replies},\"secondary_acks\":{secondary_acks},\"secondary_offers\":{secondary_offers},\"no_offer\":{no_offer},\"bad_reply\":{bad_reply},\"expiry_while_low\":{expiry_low},\"nested_samples\":{nested},\"exceptions\":{exceptions:?},\"first_failure\":{},\"min_release_gap_ns\":{min_release_gap},\"max_timer_start_ns\":{max_timer_start},\"instructions\":{},\"skipped\":{}}}",
            first_failure.map_or("null".to_string(), |v| v.to_string()), m.cpu.instructions, m.skipped);
    }
}
