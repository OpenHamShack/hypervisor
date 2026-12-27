//! Synthetic front-panel deadline queries: idle and eight timed holds.
use ic7300::frontpanel::{Config, FrontPanel, OFF_KEYS};
use std::{hint::black_box, time::Instant};
fn main() {
    for holds in [false, true] {
        let mut panel = FrontPanel::new(Config::default());
        if holds { for bit in 0..8 { panel.hold_bit(0, OFF_KEYS, bit, 100 + bit as u32); } }
        let mut times = Vec::new();
        for _ in 0..7 {
            let start = Instant::now();
            for _ in 0..2_000_000 { black_box(black_box(&panel).next_event_ns()); }
            times.push(start.elapsed().as_nanos() as f64 / 2_000_000.0);
        }
        times.sort_by(f64::total_cmp);
        println!("panel holds={holds}: {:.3} ns/query", times[3]);
    }
}
