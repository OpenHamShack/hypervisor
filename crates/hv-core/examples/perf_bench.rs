//! Synthetic host measurements only: no firmware, hardware or MMIO effects.
use hv_core::guestclock::{GuestClock, HostEpoch};
use std::{hint::black_box, time::Instant};

fn measure(mut run: impl FnMut(u64) -> u64) -> f64 {
    const N: u64 = 2_000_000;
    let mut samples = Vec::new();
    for _ in 0..7 {
        let start = Instant::now();
        let mut sum = 0u64;
        for i in 0..N {
            sum = sum.wrapping_add(run(black_box(i)));
        }
        black_box(sum);
        samples.push(start.elapsed().as_nanos() as f64 / N as f64);
    }
    samples.sort_by(f64::total_cmp);
    samples[3]
}

#[inline(never)]
fn original_epoch(epoch: HostEpoch, tick: u64) -> u64 {
    // The original HostEpoch::ns constructed a new GuestClock per read.
    let mut clock = GuestClock::new(epoch.freq(), 0);
    clock.t_entry = epoch.ticks();
    clock.ns(tick)
}
#[inline(never)]
fn cached_epoch(epoch: HostEpoch, tick: u64) -> u64 {
    epoch.ns(tick)
}

type Table = [(&'static str, u64, u64); 24];
#[inline(never)]
fn original_account(table: &mut Table, name: &'static str) {
    if let Some(e) = table
        .iter_mut()
        .find(|e| e.1 == 0 || core::ptr::eq(e.0, name))
    {
        *e = (name, e.1 + 1, e.2 + 1);
    }
}
#[inline(never)]
fn cached_account(table: &mut Table, last: &mut [usize; 2], name: &'static str) {
    hv_core::stats::account_device(table, last, name, 1);
}

fn main() {
    for hz in [19_200_000, 54_000_000] {
        let epoch = HostEpoch::new(1000, hz);
        let before = measure(|i| original_epoch(black_box(epoch), i + 1000));
        let after = measure(|i| cached_epoch(black_box(epoch), i + 1000));
        println!(
            "epoch {hz} Hz: before {before:.3} ns/read, after {after:.3} ns/read, speedup {:.2}x",
            before / after
        );
    }
    let mut table: Table = std::array::from_fn(|i| {
        let name: &'static str = Box::leak(format!("dev{i}").into_boxed_str());
        (name, 1, 0)
    });
    let names = [table[0].0, table[23].0];
    for alternating in [false, true] {
        let before = measure(|i| {
            original_account(
                black_box(&mut table),
                black_box(names[if alternating { i as usize & 1 } else { 1 }]),
            );
            0
        });
        let mut last = [0; 2];
        let after = measure(|i| {
            cached_account(
                black_box(&mut table),
                black_box(&mut last),
                black_box(names[if alternating { i as usize & 1 } else { 1 }]),
            );
            0
        });
        println!(
            "account alternating={alternating}: before {before:.3} ns/access, after {after:.3} ns/access, speedup {:.2}x",
            before / after
        );
    }
}
