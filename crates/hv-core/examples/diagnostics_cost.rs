//! Host model only; no inference about native guest latency.
#[cfg(feature = "pidebug")]
fn main() {
    use hv_core::diagnostics::{Published, Record, Ring, Snapshot};
    use std::{hint::black_box, time::Instant};
    let ring = Ring::<2048>::new();
    let snapshot = Published::new();
    let mut results = Vec::new();
    let n = 500_000;
    for mode in 0..3 {
        let start = Instant::now();
        for i in 0..n {
            let t = black_box(i);
            match mode {
                0 => {
                    black_box(t);
                }
                1 => {
                    black_box(&ring).push(Record {
                        ticks: t,
                        pc: 0x200abaa0,
                        guest: 1,
                        core: 2,
                        ..Record::default()
                    });
                }
                _ => {
                    black_box(&snapshot).store(Snapshot {
                        ticks: t,
                        ..Snapshot::default()
                    });
                }
            }
        }
        results.push(start.elapsed().as_nanos() as f64 / n as f64);
    }
    println!(
        "host ns/iteration: baseline={:.2} event-record={:.2} snapshot={:.2}",
        results[0], results[1], results[2]
    );
    println!(
        "bytes: pc-ring-8192={} event-ring-2048={} published={}",
        core::mem::size_of::<Ring<8192>>(),
        core::mem::size_of::<Ring<2048>>(),
        core::mem::size_of::<Published>()
    );
}
#[cfg(not(feature = "pidebug"))]
fn main() {
    panic!("enable pidebug");
}
