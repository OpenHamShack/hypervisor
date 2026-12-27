//! Host-only timer model: an idle IC-7300 Board::run_due at 4000 exits/s.
//! Measures added work, not firmware speed or A53/A72 interrupt cost.
#[cfg(feature = "fwtrace")]
fn main() {
    use hv_core::{
        fwtrace::{Command, Trace},
        mmio::{Ctx, GuestMem},
    };
    use std::{hint::black_box, time::Instant};
    struct Mem;
    impl GuestMem for Mem {
        fn read(&mut self, _: u32, out: &mut [u8]) -> Result<(), ()> {
            out.fill(0);
            Ok(())
        }
        fn write(&mut self, _: u32, _: &[u8]) -> Result<(), ()> {
            Ok(())
        }
    }
    const ITER: u64 = 200_000;
    #[inline(never)]
    fn trial(mode: u8) -> f64 {
        let mut board = Box::new(ic7300::board::Board::new(&[], 0, &[]));
        let trace = Box::new(Trace::<4096>::new());
        trace.enable(1_000_000_000);
        if mode == 2 {
            trace.request(Command::Start).unwrap();
            trace.service(0);
            trace.release();
        }
        let start = Instant::now();
        for i in 0..ITER {
            let t = black_box(i * 250_000);
            if mode != 0 {
                black_box(&trace).service(t);
                black_box(&trace).sample(t, black_box(0x2005_2e30), 0x13);
            }
            board.run_due(&Ctx { now_ns: t }, &mut Mem);
            black_box(board.next_event_ns());
            black_box(board.irq_line());
        }
        let ns = start.elapsed().as_nanos() as f64 / ITER as f64;
        black_box(board);
        black_box(trace);
        ns
    }
    let mut values: [Vec<f64>; 3] = Default::default();
    for round in 0..9 {
        for j in 0..3 {
            let mode = (j + round) % 3;
            values[mode].push(trial(mode as u8));
        }
    }
    let median: Vec<_> = values
        .iter_mut()
        .map(|v| {
            v.sort_by(f64::total_cmp);
            v[v.len() / 2]
        })
        .collect();
    println!(
        "idle IC-7300 timer model, 200000 exits/trial, 9 rotated trials, 4000 exits/s, max 1000 samples/s"
    );
    for (i, name) in ["no hook", "feature stopped", "feature recording"]
        .iter()
        .enumerate()
    {
        println!(
            "{name}: {:.2} ns/exit; delta {:.2} ns/exit ({:+.2}% model time); {:.5}% of one host core at 4000 exits/s",
            median[i],
            median[i] - median[0],
            100.0 * (median[i] / median[0] - 1.0),
            (median[i] - median[0]) * 4000.0 / 1e7
        );
    }
    println!(
        "trace storage: {} bytes",
        std::mem::size_of::<Trace<4096>>()
    );
}
#[cfg(not(feature = "fwtrace"))]
fn main() {
    eprintln!("requires --features fwtrace");
}
