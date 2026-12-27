//! Firmware-free stdin adapter to the production SCIF3 peer
//! (`ic9700::subcpu::SubCpu`) for tools/subcpu_scenario.py, which schedules
//! main's pins and byte clocks. One line in, one JSON state line out:
//!   <guest ns> observe | request 0|1 | byte HH | clocks N | send 0|1 | reset
//! `request` is P5_5, `send` P5_3 between requests, `byte` a byte main
//! transmits, `clocks` main's receive-only byte clocks (a reply, or stale
//! bytes when nothing is offered). No MMIO, firmware or device I/O.
use ic9700::subcpu::{Assumptions, OutOfBand, REPLY_MAX, SubCpu};
use std::io::{self, BufRead, Write};

fn main() {
    let mut a = Assumptions::default();
    for arg in std::env::args().skip(1) {
        let (key, value) = arg.split_once('=').expect("key=value");
        match key {
            "loop_ns" => a.loop_ns = value.parse().expect("loop_ns"),
            "out_of_band" => a.out_of_band = match value {
                "allow" => OutOfBand::Allow, "ignore" => OutOfBand::Ignore,
                "latch" => OutOfBand::Latch, _ => panic!("out_of_band"),
            },
            "main_ranges_hz" => {
                let ranges: Vec<_> = value.split(',').map(|r| {
                    let (lo, hi) = r.split_once(':').expect("lo:hi");
                    (lo.parse::<u64>().unwrap(), hi.parse::<u64>().unwrap())
                }).collect();
                a.main_ranges_hz = ranges.try_into().expect("three ranges");
                assert!(a.main_ranges_hz.iter().all(|&(lo, hi)| lo <= hi));
            }
            _ => panic!("unknown assumption: {key}"),
        }
    }
    assert!(a.loop_ns > 0, "loop_ns must be positive");
    let new = || SubCpu::with_assumptions(ic9700::board::SUBCPU_REGION, ic9700::board::SUBCPU_VERSION, a);
    let mut peer = new();
    let mut now = 0;
    for line in io::stdin().lock().lines() {
        let line = line.unwrap();
        let mut words = line.split_whitespace();
        let at: u64 = words.next().unwrap().parse().unwrap();
        assert!(at >= now, "guest time must be monotonic");
        // Device deadlines due by now run before the guest's operation.
        while let Some(due) = peer.next_event_ns().filter(|&due| due <= at) {
            peer.step(due);
        }
        now = at;
        let mut wire = [0; REPLY_MAX];
        let mut n = 0;
        let level = |w: Option<&str>| match w { Some("0") => false, Some("1") => true, _ => panic!("0 or 1") };
        match words.next().unwrap() {
            "observe" => {}
            "request" => peer.request(now, level(words.next())),
            "byte" => peer.cpu_byte(u8::from_str_radix(words.next().unwrap(), 16).unwrap()),
            "clocks" => peer.receive_clocks(words.next().unwrap().parse().unwrap()),
            "send" => n = peer.send_now(now, level(words.next()), &mut wire),
            "reset" => peer = new(),
            _ => panic!("unknown operation"),
        }
        assert!(words.next().is_none(), "trailing input");
        // A regression tool must itself fail closed on effective TX state.
        for block in [peer.control, *peer.applied_control()] {
            assert_eq!((block[5], block[6] & 1, block[12] & 15), (0, 0, 0));
        }
        let hex = |b: &[u8]| b.iter().map(|v| format!("{v:02x}")).collect::<String>();
        println!("{{\"ready\":{},\"reply_line\":{},\"locked\":{},\"frames\":{},\"dropped\":{},\"out_of_band\":{},\"replies\":{},\"faults\":{},\"control\":\"{}\",\"applied\":\"{}\",\"wire\":\"{}\"}}",
            peer.ready(), peer.reply_line(), peer.locked(), peer.frames, peer.dropped,
            peer.out_of_band, peer.replies, peer.faults, hex(&peer.control),
            hex(peer.applied_control()), hex(&wire[..n]));
        io::stdout().flush().unwrap();
    }
}
