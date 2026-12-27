//! Receive ADC inputs through the actual MMIO map and host fpctl parser.
use hv_core::mmio::{Ctx};
use ic9700::board::Board;
use parts::fpctl::Fpctl;

#[test]
fn rx_meters_default_and_host_configuration() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    let ctx = Ctx { now_ns: 0 };
    let mut mem = hv_core::mmio::testkit::Ram::new(0x20000000, 0x1000);
    let read = |b: &mut Board, mem: &mut hv_core::mmio::testkit::Ram, at| b.read(&ctx, at, 2, mem).unwrap().0;
    assert_eq!(read(&mut b, &mut mem, 0xe8005802) >> 6, 743);
    assert_eq!(read(&mut b, &mut mem, 0xe8005804) >> 4, 0);
    let mut ctl = Fpctl::receive_only();
    let mut replies = std::vec::Vec::new();
    for cmd in ["rx-adc 700 3\n", "rx-adc 1024 1\n", "rx-adc 1 -1\n"] {
        ctl.input(0, &mut b.panel(), cmd.as_bytes(), &mut |r| replies.push(r.to_owned()));
    }
    assert!(replies[0].starts_with("ok"));
    assert!(replies[1..].iter().all(|r| r.starts_with("err")));
    assert_eq!(read(&mut b, &mut mem, 0xe8005802) >> 6, 700);
    assert_eq!(read(&mut b, &mut mem, 0xe8005804) >> 4, 12);
    b.write(&ctx, 0xe8005860, 2, 0x20bf, &mut mem).unwrap();
    b.run_due(&Ctx { now_ns: 1_000_000_000 }, &mut mem);
    assert_eq!(read(&mut b, &mut mem, 0xe8005802) >> 6, 700);
}
