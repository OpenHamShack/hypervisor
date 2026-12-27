//! DSP notification protocol; see notes/ic9700-fpga-regs.md.
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::board::{Board, CS2_BASE};
use rza1::spi::SpiTarget;

#[test]
fn dsp_request_releases_after_four_receive_clocks() {
    let mut b = Board::new(&[], 0, &[]);
    b.parts.dsp = ic9700::dvdsp::DvDsp::new("9.87");
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    let request =
        |b: &mut Board, ram: &mut Ram| b.read(&ctx, CS2_BASE + 0xa, 1, ram).unwrap().0 & 2 != 0;
    assert!(request(&mut b, &mut ram));
    let length = b.parts.dsp.transfer(0, 0xff) as usize;
    assert!(length > 4);
    for _ in 1..4 {
        assert!(request(&mut b, &mut ram));
        b.parts.dsp.transfer(0, 0xff);
    }
    assert!(
        !request(&mut b, &mut ram),
        "the DSP drops its request before its frame ends"
    );
    // Dropping request must not discard the remaining frame.
    let tail: Vec<_> = (4..=length)
        .map(|_| b.parts.dsp.transfer(0, 0xff))
        .collect();
    assert!(tail.windows(4).any(|bytes| bytes == b"9.87"));
    assert_eq!(tail.last(), Some(&0xff));
    assert_eq!(b.parts.dsp.transfer(0, 0xff), 0xff);
    assert!(!request(&mut b, &mut ram));
    // A new status request must raise the line again.
    for byte in [3, 0, 1, 0xff] {
        b.parts.dsp.transfer(0, byte);
    }
    assert!(request(&mut b, &mut ram));
}
