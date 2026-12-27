//! Synthetic producer fields, shared by the model and real Nios backend.
use ic9700::{fpga::Fpga, receiver_words};

#[test]
fn narrow_width_format_uses_the_processing_case_and_six_bit_selector() {
    let mut f = Fpga::new("327");
    let mut tag = 0;
    for rx in 0..2 {
        for case in 0..=5 {
            for (q, width) in [(0, None), (5, Some(250)), (10, Some(500)),
                               (63, Some(3150)), (64, None)] {
                // Bit 29 and the signed shift do not alter this width.
                let sideband = if case & 1 == 1 { 1 << 29 } else { 0 };
                let pb = 0x80000000 | sideband | (q << 16) | ((-27i32 as u32) & 8191);
                f.write(0x440 + rx * 0x100, pb);
                f.write(0x444 + rx * 0x100, case << 8);
                tag = (tag + 1) & 15;
                f.write(0x73c, tag);
                assert_eq!(receiver_words::if_width(&f, rx as usize), width, "rx={rx} case={case} q={q}");
                #[cfg(feature = "fpga-real")]
                assert!(f.real.healthy());
            }
        }
        // AM has no qualified narrow-width producer branch.
        f.write(0x444 + rx * 0x100, 10 << 8);
        f.write(0x440 + rx * 0x100, 0x800a0000);
        tag = (tag + 1) & 15;
        f.write(0x73c, tag);
        assert_eq!(receiver_words::if_width(&f, rx as usize), None);
    }
}
