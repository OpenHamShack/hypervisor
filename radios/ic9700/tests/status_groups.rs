//! Absent producer contracts for the remaining E1.50 status groups.
//! The idle word is invalid/idle, never evidence of a working detector or
//! PLL. It is zero except where a real IC-9700 reads something else at
//! idle (silicon census 3 Dec 2026). Explicit raw fabric result inputs are
//! absent here; channel level and guest requests cannot manufacture them.
use ic9700::fpga::Fpga;

fn unavailable(offsets: &[(u32, u32)]) {
    let mut f = Fpga::new("3.27");
    for level in [-1400, -600, -300, 0] {
        f.set_level(0, level);
        f.set_level(1, -1400 - level);
        // Commands, gate requests and even TX-looking guest writes cannot
        // conjure a decoder, processing result or transmitter measurement.
        for off in [0x400, 0x500, 0x4e0, 0x5e0, 0x4e4, 0x5e4, 0x600, 0x738] {
            f.write(off, u32::MAX);
        }
        f.step(1_000_000_000);
        for &(off, idle) in offsets {
            f.write(off, u32::MAX);
            #[cfg(feature = "fpga-trace")]
            let before = f.accesses.counts[(off / 4) as usize].reads;
            for _ in 0..3 {
                assert_eq!(f.read(off, 4), idle, "unavailable input at {off:x}");
                for lane in 0..4 { assert_eq!(f.read(off + lane, 1), idle >> (lane * 8) & 0xff); }
                for lane in [0, 2] { assert_eq!(f.read(off + lane, 2), idle >> (lane * 8) & 0xffff); }
            }
            #[cfg(feature = "fpga-trace")]
            {
                let index = (off / 4) as usize;
                f.accesses.context(index, false, 0x200fc814, 4, 3);
                assert!(f.accesses.first[index][0].incomplete,
                    "an honest default must remain incomplete in the census");
                assert_eq!(f.accesses.counts[index].reads - before, 21);
            }
        }
        f.rf_off();
        f.configuration_reset();
        for &(off, idle) in offsets { assert_eq!(f.read(off, 4), idle); }
    }
}

#[test]
fn dv_inhibit_has_no_decoded_frame_source() { unavailable(&[(0x740, 0), (0x780, 0)]); }

#[test]
fn paired_display_detectors_have_no_calibrated_source() { unavailable(&[(0x748, 0xffff), (0x788, 0xffff)]); }

#[test]
fn processing_results_do_not_acknowledge_an_unimplemented_engine() { unavailable(&[(0x750, 0), (0x790, 0)]); }

#[test]
fn tuning_corrections_are_invalid_rather_than_valid_zero_error() {
    // MAIN's idle 0x200 keeps both valid bits (15, 31) clear.
    unavailable(&[(0x754, 0x200), (0x794, 0)]);
}

#[test]
fn soft_cpu_word_reads_silicon_idle() { unavailable(&[(0x008, 0x5501)]); }

#[test]
fn reference_measurement_without_a_source_stays_unavailable() { unavailable(&[(0x7e0, 0x8000)]); }

#[test]
fn transmit_flags_and_measurements_stay_idle() { unavailable(&[(0x7c0, 0), (0x7c4, 0)]); }
