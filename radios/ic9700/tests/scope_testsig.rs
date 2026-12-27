//! The synthetic scope test signal (feature `scope-testsig`): with no RF
//! plugged in, fpga.rs's idle acquisition clock must show the configured
//! carrier and noise floor instead of its stock all-zero row - and with
//! that feature's `Config::SILENT`, the row stays exactly what the
//! feature being off already publishes (behaviour, not source text: see
//! house rules).
#![cfg(feature = "scope-testsig")]
use ic9700::fpga::{BINS, Fpga, scope_testsig::{Config, Tone}};

/// Scope unit 0, receiver 0, a 20 kHz span (`regs[2] = 200`: `span_hz =
/// regs[2] * 100`), at the default speed (29 rows/s). Two `step`s: the
/// first only starts the row's timer (`scope_clock`'s "switching on
/// starts a row; it completes a period later"), the second, a full
/// second on, is well past one ~34 ms period and publishes it.
fn first_row(fpga: &mut Fpga) -> [u8; BINS] {
    let s = &mut fpga.scopes[0];
    s.write(0, 0x20);
    s.write(2, 200);
    fpga.step(0);
    fpga.step(1_000_000_000);
    let mut row = [0u8; BINS];
    assert!(fpga.scopes[0].read_bytes(0, &mut row, false));
    row
}

#[test]
fn default_config_shows_a_carrier_off_centre_above_a_noise_floor() {
    let mut fpga = Fpga::new("3.27");
    fpga.scope_testsig = Config::default();
    let row = first_row(&mut fpga);
    let bin = row.iter().position(|&v| v == Config::default().carrier.level)
        .expect("the default carrier's level must appear in the row");
    assert!(bin > 237, "the default carrier must sit off centre (bin 237), got bin {bin}");
    assert!(row.iter().all(|&v| v > 0), "every bin should be at or above the noise floor");
}

#[test]
fn silent_config_leaves_the_idle_row_exactly_as_the_feature_off_does() {
    let mut fpga = Fpga::new("3.27");
    fpga.scope_testsig = Config::SILENT;
    assert_eq!(first_row(&mut fpga), [0u8; BINS]);
}

#[test]
fn configured_carrier_lands_at_its_offset_and_level_over_the_floor() {
    let mut fpga = Fpga::new("3.27");
    fpga.scope_testsig = Config {
        carrier: Tone { offset_hz: 4_000, level: 222 },
        tones: [Tone::OFF; 2],
        noise_floor: 10,
    };
    let row = first_row(&mut fpga);
    // 20 kHz span over 475 bins: +4 kHz is bin 237 + 4000 * 475 / 20000 = 332.
    assert_eq!(row[332], 222);
    assert!(row.iter().all(|&v| v >= 10), "every bin must be at or above the floor");
    // Only the carrier's own bin should reach its level; floor bins sit
    // low enough that the carrier is still unambiguous on a waterfall.
    assert!(row.iter().filter(|&&v| v >= 200).count() == 1);
}

#[test]
fn extra_tones_appear_alongside_the_carrier() {
    let mut fpga = Fpga::new("3.27");
    fpga.scope_testsig = Config {
        carrier: Tone { offset_hz: -4_000, level: 180 },
        tones: [Tone { offset_hz: 2_000, level: 150 }, Tone::OFF],
        noise_floor: 0,
    };
    let row = first_row(&mut fpga);
    // Carrier at bin 237 - 95 = 142; extra tone at bin 237 + 47.5 -> 47 or 48.
    assert_eq!(row[142], 180);
    assert!(row[284] == 150 || row[285] == 150, "the extra tone must land near bin 284-285, row: {row:?}");
}
