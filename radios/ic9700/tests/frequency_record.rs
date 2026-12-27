//! I: executable regression of hv's receive-record abstraction. This is
//! explicitly NOT a simulation of the unavailable decoded FPGA logic cone.
#![cfg(feature = "subcpu-real")]
use ic9700::{armv6m::Bus, fpga::Fpga, stm32f030::Hardware};

const TDR: u32 = 0x4001_3828;
const GPIO_SET: u32 = 0x4800_0018;
const GPIO_CLEAR: u32 = 0x4800_0028;

fn strobe(hw: &mut Hardware) {
    hw.write(GPIO_CLEAR, 4, 1 << 10);
    hw.write(GPIO_SET, 4, 1 << 10);
}

#[test]
fn receive_record_requires_strobe_and_bad_lengths_preserve_previous_lo() {
    let mut hw = Hardware::new(&[]);
    let mut fpga = Fpga::new("327");
    let hz = 145_000_000u32;
    let mut record = [0; 5];
    record[1..].copy_from_slice(&hz.to_be_bytes());
    for (i, byte) in record.into_iter().enumerate() {
        hw.write(TDR, 4, byte as u32);
        hw.advance((i as u64 + 1) * 160);
        assert_eq!(hw.lo_hz, [None, None]);
    }
    strobe(&mut hw);
    fpga.set_rf_tuned(hw.lo_hz);
    assert_eq!(fpga.read(0x720, 4), hz);
    assert_eq!(fpga.read(0x724, 4), 0);
    assert_eq!(hw.lo_records, 1);
    hw.write(GPIO_SET, 4, 1 << 10);
    assert_eq!(hw.lo_records, 1, "a held strobe is not a second rising edge");
    for length in [0, 3, 6] {
        for _ in 0..length { hw.write(TDR, 4, 0); }
        strobe(&mut hw);
        assert_eq!(hw.lo_hz, [Some(hz as u64), None]);
    }
    assert_eq!(hw.bad_lo, 2, "empty strobes are ignored by this model");
    // Recovery is at a clean strobe boundary in this abstraction.
    for byte in [0x40, 0x19, 0xed, 0x92, 0xc0] { hw.write(TDR, 4, byte); }
    strobe(&mut hw);
    assert_eq!(hw.lo_hz, [Some(hz as u64), Some(435_000_000)]);
    assert_eq!(hw.pf0_high, 0);
    // Fresh peripheral state discards a partial record. Actual FPGA reset
    // retention is not established by resetting this STM32 abstraction.
    hw.write(TDR, 4, 0x40);
    hw = Hardware::new(&[]);
    strobe(&mut hw);
    assert_eq!(hw.lo_hz, [None, None]);
    assert_eq!(hw.lo_records, 0);
}
