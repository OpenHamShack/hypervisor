//! Inferred IC-9700 board inputs, separate from the C5517 interpreter.
//!
//! Service manual, MAIN UNIT (3/13), p. 10-3: GPAIN0..3 are DV_MAT1..4,
//! with 100 kOhm pull-downs R509/R506/R507/R508 and test pads
//! CP505/CP502/CP503/CP504. No external drive is shown. Nominal DC is 0 V.
use crate::{exec::BusError, peripherals::C5517, sar::Conversion};

/// IC301 CS2 +0: high permits DSP sleep; low wakes GPIO16 / INT0.
/// Firmware and board evidence: notes/c55x-idle3.md.
pub const DSP_PD: u8 = 1 << 3;
pub const DSP_NRESET: u8 = 1 << 5;

/// Board assumptions (I), not measured samples. Public fields allow straps,
/// test-pad drive and reference voltage to be overridden by the caller.
pub struct Ic9700 {
    /// DV_MAT1..4 pin voltages, in microvolts. SAR channels are 2..5.
    pub dv_mat_microvolts: [u32; 4],
    /// VDDA_ANA, nominal ANA_LDO output (TI SPRS727C, section 5.2).
    pub sar_reference_microvolts: u32,
}

impl Default for Ic9700 {
    fn default() -> Self {
        Self {
            dv_mat_microvolts: [0; 4],
            sar_reference_microvolts: 1_300_000,
        }
    }
}

impl Ic9700 {
    /// IC301 PL3C -> IC502 GPIO16/N9 and INT0/C6. Reset is a separate
    /// CPU input, handled by the owner of the CPU, never by a GPIO write.
    pub fn dsp_control<const N: usize>(bus: &mut C5517<N>, control: u8) {
        let high = control & DSP_PD != 0;
        bus.gpio_pin_input(16, high).expect("GPIO16 exists");
        bus.int0_input(high);
    }

    /// TI SPRUH16B chapter 12: direct GPAIN0..3, VDDA reference, no GPO
    /// drive, no half-scale or internal measurement routing. Other routes
    /// remain unsupported. Quantize an ideal 10-bit unipolar ADC, saturating
    /// at full scale. The pulled-low defaults produce code 0 for all four.
    pub fn sar_sample(&self, request: Conversion) -> Result<u16, BusError> {
        if !(2..=5).contains(&request.channel)
            || request.pin_control & !0x4000 != 0x3100
            || request.gpo_control != 0
            || self.sar_reference_microvolts == 0
        {
            return Err(BusError::Unsupported);
        }
        let pin = self.dv_mat_microvolts[usize::from(request.channel - 2)];
        Ok(((u64::from(pin) * 1024 / u64::from(self.sar_reference_microvolts)).min(1023)) as u16)
    }
}
