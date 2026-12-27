//! AIS ROM PLL interpretation, TI SPRABB1C D.1/D.6 and table 3;
//! SPRUH91D 7.4.5/7.4.10. No firmware clock words are compiled in.
#![allow(dead_code)]
#[derive(Clone, Debug)]
pub struct RomFunction {
    pub index: u16,
    pub args: Vec<u32>,
}

pub fn core_hz(functions: &[RomFunction], oscillator_hz: u32) -> Result<u32, String> {
    if oscillator_hz == 0 {
        return Err("oscillator frequency must be positive".into());
    }
    let mut pll = None;
    for f in functions {
        if matches!(f.index, 0 | 5) {
            let expected = if f.index == 0 { 2 } else { 3 };
            if f.args.len() != expected {
                return Err("invalid AIS ROM PLL argument count".into());
            }
            let config = f.args[0];
            let multiplier = (config >> 24) + 1;
            let postdiv = ((config >> 16) & 255) + 1;
            if multiplier > 32 || postdiv > 32 || f.args[1] >> 24 > 1 {
                return Err("invalid AIS ROM PLL fields".into());
            }
            // ROM initializes PREDIV and PLLDIV1/6 to divide-by-one.
            // Report only integral Hz; retain caller responsibility for OSCIN.
            let numerator = oscillator_hz as u64 * multiplier as u64;
            if !numerator.is_multiple_of(postdiv as u64) {
                return Err("nonintegral AIS core frequency".into());
            }
            pll = Some(
                u32::try_from(numerator / postdiv as u64)
                    .map_err(|_| "AIS core frequency overflow")?,
            );
        }
    }
    pll.ok_or_else(|| "AIS has no supported ROM PLL configuration".into())
}

/// Runtime PLL state, initially set by the ROM arguments. Observes guest writes;
/// it neither patches instructions nor assumes application PLL settings.
#[derive(Clone, Debug)]
pub struct Clock {
    oscillator: u32,
    multiplier: u32,
    prediv: u32,
    postdiv: u32,
    sysdiv: u32,
    enabled: bool,
}
impl Clock {
    pub fn from_rom(functions: &[RomFunction], oscillator: u32) -> Result<Self, String> {
        core_hz(functions, oscillator)?;
        let f = functions
            .iter()
            .rev()
            .find(|f| matches!(f.index, 0 | 5))
            .unwrap();
        Ok(Self {
            oscillator,
            multiplier: (f.args[0] >> 24) + 1,
            prediv: 1,
            postdiv: ((f.args[0] >> 16) & 255) + 1,
            sysdiv: 1,
            enabled: true,
        })
    }
    pub fn observe(&mut self, address: u32, value: u32) {
        fn divisor(value: u32) -> u32 {
            if value & 0x8000 != 0 {
                (value & 31) + 1
            } else {
                1
            }
        }
        match address {
            0x01c11100 => self.enabled = value & 1 != 0,
            0x01c11110 => self.multiplier = (value & 31) + 1,
            0x01c11114 => self.prediv = divisor(value),
            0x01c11118 => self.sysdiv = divisor(value),
            0x01c11128 => self.postdiv = divisor(value),
            _ => {}
        }
    }
    pub fn frequency(&self) -> Result<u32, String> {
        let (numerator, denominator) = if self.enabled {
            (
                self.oscillator as u64 * self.multiplier as u64,
                (self.prediv * self.postdiv * self.sysdiv) as u64,
            )
        } else {
            (self.oscillator as u64, self.sysdiv as u64)
        };
        if numerator % denominator != 0 {
            return Err("nonintegral runtime core frequency".into());
        }
        u32::try_from(numerator / denominator).map_err(|_| "runtime core frequency overflow".into())
    }
}
