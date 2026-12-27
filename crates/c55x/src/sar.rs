//! C5517 SAR ADC, TI SPRUH16B 12.2 and 12.3. No assumed board voltages.
//! One supplied SYSCLK tick per functional CPU packet in the boot harness.
use crate::exec::BusError;

/// An external analog observation is needed for this conversion. Control
/// fields describe its reference/attenuation and pin routing, not a sample.
/// Deliberately no Debug implementation for peripheral configuration values.
#[derive(Clone, Copy)]
pub struct Conversion {
    pub channel: u8,
    pub pin_control: u16,
    pub gpo_control: u16,
}

pub struct Sar {
    control: u16,
    data: u16,
    divider: u16,
    pins: u16,
    gpo: u16,
    active: Option<Conversion>,
    sample: Option<u16>,
    elapsed: u32,
    delivered: bool,
    interrupt: bool,
}
impl Default for Sar {
    fn default() -> Self {
        Self {
            control: 0,
            data: 0x7000,
            divider: 0x7fff,
            pins: 0,
            gpo: 0,
            active: None,
            sample: None,
            elapsed: 0,
            delivered: false,
            interrupt: false,
        }
    }
}
impl Sar {
    /// Exactly one request per conversion. Sampling is external and must not
    /// be inferred from SARDATA's reset value. Completion still waits for the
    /// divider and the 32 SAR-clock conversion interval.
    pub fn take_conversion(&mut self) -> Option<Conversion> {
        if self.delivered {
            return None;
        }
        let request = self.active?;
        self.delivered = true;
        Some(request)
    }
    /// Supply the 10-bit code measured using the request's configuration.
    pub fn complete(&mut self, code: u16) -> Result<(), BusError> {
        if code > 0x3ff {
            return Err(BusError::Unsupported);
        }
        if self.active.is_none() || !self.delivered || self.sample.is_some() {
            return Err(BusError::NotReady);
        }
        self.sample = Some(code);
        self.finish();
        Ok(())
    }
    pub(crate) fn interrupt(&self) -> bool {
        self.interrupt
    }
    fn finish(&mut self) {
        if self.elapsed < (u32::from(self.divider) + 1) * 32 {
            return;
        }
        if let (Some(request), Some(code)) = (self.active, self.sample) {
            self.data = (u16::from(request.channel) << 12) | code;
            self.control &= !0x8000;
            self.active = None;
            self.sample = None;
            self.interrupt = true;
        }
    }
    pub(crate) fn tick(&mut self, clocks: u32) {
        self.interrupt = false;
        if self.active.is_none() {
            return;
        }
        self.elapsed = self.elapsed.saturating_add(clocks);
        if self.elapsed >= (u32::from(self.divider) + 1) * 3 {
            self.data |= 0x8000;
        }
        self.finish();
    }
    pub(crate) fn read(&mut self, port: u16) -> Result<u16, BusError> {
        Ok(match port {
            0x7012 => self.control,
            0x7014 => {
                if self.active.is_some()
                    && self.elapsed >= (u32::from(self.divider) + 1) * 32
                    && self.sample.is_none()
                {
                    return Err(BusError::NotReady);
                }
                if self.pins & 0x4000 != 0 {
                    self.data & 0x3ff
                } else {
                    self.data
                }
            }
            0x7016 => self.divider,
            0x7018 => self.pins,
            0x701a => self.gpo,
            _ => return Err(BusError::Unmapped),
        })
    }
    pub(crate) fn write(&mut self, port: u16, value: u16) -> Result<(), BusError> {
        match port {
            0x7012 => {
                if self.active.is_some() {
                    return Err(BusError::NotReady);
                }
                if value & 0x8000 != 0 {
                    // Main uses powered, single-channel, single-shot mode.
                    if value & 0x0c00 != 0x0400 || (value >> 12) & 7 >= 6 {
                        return Err(BusError::Unsupported);
                    }
                    if self.pins & 0x3000 != 0x3000 {
                        return Err(BusError::NotReady);
                    }
                    self.active = Some(Conversion {
                        channel: ((value >> 12) & 7) as u8,
                        pin_control: self.pins,
                        gpo_control: self.gpo,
                    });
                    self.elapsed = 0;
                    self.delivered = false;
                    self.sample = None;
                    self.interrupt = false;
                }
                self.control = value & 0xfc00;
            }
            0x7014 => return Err(BusError::ReadOnly),
            0x7016 | 0x7018 | 0x701a => {
                if self.active.is_some() {
                    return Err(BusError::NotReady);
                }
                match port {
                    0x7016 => self.divider = value & 0x7fff,
                    0x7018 => self.pins = value & 0x771b,
                    _ => {
                        if value & 0x300 != 0 {
                            return Err(BusError::Unsupported); // Touchscreen/pen IRQ.
                        }
                        self.gpo = value & 0xff;
                    }
                }
            }
            _ => return Err(BusError::Unmapped),
        }
        Ok(())
    }
}
