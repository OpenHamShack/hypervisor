//! Opaque, known-image passive-serial configuration receiver. This does not
//! interpret a Cyclone bitstream or emulate its configured logic. nCONFIG,
//! nSTATUS and CONF_DONE roles: Cyclone IV handbook, volume 1, chapter 8.
use crate::execute::BusError;

/// GPIO numbers are bank * 16 + pin. Board wiring belongs to the caller.
#[derive(Clone, Copy)]
pub struct ConfigurationPins {
    pub nconfig: u8,
    pub nstatus: u8,
    pub done: u8,
}
pub(crate) struct Configuration<'a> {
    pub pins: ConfigurationPins,
    expected: &'a [u8],
    received: usize,
    high: bool,
    armed: bool,
    failed: bool,
}
impl<'a> Configuration<'a> {
    // Caller supplies a valid image in the flash wire byte order, without its
    // container/version metadata. Equality is the only payload operation.
    pub fn new(pins: ConfigurationPins, expected: &'a [u8]) -> Result<Self, BusError> {
        if expected.is_empty()
            || [pins.nconfig, pins.nstatus, pins.done]
                .iter()
                .any(|p| *p >= 144)
            || pins.nconfig == pins.nstatus
            || pins.nconfig == pins.done
            || pins.nstatus == pins.done
        {
            return Err(BusError::Device(0x01e26000));
        }
        Ok(Self {
            pins,
            expected,
            received: 0,
            high: true,
            armed: false,
            failed: false,
        })
    }
    pub fn nconfig(&mut self, high: bool) {
        if !high {
            self.received = 0;
            self.failed = false;
            self.armed = true;
        }
        self.high = high;
    }
    pub fn byte(&mut self, byte: u8) {
        if !self.high || !self.armed || self.failed || self.done() {
            return;
        }
        if self.expected[self.received] == byte {
            self.received += 1;
        } else {
            self.failed = true;
        }
    }
    pub fn status(&self) -> bool {
        self.high && !self.failed
    }
    pub fn done(&self) -> bool {
        self.status() && self.received == self.expected.len()
    }
}
