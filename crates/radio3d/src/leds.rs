//! Firmware panel outputs shared by the model, protocol and displays.
use core::fmt;

pub const POWER: u8 = 1;
pub const RX: u8 = 2;
pub const TX: u8 = 4;
pub const CHANNELS: u8 = POWER | RX | TX;

/// Version 1: POWER, green RX and red TX. Unknown is distinct from off.
/// This is an output snapshot, never a transmit control.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Leds {
    pub on: u8,
    pub known: u8,
}

impl Leds {
    pub const UNKNOWN: Self = Self { on: 0, known: 0 };
    pub const fn ic7300(control: u8) -> Self {
        Self { on: control & CHANNELS, known: CHANNELS }
    }
    pub const fn word(self) -> u16 {
        (self.on & self.known & CHANNELS) as u16 | ((self.known & CHANNELS) as u16) << 8
    }
    pub const fn from_word(word: u16) -> Self {
        let known = (word >> 8) as u8 & CHANNELS;
        Self { on: word as u8 & known, known }
    }
    /// UI colour, 0xAARRGGBB. Preserve both RX/TX channels for service tests.
    pub const fn colour(self, channels: u8) -> u32 {
        if self.known & channels != channels { return 0xff60_6468; }
        let on = self.on & channels;
        if on & TX != 0 {
            if on & RX != 0 { 0xffff_c020 } else { 0xffff_3020 }
        } else if on & (POWER | RX) != 0 { 0xff30_e060 }
        else { 0xff18_201c }
    }
}

impl fmt::Display for Leds {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = Self::from_word(self.word());
        write!(f, "panel-v=1 leds={:02x} leds-known={:02x}", s.on, s.known)
    }
}
