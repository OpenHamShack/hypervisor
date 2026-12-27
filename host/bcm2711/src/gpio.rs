//! GPIO function select and pulls, for the pins hv takes: today only the
//! Wi-Fi chip's SDIO bus (emmc.rs, GPIO 34-39).
//!
//! Function select is at the Zero's offsets (three bits a pin, ten pins a
//! register). Pulls are the one register set the BCM2711 changed: the old
//! GPPUD/GPPUDCLK sequence is gone, and each pin has a two-bit field in
//! GPIO_PUP_PDN_CNTRL_REG0-3 at 0xE4-0xF0, sixteen pins a register,
//! written directly - with 01 pull-up and 10 pull-down, the reverse of
//! GPPUD's encoding (BCM2711 datasheet 5.2; the sibling kernel's bsp/pi400
//! gpio.rs, proven on this board).
//!
//! Only core 3 calls these, so the read-modify-writes take no lock.

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Function {
    Input = 0,
    Output = 1,
    Alt0 = 4,
    Alt1 = 5,
    Alt2 = 6,
    Alt3 = 7,
    Alt4 = 3,
    Alt5 = 2,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Pull {
    None,
    Up,
    Down,
}

const GPFSEL0: usize = 0x00;
const PUP_PDN_CNTRL0: usize = 0xE4;

/// (offset from the GPIO base, mask, bits) for `pin`'s function.
pub const fn function_field(pin: u32, f: Function) -> (usize, u32, u32) {
    let shift = (pin % 10) * 3;
    (GPFSEL0 + (pin as usize / 10) * 4, 7 << shift, (f as u32) << shift)
}

/// (offset from the GPIO base, mask, bits) for `pin`'s pull.
pub const fn pull_field(pin: u32, pull: Pull) -> (usize, u32, u32) {
    let shift = (pin % 16) * 2;
    let bits = match pull {
        Pull::None => 0b00,
        Pull::Up => 0b01,
        Pull::Down => 0b10,
    };
    (PUP_PDN_CNTRL0 + (pin as usize / 16) * 4, 0b11 << shift, bits << shift)
}

#[cfg(target_arch = "aarch64")]
const BASE: usize = crate::PERIPH + 0x20_0000;

#[cfg(target_arch = "aarch64")]
fn update((offset, mask, bits): (usize, u32, u32)) {
    let a = BASE + offset;
    crate::wr(a, crate::rd(a) & !mask | bits);
}

#[cfg(target_arch = "aarch64")]
pub fn set_function(pin: u32, f: Function) {
    update(function_field(pin, f));
}

#[cfg(target_arch = "aarch64")]
pub fn set_pull(pin: u32, pull: Pull) {
    update(pull_field(pin, pull));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_wifi_pins_are_in_fsel3_and_the_third_pull_register() {
        // GPIO 34-39: GPFSEL3 (0x0c) bits 12..29; pulls in REG2 (0xEC).
        assert_eq!(function_field(34, Function::Alt3), (0x0c, 7 << 12, 7 << 12));
        assert_eq!(function_field(39, Function::Alt3), (0x0c, 7 << 27, 7 << 27));
        assert_eq!(pull_field(35, Pull::Up), (0xEC, 0b11 << 6, 0b01 << 6));
        assert_eq!(pull_field(34, Pull::None), (0xEC, 0b11 << 4, 0));
    }

    #[test]
    fn pull_down_is_10_not_gppuds_01() {
        assert_eq!(pull_field(0, Pull::Down).2, 0b10);
        assert_eq!(pull_field(0, Pull::Up).2, 0b01);
    }
}
