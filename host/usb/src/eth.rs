//! What USB Ethernet drivers share: vendor control requests, the MII PHY's
//! link state, the bulk endpoint pair, and a station address for an
//! adapter without a usable one. From the sibling kernel's
//! kernel/src/usb/ethernet.rs (same owner), cut to what the AX88179 uses.

use crate::Error; #[cfg(not(feature = "axge-only"))] use crate::{Bus, Endpoint, time};

/// Register access through the device's control endpoint, as the
/// drivers see it: a trait so their sequences can be tested against a
/// recording fake.
pub trait Usb {
    fn control(&mut self, kind: u8, request: u8, value: u16, index: u16, data: &mut [u8]) -> Result<usize, Error>;
    fn sleep_us(&mut self, us: u64);
}

/// A real device's control endpoint.
#[cfg(not(feature = "axge-only"))] pub struct DeviceControl<'a> {
    pub bus: &'a mut Bus,
    pub ep0: Endpoint,
}

#[cfg(not(feature = "axge-only"))] impl Usb for DeviceControl<'_> {
    fn control(&mut self, kind: u8, request: u8, value: u16, index: u16, data: &mut [u8]) -> Result<usize, Error> {
        self.bus.control(&self.ep0, kind, request, value, index, data)
    }
    fn sleep_us(&mut self, us: u64) {
        time::delay_us(us);
    }
}

/// A vendor IN request that must return exactly `data.len()` bytes.
pub fn read(io: &mut impl Usb, request: u8, value: u16, index: u16, data: &mut [u8]) -> Result<(), Error> {
    if io.control(0xc0, request, value, index, data)? != data.len() {
        return Err(Error::Transaction);
    }
    Ok(())
}

/// A vendor OUT request.
pub fn write(io: &mut impl Usb, request: u8, value: u16, index: u16, data: &mut [u8]) -> Result<(), Error> {
    if io.control(0x40, request, value, index, data)? != data.len() {
        return Err(Error::Transaction);
    }
    Ok(())
}

/// The bulk IN and OUT endpoints (number, max packet) of interface 0,
/// alternate setting 0.
pub fn bulk_endpoints(cfg: &[u8]) -> Option<((u8, u16), (u8, u16))> {
    let (mut input, mut output) = (None, None);
    let mut selected = false;
    for d in crate::descriptors(cfg) {
        match d[1] {
            4 if d.len() >= 9 => selected = d[2] == 0 && d[3] == 0,
            5 if d.len() >= 7 && selected && d[3] & 3 == 2 => {
                let ep = (d[2] & 15, u16::from_le_bytes([d[4], d[5]]) & 0x7ff);
                if ep.0 == 0 || !matches!(ep.1, 8 | 16 | 32 | 64 | 512) {
                    return None;
                }
                if d[2] & 0x80 != 0 {
                    input.get_or_insert(ep);
                } else {
                    output.get_or_insert(ep);
                }
            }
            _ => {}
        }
    }
    Some((input?, output?))
}

/// An address the adapter cannot use: blank, all ones, multicast, or an
/// all-zero OUI.
pub fn needs_derived_mac(mac: &[u8; 6]) -> bool {
    *mac == [0; 6] || *mac == [0xff; 6] || mac[0] & 1 != 0 || (mac[0] == 0 && mac[1] == 0 && mac[2] == 0)
}

fn mix(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x ^= x >> 30;
    x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x ^= x >> 27;
    x = x.wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^= x >> 31;
    x
}

/// A locally administered unicast address from the Pi's serial and the
/// adapter's USB address: the sibling kernel's derivation exactly, so this board
/// keeps the address (and so its existing DHCP lease) it has under
/// the sibling kernel - the test host's board 1's AX88179 adapter has none of its own.
pub fn derive_mac(serial: u64, index: u8) -> [u8; 6] {
    let bytes = mix(serial ^ (index as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)).to_be_bytes();
    let mut mac = [0u8; 6];
    mac[0] = (bytes[0] & 0xFC) | 0x02;
    mac[1..].copy_from_slice(&bytes[1..6]);
    mac
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Link {
    Unknown,
    Down,
    Up { mbps: u16, full: bool, pause: bool },
}

/// The link from the PHY's registers through `read` (BMCR 0, BMSR 1,
/// ANAR 4, ANLPAR 5, and for gigabit 9 and 10).
pub fn phy_link(mut read: impl FnMut(u16) -> Result<u16, Error>, gigabit: bool) -> Result<Link, Error> {
    // BMSR's link bit latches low: read twice for the current state.
    read(1)?;
    let status = read(1)?;
    if status == 0xffff || status & 4 == 0 {
        return Ok(Link::Down);
    }
    let control = read(0)?;
    if control & 0x1000 == 0 {
        // Forced, not negotiated.
        return Ok(Link::Up {
            mbps: if control & 0x40 != 0 {
                1000
            } else if control & 0x2000 != 0 {
                100
            } else {
                10
            },
            full: control & 0x100 != 0,
            pause: false,
        });
    }
    if status & 0x20 == 0 {
        return Ok(Link::Down);
    }
    let local = read(4)?;
    let peer = read(5)?;
    let common = local & peer;
    if gigabit {
        let advertised = read(9)?;
        let partner = read(10)?;
        if advertised & 0x200 != 0 && partner & 0x800 != 0 {
            return Ok(Link::Up { mbps: 1000, full: true, pause: common & 0x400 != 0 });
        }
        if advertised & 0x100 != 0 && partner & 0x400 != 0 {
            return Ok(Link::Up { mbps: 1000, full: false, pause: false });
        }
    }
    for (bit, mbps, full) in [(0x100, 100, true), (0x80, 100, false), (0x40, 10, true), (0x20, 10, false)] {
        if common & bit != 0 {
            return Ok(Link::Up { mbps, full, pause: full && common & 0x400 != 0 });
        }
    }
    Ok(Link::Down)
}

/// BMCR reset, and wait (up to a second) for it to finish.
pub fn reset_phy<T: Usb>(io: &mut T, mut access: impl FnMut(&mut T, u16, Option<u16>) -> Result<u16, Error>) -> Result<(), Error> {
    access(io, 0, Some(0x8000))?;
    for _ in 0..100 {
        io.sleep_us(10_000);
        if access(io, 0, None)? & 0x8000 == 0 {
            return Ok(());
        }
    }
    Err(Error::Timeout)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_derived_address_is_local_unicast_and_stable() {
        let a = derive_mac(0x1234_5678_9abc, 1);
        assert_eq!(a[0] & 3, 2);
        assert_eq!(a, derive_mac(0x1234_5678_9abc, 1));
        assert_ne!(a, derive_mac(0x1234_5678_9abc, 2));
        assert!(!needs_derived_mac(&a));
        assert!(needs_derived_mac(&[0; 6]) && needs_derived_mac(&[1, 2, 3, 4, 5, 6]));
    }

    #[test]
    fn a_negotiated_gigabit_link_and_a_dead_one() {
        let regs = |r: u16| -> Result<u16, Error> {
            Ok(match r {
                0 => 0x1140,
                1 => 0x796d,
                4 => 0x05e1,
                5 => 0xc5e1,
                9 => 0x0200,
                10 => 0x3800,
                _ => 0,
            })
        };
        assert_eq!(phy_link(regs, true), Ok(Link::Up { mbps: 1000, full: true, pause: true }));
        assert_eq!(phy_link(regs, false), Ok(Link::Up { mbps: 100, full: true, pause: true }));
        assert_eq!(phy_link(|r| Ok(if r == 1 { 0x7949 } else { 0 }), true), Ok(Link::Down));
    }

    #[test]
    fn the_bulk_pair_of_interface_zero() {
        let cfg = [
            9, 2, 39, 0, 1, 1, 0, 0xa0, 0x64, //
            9, 4, 0, 0, 3, 0xff, 0xff, 0, 0, //
            7, 5, 0x81, 3, 8, 0, 11, //
            7, 5, 0x82, 2, 0, 2, 0, //
            7, 5, 0x03, 2, 0, 2, 0,
        ];
        assert_eq!(bulk_endpoints(&cfg), Some(((2, 512), (3, 512))));
        assert_eq!(bulk_endpoints(&cfg[..32]), None);
    }
}
