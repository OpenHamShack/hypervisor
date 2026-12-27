//! First MAIN stage-2 access witnesses. Emulator-only, no values or bytes.
//! This includes GIC/GPIO short paths; DMA and direct-mapped RAM are excluded.

#[cfg(not(test))]
use super::uart;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
struct Key { address: u32, width: u8, write: bool }

struct Census<const N: usize> { keys: [Option<Key>; N], lost: u64 }
impl<const N: usize> Census<N> {
    const fn new() -> Self { Self { keys: [None; N], lost: 0 } }
    fn insert(&mut self, key: Key) -> bool {
        let start = (key.address.wrapping_mul(0x9e37_79b1) ^
            ((key.width as u32) << 8) ^ key.write as u32) as usize % N;
        for step in 0..N.min(64) {
            let slot = &mut self.keys[(start + step) % N];
            if *slot == Some(key) { return false; }
            if slot.is_none() { *slot = Some(key); return true; }
        }
        self.lost += 1;
        false
    }
}

#[cfg(not(test))]
pub fn observe(address: u32, width: u8, write: bool, pc: u32) {
    if !(0x20005000..0x2040a334).contains(&pc) { return; }
    // Standalone sat-test owns one VM and one UART writer.
    static mut SEEN: Census<32768> = Census::new();
    let seen = unsafe { &mut *(&raw mut SEEN) };
    let lost = seen.lost;
    if seen.insert(Key { address, width, write }) {
        println!("census: {} {address:08x} {width} {pc:08x}",
            if write { "W" } else { "R" });
    }
    if lost != seen.lost && seen.lost.is_power_of_two() {
        println!("census: lost {}", seen.lost);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn distinguishes_direction_width_and_zero_address() {
        let mut c = Census::<16>::new();
        for key in [Key::default(), Key { write: true, ..Key::default() },
            Key { width: 4, ..Key::default() }] {
            assert!(c.insert(key));
            assert!(!c.insert(key));
        }
        assert_eq!(c.lost, 0);
    }
    #[test]
    fn saturation_reports_loss_and_preserves_existing_keys() {
        let mut c = Census::<2>::new();
        assert!(c.insert(Key::default()));
        assert!(c.insert(Key { address: 2, ..Key::default() }));
        assert!(!c.insert(Key { address: 4, ..Key::default() }));
        assert_eq!(c.lost, 1);
        assert!(!c.insert(Key::default()));
        assert_eq!(c.lost, 1);
    }
}
