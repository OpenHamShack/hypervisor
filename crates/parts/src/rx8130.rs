//! The Epson RX8130CE real-time clock: the IC-705's IC751 on RIIC1 at 0x32.
//!
//! The same family as the RX-8803 (rx8803.rs) and the same behaviour as
//! far as a radio uses it: a BCD calendar latched on a START, flags cleared
//! by writing 0, and the update interrupt. Only the map moves: the
//! calendar is at 10h-16h, the extension, flag and control registers at
//! 1Ch-1Eh (datasheet, "Register table"), and the pointer covers 00h-3Fh.
//! The rest (the alarm, the timer, 30h-32h's offset and backup settings)
//! is storage.
//!
//! The IC-705 keeps its clock by the update interrupt: 705E140 reads the
//! time once at boot, sets Control0 (1Eh) to 20h (UIE), and re-reads the
//! calendar on each interrupt. /IRQ reaches the CPU on P8_2 as IRQ0,
//! falling edge. It must be a pulse, as the RX-8803's model already makes
//! it: the firmware clears IRQRR but never UF, so a line held low until UF
//! is cleared gives exactly one interrupt and the radio's clock stops
//! (icom-emu machines/ic705/notes/apps.md, "the radio's clock was frozen").

pub use crate::rx8803::Rx8803 as Rx8130;
use crate::rx8803::{Layout, I2C_ADDR as ADDR};

pub const I2C_ADDR: u8 = ADDR;

pub const LAYOUT: Layout = Layout { regs: 0x40, sec: 0x10, ext: 0x1c, flag: 0x1d, ctrl: 0x1e };

/// An RX8130 reading `unix` seconds at guest time `now_ns`.
pub fn new(now_ns: u64, unix: i64) -> Rx8130 {
    Rx8130::with_layout(LAYOUT, now_ns, unix)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rx8803::INT_LOW_NS;

    const S: u64 = 1_000_000_000;

    fn regs(r: &mut Rx8130, now: u64, at: u8, n: usize) -> [u8; 8] {
        r.start(now, false);
        r.write(at);
        r.start(now, true);
        let mut b = [0; 8];
        for x in b.iter_mut().take(n) {
            *x = r.read();
        }
        r.stop(now);
        b
    }

    #[test]
    fn the_calendar_is_at_10h() {
        // 2026-11-22 13:45:58, a Sunday.
        let mut r = new(5 * S, 1_795_355_158);
        assert_eq!(&regs(&mut r, 5 * S, 0x10, 7)[..7], &[0x58, 0x45, 0x13, 0x01, 0x22, 0x11, 0x26]);
        assert_eq!(regs(&mut r, 5 * S, 0x00, 1)[0], 0, "00h-0Fh are not the calendar here");
    }

    #[test]
    fn uie_pulses_irq_each_second_and_sets_uf() {
        let mut r = new(0, 1_795_355_158);
        // 705E140's set-up: Control0 = 20h.
        r.start(0, false);
        r.write(0x1e);
        r.write(0x20);
        r.stop(0);
        assert_eq!(r.next_event_ns(), Some(S));
        r.step(S);
        assert!(r.int_low(S) && r.int_low(S + INT_LOW_NS - 1));
        assert!(!r.int_low(S + INT_LOW_NS), "a pulse, not a level held until UF clears");
        assert_eq!(regs(&mut r, S, 0x1d, 1)[0] & 0x20, 0x20, "UF");
        // UF never cleared, as the firmware leaves it: the next second still pulses.
        r.step(2 * S);
        assert!(r.int_low(2 * S));
    }
}
