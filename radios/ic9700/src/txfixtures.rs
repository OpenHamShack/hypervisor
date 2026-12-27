//! Standalone, RAM-only sensor and continuous device-clock acceleration.
//! No guest RAM, TX permission, calibration or actuator state is written.
use super::{Board, txprotect_probe};

#[derive(Debug, PartialEq, Eq)]
pub enum Input {
    Adc([u16; 5]),
    Temperature([u16; 3]),
    Rate(u8),
}

pub fn parse(line: &str) -> Option<Input> {
    if let Some(txprotect_probe::Input::Adc(v)) = txprotect_probe::parse(line) {
        return Some(Input::Adc(v));
    }
    let mut fields = line.split_ascii_whitespace();
    let kind = fields.next()?;
    let mut count = || {
        let v = fields.next()?;
        if !v.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        v.parse::<u16>().ok().filter(|v| *v <= 1023)
    };
    let input = match kind {
        "temperature" => Input::Temperature([count()?, count()?, count()?]),
        "rate" => {
            let v = count()?;
            if !(1..=64).contains(&v) {
                return None;
            }
            Input::Rate(v as u8)
        }
        _ => return None,
    };
    fields.next().is_none().then_some(input)
}

pub fn sensors(board: &mut Board, input: Input) -> bool {
    match input {
        Input::Adc(v) => txprotect_probe::inject(board, txprotect_probe::Input::Adc(v)),
        Input::Temperature(v) if v.iter().all(|n| *n <= 1023) => {
            board.parts.sub.set_pa_temperatures(v)
        }
        _ => false,
    }
}

/// Rebase on each rate change, preserving continuity and all pending deadlines.
/// This accelerates device time, including timer interrupts; it never edits a
/// firmware countdown. Guests must still execute and service every interrupt.
pub struct Clock {
    base_ns: u64,
    device_ns: u64,
    rate: u8,
}
impl Clock {
    pub const fn new() -> Self {
        Self {
            base_ns: 0,
            device_ns: 0,
            rate: 1,
        }
    }
    pub fn ns(&self, base: u64) -> u64 {
        self.device_ns.saturating_add(
            base.saturating_sub(self.base_ns)
                .saturating_mul(self.rate as u64),
        )
    }
    /// Round up: a host timer must not service a device deadline early.
    pub fn base(&self, device: u64) -> u64 {
        self.base_ns.saturating_add(
            device
                .saturating_sub(self.device_ns)
                .div_ceil(self.rate as u64),
        )
    }
    pub fn set_rate(&mut self, base: u64, rate: u8) -> bool {
        if !(1..=64).contains(&rate) {
            return false;
        }
        self.device_ns = self.ns(base);
        self.base_ns = base;
        self.rate = rate;
        true
    }
    pub fn rate(&self) -> u8 {
        self.rate
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::{Ctx, testkit::Ram};

    #[test]
    fn continuous_clock_and_deadlines_across_rate_changes() {
        let mut c = Clock::new();
        assert_eq!(c.ns(99), 99);
        assert!(c.set_rate(100, 64));
        assert_eq!(c.ns(100), 100);
        assert_eq!(c.ns(110), 740);
        assert_eq!(c.base(741), 111);
        assert!(c.set_rate(110, 2));
        assert_eq!(c.ns(110), 740);
        assert_eq!(c.ns(111), 742);
        for deadline in 740..900 {
            let base = c.base(deadline);
            assert!(c.ns(base) >= deadline);
            if base > 110 {
                assert!(c.ns(base - 1) < deadline);
            }
        }
        assert!(!c.set_rate(120, 0));
        assert!(!c.set_rate(120, 65));
        assert_eq!(c.rate(), 2);
    }

    #[test]
    fn physical_inputs_are_atomic_and_do_not_admit_keying() {
        for line in [
            "tx 1",
            "power 1",
            "tot 1",
            "rate 0",
            "rate 65",
            "rate +1",
            "rate -1",
            "temperature 1 2 1024",
            "temperature 1 2 3 extra",
        ] {
            assert_eq!(parse(line), None, "{line}");
        }
        let mut board = Board::new(&[], 0, &[]);
        assert!(sensors(
            &mut board,
            parse("temperature 639 706 772").unwrap()
        ));
        assert!(!sensors(&mut board, Input::Temperature([1, 2, 1024])));
        assert!(sensors(
            &mut board,
            parse("adc 614 1023 300 400 500").unwrap()
        ));
        assert!(!sensors(&mut board, Input::Adc([1, 2, 3, 4, 1024])));
        let ctx = Ctx { now_ns: 0 };
        let mut ram = Ram::new(0x20000000, 4096);
        board.write(&ctx, 0xe8005860, 2, 0x20bf, &mut ram).unwrap();
        board.run_due(&Ctx { now_ns: 1_000_000 }, &mut ram);
        assert_eq!(
            board.read(&ctx, 0xe8005802, 2, &mut ram).unwrap().0 >> 6,
            614
        );
        let count = || {
            let mut log = std::string::String::new();
            tx_guard::log(&mut log).unwrap();
            log.split_ascii_whitespace()
                .find_map(|s| s.strip_prefix("civ="))
                .unwrap()
                .parse::<u32>()
                .unwrap()
        };
        let before = count();
        assert_eq!(board.civ_feed(b"\xfe\xfe\xa2\xe0\x1c\x00\x01\xfd"), 8);
        assert!(count() > before);
    }
}
