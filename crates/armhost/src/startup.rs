//! Optional PC-runner power-on variation. Device clocks keep their rate;
//! only their reset origin is delayed by at most 50 microseconds relative
//! to the CPU. No instruction, firmware or nonvolatile state is changed.
#[derive(Clone, Copy, Debug, Default)]
pub struct DeviceTime {
    pub delay_ns: u64,
}
impl DeviceTime {
    pub fn new(seed: Option<u64>) -> Self {
        // SplitMix64 finalizer: stable across hosts and Rust versions.
        let delay_ns = seed.map_or(0, |s| {
            let mut x = s.wrapping_add(0x9e3779b97f4a7c15);
            x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
            x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
            (x ^ (x >> 31)) % 50_001
        });
        Self { delay_ns }
    }
    pub fn device_ns(self, cpu_ns: u64) -> u64 {
        cpu_ns.saturating_sub(self.delay_ns)
    }
    pub fn deadline(self, device_ns: u64) -> u64 {
        device_ns.saturating_add(self.delay_ns)
    }
}

/// Absolute Unix seconds, within the calendar's unambiguous BCD century.
pub fn rtc_start(value: &str) -> Result<i64, String> {
    let ns = value
        .parse::<i64>()
        .map_err(|_| "--rtc-start requires integer Unix seconds")?;
    if !(946_684_800..4_102_444_800).contains(&ns) {
        return Err("--rtc-start must be in 2000..2099 UTC".into());
    }
    Ok(ns)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn startup_skew_moves_the_first_event_without_changing_its_period() {
        let time = DeviceTime::new(Some(42));
        assert!(time.delay_ns > 0 && time.delay_ns <= 50_000);
        assert_eq!(time.delay_ns, DeviceTime::new(Some(42)).delay_ns);
        assert_ne!(time.delay_ns, DeviceTime::new(Some(43)).delay_ns);
        let first = time.deadline(250_000);
        assert_eq!(time.device_ns(first - 1), 249_999);
        assert_eq!(time.device_ns(first), 250_000);
        assert_eq!(time.deadline(500_000) - first, 250_000);
        assert_eq!(time.device_ns(0), 0);
        assert_eq!(time.deadline(u64::MAX), u64::MAX);
        assert_eq!(DeviceTime::default().deadline(123), 123);
        assert_eq!(DeviceTime::default().device_ns(123), 123);
    }
    #[test]
    fn rtc_input_accepts_valid_seconds_and_rejects_invalid_calendars() {
        assert_eq!(rtc_start("1798761599").unwrap(), 1798761599);
        for bad in ["nan", "-1", "0", "4102444800", "1798761599.1"] {
            assert!(rtc_start(bad).is_err(), "{bad}");
        }
    }
}
