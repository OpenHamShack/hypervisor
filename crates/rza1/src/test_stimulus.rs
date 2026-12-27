//! TEST-ONLY stimuli for bus masters that are slow to stop (Cargo.toml's
//! `test-dma-slow-stop` and `test-openvg-no-ack`). hv's models stop at
//! once; silicon need not, and code that stops masters before taking the
//! machine over (the companion firmware project's hand-over) must cope. Each is a build-time
//! schedule, parsed here so a malformed value fails the build:
//!
//! - ICOM_HV_DMA_STOP = "never" (default) or MS: how long a channel that
//!   was enabled when CLREN came keeps CHSTAT.TACT set (a transfer still
//!   in flight, as with a peripheral that keeps requesting). EN clears as
//!   ever, and the channel moves no more data.
//! - ICOM_HV_DMA_STOP_CH = "active" (default: every channel enabled at its
//!   CLREN) or one channel number 0-15.
//! - ICOM_HV_OPENVG_ACK = "never" (default) or MS: how long after STBREQ2
//!   bit 0 is set STBACK2 bit 0 follows.
//!
//! None of this touches a transmit path; it only delays status bits.

/// A duration in ms, or `None` for never.
pub const fn ms_or_never(v: Option<&str>) -> Option<u64> {
    let Some(v) = v else { return None };
    let b = v.as_bytes();
    if b.is_empty() || is(b, b"never") { return None; }
    Some(number(b, u64::MAX))
}

/// A channel number, or `None` for "active".
pub const fn channel(v: Option<&str>) -> Option<usize> {
    let Some(v) = v else { return None };
    let b = v.as_bytes();
    if b.is_empty() || is(b, b"active") { return None; }
    Some(number(b, 15) as usize)
}

const fn is(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() { return false; }
    let mut i = 0;
    while i < a.len() { if a[i] != b[i] { return false; } i += 1; }
    true
}

const fn number(b: &[u8], max: u64) -> u64 {
    let (mut v, mut i) = (0u64, 0);
    while i < b.len() {
        if !b[i].is_ascii_digit() || v > max / 10 { panic!("test stimulus: a number, \"never\" or \"active\" expected"); }
        v = v * 10 + (b[i] - b'0') as u64;
        i += 1;
    }
    if v > max { panic!("test stimulus: value out of range"); }
    v
}

#[cfg(feature = "test-dma-slow-stop")]
pub const DMA_STOP_MS: Option<u64> = ms_or_never(option_env!("ICOM_HV_DMA_STOP"));
#[cfg(feature = "test-dma-slow-stop")]
pub const DMA_STOP_CH: Option<usize> = channel(option_env!("ICOM_HV_DMA_STOP_CH"));
#[cfg(feature = "test-openvg-no-ack")]
pub const OPENVG_ACK_MS: Option<u64> = ms_or_never(option_env!("ICOM_HV_OPENVG_ACK"));

/// Guest time until which a held bit stays, from `now_ns`.
pub const fn until(now_ns: u64, ms: Option<u64>) -> u64 {
    match ms { Some(ms) => now_ns.saturating_add(ms.saturating_mul(1_000_000)), None => u64::MAX }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn schedules_parse() {
        assert_eq!(ms_or_never(None), None);
        assert_eq!(ms_or_never(Some("never")), None);
        assert_eq!(ms_or_never(Some("50")), Some(50));
        assert_eq!(channel(Some("active")), None);
        assert_eq!(channel(Some("12")), Some(12));
        assert_eq!(until(1_000, Some(50)), 50_001_000);
        assert_eq!(until(1_000, None), u64::MAX);
    }
}
