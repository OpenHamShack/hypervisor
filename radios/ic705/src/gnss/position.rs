//! A fixed position in signed millionths of a degree; no floating point at EL2.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Position {
    pub(super) lat_e6: i32,
    pub(super) lon_e6: i32,
}

impl Position {
    pub fn new(lat_e6: i32, lon_e6: i32) -> Option<Self> {
        if !(-90_000_000..=90_000_000).contains(&lat_e6)
            || !(-180_000_000..=180_000_000).contains(&lon_e6)
        {
            return None;
        }
        Some(Self { lat_e6, lon_e6 })
    }

    /// `latitude,longitude` in decimal degrees, up to six fractional digits.
    pub fn parse(s: &str) -> Option<Self> {
        let (lat, lon) = s.split_once(',')?;
        Self::new(degrees(lat)?, degrees(lon)?)
    }
}

fn degrees(s: &str) -> Option<i32> {
    let (negative, s) = match s.as_bytes().first()? {
        b'-' => (true, &s[1..]),
        b'+' => (false, &s[1..]),
        _ => (false, s),
    };
    let (whole, fraction) = s.split_once('.').unwrap_or((s, ""));
    if whole.is_empty()
        || !whole.bytes().all(|b| b.is_ascii_digit())
        || fraction.len() > 6
        || !fraction.bytes().all(|b| b.is_ascii_digit())
        || (s.contains('.') && fraction.is_empty())
    {
        return None;
    }
    let mut value = whole.parse::<i32>().ok()?.checked_mul(1_000_000)?;
    if !fraction.is_empty() {
        value = value
            .checked_add(fraction.parse::<i32>().ok()? * 10i32.pow(6 - fraction.len() as u32))?;
    }
    Some(if negative { -value } else { value })
}
