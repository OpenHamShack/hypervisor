//! The Pi's read-only USB catalogue, from `iq ls`.
use crate::image::invalid;
use std::io;
#[derive(Clone, Debug)]
pub struct Recording {
    pub ready: bool,
    pub centre: i64,
    pub rate: u32,
    pub path: String,
    pub reason: String,
}
impl Recording {
    pub fn parse(line: &str) -> io::Result<Self> {
        let f: Vec<_> = line.splitn(5, '\t').collect();
        if f.len() != 5 || !matches!(f[0], "ready" | "unavailable") {
            return Err(invalid("invalid I/Q catalogue row"));
        }
        Ok(Self {
            ready: f[0] == "ready",
            centre: f[1].parse().map_err(|_| invalid("invalid I/Q frequency"))?,
            rate: f[2].parse().map_err(|_| invalid("invalid I/Q rate"))?,
            path: f[3].into(),
            reason: f[4].into(),
        })
    }
    pub fn covers(&self, radio: &str) -> bool {
        if self.centre == 0 {
            return true;
        }
        let lo = self.centre - self.rate as i64 / 2;
        let hi = self.centre + self.rate as i64 / 2;
        let overlap = |a, b| hi >= a && lo <= b;
        match radio {
            "ic7300" | "ic7610" => overlap(30_000, 74_800_000),
            "ic705" => overlap(30_000, 199_999_999) || overlap(400_000_000, 470_000_000),
            "ic9700" => {
                overlap(144_000_000, 148_000_000)
                    || overlap(430_000_000, 450_000_000)
                    || overlap(1_240_000_000, 1_300_000_000)
            }
            _ => false,
        }
    }
}
