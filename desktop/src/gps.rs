//! GPS panel state from `gps status`, with `info` as an older-host fallback.
use crate::{
    client::{Client, Info},
    image::invalid,
    settings::Snapshot,
};
use std::io;
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Model {
    pub fix: String,
    pub satellites: Option<u32>,
    pub grid: String,
    pub utc_source: String,
    pub data_feed: String,
}
impl Model {
    pub fn refresh(client: &Client) -> io::Result<Self> {
        Self::parse(&client.ask("gps status")?)
    }
    pub fn from_info(info: &Info) -> Option<Self> {
        Self::parse(&info.raw).ok()
    }
    pub fn parse(raw: &str) -> io::Result<Self> {
        let s = Snapshot::parse(raw);
        if !matches!(s.get("gps"), "none" | "nofix" | "fix") {
            return Err(invalid("GPS status unavailable"));
        }
        Ok(Self {
            fix: s.get("gps").into(),
            satellites: s.get("sats").parse().ok(),
            grid: match s.get("grid") {
                "" | "------" => "—",
                v => v,
            }
            .into(),
            utc_source: match s.get("clock_source") {
                "" => "unavailable",
                v => v,
            }
            .into(),
            data_feed: match s.get("data9700") {
                "" => "not reported by this host",
                v => v,
            }
            .into(),
        })
    }
}
