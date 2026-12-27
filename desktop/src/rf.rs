//! RF source panel model, independent of egui.
use crate::{client::Client, image::invalid, iq::Recording, settings::Snapshot};
use std::io;
pub const RADIOS: [&str; 4] = ["ic7300", "ic9700", "ic705", "ic7610"];
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub enum Source {
    #[default]
    Off,
    Kiwi(String),
    Iq(String),
}
#[derive(Clone, Default)]
pub struct Radio {
    pub source: Source,
    pub calibration: Option<i32>,
}
#[derive(Clone, Default)]
pub struct Model {
    pub radios: [Radio; 4],
    pub active: String,
    pub state: String,
    pub level: Option<i32>,
}
impl Model {
    pub fn refresh(client: &Client) -> io::Result<Self> {
        Self::parse(&client.ask("rf status")?)
    }
    pub fn parse(raw: &str) -> io::Result<Self> {
        let s = Snapshot::parse(raw);
        let mut model = Self {
            active: s.get("live_radio").into(),
            state: s.get("state").into(),
            level: s.get("level_dbm10").parse().ok(),
            ..Self::default()
        };
        for (i, r) in model.radios.iter_mut().enumerate() {
            if let Some((kind, hex)) = s.get(&format!("rf{i}")).split_once(':') {
                let source = String::from_utf8(unhex(hex)?)
                    .map_err(|_| invalid("RF source is not UTF-8"))?;
                r.source = match kind {
                    "0" => Source::Off,
                    "1" => Source::Kiwi(source),
                    "2" => Source::Iq(source),
                    _ => return Err(invalid("unknown RF source kind")),
                };
            }
            r.calibration = s.get(&format!("cal{i}")).parse().ok();
        }
        Ok(model)
    }
    pub fn select(client: &Client, radio: &str, source: &Source) -> io::Result<String> {
        validate_radio(radio)?;
        let tail = match source {
            Source::Off => "off".into(),
            Source::Kiwi(s) => {
                valid_source(s)?;
                if !s.starts_with("kiwi:") {
                    return Err(invalid("Use kiwi:HOST:PORT"));
                }
                format!("kiwi {s}")
            }
            Source::Iq(s) => {
                valid_source(s)?;
                format!("iq {s}")
            }
        };
        client.ask(&format!("rf {radio} {tail}"))
    }
    pub fn calibrate(client: &Client, radio: &str, db10: i32) -> io::Result<String> {
        validate_radio(radio)?;
        if !(-2000..=1000).contains(&db10) {
            return Err(invalid("Calibration must be -200..100 dB"));
        }
        client.ask(&format!("rf {radio} calibration {db10}"))
    }
}
fn validate_radio(r: &str) -> io::Result<()> {
    if RADIOS.contains(&r) {
        Ok(())
    } else {
        Err(invalid("unknown radio"))
    }
}
fn valid_source(s: &str) -> io::Result<()> {
    if s.is_empty() || s.len() > 192 || s.chars().any(char::is_control) {
        Err(invalid("invalid RF source"))
    } else {
        Ok(())
    }
}
#[derive(Clone)]
pub struct Receiver {
    pub source: String,
    pub label: String,
    pub search: String,
    pub favourite: bool,
    pub usable: bool,
    pub why: String,
    pub bands: Vec<(i64, i64)>,
}
impl Receiver {
    pub fn parse_list(json: &serde_json::Value) -> io::Result<Vec<Self>> {
        json["receivers"]
            .as_array()
            .ok_or_else(|| invalid("directory lacks receivers"))?
            .iter()
            .filter(|r| r["source"].is_string())
            .map(|r| {
                let strval = |k| r[k].as_str().unwrap_or("").to_owned();
                Ok(Self {
                    source: strval("source"),
                    label: r["label"]
                        .as_str()
                        .filter(|l| !l.is_empty())
                        .unwrap_or(r["name"].as_str().unwrap_or(""))
                        .into(),
                    search: ["name", "call", "loc", "grid", "url", "label"]
                        .map(|k| strval(k))
                        .join(" ")
                        .to_lowercase(),
                    favourite: r["favourite"].as_bool().unwrap_or(false),
                    usable: r["usable"].as_bool().unwrap_or(false),
                    why: strval("why"),
                    bands: r["bands_hz"]
                        .as_array()
                        .map(|a| {
                            a.iter()
                                .filter_map(|p| Some((p[0].as_i64()?, p[1].as_i64()?)))
                                .collect()
                        })
                        .unwrap_or_default(),
                })
            })
            .collect()
    }
    pub fn covers(&self, radio: &str) -> bool {
        let bands = if self.bands.is_empty() {
            vec![(0, 30_000_000)]
        } else {
            self.bands.clone()
        };
        bands.into_iter().any(|(lo, hi)| {
            let hi = if lo == 0 && hi > 32_000_000 {
                30_000_000
            } else {
                hi
            };
            Recording {
                ready: true,
                centre: (lo + hi) / 2,
                rate: (hi - lo).max(0).min(u32::MAX as i64) as u32,
                path: String::new(),
                reason: String::new(),
            }
            .covers(if radio == "ic7610" { "ic7300" } else { radio })
        })
    }
}

fn unhex(s: &str) -> io::Result<Vec<u8>> {
    if s.len() > 384 || s.len() % 2 != 0 || !s.is_ascii() {
        return Err(invalid("bad RF source encoding"));
    }
    (0..s.len())
        .step_by(2)
        .map(|i| {
            u8::from_str_radix(&s[i..i + 2], 16).map_err(|_| invalid("bad RF source encoding"))
        })
        .collect()
}
