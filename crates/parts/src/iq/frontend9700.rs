//! Receive-only, relative RF front end. Sources/limits: notes/ic9700-rx-frontend.md.
//! Conditional device gains are an inventory, not a calibrated board cascade.
//! Unknown terms stay None. Fitted frequency curves use antenna RF Hz, even
//! on the 23 cm downconverted path; no TX compensation or DAC code is used.
use super::{PI, cos, sin};
pub const POINTS: usize = 8;
const TAPS: usize = 33;
const GRID: usize = 128;
const Q: f64 = (1u32 << 20) as f64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub enum Path {
    Vhf,
    Uhf,
    IfA,
    IfB,
}
impl Path {
    pub fn for_rf(hz: u64, rfb: bool) -> Self {
        if hz < 300_000_000 {
            Self::Vhf
        } else if hz <= 500_000_000 {
            Self::Uhf
        } else if rfb {
            Self::IfB
        } else {
            Self::IfA
        }
    }
}

/// Only receive bits from completed port-10 requests. External preamp
/// supply, speaker, ALC and every other select-1 bit are deliberately absent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Switches {
    pub preamp: bool,
    pub attenuator: bool,
    pub preamp_known: bool,
}
impl Switches {
    pub fn from_port10(path: Path, select8: u8, select16: u16) -> Self {
        let (on, off, att) = match path {
            Path::Vhf => (select8 & 4 != 0, select8 & 4 == 0, select8 & 16 != 0),
            Path::Uhf => (select8 & 32 != 0, select8 & 32 == 0, select8 & 128 != 0),
            _ => (
                select16 & 0x1000 != 0,
                select16 & 0x2000 != 0,
                select16 & 0x8000 != 0,
            ),
        };
        Self {
            preamp: on && !att,
            attenuator: att,
            preamp_known: att || on != off,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Point {
    pub rf_hz: u64,
    pub db10: i16,
}

/// Piecewise linear amplitude response in dB. Endpoint values extend outside
/// the knots. Fixed capacity makes a later measured sweep cheap to install.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Curve {
    pub points: [Point; POINTS],
    pub len: u8,
}
impl Curve {
    fn valid(&self) -> bool {
        let n = self.len as usize;
        (1..=POINTS).contains(&n)
            && self.points[..n]
                .iter()
                .all(|p| p.rf_hz <= 10_000_000_000 && (-1200..=600).contains(&p.db10))
            && self.points[..n].windows(2).all(|w| w[0].rf_hz < w[1].rf_hz)
    }
    fn at(&self, hz: i64) -> f64 {
        let points = &self.points[..self.len as usize];
        if hz <= points[0].rf_hz as i64 {
            return points[0].db10 as f64;
        }
        for w in points.windows(2) {
            if hz < w[1].rf_hz as i64 {
                return w[0].db10 as f64
                    + (w[1].db10 - w[0].db10) as f64 * (hz - w[0].rf_hz as i64) as f64
                        / (w[1].rf_hz - w[0].rf_hz) as f64;
            }
        }
        points[points.len() - 1].db10 as f64
    }
}

/// Conditional signed gains and positive losses, tenths of a dB. Some(0)
/// denotes an absent stage or empty known subtotal; unmeasured loss is None.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Budget {
    pub preamp_db10: [Option<i16>; 2],
    pub post_amp_db10: Option<i16>,
    pub mixer_db10: Option<i16>,
    pub routing_loss_db10: Option<i16>,
    pub known_filter_loss_db10: Option<i16>,
    pub other_loss_db10: Option<i16>,
    pub hidden_gain_db10: Option<i16>,
    pub att_db10: Option<i16>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Parameters {
    pub budget: Budget,
    /// Model correction relative to the preamp-OFF, ATT-OFF input reference.
    /// A fitted total response belongs here, without adding the inventory sum.
    pub reference_db10: i16,
    /// None means unmeasured selectivity; the model then uses a flat response.
    pub selectivity: [Option<Curve>; 2],
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Table {
    pub paths: [Parameters; 4],
}
const DIRECT: Budget = Budget {
    preamp_db10: [Some(-10), Some(180)],
    post_amp_db10: Some(0),
    mixer_db10: Some(0),
    routing_loss_db10: Some(3),
    known_filter_loss_db10: Some(0),
    other_loss_db10: None,
    hidden_gain_db10: None,
    att_db10: Some(100),
};
const IF: Budget = Budget {
    preamp_db10: [None, None],
    post_amp_db10: Some(197),
    mixer_db10: Some(28),
    routing_loss_db10: Some(6),
    known_filter_loss_db10: Some(153),
    other_loss_db10: None,
    hidden_gain_db10: None,
    att_db10: Some(100),
};
impl Table {
    /// I: device-typical starting inventory from SM-nets, not measured radio
    /// gains. Only known preamp differences and nominal ATT affect defaults.
    pub const NOMINAL: Self = Self {
        paths: [
            Parameters {
                budget: DIRECT,
                reference_db10: 0,
                selectivity: [None; 2],
            },
            Parameters {
                budget: Budget {
                    post_amp_db10: Some(165),
                    ..DIRECT
                },
                reference_db10: 0,
                selectivity: [None; 2],
            },
            Parameters {
                budget: IF,
                reference_db10: 0,
                selectivity: [None; 2],
            },
            Parameters {
                budget: IF,
                reference_db10: 0,
                selectivity: [None; 2],
            },
        ],
    };
    pub fn evaluate(&self, path: Path, switches: Switches) -> Result<Evaluation, &'static str> {
        let p = self.paths[path as usize];
        if !(-1200..=600).contains(&p.reference_db10)
            || p.selectivity.into_iter().flatten().any(|c| !c.valid())
        {
            return Err("invalid receive front-end response");
        }
        let b = p.budget;
        let terms = [
            b.preamp_db10[switches.preamp as usize],
            b.post_amp_db10,
            b.mixer_db10,
            b.routing_loss_db10,
            b.known_filter_loss_db10,
            b.other_loss_db10,
            b.hidden_gain_db10,
            b.att_db10,
        ];
        if terms
            .into_iter()
            .flatten()
            .any(|v| !(-1200..=600).contains(&v))
            || b.preamp_db10
                .into_iter()
                .flatten()
                .any(|v| !(-1200..=600).contains(&v))
            || [
                b.routing_loss_db10,
                b.known_filter_loss_db10,
                b.other_loss_db10,
                b.att_db10,
            ]
            .into_iter()
            .flatten()
            .any(|v| v < 0)
        {
            return Err("invalid receive front-end budget");
        }
        let preamp = if !switches.preamp {
            Some(0)
        } else {
            b.preamp_db10[1]
                .zip(b.preamp_db10[0])
                .map(|(on, off)| i32::from(on) - i32::from(off))
        };
        let relative = i32::from(p.reference_db10) + preamp.unwrap_or(0)
            - if switches.attenuator {
                i32::from(b.att_db10.unwrap_or(0))
            } else {
                0
            };
        if !(-1200..=600).contains(&relative) {
            return Err("receive front-end gain out of range");
        }
        Ok(Evaluation {
            relative_db10: relative as i16,
            // This partial sum is diagnostic only and is never an AF multiplier.
            known_sum_db10: terms[..7]
                .iter()
                .enumerate()
                .filter_map(|(i, &v)| {
                    v.map(|v| {
                        if (3..=5).contains(&i) {
                            -i32::from(v)
                        } else {
                            i32::from(v)
                        }
                    })
                })
                .sum(),
            unknown_terms: terms.iter().filter(|v| v.is_none()).count() as u8,
            controls_known: switches.preamp_known
                && preamp.is_some()
                && (!switches.attenuator || b.att_db10.is_some()),
            selectivity_known: p.selectivity[switches.preamp as usize].is_some(),
        })
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Evaluation {
    pub relative_db10: i16,
    pub known_sum_db10: i32,
    pub unknown_terms: u8,
    pub controls_known: bool,
    pub selectivity_known: bool,
}

fn amplitude(db10: f64) -> f64 {
    // exp(db10 * ln(10)/200), range-reduced Taylor; configuration only.
    let x = db10 * (core::f64::consts::LN_10 / 200.);
    let k = (x / core::f64::consts::LN_2) as i32;
    let r = x - k as f64 * core::f64::consts::LN_2;
    let mut sum = 1.;
    let mut term = 1.;
    for n in 1..=12 {
        term *= r / n as f64;
        sum += term;
    }
    sum * if k >= 0 {
        (1u64 << k) as f64
    } else {
        1. / (1u64 << -k) as f64
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Request {
    parameters: Parameters,
    switches: Switches,
}
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Memory {
    samples: [[i32; 2]; TAPS],
    pos: usize,
}
impl Memory {
    const NEW: Self = Self {
        samples: [[0; 2]; TAPS],
        pos: 0,
    };
}

/// A bounded complex FIR approximates a fitted RF response before demod,
/// meter and scope. Separate equal histories support Chain's split AF/IF API.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub(super) struct Stage {
    request: Option<Request>,
    kernel: [[i32; 2]; TAPS],
    scalar: bool,
    memory: [Memory; 2],
}
impl Stage {
    pub const fn new() -> Self {
        Self {
            request: None,
            kernel: [[0; 2]; TAPS],
            scalar: true,
            memory: [Memory::NEW; 2],
        }
    }
    pub fn reset(&mut self) {
        self.memory = [Memory::NEW; 2];
    }
    pub fn reset_if(&mut self) {
        self.memory[1] = Memory::NEW;
    }
    pub fn configure(
        &mut self,
        rate: u32,
        centre: i64,
        table: Option<&Table>,
        path: Path,
        switches: Switches,
    ) -> Result<(bool, Option<Evaluation>), &'static str> {
        let evaluated = table.map(|t| t.evaluate(path, switches)).transpose();
        let evaluation = match evaluated {
            Ok(v) => v,
            Err(e) => {
                self.request = None;
                self.reset();
                return Err(e);
            }
        };
        let request = table.map(|t| Request {
            parameters: t.paths[path as usize],
            switches,
        });
        if request == self.request {
            return Ok((false, evaluation));
        }
        self.request = request;
        self.reset();
        let Some(r) = request else {
            return Ok((true, evaluation));
        };
        let gain = evaluation.unwrap().relative_db10 as f64;
        self.kernel.fill([0; 2]);
        let curve = r.parameters.selectivity[r.switches.preamp as usize];
        self.scalar = curve.is_none_or(|c| c.len == 1);
        if self.scalar {
            self.kernel[0][0] =
                (Q * amplitude((gain + curve.map_or(0., |c| c.at(centre))).clamp(-1200., 600.)))
                    as i32;
        } else {
            let curve = curve.unwrap();
            for (k, tap) in self.kernel.iter_mut().enumerate() {
                let n = k as f64 - (TAPS / 2) as f64;
                let window = 0.42 - 0.5 * cos(2. * PI * k as f64 / (TAPS - 1) as f64)
                    + 0.08 * cos(4. * PI * k as f64 / (TAPS - 1) as f64);
                let mut value = [0.; 2];
                for bin in 0..GRID {
                    let f = bin as f64 / GRID as f64 - 0.5;
                    let a = amplitude(
                        (gain + curve.at(centre.saturating_add((f * rate as f64) as i64)))
                            .clamp(-1200., 600.),
                    );
                    value[0] += a * cos(2. * PI * f * n);
                    value[1] += a * sin(2. * PI * f * n);
                }
                *tap = value.map(|v| (v * window * Q / GRID as f64) as i32);
            }
        }
        Ok((true, evaluation))
    }
    pub fn push(&mut self, raw: [i32; 2], channel: usize) -> [i32; 2] {
        let raw = raw.map(|v| v.clamp(-32768, 32767));
        if self.request.is_none() {
            return raw;
        }
        if self.scalar {
            return raw.map(|v| {
                ((v as i64 * self.kernel[0][0] as i64) >> 20).clamp(-32768, 32767) as i32
            });
        }
        let m = &mut self.memory[channel];
        m.samples[m.pos] = raw;
        let mut sum = [0i64; 2];
        for (k, c) in self.kernel.iter().enumerate() {
            let v = m.samples[(m.pos + TAPS - k) % TAPS];
            sum[0] += v[0] as i64 * c[0] as i64 - v[1] as i64 * c[1] as i64;
            sum[1] += v[0] as i64 * c[1] as i64 + v[1] as i64 * c[0] as i64;
        }
        m.pos = (m.pos + 1) % TAPS;
        sum.map(|v| (v >> 20).clamp(-32768, 32767) as i32)
    }
}
