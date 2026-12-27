//! UAC1 playback Feature Units only (Audio 1.0 §5.2.2.4).
//! Mute is Boolean (GET_CUR only); volume is signed 1/256 dB.
use crate::{Bus, Clock, usb::Setup, xhci::{Dma, Error, Xhci, code, isoch::Command}};
pub const MAX_CONTROLS: usize = 32;

#[derive(Clone, Copy, Debug)]
pub struct Control {
    pub request: Setup,
    pub initial: Option<i16>,
    pub current: Option<i16>,
    pub min: Option<i16>,
    pub max: Option<i16>,
    pub resolution: Option<i16>,
    pub errors: u32,
}
impl Control {
    const EMPTY: Self = Self { request: Setup::new(0, 0, 0, 0, 0), initial: None,
        current: None, min: None, max: None, resolution: None, errors: 0 };
    pub fn volume(self) -> bool { self.request.value >> 8 == 2 }
    fn volume_value(self, percent: Option<u8>) -> i16 {
        let (Some(min), Some(max)) = (self.min, self.max) else { return 0; };
        if min > max { return 0; }
        let (min, max) = (min as i32, max as i32);
        let target = match percent {
            Some(p) => min + (max - min) * p as i32 / 100,
            None => 0i32.clamp(min, max),
        };
        let step = self.resolution.filter(|r| *r > 0).unwrap_or(1) as i32;
        (min + (target - min) / step * step) as i16
    }
}
#[derive(Clone, Copy)]
enum Stage { Initial, Min, Max, Resolution, Set, ReadBack }
#[derive(Clone, Copy)]
enum Kind { Startup, Volume(u8), Mute(bool) }
#[derive(Clone, Copy)]
struct Job { index: usize, stage: Stage, kind: Kind }
pub struct FeatureControls {
    pub controls: [Control; MAX_CONTROLS],
    pub len: usize,
    pub ready: bool,
    pub failed: bool,
    job: Option<Job>,
    pending: bool,
    recovery: Option<(Command, u8)>,
    volume_queue: Option<u8>,
    mute_queue: Option<bool>,
}
impl FeatureControls {
    pub const fn new() -> Self {
        Self { controls: [Control::EMPTY; MAX_CONTROLS], len: 0, ready: false, failed: false,
            job: None, pending: false, recovery: None, volume_queue: None, mute_queue: None }
    }
    pub(crate) fn discover(&mut self, d: &[u8], f: crate::audio::Format) -> Result<(), Error> {
        while let Some(request) = crate::audio::feature_request(d, f, self.len) {
            if self.len == MAX_CONTROLS { return Err(Error::Unsupported("too many playback controls")); }
            self.controls[self.len].request = request;
            self.len += 1;
        }
        self.ready = self.len == 0;
        self.job = (self.len != 0).then_some(Job { index: 0, stage: Stage::Initial, kind: Kind::Startup });
        Ok(())
    }
    pub fn request_volume(&mut self, percent: u8) -> Result<(), &'static str> {
        if percent > 100 { return Err("use volume 0..100"); }
        self.volume_queue = Some(percent);
        Ok(())
    }
    pub fn request_mute(&mut self, mute: bool) {
        self.mute_queue = Some(mute);
    }
    pub fn busy(&self) -> bool { self.job.is_some() || self.pending || self.recovery.is_some() || self.volume_queue.is_some() || self.mute_queue.is_some() }
    fn next(&mut self, j: Job) {
        let c = self.controls[j.index];
        let stage = match j.stage {
            Stage::Initial if c.volume() => Some(Stage::Min),
            Stage::Initial => Some(Stage::Set),
            Stage::Min => Some(Stage::Max),
            Stage::Max => Some(Stage::Resolution),
            Stage::Resolution => Some(Stage::Set),
            Stage::Set => Some(Stage::ReadBack),
            Stage::ReadBack => None,
        };
        self.job = if let Some(stage) = stage { Some(Job { stage, ..j }) } else {
            let next = (j.index + 1..self.len).find(|&i| match j.kind {
                Kind::Startup => true,
                Kind::Volume(_) => self.controls[i].volume(),
                Kind::Mute(_) => !self.controls[i].volume(),
            });
            next.map(|index| Job { index, stage: if matches!(j.kind, Kind::Startup) {
                Stage::Initial } else { Stage::Set }, ..j })
        };
        if self.job.is_none() && matches!(j.kind, Kind::Startup) { self.ready = true; }
    }
    pub fn step<B: Bus, D: Dma, C: Clock>(&mut self, x: &mut Xhci<B, D, C>, slot: u8) -> Result<(), Error> {
        if self.failed { return Err(Error::Unsupported("playback EP0 recovery failed")); }
        if let Some((command, stage)) = self.recovery {
            if let Some(result) = x.command_poll(command) {
                match result {
                    Ok(_) | Err(Error::Code(code::CONTEXT_STATE)) if stage < 2 => {
                        self.recovery = Some((x.audio_control_recovery(slot, stage + 1), stage + 1));
                    }
                    Ok(_) => { x.audio_control_recovered(slot); self.recovery = None; }
                    Err(e) => { self.failed = true; return Err(e); }
                }
            }
            return Ok(());
        }
        if self.pending {
            let mut bytes = [0; 2];
            let Some(result) = x.control_poll(slot, &mut bytes) else { return Ok(()); };
            self.pending = false;
            let j = self.job.unwrap();
            let c = &mut self.controls[j.index];
            let success = match result {
                Ok(n) if matches!(j.stage, Stage::Set) || n == c.request.length as usize => true,
                _ => false,
            };
            if success {
                let value = if c.volume() { i16::from_le_bytes(bytes) } else { bytes[0] as i16 };
                match j.stage {
                    Stage::Initial => { c.initial = Some(value); c.current = Some(value); }
                    Stage::Min => c.min = Some(value), Stage::Max => c.max = Some(value),
                    Stage::Resolution => c.resolution = Some(value),
                    Stage::ReadBack => c.current = Some(value), Stage::Set => c.current = None,
                }
            } else {
                c.errors = c.errors.saturating_add(1);
                if matches!(j.stage, Stage::ReadBack | Stage::Set) { c.current = None; }
                // Even optional/unsupported requests fence EP0 before reuse.
                self.recovery = Some((x.audio_control_recovery(slot, 0), 0));
            }
            self.next(j);
            return Ok(());
        }
        if self.job.is_none() {
            let kind = self.volume_queue.take().map(Kind::Volume)
                .or_else(|| self.mute_queue.take().map(Kind::Mute));
            if let Some(kind) = kind {
                if let Some(index) = (0..self.len).find(|&i| self.controls[i].volume() == matches!(kind, Kind::Volume(_))) {
                    self.job = Some(Job { index, stage: Stage::Set, kind });
                }
            }
        }
        if let Some(j) = self.job {
            let c = self.controls[j.index];
            let mut request = c.request;
            let value = if c.volume() {
                c.volume_value(if let Kind::Volume(p) = j.kind { Some(p) } else { None })
            } else { i16::from(matches!(j.kind, Kind::Mute(true))) };
            let bytes = value.to_le_bytes();
            if !matches!(j.stage, Stage::Set) {
                request.request_type = 0xa1;
                request.request = match j.stage {
                    Stage::Min => 0x82, Stage::Max => 0x83, Stage::Resolution => 0x84, _ => 0x81,
                };
            }
            x.control_start(slot, request, &bytes[..request.length as usize])?;
            self.pending = true;
        }
        Ok(())
    }
}
impl Default for FeatureControls { fn default() -> Self { Self::new() } }
