//! The only grant path is physical_touch, called directly by the Pi's
//! firmware touch-buffer poll. Remote pointer words and command queues have
//! no route to it. The renderer only acknowledges that a prompt is visible.
use crate::settings::Shared;
use cardstore::settings::{Result, Settings, Text, UsbSpeaker};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Pending,
    Confirmed,
    Refused,
}
impl Status {
    pub fn word(self) -> &'static str {
        match self {
            Self::Pending => "pending",
            Self::Confirmed => "confirmed",
            Self::Refused => "refused",
        }
    }
}
#[derive(Clone, Copy)]
pub struct View {
    pub token: u32,
    pub slot: u8,
    pub name: Text<126>,
    pub serial: Text<126>,
    pub vendor: u16,
    pub product: u16,
    pub root: u8,
    pub route: u32,
    pub status: Status,
    pub prompt: bool,
    key: Option<UsbSpeaker>,
    radio_like: bool,
}
#[derive(Clone, Copy)]
pub(crate) struct Session {
    view: Option<View>,
    token: u32,
    presented: Option<(u32, (u32, u32))>,
    neutral: bool,
    held: Option<(u32, bool)>,
}
impl Session {
    const fn new() -> Self {
        Self {
            view: None,
            token: 0,
            presented: None,
            neutral: false,
            held: None,
        }
    }
    fn attach(&mut self, mut view: View, settings: &Settings) {
        self.token = self.token.wrapping_add(1);
        view.token = self.token;
        view.status = if view.radio_like || view.key.is_none() {
            Status::Refused
        } else if settings.usb_speakers.contains(&view.key.unwrap()) {
            Status::Confirmed
        } else {
            Status::Pending
        };
        view.prompt = view.status == Status::Pending;
        self.view = Some(view);
        self.presented = None;
        self.neutral = false;
        self.held = None;
    }
    fn allowed(&mut self, slot: u8, settings: &Settings) -> bool {
        let Some(view) = self.view.as_mut().filter(|v| v.slot == slot) else {
            return false;
        };
        let confirmed = view.status == Status::Confirmed
            && view
                .key
                .is_some_and(|key| settings.usb_speakers.contains(&key));
        if view.status == Status::Confirmed && !confirmed {
            view.status = Status::Refused;
            view.prompt = false;
        }
        tx_guard::confirmed_usb_playback(view.vendor, view.radio_like, confirmed)
    }
    fn present(&mut self, token: u32, display: (u32, u32)) {
        if self.view.is_some_and(|v| v.token == token && v.prompt) {
            self.presented = Some((token, display));
        }
    }
    fn physical_touch(
        &mut self,
        finger: Option<(u16, u16)>,
        cfg: &mut Settings,
        save: impl FnOnce(&Settings) -> Result<()>,
    ) -> Result<bool> {
        let Some(view) = self.view.filter(|v| v.prompt) else {
            self.held = None;
            return Ok(false);
        };
        let Some((token, display)) = self.presented.filter(|(t, _)| *t == view.token) else {
            self.held = None;
            self.neutral = false;
            return Ok(true);
        };
        let hit = |(x, y): (u16, u16)| {
            let (allow, later) = buttons(display);
            if allow.contains(x as u32, y as u32) {
                Some(true)
            } else if later.contains(x as u32, y as u32) {
                Some(false)
            } else {
                None
            }
        };
        if let Some(point) = finger {
            if self.neutral {
                self.held = hit(point).map(|allow| (token, allow));
                self.neutral = false;
            } else if self
                .held
                .is_some_and(|(_, allow)| hit(point) != Some(allow))
            {
                self.held = None;
            }
            return Ok(true);
        }
        self.neutral = true;
        let Some((held_token, allow)) = self.held.take() else {
            return Ok(true);
        };
        if token != held_token {
            return Ok(true);
        }
        if allow {
            let key = view.key.ok_or("USB speaker identity unavailable")?;
            let mut candidate = *cfg;
            if !candidate.usb_speakers.contains(&key) {
                let free = candidate
                    .usb_speakers
                    .iter_mut()
                    .find(|k| **k == UsbSpeaker::EMPTY)
                    .ok_or("USB speakers full; use USB speakers: forget")?;
                *free = key;
            }
            // No playback grant before the verified card save succeeds.
            save(&candidate)?;
            *cfg = candidate;
        }
        let v = self.view.as_mut().unwrap();
        v.status = if allow {
            Status::Confirmed
        } else {
            Status::Refused
        };
        v.prompt = false;
        self.presented = None;
        Ok(true)
    }
}
static SESSION: Shared<Session> = Shared::new(Session::new());
pub fn view() -> Option<View> {
    SESSION.with(|s| s.view)
}
pub fn presented(token: u32, display: (u32, u32)) {
    SESSION.with(|s| s.present(token, display));
}
pub fn buttons((w, h): (u32, u32)) -> (input::flat::Rect, input::flat::Rect) {
    use input::flat::Rect;
    let gap = w / 40;
    let a = Rect {
        x: gap,
        y: h * 3 / 4,
        w: (w - gap * 3) / 2,
        h: h / 8,
    };
    (
        a,
        Rect {
            x: gap * 2 + a.w,
            ..a
        },
    )
}
pub(crate) fn attach(
    slot: u8,
    name: &str,
    serial: &[u8],
    vendor: u16,
    product: u16,
    path: Option<(u8, u32)>,
    radio_like: bool,
) {
    let (root, route) = path.unwrap_or((0, 0));
    let mut shown = [b'?'; 126];
    for (out, pair) in shown.iter_mut().zip(serial.chunks_exact(2)) {
        if pair[1] == 0 && (32..=126).contains(&pair[0]) {
            *out = pair[0];
        }
    }
    let key = UsbSpeaker::new(vendor, product, serial, root, route).ok();
    let view = View {
        token: 0,
        slot,
        name: Text::new(name).unwrap_or(Text::empty()),
        serial: Text::new(core::str::from_utf8(&shown[..serial.len() / 2]).unwrap_or("?")).unwrap(),
        vendor,
        product,
        root,
        route,
        key,
        radio_like: radio_like || vendor == 0x0c26,
        status: Status::Refused,
        prompt: false,
    };
    SESSION.with(|s| s.attach(view, &crate::settings::snapshot()));
}
pub(crate) fn gone(slot: u8) {
    SESSION.with(|s| {
        if s.view.is_some_and(|v| v.slot == slot) {
            *s = Session {
                token: s.token,
                ..Session::new()
            };
        }
    });
}
pub(crate) fn allowed(slot: u8) -> bool {
    SESSION.with(|s| s.allowed(slot, &crate::settings::snapshot()))
}

/// Transaction shared by the real touch poll and the host upgrade regression.
/// Stage gesture/grant state too: a failed card save must not grant playback.
pub(crate) fn touch_with(
    finger: Option<(u16, u16)>,
    save: impl FnOnce(&Settings) -> Result<()>,
) -> Result<bool> {
    SESSION.with(|s| {
        if !s.view.is_some_and(|v| v.prompt) {
            return Ok(false);
        }
        let mut staged = *s;
        crate::settings::modify(
            |cfg| staged.physical_touch(finger, cfg, |_| Ok(())).map(|_| ()),
            save,
        )?;
        *s = staged;
        Ok(true)
    })
}
/// Private to the host; only genet3's bcm2711::touch::poll branch calls this.
#[cfg(target_arch = "aarch64")]
pub(crate) fn physical_touch(finger: Option<(u16, u16)>) -> bool {
    if crate::settings::BRIGHTNESS.load(core::sync::atomic::Ordering::Relaxed) == 0 {
        return SESSION.with(|s| {
            s.presented = None;
            s.neutral = false;
            s.held = None;
            s.view.is_some_and(|v| v.prompt)
        });
    }
    let before = view().map(|v| v.status);
    let result = touch_with(finger, |candidate| {
        crate::core3::genet3::card().and_then(|d| crate::radios::host_save(d, candidate))
    });
    if let Err(e) = result {
        bcm2711::uart::print_line(format_args!("usb-audio: confirmation refused: {e}"));
    }
    if let Some(v) = view().filter(|v| Some(v.status) != before) {
        bcm2711::uart::print_line(format_args!(
            "usb-audio: {} {:04x}:{:04x} (physical screen)",
            v.status.word(),
            v.vendor,
            v.product
        ));
    }
    result.unwrap_or(true)
}

#[cfg(test)]
#[path = "usb_speakers_tests.rs"]
mod tests;

pub struct Info;
impl core::fmt::Display for Info {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        if let Some(v) = view() {
            write!(
                f,
                "usb_speaker={} usb_speaker_device={:04x}:{:04x} usb_speaker_name={:?} usb_speaker_serial={:?} usb_speaker_port={}:{:05x}",
                v.status.word(),
                v.vendor,
                v.product,
                v.name.as_str(),
                v.serial.as_str(),
                v.root,
                v.route
            )
        } else {
            write!(f, "usb_speaker=refused usb_speaker_device=none")
        }
    }
}
