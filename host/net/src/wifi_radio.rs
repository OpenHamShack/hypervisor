//! Physical radio interface policy. Debug/control port selection is elsewhere.
use core::sync::atomic::{AtomicU32, Ordering};
use hv_core::wifi_radio::{Action, Address, Ap, Credential, Feedback, Link, Request, State};

pub static LINK: Link = Link::new();
static STATUS: AtomicU32 = AtomicU32::new(0);
static IP: AtomicU32 = AtomicU32::new(0);
static RSSI: AtomicU32 = AtomicU32::new((-88i32) as u32);
pub fn info(f: &mut impl core::fmt::Write) -> core::fmt::Result {
    let s = STATUS.load(Ordering::Relaxed);
    let mode = match s & 7 {
        0 => "staged",
        1 => "off",
        2 => "station",
        3 => "ap",
        _ => "rejected",
    };
    let state = if s & 7 == 0 && crate::wifi::LINKED.load(Ordering::Relaxed) {
        "linked"
    } else {
        match (s >> 3) & 7 {
            1 => "joining",
            2 => "linked",
            3 => "failed",
            _ => "idle",
        }
    };
    let ip = if s & 7 == 0 {
        crate::wifi::ADDRESS.load(Ordering::Relaxed)
    } else {
        IP.load(Ordering::Relaxed)
    }
    .to_be_bytes();
    write!(
        f,
        " wifi-radio={mode},{state} radio-ip={}.{}.{}.{} rssi={} stations={}",
        ip[0],
        ip[1],
        ip[2],
        ip[3],
        RSSI.load(Ordering::Relaxed) as i32,
        s >> 8
    )
}
fn publish(request: Request, feedback: Feedback) {
    let mode = match request.action {
        Action::Fallback => 0,
        Action::Stop => 1,
        Action::Station { .. } => 2,
        Action::AccessPoint(_) => 3,
        Action::Reject => 4,
    };
    let state = match feedback.state {
        State::Idle => 0,
        State::Joining => 1,
        State::Linked => 2,
        State::Failed => 3,
    };
    IP.store(
        feedback.address.map_or(0, |a| u32::from_be_bytes(a.ip)),
        Ordering::Relaxed,
    );
    RSSI.store(feedback.rssi as i32 as u32, Ordering::Relaxed);
    STATUS.store(
        mode | state << 3 | (feedback.stations as u32) << 8,
        Ordering::Relaxed,
    );
    LINK.report(feedback);
}

/// Driver boundary shared by real SDIO hardware and the host test radio.
pub trait Driver {
    fn stop(&mut self) -> Result<(), &'static str>;
    fn station(&mut self, credential: Credential) -> Result<(), &'static str>;
    fn ap(&mut self, config: Ap) -> Result<(), &'static str>;
    fn poll(&mut self) -> Result<State, &'static str>;
    fn rssi(&mut self) -> Result<i16, &'static str>;
    fn stations(&mut self) -> Result<u8, &'static str>;
}
pub struct Controller {
    pub request: Request,
    pub feedback: Feedback,
    deadline: u64,
    next_stats: u64,
    terminal: bool,
    had_link: bool,
    retry_at: Option<u64>,
    pub error: Option<&'static str>,
}
impl Default for Controller {
    fn default() -> Self {
        Self::new()
    }
}
impl Controller {
    pub const fn new() -> Self {
        Self {
            request: Request::NONE,
            feedback: Feedback::NONE,
            deadline: 0,
            next_stats: 0,
            terminal: false,
            had_link: false,
            retry_at: None,
            error: None,
        }
    }
    pub fn step(&mut self, driver: &mut impl Driver, request: Request, now_ms: u64) {
        if request != self.request {
            self.request = request;
            self.feedback = Feedback {
                epoch: request.epoch,
                ..Feedback::NONE
            };
            self.terminal = false;
            self.had_link = false;
            self.retry_at = None;
            self.next_stats = 0;
            self.error = None;
            let result = driver.stop().and_then(|()| match request.action {
                Action::Station { credential, .. } => driver.station(credential),
                Action::AccessPoint(a) => {
                    crate::radio_dhcp::Server::validate(a).and_then(|()| driver.ap(a))
                }
                Action::Reject => Err(
                    "wifi-radio: settings rejected; unsupported security, key format or address",
                ),
                _ => Ok(()),
            });
            self.deadline = now_ms + 9_000; // the menu gives up at 10 s
            if let Err(e) = result {
                self.failed(driver, e, now_ms);
            }
        }
        if self.terminal
            || matches!(
                request.action,
                Action::Stop | Action::Fallback | Action::Reject
            )
        {
            publish(self.request, self.feedback);
            return;
        }
        if let Some(at) = self.retry_at {
            if now_ms < at {
                publish(self.request, self.feedback);
                return;
            }
            self.retry_at = None;
            self.deadline = now_ms + 9_000;
            if let Action::Station { credential, .. } = request.action {
                if let Err(e) = driver.station(credential) {
                    self.failed(driver, e, now_ms);
                    publish(self.request, self.feedback);
                    return;
                }
            }
        }
        match driver.poll() {
            Err(e) => self.failed(driver, e, now_ms),
            Ok(State::Failed) => self.failed(
                driver,
                "wifi-radio: station authentication or association failed",
                now_ms,
            ),
            Ok(State::Joining) if now_ms >= self.deadline => {
                self.failed(driver, "wifi-radio: station join timed out", now_ms)
            }
            Ok(state) => {
                if self.feedback.state == State::Linked && state != State::Linked {
                    self.deadline = now_ms + 9_000;
                }
                self.feedback.state = state;
                self.had_link |= state == State::Linked;
                if state != State::Linked {
                    self.feedback.address = None;
                }
                if state == State::Linked && now_ms >= self.next_stats {
                    self.next_stats = now_ms + 5_000;
                    if matches!(request.action, Action::AccessPoint(_)) {
                        self.feedback.stations = driver.stations().unwrap_or(0);
                    } else {
                        self.feedback.rssi = driver.rssi().unwrap_or(-88);
                    }
                }
            }
        }
        publish(self.request, self.feedback);
    }
    fn failed(&mut self, driver: &mut impl Driver, error: &'static str, now_ms: u64) {
        let _ = driver.stop();
        // A failed initial/menu join stays failed. An established network
        // that disappeared can return without another menu operation.
        let reconnect = self.had_link && matches!(self.request.action, Action::Station { .. });
        self.terminal = !reconnect;
        self.retry_at = reconnect.then_some(now_ms + 10_000);
        self.feedback.state = State::Failed;
        self.feedback.address = None;
        // The trace accepted reason 15 for a failed handshake. It is a
        // translation for our stand-in, not a claim about a real CC3120.
        self.feedback.reason =
            if !self.had_link && matches!(self.request.action, Action::Station { .. }) {
                15
            } else {
                0
            };
        self.error = Some(error);
    }
    pub fn address(&self) -> Option<Address> {
        if self.feedback.state != State::Linked {
            return None;
        }
        match self.request.action {
            Action::AccessPoint(a) => Some(a.address),
            Action::Station { address, .. } => address,
            _ => None,
        }
    }
    pub fn dhcp(&self) -> bool {
        matches!(self.request.action, Action::Station { address: None, .. })
    }
    pub fn ap_config(&self) -> Option<Ap> {
        if self.feedback.state == State::Linked {
            if let Action::AccessPoint(a) = self.request.action {
                return Some(a);
            }
        }
        None
    }
    pub fn acquired(&mut self, address: Option<Address>) {
        self.feedback.address = address;
        publish(self.request, self.feedback);
    }
}
