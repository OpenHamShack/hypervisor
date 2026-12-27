//! Radio-side WLAN configuration, independent of debug/control routing.
//! Secrets deliberately have no Debug implementation. The mailbox never waits
//! on another core: a busy owner simply tries again at its next timer pass.
use core::{
    cell::UnsafeCell,
    sync::atomic::{AtomicBool, Ordering},
};

#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Credential {
    pub security: u8,
    pub ssid_len: u8,
    pub key_len: u8,
    pub ssid: [u8; 32],
    pub key: [u8; 64],
}
impl Credential {
    pub const EMPTY: Self = Self {
        security: 0,
        ssid_len: 0,
        key_len: 0,
        ssid: [0; 32],
        key: [0; 64],
    };
    pub fn new(security: u8, ssid: &[u8], key: &[u8]) -> Option<Self> {
        if !(1..=32).contains(&ssid.len())
            || !matches!((security, key.len()), (0, 0) | (2, 8..=63))
            || !key.iter().all(|b| (0x20..=0x7e).contains(b))
        {
            return None;
        }
        let mut c = Self {
            security,
            ssid_len: ssid.len() as u8,
            key_len: key.len() as u8,
            ..Self::EMPTY
        };
        c.ssid[..ssid.len()].copy_from_slice(ssid);
        c.key[..key.len()].copy_from_slice(key);
        Some(c)
    }
    pub fn ssid(&self) -> &[u8] {
        &self.ssid[..self.ssid_len as usize]
    }
    pub fn key(&self) -> &[u8] {
        &self.key[..self.key_len as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Address {
    pub ip: [u8; 4],
    pub mask: [u8; 4],
    pub gateway: [u8; 4],
    pub dns: [u8; 4],
}
impl Address {
    pub const AP: Self = Self {
        ip: [192, 168, 59, 1],
        mask: [255, 255, 255, 0],
        gateway: [192, 168, 59, 1],
        dns: [192, 168, 59, 1],
    };
    pub fn prefix(&self) -> Option<u8> {
        let mask = u32::from_be_bytes(self.mask);
        let n = mask.leading_ones();
        (n > 0 && n <= 30 && mask == u32::MAX << (32 - n) && self.ip != [0; 4] && self.ip[0] < 224)
            .then_some(n as u8)
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Ap {
    pub credential: Credential,
    pub channel: u8,
    pub hidden: bool,
    pub max_stations: u8,
    pub aging: u16,
    pub address: Address,
    pub first: [u8; 4],
    pub last: [u8; 4],
    pub lease: u32,
}
impl Ap {
    pub const EMPTY: Self = Self {
        credential: Credential::EMPTY,
        channel: 1,
        hidden: false,
        max_stations: 1,
        aging: 60,
        address: Address::AP,
        first: [192, 168, 59, 10],
        last: [192, 168, 59, 19],
        lease: 4096,
    };
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Action {
    Fallback,
    Stop,
    Reject,
    Station {
        credential: Credential,
        address: Option<Address>,
    },
    AccessPoint(Ap),
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Request {
    pub epoch: u32,
    pub action: Action,
}
impl Request {
    pub const NONE: Self = Self {
        epoch: 0,
        action: Action::Fallback,
    };
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Idle,
    Joining,
    Linked,
    Failed,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Feedback {
    pub epoch: u32,
    pub state: State,
    pub address: Option<Address>,
    pub rssi: i16,
    pub stations: u8,
    pub reason: u8,
}
impl Feedback {
    pub const NONE: Self = Self {
        epoch: 0,
        state: State::Idle,
        address: None,
        rssi: -88,
        stations: 0,
        reason: 0,
    };
}
#[derive(Clone, Copy)]
pub struct Scan {
    pub count: u8,
    pub entries: [[u8; 44]; 30],
}
impl Scan {
    pub const EMPTY: Self = Self {
        count: 0,
        entries: [[0; 44]; 30],
    };
}
struct Data {
    request: Request,
    feedback: Feedback,
    scan_wanted: bool,
    scan: Scan,
}
pub struct Link {
    busy: AtomicBool,
    data: UnsafeCell<Data>,
}
// Every access, including reads, holds the acquire/release lock.
unsafe impl Sync for Link {}
impl Default for Link {
    fn default() -> Self {
        Self::new()
    }
}
impl Link {
    pub const fn new() -> Self {
        Self {
            busy: AtomicBool::new(false),
            data: UnsafeCell::new(Data {
                request: Request::NONE,
                feedback: Feedback::NONE,
                scan_wanted: false,
                scan: Scan::EMPTY,
            }),
        }
    }
    fn with<R>(&self, f: impl FnOnce(&mut Data) -> R) -> Option<R> {
        if self
            .busy
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            return None;
        }
        struct Unlock<'a>(&'a AtomicBool);
        impl Drop for Unlock<'_> {
            fn drop(&mut self) {
                self.0.store(false, Ordering::Release);
            }
        }
        let _unlock = Unlock(&self.busy);
        Some(f(unsafe { &mut *self.data.get() }))
    }
    pub fn exchange(&self, request: Request) -> Option<Feedback> {
        self.with(|d| {
            d.request = request;
            d.feedback
        })
    }
    pub fn request(&self) -> Option<Request> {
        self.with(|d| d.request)
    }
    pub fn report(&self, feedback: Feedback) {
        self.with(|d| {
            if d.request.epoch == feedback.epoch {
                d.feedback = feedback;
            }
        });
    }
    pub fn scan_request(&self) -> bool {
        self.with(|d| d.scan_wanted = true).is_some()
    }
    pub fn scan_wanted(&self) -> bool {
        self.with(|d| d.scan_wanted).unwrap_or(false)
    }
    pub fn scan_report(&self, scan: Scan) {
        self.with(|d| {
            d.scan = scan;
            d.scan_wanted = false;
        });
    }
    pub fn scan(&self) -> Option<Scan> {
        self.with(|d| d.scan)
    }
}
