//! Cooperative USB Ethernet driver. Replays the existing BSD register sequence
//! against completed control operations; the first unfinished operation
//! yields. Thus the Zero and xHCI use exactly the same setup/link logic,
//! including PHY reset retries and clock delays, without spinning core 3.
use crate::{
    Error,
    axge::{self, MAX_AGGREGATE, Unpacker},
    eth::{Link, Usb},
};

/// Queued transfers, with storage owned by the controller until completion.
/// A pending IN may wait indefinitely for traffic. Errors require the owner
/// to disable the slot before reclaiming storage (no DMA after detach).
pub trait Transport {
    fn control_start(
        &mut self,
        kind: u8,
        request: u8,
        value: u16,
        index: u16,
        data: &[u8],
    ) -> Result<(), Error>;
    fn control_poll(&mut self, data: &mut [u8]) -> Option<Result<usize, Error>>;
    fn in_start(&mut self, len: usize) -> Result<(), Error>;
    fn in_poll(&mut self, data: &mut [u8]) -> Option<Result<usize, Error>>;
    fn out_start(&mut self, data: &[u8]) -> Result<(), Error>;
    fn out_poll(&mut self) -> Option<Result<usize, Error>>;
}

/// Device selection is shared by the Pi and fake-xHCI tests. The Realtek
/// USB identity is only a candidate: bring-up also checks its chip version.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Ax88179,
    Ax88178a,
    #[cfg(feature = "usb-eth")]
    Rtl8152,
}
impl Kind {
    pub fn claims(vendor: u16, product: u16) -> Option<Self> {
        match crate::axge::claims(vendor, product) {
            Some("AX88179") => return Some(Self::Ax88179),
            Some("AX88178A") => return Some(Self::Ax88178a),
            _ => {}
        }
        #[cfg(feature = "usb-eth")]
        if crate::rtl8152::claims(vendor, product) {
            return Some(Self::Rtl8152);
        }
        None
    }
}
enum Driver {
    Axge {
        compatibility: bool,
        name: &'static str,
    },
    #[cfg(feature = "usb-eth")]
    Rtl8152(crate::rtl8152::Initializer),
}
enum Unpack {
    Axge(Unpacker),
    #[cfg(feature = "usb-eth")]
    Rtl8152(crate::rtl8152::Unpacker),
}
impl Unpack {
    fn next(&mut self) -> Option<&[u8]> {
        match self {
            Self::Axge(u) => u.next(),
            #[cfg(feature = "usb-eth")]
            Self::Rtl8152(u) => u.next(),
        }
    }
    fn push(&mut self, bytes: &[u8], complete: bool) {
        match self {
            Self::Axge(u) => u.push(bytes, complete),
            #[cfg(feature = "usb-eth")]
            Self::Rtl8152(u) => u.push(bytes, complete),
        }
    }
    fn into_buffer(self) -> &'static mut [u8; MAX_AGGREGATE] {
        match self {
            Self::Axge(u) => u.into_buffer(),
            #[cfg(feature = "usb-eth")]
            Self::Rtl8152(u) => u.into_buffer(),
        }
    }
}

#[derive(Clone, Copy)]
struct Done {
    data: [u8; 8],
    len: usize,
}
const OPERATIONS: usize = 256; // includes 100 PHY-reset retries
struct Sequence {
    done: [Done; OPERATIONS],
    used: usize,
    cursor: usize,
    pending: bool,
    sleeping: Option<(usize, u64)>,
    blocked: bool,
}
impl Sequence {
    fn new() -> Self {
        Self {
            done: [Done {
                data: [0; 8],
                len: 0,
            }; OPERATIONS],
            used: 0,
            cursor: 0,
            pending: false,
            sleeping: None,
            blocked: false,
        }
    }
    fn begin(&mut self) {
        self.cursor = 0;
        self.blocked = false;
    }
    fn reset(&mut self) {
        self.used = 0;
        self.begin();
        self.sleeping = None;
        self.pending = false;
    }
}
struct Replay<'a, T> {
    seq: &'a mut Sequence,
    io: &'a mut T,
    now: u64,
}
impl<T: Transport> Usb for Replay<'_, T> {
    fn control(
        &mut self,
        kind: u8,
        request: u8,
        value: u16,
        index: u16,
        data: &mut [u8],
    ) -> Result<usize, Error> {
        let s = &mut self.seq;
        if s.blocked {
            return Err(Error::Nak);
        }
        if s.cursor < s.used {
            let d = s.done[s.cursor];
            s.cursor += 1;
            if kind & 0x80 != 0 {
                data[..d.len].copy_from_slice(&d.data[..d.len]);
            }
            return Ok(d.len);
        }
        if s.used == OPERATIONS || data.len() > 8 {
            return Err(Error::Transaction);
        }
        if !s.pending {
            self.io.control_start(kind, request, value, index, data)?;
            s.pending = true;
        }
        match self.io.control_poll(data) {
            None => {
                s.blocked = true;
                Err(Error::Nak)
            }
            Some(r) => {
                s.pending = false;
                let n = r?;
                if n > data.len() {
                    return Err(Error::Transaction);
                }
                let mut d = Done {
                    data: [0; 8],
                    len: n,
                };
                d.data[..n].copy_from_slice(&data[..n]);
                s.done[s.used] = d;
                s.used += 1;
                s.cursor += 1;
                // At most one completed control transfer per pass.
                s.blocked = true;
                Ok(n)
            }
        }
    }
    fn sleep_us(&mut self, us: u64) {
        let s = &mut self.seq;
        if s.blocked {
            return;
        }
        if s.cursor < s.used {
            s.cursor += 1;
            return;
        }
        let (_, until) = *s.sleeping.get_or_insert((s.cursor, self.now + us));
        if self.now < until {
            s.blocked = true;
            return;
        }
        s.sleeping = None;
        if s.used == OPERATIONS {
            s.blocked = true;
            return;
        }
        s.used += 1;
        s.cursor += 1;
    }
}

/// Clause 22 PHY settings, shared by both supported adapter families.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkConfig {
    pub up: bool,
    pub speed: u16,
}
impl Default for LinkConfig {
    fn default() -> Self {
        Self { up: true, speed: 0 }
    }
}
fn configure_phy(
    mut write: impl FnMut(u16, u16) -> Result<(), Error>,
    gigabit: bool,
    config: LinkConfig,
) -> Result<(), Error> {
    if !config.up {
        write(0, 0x0800)?;
        return Ok(());
    }
    write(
        4,
        match config.speed {
            10 => 0x0441,
            100 => 0x0501,
            _ => 0x05e1,
        },
    )?;
    if gigabit {
        write(9, if config.speed == 0 { 0x0200 } else { 0 })?;
    }
    write(0, 0x1200)
}

pub struct Adapter {
    pub mac: Option<[u8; 6]>,
    pub derived_mac: bool,
    desired: LinkConfig,
    applied: Option<LinkConfig>,
    configuring: Option<LinkConfig>,
    pub link: Link,
    driver: Driver,
    serial: u64,
    index: u8,
    sequence: Sequence,
    next_link: u64,
    unpacker: Unpack,
    chunk: [u8; MAX_AGGREGATE],
    tx: [u8; 2056],
    rx_pending: bool,
    tx_pending: bool,
    tx_zlp: bool,
    mps: usize,
    pub received: u32,
    pub sent: u32,
}
impl Adapter {
    pub fn new(
        compatibility: bool,
        serial: u64,
        index: u8,
        mps: u16,
        buf: &'static mut [u8; MAX_AGGREGATE],
    ) -> Self {
        Self::selected(Kind::Ax88179, compatibility, false, serial, index, mps, buf)
    }
    pub fn selected(
        kind: Kind,
        compatibility: bool,
        full_speed: bool,
        serial: u64,
        index: u8,
        mps: u16,
        buf: &'static mut [u8; MAX_AGGREGATE],
    ) -> Self {
        let (driver, unpacker) = match kind {
            Kind::Ax88179 | Kind::Ax88178a => (
                Driver::Axge {
                    compatibility,
                    name: if kind == Kind::Ax88179 {
                        "AX88179"
                    } else {
                        "AX88178A"
                    },
                },
                Unpack::Axge(Unpacker::new(buf)),
            ),
            #[cfg(feature = "usb-eth")]
            Kind::Rtl8152 => (
                Driver::Rtl8152(crate::rtl8152::Initializer::new(full_speed)),
                Unpack::Rtl8152(crate::rtl8152::Unpacker::new(buf)),
            ),
        };
        let _ = full_speed;
        Self {
            mac: None,
            derived_mac: false,
            desired: LinkConfig::default(),
            applied: None,
            configuring: None,
            link: Link::Unknown,
            driver,
            serial,
            index,
            sequence: Sequence::new(),
            next_link: 0,
            unpacker,
            chunk: [0; MAX_AGGREGATE],
            tx: [0; 2056],
            rx_pending: false,
            tx_pending: false,
            tx_zlp: false,
            mps: mps as usize,
            received: 0,
            sent: 0,
        }
    }
    pub fn configure_link(&mut self, config: LinkConfig) -> Result<(), Error> {
        if !matches!(config.speed, 0 | 10 | 100) {
            return Err(Error::Transaction);
        }
        self.desired = config;
        Ok(())
    }
    pub fn link_config(&self) -> LinkConfig {
        self.desired
    }
    /// One bounded pass, including completed TXs. Errors are fatal to this
    /// attachment; its owner disables the slot and waits for a new plug.
    pub fn step(&mut self, io: &mut impl Transport, now: u64) -> Result<(), Error> {
        if self.mac.is_some()
            && self.configuring.is_none()
            && self.desired != self.applied.unwrap_or_default()
            && self.sequence.used == 0
            && !self.sequence.pending
        {
            self.configuring = Some(self.desired);
        }
        if self.configuring.is_some()
            || self.mac.is_none()
            || self.sequence.pending
            || self.sequence.used != 0
            || (self.desired.up && now >= self.next_link)
        {
            self.sequence.begin();
            let mut replay = Replay {
                seq: &mut self.sequence,
                io,
                now,
            };
            let result = if let Some(config) = self.configuring {
                match &mut self.driver {
                    Driver::Axge { .. } => configure_phy(
                        |r, v| axge::phy(&mut replay, r, Some(v)).map(|_| ()),
                        true,
                        config,
                    ),
                    #[cfg(feature = "usb-eth")]
                    Driver::Rtl8152(_) => configure_phy(
                        |r, v| crate::rtl8152::mii(&mut replay, r, Some(v)).map(|_| ()),
                        false,
                        config,
                    ),
                }
            } else {
                match &mut self.driver {
                    Driver::Axge { compatibility, .. } => {
                        if self.mac.is_none() {
                            axge::initialize(&mut replay, *compatibility, self.serial, self.index)
                                .map(|(mac, derived)| {
                                    self.derived_mac = derived;
                                    self.mac = Some(mac);
                                })
                        } else {
                            axge::poll_link(&mut replay, self.link).map(|link| {
                                self.link = link;
                            })
                        }
                    }
                    #[cfg(feature = "usb-eth")]
                    Driver::Rtl8152(init) => {
                        if self.mac.is_none() {
                            init.step(&mut replay, self.serial, self.index).map(|mac| {
                                self.derived_mac = init.derived_mac;
                                self.mac = mac;
                            })
                        } else {
                            crate::rtl8152::poll_link(&mut replay, &self.mac.unwrap(), self.link)
                                .map(|link| {
                                    self.link = link;
                                })
                        }
                    }
                }
            };
            match result {
                Err(Error::Nak) if self.sequence.blocked => {}
                Err(e) => return Err(e),
                Ok(()) => {
                    if let Some(config) = self.configuring.take() {
                        self.applied = Some(config);
                        self.link = Link::Down;
                    }
                    self.sequence.reset();
                    self.next_link = if self.link == Link::Unknown {
                        now
                    } else {
                        now + 1_000_000
                    };
                }
            }
        }
        if self.tx_pending {
            if let Some(r) = io.out_poll() {
                r?;
                self.tx_pending = false;
                if self.tx_zlp {
                    io.out_start(&[])?;
                    self.tx_pending = true;
                    self.tx_zlp = false;
                } else {
                    self.sent = self.sent.wrapping_add(1);
                }
            }
        }
        Ok(())
    }
    pub fn chip(&self) -> &'static str {
        match &self.driver {
            Driver::Axge { name, .. } => name,
            #[cfg(feature = "usb-eth")]
            Driver::Rtl8152(init) => match init.version {
                0x4c00 => "RTL8152",
                0x4c10 => "RTL8152B",
                _ => "unknown",
            },
        }
    }
    /// Raw masked TCR1, retained even when the family check fails.
    pub fn chip_version(&self) -> Option<u16> {
        match &self.driver {
            Driver::Axge { .. } => None,
            #[cfg(feature = "usb-eth")]
            Driver::Rtl8152(init) => Some(init.version),
        }
    }
    pub fn can_send(&self) -> bool {
        self.desired.up && matches!(self.link, Link::Up { .. }) && !self.tx_pending
    }
    pub fn send(&mut self, io: &mut impl Transport, frame: &[u8]) -> Result<(), Error> {
        if !self.can_send() {
            return Err(Error::Nak);
        }
        if !(14..=1514).contains(&frame.len()) || self.mps == 0 {
            return Err(Error::Transaction);
        }
        let n = match self.driver {
            Driver::Axge { .. } => axge::wrap(frame, &mut self.tx),
            #[cfg(feature = "usb-eth")]
            Driver::Rtl8152(_) => crate::rtl8152::wrap(frame, &mut self.tx),
        };
        io.out_start(&self.tx[..n])?;
        self.tx_pending = true;
        self.tx_zlp = n % self.mps == 0;
        Ok(())
    }
    pub fn recv(
        &mut self,
        io: &mut impl Transport,
        out: &mut [u8],
    ) -> Result<Option<usize>, Error> {
        if !self.desired.up || !matches!(self.link, Link::Up { .. }) {
            return Ok(None);
        }
        if let Some(frame) = self.unpacker.next() {
            if frame.len() <= out.len() {
                out[..frame.len()].copy_from_slice(frame);
                self.received = self.received.wrapping_add(1);
                return Ok(Some(frame.len()));
            }
            return Ok(None);
        }
        let capacity = match self.driver {
            Driver::Axge { .. } => self.chunk.len(),
            #[cfg(feature = "usb-eth")]
            Driver::Rtl8152(_) => 4096,
        };
        if !self.rx_pending {
            io.in_start(capacity)?;
            self.rx_pending = true;
        }
        if let Some(r) = io.in_poll(&mut self.chunk) {
            self.rx_pending = false;
            let n = r?;
            if n > capacity {
                return Err(Error::Transaction);
            }
            self.unpacker.push(&self.chunk[..n], n < capacity);
        }
        Ok(None)
    }
    /// Only after Disable Slot has completed.
    pub fn into_buffer(self) -> &'static mut [u8; MAX_AGGREGATE] {
        self.unpacker.into_buffer()
    }
}
