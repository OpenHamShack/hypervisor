//! Service ownership is independent of the medium carrying an interface.
//! Split falls back only on adapter removal, never on a radio cable fault.
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use smoltcp::socket::tcp;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    Single,
    Split,
}
impl Layout {
    pub fn word(self) -> &'static str {
        match self {
            Self::Single => "single",
            Self::Split => "split",
        }
    }
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "single" => Some(Self::Single),
            "split" => Some(Self::Split),
            _ => None,
        }
    }
    pub fn encode(self) -> &'static [u8] {
        match self {
            Self::Single => b"single\n",
            Self::Split => b"split\n",
        }
    }
    pub fn decode(b: &[u8]) -> Result<Self, &'static str> {
        match b {
            b"single\n" => Ok(Self::Single),
            b"split\n" => Ok(Self::Split),
            _ => Err("invalid saved network layout"),
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    Off,
    Debug,
    Radio,
    Both,
}
impl Role {
    pub fn debug(self) -> bool {
        matches!(self, Self::Debug | Self::Both)
    }
    pub fn radio(self) -> bool {
        matches!(self, Self::Radio | Self::Both)
    }
    pub fn word(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Debug => "debug",
            Self::Radio => "radio",
            Self::Both => "debug+radio",
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    pub layout: Layout,
    pub radio_present: bool,
    pub radio_wifi: bool,
}
impl Policy {
    pub fn gate_debug(self, sockets: &mut smoltcp::iface::SocketSet<'_>, interface: usize) {
        if self.role(interface).debug() { return; }
        for (_, socket) in sockets.iter_mut() {
            if let smoltcp::socket::Socket::Tcp(s) = socket
                && (7300..=7310).contains(&s.listen_endpoint().port) { s.abort(); }
        }
    }
    // Interface indices are the existing guest bridge ABI: built-in, Wi-Fi,
    // USB. A future wifi-radio layout can choose another index here.
    pub fn role(self, i: usize) -> Role {
        if self.radio_wifi {
            return match i { 0 => Role::Debug, 1 => Role::Radio, _ => Role::Off };
        }
        match (self.layout, self.radio_present, i) {
            (Layout::Split, true, 0 | 1) => Role::Debug,
            (Layout::Split, true, 2) => Role::Radio,
            (_, _, 0 | 1) => Role::Both,
            _ => Role::Off,
        }
    }
    pub fn radio_interface(self) -> usize {
        if self.radio_wifi { 1 } else if self.role(2).radio() { 2 } else { 0 }
    }
}
pub static LAYOUT: AtomicBool = AtomicBool::new(true);
pub static PRESENT: AtomicBool = AtomicBool::new(false);
pub static BUILTIN_ADDR: AtomicU32 = AtomicU32::new(0);
pub static RADIO_ADDR: AtomicU32 = AtomicU32::new(0);
pub fn policy() -> Policy {
    Policy {
        layout: if LAYOUT.load(Ordering::Relaxed) {
            Layout::Split
        } else {
            Layout::Single
        },
        radio_present: PRESENT.load(Ordering::Relaxed),
        radio_wifi: radio_wifi(),
    }
}
pub fn radio_wifi() -> bool {
    #[cfg(feature = "wifi-radio")]
    { crate::wifi_radio::LINK.request().is_some_and(|r| r.action != hv_core::wifi_radio::Action::Fallback) }
    #[cfg(not(feature = "wifi-radio"))]
    { false }
}

/// Close debug listeners before polling packets on a radio-only medium.
pub fn gate_debug(sockets: &mut smoltcp::iface::SocketSet<'_>, interface: usize) {
    policy().gate_debug(sockets, interface);
}
pub fn apply(layout: Layout) {
    LAYOUT.store(layout == Layout::Split, Ordering::Relaxed);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    Roles,
    Layout(Layout),
    Link(bool),
    Speed(u16),
}
pub fn parse(w: &mut core::str::SplitAsciiWhitespace<'_>) -> Result<Command, &'static str> {
    Ok(match w.next() {
        Some("roles") => Command::Roles,
        Some("layout") => {
            Command::Layout(Layout::parse(w.next().unwrap_or("")).ok_or("net layout single|split")?)
        }
        Some("radio") => match (w.next(), w.next()) {
            (Some("link"), Some("up")) => Command::Link(true),
            (Some("link"), Some("down")) => Command::Link(false),
            (Some("speed"), Some("auto")) => Command::Speed(0),
            (Some("speed"), Some("10")) => Command::Speed(10),
            (Some("speed"), Some("100")) => Command::Speed(100),
            _ => return Err("net radio link down|up, net radio speed 10|100|auto"),
        },
        _ => return Err("net roles, net layout single|split, net radio link|speed"),
    })
}
/// Called before polling an interface so a forbidden port cannot handshake.
pub fn gate_tcp(s: &mut tcp::Socket<'_>, allowed: bool) -> bool {
    if !allowed {
        s.abort();
    }
    allowed
}
pub fn radio_name(name: &str) -> Option<&'static str> {
    match name {
        #[cfg(feature = "rsba1")]
        "ic7300" | "IC-7300" => Some("ic7300"),
        "ic705" | "IC-705" => Some("ic705"),
        "ic9700" | "IC-9700" => Some("ic9700"),
        "ic7610" | "IC-7610" => Some("ic7610"),
        _ => None,
    }
}
pub fn dhcp_options(name: &str) -> &'static [smoltcp::wire::DhcpOption<'static>] {
    use smoltcp::wire::DhcpOption;
    static IC705: [DhcpOption<'static>; 1] = [DhcpOption {
        kind: 12,
        data: b"IC-705",
    }];
    static IC7300: [DhcpOption<'static>; 1] = [DhcpOption { kind: 12, data: b"IC-7300" }];
    static IC9700: [DhcpOption<'static>; 1] = [DhcpOption {
        kind: 12,
        data: b"IC-9700",
    }];
    static IC7610: [DhcpOption<'static>; 1] = [DhcpOption {
        kind: 12,
        data: b"IC-7610",
    }];
    match radio_name(name) {
        Some("ic7300") => &IC7300,
        Some("ic705") => &IC705,
        Some("ic9700") => &IC9700,
        Some("ic7610") => &IC7610,
        _ => &[],
    }
}
