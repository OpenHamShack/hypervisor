//! `panel status` returns owner-side status including firmware LEDs (panel-v=1).
//!
//! The control port, tcp 7305: what a firmware try needs from the build host
//! besides the radio's own ports (tools/fw_try, notes/fwtry.md).
//!
//! - **boot**: a new board image over the network, booted through zboot's
//!   mailbox, as the sibling kernel's `BOOT` and the card's picker do. A serial
//!   send carries about 88 KB/s, so a 3-7 MB image took 35-80 s; this takes
//!   one or two. The image must name the run it replaces (its `SESS` tag),
//!   so a session can only boot over the run it knows is up: the lock on
//!   the test host is what says whose turn it is, and the tag check stops a stale
//!   client replacing another session's run by accident.
//! - **read**: the radio's flash, EEPROM or SD card back to the build host, so the
//!   result of an install can be inspected and diffed against what the
//!   patcher meant to write.
//! - **lcd**: the radio's LCD plane, read from guest RAM by this core, so
//!   a try gets its screen at set times without a serial dump, which holds
//!   EL2 on core 0 for a quarter of a second (main.rs, LCD_DUMPS_MS).
//! - **sd**: an SD card image written into Pi RAM, then inserted into the
//!   radio's slot (or ejected), as a user puts a card in.
//! - **install** and **card** (the Pi 400 / Pi 4 only): a new board image
//!   written to the Pi's own SD card through zboot's slot code, as a trial
//!   zboot takes back unless it confirms, and the card's state, files and
//!   listing read back (cardinstall.rs). The same tag rule as `boot`.
//! - **put** and **card rm** (the Pi only): a radio's image written into
//!   the card's `radios` folder for the picker, or a radio's image or
//!   saved settings removed (radios.rs). Only `radios/NAME.img` (and for
//!   `rm`, `radios/NAME.eep`) and exactly `debug/dialogs.txt` and
//!   `debug/config.txt` for `put` can be named. Debug puts require the picker,
//!   validate at most 16 KiB with the readers' parsers, and take effect on the
//!   next radio start. Root config.txt, zboot and the program are unreachable;
//!   a put is copy-on-write, as an
//!   install's program file is. The same tag rule as `install`.
//!   One client at a time; one command line, then its bytes:
//!
//! ```text
//! genet status|delay mac-id|no-id|speed auto|1000|100|test N -> GENET only (usb-eth); test replies after N paced ARPs + 2 s
//! info                           -> ok tag=T radio=R flash=N eeprom=N sd=none|in|out:BLOCKS flashlog=E,P lcd=W,H,STRIDE audio_clients=N audio_dropped=N audio_channels=N
//!                                  Pi 4 also reports medium=usb|sd|network|unknown store_id=HEX
//! panel FPCTL_LINE               -> deferred fpctl reply, receive-only guest-owner parser
//! boot LEN CRC TAG + LEN bytes   -> ok booting | err WHY   (CRC: CRC-32 hex; TAG: the running run's)
//! read flash|eeprom|sd|lcd|log|ram OFF LEN -> ok LEN CRC + LEN bytes | err WHY
//! write sd OFF LEN CRC + bytes   -> ok | err WHY            (only while the card is out)
//! sd insert BLOCKS | sd eject    -> ok | err WHY
//! install LEN CRC TAG + LEN bytes -> ok installed ... | err WHY   (then a reset into the trial)
//! card check                     -> full read-only report, then proven safe repairs
//! card status                    -> ok boot=B trial=T state=S ...
//! card ls [DIR] | card get NAME  -> ok LEN CRC + LEN bytes | err WHY
//! put radios/NAME.img LEN CRC TAG + LEN bytes -> ok put PATH LEN CRC | err WHY
//! put debug/dialogs.txt|debug/config.txt LEN CRC TAG + LEN bytes -> ok put PATH LEN CRC | err WHY
//! card rm radios/NAME.img|radios/NAME.eep|radios -> ok removed | err WHY  (the folder once empty)
//! ```
//!
//! Access defaults to Open. Configured PIN/allowed-host policies gate mutations,
//! including all trace requests; image writes also check the run tag.
//! Numbers are decimal except CRCs.
//!
//! The regions are registered by the hypervisor on core 0 before the
//! network starts (`publish`), and the SD card's insertion is a request
//! core 0 acts on (`SD_REQUEST`): the card model is core 0's.

use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

pub const CTL_PORT: u16 = 7305;
pub const LINE_MAX: usize = 768;
/// Diagnostic reads must yield to the network loop between chunks. The
/// largest supported LCD fits in 4 MiB; larger RAM reads use multiple requests.
pub const LCD_READ_MAX: usize = 4 << 20;
pub const LOG_READ_MAX: usize = 64 << 10;
pub const RAM_READ_MAX: usize = 1 << 20;

#[cfg(feature = "fwtrace")]
pub static TRACE: hv_core::fwtrace::Trace<4096> = hv_core::fwtrace::Trace::new();

/// Where a boot image is staged: zboot's floor is 0x0500_0000, and this is
/// cardstore's handoff::STAGING, where the picker stages radios
/// (bcm2710::memmap::BOOT_STAGING).
#[cfg(not(feature = "pi400"))] pub const BOOT_STAGING: usize = cardstore::handoff::STAGING; #[cfg(feature = "pi400")] pub const BOOT_STAGING: usize = bcm2711::memmap::BOOT_STAGING.start; // the Pi 400's GPU arena is where the Zero stages

/// The address a booting image had, left for the next one across the
/// reset (beside zboot's mailbox at 0x71000 and the picker's note at
/// 0x71800, in low memory nothing loads over): the network is then up
/// as soon as the link is, rather than when DHCP answers. On board 1 that
/// was 10 s after link-up (13 s into the main image), so a try's first
/// screens and CI-V answers had nobody to read them. DHCP still runs and
/// takes over if the lease says otherwise.
pub const NET_NOTE: usize = 0x7_1840;
const NET_MAGIC: &[u8; 8] = b"IHVNET01";

/// (address, prefix length, router) as a 24-byte note with a CRC.
pub fn net_note(addr: [u8; 4], prefix: u8, router: [u8; 4]) -> [u8; 24] {
    let mut b = [0u8; 24];
    b[..8].copy_from_slice(NET_MAGIC);
    b[8..12].copy_from_slice(&addr);
    b[12] = prefix;
    b[16..20].copy_from_slice(&router);
    let c = hv_core::crc32::update(0, &b[..20]);
    b[20..].copy_from_slice(&c.to_le_bytes());
    b
}

pub fn read_net_note(b: &[u8; 24]) -> Option<([u8; 4], u8, [u8; 4])> {
    if &b[..8] != NET_MAGIC || hv_core::crc32::update(0, &b[..20]).to_le_bytes() != b[20..24] || b[12] > 32 {
        return None;
    }
    Some((b[8..12].try_into().unwrap(), b[12], b[16..20].try_into().unwrap()))
}

/// A region core 3 may read (and for the SD card, write).
pub struct Region {
    pub addr: AtomicUsize,
    pub len: AtomicUsize,
}

impl Region {
    pub(crate) const fn new() -> Region {
        Region { addr: AtomicUsize::new(0), len: AtomicUsize::new(0) }
    }

    pub fn set(&self, addr: usize, len: usize) {
        self.addr.store(addr, Ordering::Relaxed);
        self.len.store(len, Ordering::Release);
    }

    pub fn get(&self) -> (usize, usize) {
        let len = self.len.load(Ordering::Acquire);
        (self.addr.load(Ordering::Relaxed), len)
    }
}

pub static FLASH: Region = Region::new();
pub static EEPROM: Region = Region::new();
/// The guest's RAM, as `read ram` sees it.
pub static RAM: Region = Region::new();
/// The guest's first external RAM window (the IC-9700's CS3 SDRAM at
/// 0x0c00_0000), as `read ext` sees it: OHS images keep their crash
/// breadcrumbs there, where `read ram` could not reach (9 Dec).
pub static EXT: Region = Region::new();
/// The RAM the SD card's blocks live in: its capacity, not the card's size.
pub static SD_RAM: Region = Region::new();
/// The LCD plane the radio scans out, and its geometry (width, height,
/// stride in bytes, RGB565); 0 until the firmware has set one up.
pub static LCD: Region = Region::new();
pub static LCD_GEOM: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];

/// The run's tag and the radio's name, set once before the network starts.
pub static TAG: Text = Text::new();
pub static RADIO: Text = Text::new();

pub struct Text {
    bytes: [AtomicU32; 16],
    len: AtomicUsize,
}

impl Text {
    pub(crate) const fn new() -> Text {
        Text { bytes: [const { AtomicU32::new(0) }; 16], len: AtomicUsize::new(0) }
    }

    pub fn set(&self, s: &[u8]) {
        let s = &s[..s.len().min(64)];
        for (i, w) in self.bytes.iter().enumerate() {
            let mut b = [0u8; 4];
            for (k, x) in b.iter_mut().enumerate() {
                *x = s.get(4 * i + k).copied().unwrap_or(0);
            }
            w.store(u32::from_le_bytes(b), Ordering::Relaxed);
        }
        self.len.store(s.len(), Ordering::Release);
    }

    pub fn get(&self, out: &mut [u8; 64]) -> usize {
        let n = self.len.load(Ordering::Acquire);
        for (i, w) in self.bytes.iter().enumerate() {
            out[4 * i..4 * i + 4].copy_from_slice(&w.load(Ordering::Relaxed).to_le_bytes());
        }
        n
    }
}

/// SD requests from core 3 to core 0: `SD_INSERT | blocks`, or `SD_EJECT`;
/// core 0 takes it (swaps 0 in) and reports the slot in `SD_STATE`.
pub static SD_REQUEST: AtomicU32 = AtomicU32::new(0);
pub const SD_INSERT: u32 = 1 << 31;
pub const SD_EJECT: u32 = 1 << 30;
/// 0: no card support; `SD_OUT`; or `SD_IN | blocks`.
pub static SD_STATE: AtomicU32 = AtomicU32::new(0);
pub const SD_OUT: u32 = 1 << 30;
pub const SD_IN: u32 = 1 << 31;

/// The flash writer's counters, published by core 0: erases, page programs.
pub static FLASH_ERASES: AtomicU32 = AtomicU32::new(0);
pub static FLASH_PROGRAMS: AtomicU32 = AtomicU32::new(0);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Which {
    Flash,
    Eeprom,
    Sd,
    Lcd,
    /// hv's own recent log (the Pi's UART ring; nothing on the Zero, which
    /// always has its serial cable).
    Log,
    /// The guest's on-chip RAM, offsets from its base (0x2000_0000 on the
    /// RZ/A1H): a radio's state read while it runs, without the `gdb`
    /// feature, which no longer fits beside picked, wifi and deck in the
    /// IC-705's slot (notes/ic705.md). Read only.
    Ram,
    /// The guest's first external RAM window, offsets from its base.
    Ext,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Cmd<'a> {
    #[cfg(feature="rtos")] Tasks(crate::rtos::Selection),
    #[cfg(feature="pidebug")] Debug(crate::debug::Command<'a>),
    #[cfg(feature = "fwtrace")]
    Trace(hv_core::fwtrace::Command<'a>),
    Auth(&'a [u8]),
    Host(&'a str),
    Panel(&'a str),
    Wifi(WifiCmd<'a>),
    IqList, IqStatus, IqStop, IqPlay { path: &'a str }, #[cfg(feature = "usb-audio")] UsbAudio(crate::usb_audio::Command),
    Perf,
    Timing,
    #[cfg(feature = "ic9700-regrank")] Regrank { phase: Option<u8> },
    BootMark { guest: usize },
    Boots { radio: Option<&'a str> },
    Info, #[cfg(feature = "usb-eth")] Net(crate::roles::Command), #[cfg(feature = "usb-eth")] Genet(crate::genet_ctl::Command),
    Boot { len: usize, crc: u32, tag: &'a [u8] },
    Read { which: Which, off: usize, len: usize },
    WriteSd { off: usize, len: usize, crc: u32 },
    Rsba1User { user: &'a [u8], len: usize },
    SdInsert { blocks: u32 },
    SdEject,
    Install { len: usize, crc: u32, tag: &'a [u8] },
    CardStatus,
    CardList { dir: &'a [u8] },
    CardGet { name: &'a [u8] },
    /// The stream controller (usb3.rs): its state, or a setting changed -
    /// which way its key pictures are turned (degrees clockwise), or its
    /// brightness (0-100).
    Deck { turn: Option<u16>, light: Option<u8> },
    /// Start a radio from the picker, or (`picker`) send a radio back.
    Pick { name: &'a [u8] },
    Put { path: &'a [u8], len: usize, crc: u32, tag: &'a [u8] },
    CardRemove { path: &'a [u8] },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WifiCmd<'a> {
    Status, List, Scan, ScanResults,
    /// Only lengths appear on command lines. Keys are raw request bodies.
    Add { len: usize },
    ApKey { len: usize },
    Priority { from: usize, to: usize },
    Forget { ssid: &'a [u8] },
}

/// The stream controller's settings, from the control port's `deck`
/// (any core 3 loop) to its driver (usb3.rs): the picture's turn in
/// quarter turns clockwise, and the brightness. Its state goes the other
/// way, as text for the reply.
/// A quarter turn clockwise (the sibling kernel's): a companion app's anticlockwise
/// layout looked upside down on the stream controller.
pub static DECK_TURN: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(1);
pub static DECK_LIGHT: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(60);
pub static DECK_STATE: Text = Text::new();

/// One command line, without its newline.
pub fn parse(line: &[u8]) -> Result<Cmd<'_>, &'static str> {
    if line.len() > LINE_MAX { return Err("command too long"); }
    let line = core::str::from_utf8(line).map_err(|_| "not text")?.trim_end_matches('\r');
    if line.bytes().any(|b| b < 32 && b != b'\t' || b == 127) {
        return Err("invalid command character");
    }
    if let Some(command) = line.strip_prefix("panel ") {
        if command.is_empty() || command.len() > 63 || command.bytes().any(|b| !(32..=126).contains(&b)) {
            return Err("invalid panel command");
        }
        return Ok(Cmd::Panel(command));
    }
    if line == "tx status" || line.starts_with("txcap ") {
        if line.len() > 63 { return Err("invalid panel command"); }
        return Ok(Cmd::Panel(line));
    }
    #[cfg(feature="rtos")]
    if line=="tasks" || line.starts_with("tasks ") {return crate::rtos::parse(line).map(Cmd::Tasks);}
    #[cfg(feature="pidebug")]
    if crate::debug::recognizes(line) && (line!="trace stop" || !cfg!(feature="fwtrace")) {return crate::debug::parse(line).map(Cmd::Debug);}
    #[cfg(feature = "fwtrace")]
    if let Some(rest) = line.strip_prefix("trace ") {
        return hv_core::fwtrace::parse(rest).map(Cmd::Trace);
    }
    if let Some(path) = line.strip_prefix("iq play ") {
        if path.is_empty() || path.len() > 192 || path.bytes().any(|b| b < 32) { return Err("invalid recording path"); }
        return Ok(Cmd::IqPlay { path });
    }
    if let Some(ssid) = line.strip_prefix("wifi forget ") {
        if ssid.is_empty() || ssid.len() > 68 { return Err("wifi forget SSID (or hex:HEXSSID)"); }
        return Ok(Cmd::Wifi(WifiCmd::Forget { ssid: ssid.as_bytes() }));
    }
    if let Some(pin)=line.strip_prefix("auth ") {if !(1..=64).contains(&pin.len())||!pin.bytes().all(|b|(32..=126).contains(&b)){return Err("invalid authentication request");}return Ok(Cmd::Auth(pin.as_bytes()));}
    if matches!(line,"settings"|"settings get"|"diagnostics"|"card check") || ["update ","cw-input ","net ip ","net hostname ","audio ","display ","access ","startup ","clock ","rf ","system "].iter().any(|p|line.starts_with(p)) {return Ok(Cmd::Host(line));}
    #[cfg(feature="usb-gps")] if line=="gps status" {return Ok(Cmd::Host(line));} let mut w = line.split_ascii_whitespace();
    let num = |s: Option<&str>| s.and_then(|s| s.parse::<usize>().ok()).ok_or("bad number");
    let hex = |s: Option<&str>| s.and_then(|s| u32::from_str_radix(s, 16).ok()).ok_or("bad CRC");
    let which = |s: Option<&str>| match s {
        Some("flash") => Ok(Which::Flash),
        Some("eeprom") => Ok(Which::Eeprom),
        Some("sd") => Ok(Which::Sd),
        Some("lcd") => Ok(Which::Lcd),
        Some("log") => Ok(Which::Log),
        Some("ram") => Ok(Which::Ram),
        Some("ext") => Ok(Which::Ext),
        _ => Err("flash, eeprom, sd, lcd, log, ram or ext"),
    };
    let c = match w.next() {
        Some("wifi") => Cmd::Wifi(match w.next() {
            Some("status") => WifiCmd::Status,
            Some("priority") => WifiCmd::Priority{from:num(w.next())?,to:num(w.next())?},
            Some("list") => WifiCmd::List,
            Some("scan") => match w.next() {
                None => WifiCmd::Scan,
                Some("results") => WifiCmd::ScanResults,
                _ => return Err("wifi scan [results]"),
            },
            Some("add") => WifiCmd::Add { len: num(w.next())? },
            Some("ap-key") => WifiCmd::ApKey { len: num(w.next())? },
            _ => return Err("wifi status|scan|list|add LEN|forget SSID|ap-key LEN"),
        }),
        Some("iq") => match w.next() {
            Some("ls") => Cmd::IqList, Some("status") => Cmd::IqStatus, Some("stop") => Cmd::IqStop,
            _ => return Err("iq ls|play PATH|stop|status"),
        }, #[cfg(feature = "usb-audio")] Some("usbaudio") => Cmd::UsbAudio(crate::usb_audio::parse(&mut w)?),
        #[cfg(feature = "usb-audio")]
        Some("usb") => match w.next() {
            Some("audio") => Cmd::UsbAudio(crate::usb_audio::parse(&mut w)?),
            _ => return Err("use usb audio [info|status|restart]"),
        },
        Some("perf") => Cmd::Perf,
        Some("timing") => Cmd::Timing,
        #[cfg(feature = "ic9700-regrank")] Some("regrank") => Cmd::Regrank { phase: crate::regrank::parse_args(&mut w)? },
        Some("boots") if w.clone().next()==Some("mark") => {
            w.next(); if w.next()!=Some("operate") {return Err("boots mark operate [0|1]");}
            let guest=match w.next() {None|Some("0")=>0,Some("1")=>1,_=>return Err("boots mark operate [0|1]")};Cmd::BootMark {guest}
        },
        Some("boots") => { let radio=w.next(); if radio.is_some_and(|n|!cardstore::store::valid_name(n)) {return Err("boots [radio-name]");} Cmd::Boots {radio} },
        Some("info") => Cmd::Info, #[cfg(feature = "usb-eth")] Some("net") => Cmd::Net(crate::roles::parse(&mut w)?), #[cfg(feature = "usb-eth")] Some("genet") => Cmd::Genet(crate::genet_ctl::parse(&mut w)?),
        Some("boot") => {
            let (len, crc) = (num(w.next())?, hex(w.next())?);
            let tag = w.next().ok_or("no tag")?;
            Cmd::Boot { len, crc, tag: tag.as_bytes() }
        }
        Some("read") => Cmd::Read { which: which(w.next())?, off: num(w.next())?, len: num(w.next())? },
        Some("write") => {
            if which(w.next())? != Which::Sd {
                return Err("only the SD card is writable");
            }
            Cmd::WriteSd { off: num(w.next())?, len: num(w.next())?, crc: hex(w.next())? }
        }
        Some("rsba1") => {
            if w.next() != Some("user") { return Err("rsba1 user NAME LEN, followed by password bytes"); }
            let user = w.next().ok_or("no username")?;
            let len = num(w.next())?;
            if user.is_empty() || user.len()>16 || !user.bytes().all(|b| (33..=126).contains(&b)) || !(1..=16).contains(&len) {
                return Err("login must be 1 to 16 printable ASCII bytes");
            }
            Cmd::Rsba1User { user: user.as_bytes(), len }
        }
        Some("sd") => match w.next() {
            Some("insert") => Cmd::SdInsert { blocks: num(w.next())?.try_into().map_err(|_| "bad block count")? },
            Some("eject") => Cmd::SdEject,
            _ => return Err("sd insert BLOCKS, or sd eject"),
        },
        Some("install") => {
            let (len, crc) = (num(w.next())?, hex(w.next())?);
            let tag = w.next().ok_or("no tag")?;
            Cmd::Install { len, crc, tag: tag.as_bytes() }
        }
        Some("card") => match w.next() {
            Some("status") => Cmd::CardStatus,
            Some("ls") => Cmd::CardList { dir: w.next().unwrap_or("/").as_bytes() },
            Some("get") => Cmd::CardGet { name: w.next().ok_or("card get NAME")?.as_bytes() },
            Some("rm") => Cmd::CardRemove { path: w.next().ok_or("card rm radios/NAME.img")?.as_bytes() },
            _ => return Err("card status, card ls, card get NAME or card rm radios/FILE"),
        },
        Some("deck") => match w.next() {
            None => Cmd::Deck { turn: None, light: None },
            Some("turn") => match num(w.next())? {
                t @ (0 | 90 | 180 | 270) => Cmd::Deck { turn: Some(t as u16), light: None },
                _ => return Err("deck turn 0, 90, 180 or 270"),
            },
            Some("light") => match num(w.next())? {
                l @ 0..=100 => Cmd::Deck { turn: None, light: Some(l as u8) },
                _ => return Err("deck light 0 to 100"),
            },
            _ => return Err("deck, deck turn DEGREES or deck light 0-100"),
        },
        Some("pick") => match w.next() {
            Some(n) if n == "picker" || input::tiles::find(n).is_some() => Cmd::Pick { name: n.as_bytes() },
            _ => return Err("pick ic7300|ic9700|ic705|ic7610, or pick picker"),
        },
        Some("put") => {
            let path = w.next().ok_or("put radios/NAME.img|debug/dialogs.txt|debug/config.txt LEN CRC TAG")?;
            let (len, crc) = (num(w.next())?, hex(w.next())?);
            let tag = w.next().ok_or("no tag")?;
            Cmd::Put { path: path.as_bytes(), len, crc, tag: tag.as_bytes() }
        }
        _ => return Err("unknown command"),
    };
    if w.next().is_some() {
        return Err("too many words");
    }
    Ok(c)
}

/// Whether `[off, off + len)` lies inside a region `size` long.
pub fn within(off: usize, len: usize, size: usize) -> bool {
    off.checked_add(len).is_some_and(|e| e <= size)
}

/// Validate before cache maintenance, CRC calculation or creating a slice.
/// `addr` is a registered host region, never a client supplied pointer.
pub fn read_address(which: Which, addr: usize, size: usize, off: usize, len: usize) -> Result<usize, &'static str> {
    let limit = match which {
        Which::Lcd => LCD_READ_MAX,
        Which::Log => LOG_READ_MAX,
        Which::Ram | Which::Ext => RAM_READ_MAX,
        _ => isize::MAX as usize,
    };
    if len > limit { return Err("read too large; request smaller chunks"); }
    if addr == 0 || size == 0 || !within(off, len, size) {
        return Err("out of range");
    }
    let start = addr.checked_add(off).ok_or("out of range")?;
    start.checked_add(len).ok_or("out of range")?;
    Ok(start)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_parse() {
        assert_eq!(parse(b"panel press MENU"), Ok(Cmd::Panel("press MENU")));
        assert_eq!(parse(b"panel tap 100 20"), Ok(Cmd::Panel("tap 100 20")));
        assert!(!writes(&Cmd::Panel("status")));
        assert_eq!(parse(b"panel status"), Ok(Cmd::Panel("status")));
        assert!(parse(b"panel ").is_err());
        assert!(parse(b"panel press MENU\nptt 1").is_err());
        assert!(parse(b"panel tap\t100 20").is_err());
        assert_eq!(parse(b"info"), Ok(Cmd::Info));
        assert_eq!(parse(b"tx status"), Ok(Cmd::Panel("tx status")));
        assert_eq!(parse(b"txcap start"), Ok(Cmd::Panel("txcap start")));
        assert_eq!(parse(b"txcap read 128"), Ok(Cmd::Panel("txcap read 128")));
        assert_eq!(parse(b"timing"), Ok(Cmd::Timing));
        assert!(!writes(&parse(b"timing").unwrap()));
        assert!(parse(b"timing reset").is_err());
        assert_eq!(parse(b"perf\r"), Ok(Cmd::Perf));
        assert!(!writes(&Cmd::Perf));
        assert!(parse(b"perf reset").is_err());
        assert_eq!(parse(b"deck"), Ok(Cmd::Deck { turn: None, light: None }));
        assert_eq!(parse(b"pick ic9700"), Ok(Cmd::Pick { name: b"ic9700" }));
        assert!(parse(b"pick").is_err());
        assert_eq!(parse(b"deck turn 270"), Ok(Cmd::Deck { turn: Some(270), light: None }));
        assert_eq!(parse(b"deck light 40"), Ok(Cmd::Deck { turn: None, light: Some(40) }));
        assert!(parse(b"deck turn 45").is_err() && parse(b"deck light 101").is_err() && parse(b"deck x").is_err());
        assert_eq!(parse(b"boot 1024 deadBEEF run-1\r"), Ok(Cmd::Boot { len: 1024, crc: 0xdead_beef, tag: b"run-1" }));
        assert_eq!(parse(b"read flash 0 16777216"), Ok(Cmd::Read { which: Which::Flash, off: 0, len: 16 << 20 }));
        assert_eq!(parse(b"read log 0 65536"), Ok(Cmd::Read { which: Which::Log, off: 0, len: 64 << 10 }));
        assert_eq!(parse(b"read ram 4822016 64"), Ok(Cmd::Read { which: Which::Ram, off: 0x49_9400, len: 64 }));
        assert_eq!(parse(b"write sd 512 1024 0"), Ok(Cmd::WriteSd { off: 512, len: 1024, crc: 0 }));
        assert_eq!(parse(b"sd insert 131072"), Ok(Cmd::SdInsert { blocks: 131072 }));
        assert_eq!(parse(b"sd eject"), Ok(Cmd::SdEject));
        assert!(parse(b"write flash 0 1 0").is_err(), "the flash is the radio's to write");
        assert!(parse(b"boot 10 zz t").is_err());
        assert!(parse(b"boot 10 0").is_err(), "a boot names the run it replaces");
        assert_eq!(parse(b"install 2048 0000abcd run-2"), Ok(Cmd::Install { len: 2048, crc: 0xabcd, tag: b"run-2" }));
        assert!(parse(b"install 2048 0000abcd").is_err(), "an install names the run it replaces, as a boot does");
        assert_eq!(parse(b"card status"), Ok(Cmd::CardStatus));
        assert_eq!(parse(b"card check"), Ok(Cmd::Host("card check")));
        assert_eq!(parse(b"card ls"), Ok(Cmd::CardList { dir: b"/" }));
        assert_eq!(parse(b"card ls linux"), Ok(Cmd::CardList { dir: b"linux" }));
        assert_eq!(parse(b"card get config.txt"), Ok(Cmd::CardGet { name: b"config.txt" }));
        assert!(parse(b"card get").is_err());
        assert!(parse(b"card put x").is_err(), "the card is written by install and put alone");
        assert_eq!(
            parse(b"put radios/ic7300.img 3000 0000abcd run-3"),
            Ok(Cmd::Put { path: b"radios/ic7300.img", len: 3000, crc: 0xabcd, tag: b"run-3" })
        );
        assert!(parse(b"put radios/ic7300.img 3000 0000abcd").is_err(), "a put names the run, as an install does");
        assert_eq!(parse(b"card rm radios/ic705.eep"), Ok(Cmd::CardRemove { path: b"radios/ic705.eep" }));
        assert!(parse(b"card rm").is_err());
        assert!(parse(b"info extra").is_err());
        assert!(parse(b"reboot").is_err());
    }

    #[test]
    fn the_net_note_round_trips_and_rejects_damage() {
        let mut n = net_note([192, 168, 1, 10], 24, [192, 168, 1, 1]);
        assert_eq!(read_net_note(&n), Some(([192, 168, 1, 10], 24, [192, 168, 1, 1])));
        n[9] ^= 1;
        assert_eq!(read_net_note(&n), None);
        assert_eq!(read_net_note(&[0; 24]), None);
    }

    #[test]
    fn ranges() {
        assert!(within(0, 16, 16));
        assert!(!within(1, 16, 16));
        assert!(!within(usize::MAX, 2, 16));
    }

    #[test]
    fn text_round_trips() {
        let t = Text::new();
        t.set(b"fw-ic9700-201500-1234");
        let mut b = [0; 64];
        let n = t.get(&mut b);
        assert_eq!(&b[..n], b"fw-ic9700-201500-1234");
    }
}

/// The Wi-Fi interface's address across a reset (the Pi's `wifi`
/// feature, wifi3.rs): NET_NOTE's format and reasons, its own magic, the
/// next 32 bytes along. Kept apart so neither interface ever starts on
/// the other's address: both are usually on the same LAN.
pub const WIFI_NOTE: usize = NET_NOTE + 0x20;
const WIFI_MAGIC: &[u8; 8] = b"IHVWIF01";

pub fn wifi_note(addr: [u8; 4], prefix: u8, router: [u8; 4]) -> [u8; 24] {
    let mut b = net_note(addr, prefix, router);
    b[..8].copy_from_slice(WIFI_MAGIC);
    let c = hv_core::crc32::update(0, &b[..20]);
    b[20..].copy_from_slice(&c.to_le_bytes());
    b
}

pub fn read_wifi_note(b: &[u8; 24]) -> Option<([u8; 4], u8, [u8; 4])> {
    if &b[..8] != WIFI_MAGIC {
        return None;
    }
    let mut c = *b;
    c[..8].copy_from_slice(NET_MAGIC);
    let crc = hv_core::crc32::update(0, &c[..20]);
    c[20..].copy_from_slice(&crc.to_le_bytes());
    // The CRC is over the note as written, magic included.
    if hv_core::crc32::update(0, &b[..20]).to_le_bytes() != b[20..24] {
        return None;
    }
    read_net_note(&c)
}

#[cfg(test)]
mod wifi_note_tests {
    use super::*;

    #[test]
    fn a_wifi_note_round_trips_and_is_never_read_as_the_ethernet_one() {
        let n = wifi_note([192, 168, 1, 77], 24, [192, 168, 1, 1]);
        assert_eq!(read_wifi_note(&n), Some(([192, 168, 1, 77], 24, [192, 168, 1, 1])));
        assert_eq!(read_net_note(&n), None);
        let e = net_note([192, 168, 1, 205], 24, [192, 168, 1, 1]);
        assert_eq!(read_wifi_note(&e), None);
        let mut bad = n;
        bad[9] ^= 1;
        assert_eq!(read_wifi_note(&bad), None);
    }
}

/// USB Ethernet's own CRC note, separate from GENET and Wi-Fi.
#[cfg(feature = "usb-eth")]
pub const USB_NOTE: usize = NET_NOTE + 0x40;
#[cfg(feature = "usb-eth")]
pub fn usb_note(addr: [u8; 4], prefix: u8, router: [u8; 4]) -> [u8; 24] {
    let mut b = net_note(addr, prefix, router);
    b[..8].copy_from_slice(b"IHVUSB01");
    let crc = hv_core::crc32::update(0, &b[..20]); b[20..].copy_from_slice(&crc.to_le_bytes()); b
}
#[cfg(feature = "usb-eth")]
pub fn read_usb_note(b: &[u8; 24]) -> Option<([u8; 4], u8, [u8; 4])> {
    if &b[..8] != b"IHVUSB01" || hv_core::crc32::update(0, &b[..20]).to_le_bytes() != b[20..] || b[12] > 32 { return None; }
    Some((b[8..12].try_into().ok()?, b[12], b[16..20].try_into().ok()?))
}

#[cfg(test)]
mod iq_tests {
    use super::*;
    #[test]
    fn commands_and_paths_with_spaces() {
        assert_eq!(parse(b"iq ls"),Ok(Cmd::IqList));assert_eq!(parse(b"iq status"),Ok(Cmd::IqStatus));assert_eq!(parse(b"iq stop"),Ok(Cmd::IqStop));
        assert_eq!(parse(b"iq play Kiwi recordings/20m CW.wav"),Ok(Cmd::IqPlay {path:"Kiwi recordings/20m CW.wav"}));
        assert!(parse(b"iq play").is_err());assert!(parse(b"iq ls extra").is_err());assert!(parse(b"iq play a\tfile.wav").is_err());
    }
}

#[cfg(all(test, feature = "fwtrace"))]
mod trace_tests {
    use super::*;
    use hv_core::fwtrace::{Command, Trace};
    #[test]
    fn trace_and_firmware_mutations_share_the_access_policy() {
        let mut policy = cardstore::settings::Settings::default();
        let peer = [10, 0, 0, 2];
        let mut session = crate::access::Session::new();
        for line in [
            "trace start", "trace stop", "trace mark checkpoint", "trace dump",
            "boot 4 0 test", "install 4 0 test", "put radios/ic7300.img 4 0 test",
            "write sd 0 4 0", "sd eject", "sd insert 1",
        ] {
            let cmd = parse(line.as_bytes()).unwrap();
            assert!(writes(&cmd), "{line}");
            assert!(session.allowed_with(&policy, peer, 0), "Open: {line}");
        }
        policy.access = 1;
        policy.pin = cardstore::settings::Text::new("invented-42").unwrap();
        assert!(!session.allowed_with(&policy, peer, 1));
        assert!(!session.authenticate_with(&policy, b"wrong", 1));
        assert!(!session.allowed_with(&policy, peer, 1));
        assert!(session.authenticate_with(&policy, b"invented-42", 1));
        assert!(session.allowed_with(&policy, peer, 1));
        assert!(!crate::access::Session::new().allowed_with(&policy, peer, 1));
        assert!(!session.allowed_with(&policy, peer, 2), "policy revokes old PIN");
        policy.access = 2;
        policy.host_count = 1;
        policy.hosts[0] = peer;
        assert!(session.allowed_with(&policy, peer, 3));
        assert!(!session.allowed_with(&policy, [10, 0, 0, 3], 3));
    }
    #[test]
    fn control_commands_apply_to_the_same_timer_engine() {
        let trace = Trace::<4>::new(); trace.enable(1000);
        for (tick, line) in [(100,b"trace start".as_slice()),(101,b"trace mark checkpoint 1"),(102,b"trace stop"),(103,b"trace dump")] {
            let Cmd::Trace(c) = parse(line).unwrap() else { panic!() };
            trace.request(c).unwrap(); trace.service(tick);
            let size = trace.response().unwrap().unwrap();
            if c == Command::Dump { assert_eq!(size,64+88); }
            trace.release();
        }
        for bad in [b"trace".as_slice(),b"trace start extra",b"trace mark",b"trace mark x\ny",b"trace dump junk"] { assert!(parse(bad).is_err()); }
        assert_eq!(parse(b"trace mark menu ready\r"),Ok(Cmd::Trace(Command::Mark("menu ready"))));
    }
}
/// Cached status for the local control transport, which cannot wait on the guest.
/// Network `panel status` goes through the owner and includes native status.
pub fn panel_status(out: &mut impl core::fmt::Write) -> core::fmt::Result {
    let leds = input::share::PANEL.leds();
    let radio = if leds.known == 7 { "ic7300" } else { "unknown" };
    writeln!(out, "ok radio={radio} {leds}")
}

/// Classify mutations for tooling. The existing network access gate also
/// applies to read operations before command dispatch.
pub fn writes(cmd:&Cmd<'_>)->bool {match cmd {
    #[cfg(feature = "ic9700-regrank")] Cmd::Regrank {..}=>false,
    #[cfg(feature="rtos")] Cmd::Tasks(_)=>false,
    #[cfg(feature="pidebug")] Cmd::Debug(c)=>crate::debug::writes(*c),
    Cmd::Panel("status") => false,
    Cmd::Boots {..}|Cmd::Timing|Cmd::Perf|Cmd::Auth(_)|Cmd::Info|Cmd::Read{..}|Cmd::CardStatus|Cmd::CardList{..}|Cmd::CardGet{..}|Cmd::IqList|Cmd::IqStatus=>false,
    #[cfg(feature="usb-gps")] Cmd::Host("gps status")=>false, Cmd::Host(s)=> !matches!(*s,"cw-input list"|"cw-input status"|"settings"|"settings get"|"diagnostics"|"audio status"|"display status"|"access status"|"startup status"|"clock status"|"rf status"|"system status"|"system log"),
    Cmd::Wifi(WifiCmd::Status|WifiCmd::List|WifiCmd::ScanResults)=>false,
    Cmd::Deck{turn:None,light:None}=>false, #[cfg(feature = "usb-audio")] Cmd::UsbAudio(crate::usb_audio::Command::Status | crate::usb_audio::Command::TapRead(_))=>false,
    #[cfg(feature="usb-eth")] Cmd::Net(crate::roles::Command::Roles)=>false,
    #[cfg(feature="usb-eth")] Cmd::Genet(crate::genet_ctl::Command::Status)=>false,
    _=>true,
}}

impl core::fmt::Debug for Cmd<'_> {fn fmt(&self,f:&mut core::fmt::Formatter<'_>)->core::fmt::Result{f.write_str("control command (fields redacted)")}}
