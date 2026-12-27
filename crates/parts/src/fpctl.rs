//! The front-panel control protocol every radio shares: ASCII command lines
//! in, one reply line out per command, `ok ...` or `err <reason>`. A radio
//! supplies its control tables and actions through [`Radio`]; the transport
//! (a socket, USB serial, a gamepad's own mapping) is left to whoever owns
//! one, and only moves bytes in and reply lines out.
//!
//! Written from the protocol's description (icom-emu machines/ic7300/README.md,
//! "The front-panel control socket") and from what its clients send and
//! expect back (tools/fp.py, webpanel.py, fpctl_check.py), so that those
//! clients and the Mac app run against this unchanged. Verbs:
//!
//! ```text
//! list                     ok keys=A,B,.. encoders=.. pots=..
//! key NAME 1|0             level
//! press NAME [MS]          down, up MS guest ms later (300); replies at once
//! hold NAME                down for 1500 guest ms; replies after the release
//! enc NAME ±N [exact]      turn N counts (the radio spreads big turns)
//! pot NAME 0..255
//! touch X Y | release      finger down or moved / lifted
//! tap X Y [MS]             touch for 150 guest ms (or MS); replies after the lift
//! power 1|0                POWER held (lets go by itself after 30 s) / let go
//! ptt 1|0                  a state the radio is pushed to, not a push
//! status                   ok radio=.. power-led= ptt= transmitting= keys= touch= vms= tx-known= panel-v=1 leds=HH leds-known=HH
//! ```
//!
//! Anything else goes to [`Radio::radio_verb`], which is where a radio's
//! byte-level verbs live (`get`, `w`, `bit`, three-argument `hold`, ...);
//! a radio without them answers `err unknown command`, which is what fp.py
//! takes to mean "time the hold yourself".
//!
//! Decisions worth knowing:
//!
//! - **Replies stay in command order.** A verb that replies late (`hold`
//!   NAME, `tap`) stops the parser until it has; lines that arrive meanwhile
//!   wait in the input buffer, and when that is full [`Fpctl::input`] takes
//!   no more bytes, so the transport stops reading - backpressure rather
//!   than a reply queue that could overflow.
//! - **Timed releases are on the guest's clock**, the `now_ns` every call
//!   carries, because the firmware times a long press on its own clock and
//!   that runs at its own pace relative to ours.
//! - **The latest command for a key wins.** `key NAME 0|1` cancels a pending
//!   timed release of that key, and a second `press` moves its release;
//!   otherwise a stale timer from an earlier press would let go of a key a
//!   later command meant to keep down.
//! - **`ptt` pursues a state.** It pushes the radio's TRANSMIT toggle only
//!   while the radio's own transmit state differs, waits for the firmware to
//!   react, and pushes again until it matches (a few tries at most, so an
//!   inhibited radio is not toggled for ever). Once the state matches the
//!   pursuit ends: if something else (CI-V) later ends the transmission,
//!   `ptt 1` from before does not start it again, and `ptt 0` never keys.
//! - **Names fold** to the table's spelling: case-insensitive, with `.`, `/`,
//!   `-`, `_` and space all one separator (runs collapse, ends trim), and
//!   `Δ` read as `DELTA_`, so `M.SCOPE`, `m_scope`, `ΔTX` and `delta-tx` are
//!   all ids. Aliases are listed per radio, never derived by splitting a
//!   name, so `SQL` is not `RF_SQL`.
//! - No allocation: fixed buffers, and the reply is written into [`Reply`].

use core::fmt::{self, Write};

/// `press` without MS.
pub const PRESS_MS: u32 = 300;
/// `hold NAME`: the firmware's long press is 1 s; half a second more so
/// that a poll or two late still counts it.
pub const HOLD_MS: u32 = 1500;
/// `tap X Y` without MS: long enough for the firmware's touch scan to see
/// it. A touch the firmware must see *held* - the IC-9700 updater's YES
/// counts a second of its own ticks - gives MS instead, so the lift is on
/// the same guest clock as those ticks. Before this a script timed such a
/// hold itself (`touch`, a sleep on the harness's clock, `release`), and
/// which clock that was depended on the runner and the QEMU clock mode.
pub const TAP_MS: u32 = 150;
/// A held POWER lets go by itself after this, so a client that dies with
/// POWER down does not leave the radio's power switch held.
pub const POWER_MAX_MS: u32 = 30_000;
/// `ptt`: how long one push of the TRANSMIT toggle is held, and how long
/// after it the radio has to show the new state before the next push. The
/// settle time is generous: a push too soon would toggle it straight back.
pub const PTT_PUSH_MS: u32 = 150;
pub const PTT_SETTLE_MS: u32 = 1000;
/// Pushes before `ptt` gives up on a radio that will not follow.
pub const PTT_TRIES: u8 = 4;

const NS_PER_MS: u64 = 1_000_000;
/// Longest command line; a longer one is answered `err line too long`.
pub const LINE_MAX: usize = 512;
/// Longest reply line (a `list` of a big panel fits several times over).
pub const REPLY_MAX: usize = 1024;
/// Longest control name after folding.
pub const NAME_MAX: usize = 32;
const ARGS_MAX: usize = 8;
const TIMERS: usize = 16;
/// Stands in the input buffer for a line that was too long, so that its
/// error reply keeps its place in the reply order.
const TOO_LONG: u8 = 0x01;

/// Why a command failed: the text after `err `.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    UnknownCommand,
    Usage,
    Range,
    UnknownKey,
    UnknownEncoder,
    UnknownPot,
    /// Every timer slot is taken (too many timed presses at once).
    Busy,
    /// The radio has no such control (a `ptt` without a TRANSMIT key).
    Unsupported,
    TxRefused,
    LineTooLong,
    ReplyTooLong,
}

impl Error {
    pub fn reason(self) -> &'static str {
        match self {
            Error::UnknownCommand => "unknown command",
            Error::Usage => "usage",
            Error::Range => "range",
            Error::UnknownKey => "unknown key",
            Error::UnknownEncoder => "unknown encoder",
            Error::UnknownPot => "unknown pot",
            Error::Busy => "busy",
            Error::Unsupported => "unsupported",
            Error::TxRefused => "TX safety: refused",
            Error::LineTooLong => "line too long",
            Error::ReplyTooLong => "reply too long",
        }
    }
}

/// One reply line, without its newline. It starts as `ok`; a verb appends
/// its fields (each with its own leading space) with `write!`.
pub struct Reply {
    buf: [u8; REPLY_MAX],
    len: usize,
    overflow: bool,
}

impl Reply {
    pub fn new() -> Reply {
        let mut r = Reply { buf: [0; REPLY_MAX], len: 0, overflow: false };
        let _ = r.write_str("ok");
        r
    }

    pub fn error(e: Error) -> Reply {
        let mut r = Reply { buf: [0; REPLY_MAX], len: 0, overflow: false };
        let _ = write!(r, "err {}", e.reason());
        r
    }

    pub fn as_str(&self) -> &str {
        // Only whole &strs are ever appended, so this cannot fail.
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    pub fn overflowed(&self) -> bool {
        self.overflow
    }
}

impl Default for Reply {
    fn default() -> Self {
        Reply::new()
    }
}

impl Write for Reply {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let b = s.as_bytes();
        if self.len + b.len() > REPLY_MAX {
            self.overflow = true;
            return Err(fmt::Error);
        }
        self.buf[self.len..self.len + b.len()].copy_from_slice(b);
        self.len += b.len();
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Key,
    Encoder,
    Pot,
}

/// Another name for a control: `name` already folded (upper case, `_`).
pub struct Alias {
    pub name: &'static str,
    pub kind: Kind,
    pub id: u8,
}

/// What a radio has. Ids are indices into `keys`, `encoders` and `pots`,
/// whose names are the canonical, folded spellings `list` prints.
pub struct Tables {
    /// `status`'s `radio=`.
    pub radio: &'static str,
    pub keys: &'static [&'static str],
    pub encoders: &'static [&'static str],
    pub pots: &'static [&'static str],
    pub aliases: &'static [Alias],
    /// The key `power` holds.
    pub power: Option<u8>,
    /// The toggle `ptt` pushes.
    pub transmit: Option<u8>,
}

impl Tables {
    /// The id of a control of `kind` called `name`, in any spelling.
    pub fn lookup(&self, kind: Kind, name: &str) -> Option<usize> {
        let mut buf = [0u8; NAME_MAX];
        let n = fold(name, &mut buf)?;
        let table = match kind {
            Kind::Key => self.keys,
            Kind::Encoder => self.encoders,
            Kind::Pot => self.pots,
        };
        if let Some(i) = table.iter().position(|t| t.as_bytes() == n) {
            return Some(i);
        }
        self.aliases
            .iter()
            .find(|a| a.kind == kind && a.name.as_bytes() == n)
            .map(|a| a.id as usize)
    }
}

/// Fold a control name to the tables' spelling (see the module notes).
/// None if it cannot be a name: too long, or a character no name has.
pub fn fold<'a>(name: &str, out: &'a mut [u8; NAME_MAX]) -> Option<&'a [u8]> {
    let mut n = 0;
    let mut push = |out: &mut [u8; NAME_MAX], b: u8| -> Option<()> {
        if b == b'_' && (n == 0 || out[n - 1] == b'_') {
            return Some(());
        }
        *out.get_mut(n)? = b;
        n += 1;
        Some(())
    };
    for c in name.chars() {
        match c {
            'Δ' | 'δ' => {
                for &b in b"DELTA_" {
                    push(out, b)?;
                }
            }
            '.' | '/' | '-' | '_' | ' ' => push(out, b'_')?,
            c if c.is_ascii_alphanumeric() => push(out, c.to_ascii_uppercase() as u8)?,
            _ => return None,
        }
    }
    while n > 0 && out[n - 1] == b'_' {
        n -= 1;
    }
    (n > 0).then_some(&out[..n])
}

/// A signed decimal, with an optional `+`.
pub fn parse_i32(s: &str) -> Result<i32, Error> {
    let s = s.strip_prefix('+').unwrap_or(s);
    s.parse::<i32>().map_err(|_| Error::Usage)
}

/// An unsigned decimal.
pub fn parse_u32(s: &str) -> Result<u32, Error> {
    if s.starts_with('+') {
        return Err(Error::Usage);
    }
    s.parse::<u32>().map_err(|_| Error::Usage)
}

/// Hex, with or without `0x`: fp.py sends `0d`, webpanel.py `d`.
pub fn parse_hex(s: &str) -> Result<u32, Error> {
    let s = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")).unwrap_or(s);
    if s.is_empty() || s.starts_with('+') {
        return Err(Error::Usage);
    }
    u32::from_str_radix(s, 16).map_err(|_| Error::Usage)
}

/// `1` or `0`, and nothing else.
pub fn parse_level(s: &str) -> Result<bool, Error> {
    match s {
        "1" => Ok(true),
        "0" => Ok(false),
        _ => Err(Error::Usage),
    }
}

/// What a radio does with the verbs. The dispatcher keeps the protocol's
/// timing (presses, holds, taps, the POWER limit, the PTT pursuit); the
/// radio only sets levels and answers questions about its state.
pub trait Radio {
    fn tables(&self) -> &'static Tables;
    /// A named control can exist in the panel manifest before its board
    /// input is implemented. Reject it before scheduling releases or PTT.
    fn supports(&self, _kind: Kind, _id: usize) -> bool {
        true
    }
    fn supports_touch(&self) -> bool {
        true
    }
    fn key(&mut self, now_ns: u64, id: usize, down: bool);
    fn key_down(&self, id: usize) -> bool;
    /// Turn `n` counts, + clockwise. Spreading a big turn so that every
    /// count arrives is the radio's job: only it knows the firmware's clamp.
    fn turn(&mut self, now_ns: u64, id: usize, n: i32);
    fn pot(&mut self, now_ns: u64, id: usize, value: u8);
    /// Pot `id`'s value as the radio has it, for a client that draws the
    /// panel (the 3D radio's knobs). None if the radio does not say.
    fn pot_value(&self, _id: usize) -> Option<u8> {
        None
    }
    /// Finger down or moved at LCD pixel (x, y), or lifted.
    fn touch(&mut self, now_ns: u64, at: Option<(i32, i32)>);
    fn touching(&self) -> Option<(u16, u16)>;
    fn power_led(&self) -> bool;
    /// Firmware panel outputs. Unsupported models stay unknown.
    fn leds(&self) -> radio3d::leds::Leds { radio3d::leds::Leds::UNKNOWN }
    /// The firmware's transmit state, also while transmit is inhibited.
    fn ptt(&self) -> bool;
    /// Whether RF is coming out.
    fn transmitting(&self) -> bool;
    /// Whether both TX readbacks above are implemented by the model.
    /// A placeholder false must never be used as evidence of inactivity.
    fn tx_state_known(&self) -> bool {
        false
    }
    /// A verb the shared set does not know. None if the radio does not know
    /// it either.
    fn radio_verb(
        &mut self,
        _now_ns: u64,
        _verb: &str,
        _args: &[&str],
        _reply: &mut Reply,
    ) -> Option<Result<(), Error>> {
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum Action {
    KeyUp(u8),
    TouchUp,
    PttCheck,
}

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
struct Timer {
    due_ns: u64,
    action: Action,
    /// The deferred reply is sent when this fires.
    reply: bool,
}

enum Done {
    Reply,
    Deferred,
    Nothing,
}

/// The protocol's state between commands: buffered input, the timers, and
/// the PTT pursuit. Every call takes the radio it acts on, so the radio's
/// models need not be owned here or borrowed for longer than a call.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Fpctl {
    receive_only: bool,
    line: [u8; LINE_MAX],
    len: usize,
    discarding: bool,
    timers: [Option<Timer>; TIMERS],
    /// A deferred reply is outstanding; later lines wait.
    waiting: bool,
    ptt_target: Option<bool>,
    ptt_tries: u8,
}

impl Default for Fpctl {
    fn default() -> Self {
        Fpctl::new()
    }
}

impl Fpctl {
    pub fn new() -> Fpctl {
        Fpctl {
            receive_only: false,
            line: [0; LINE_MAX],
            len: 0,
            discarding: false,
            timers: [None; TIMERS],
            waiting: false,
            ptt_target: None,
            ptt_tries: 0,
        }
    }

    /// Host entry point. The unrestricted constructor is for peripheral
    /// model/protocol tests; every hypervisor input uses this constructor.
    pub fn receive_only() -> Self {
        Self { receive_only: true, ..Self::new() }
    }

    /// Drop everything: a new client, or the radio's reset. Keys a timer
    /// would have released stay as they are; the radio's own reset clears
    /// them.
    pub fn reset(&mut self) {
        let restricted = self.receive_only;
        *self = Fpctl::new();
        self.receive_only = restricted;
    }

    /// Bytes from the client. Complete lines run now (unless a deferred
    /// reply holds them back); replies go to `out`, one line each without
    /// its newline. Returns how many bytes were taken: fewer than given
    /// only while lines wait behind a deferred reply and the buffer is full.
    pub fn input<R: Radio + ?Sized>(
        &mut self,
        now_ns: u64,
        radio: &mut R,
        bytes: &[u8],
        out: &mut dyn FnMut(&str),
    ) -> usize {
        let mut used = 0;
        for &b in bytes {
            if self.discarding {
                used += 1;
                if b == b'\n' {
                    self.discarding = false;
                    // Room is certain: the buffer was empty when the long
                    // line started.
                    self.line[self.len] = TOO_LONG;
                    self.line[self.len + 1] = b'\n';
                    self.len += 2;
                }
                continue;
            }
            if self.len == LINE_MAX {
                if self.line[..self.len].contains(&b'\n') {
                    break; // lines are waiting: backpressure
                }
                // One line has filled the buffer: drop it, keep its place.
                self.len = 0;
                self.discarding = true;
                used += 1;
                if b == b'\n' {
                    self.discarding = false;
                    self.line[0] = TOO_LONG;
                    self.line[1] = b'\n';
                    self.len = 2;
                }
                continue;
            }
            self.line[self.len] = b;
            self.len += 1;
            used += 1;
        }
        self.step(now_ns, radio, out);
        used
    }

    /// Run what is due at `now_ns` (timed releases, deferred replies, the
    /// PTT pursuit), then any lines that were waiting.
    pub fn step<R: Radio + ?Sized>(&mut self, now_ns: u64, radio: &mut R, out: &mut dyn FnMut(&str)) {
        loop {
            while let Some(i) = self.due(now_ns) {
                let t = self.timers[i].take().unwrap();
                match t.action {
                    Action::KeyUp(id) => radio.key(now_ns, id as usize, false),
                    Action::TouchUp => radio.touch(now_ns, None),
                    Action::PttCheck => self.ptt_check(now_ns, radio),
                }
                if t.reply {
                    self.waiting = false;
                    out("ok");
                }
            }
            if !self.run_lines(now_ns, radio, out) {
                break;
            }
        }
    }

    /// When `step` next has something to do.
    pub fn next_event_ns(&self) -> Option<u64> {
        self.timers.iter().flatten().map(|t| t.due_ns).min()
    }

    /// Whether a deferred reply is outstanding.
    pub fn waiting(&self) -> bool {
        self.waiting
    }

    /// The earliest timer due by `now_ns`.
    fn due(&self, now_ns: u64) -> Option<usize> {
        (0..TIMERS)
            .filter(|&i| self.timers[i].is_some_and(|t| t.due_ns <= now_ns))
            .min_by_key(|&i| self.timers[i].unwrap().due_ns)
    }

    /// Run complete lines until none is left or one defers. True if a
    /// timer may have become due meanwhile (a zero-length press).
    fn run_lines<R: Radio + ?Sized>(&mut self, now_ns: u64, radio: &mut R, out: &mut dyn FnMut(&str)) -> bool {
        let mut ran = false;
        while !self.waiting {
            let Some(nl) = self.line[..self.len].iter().position(|&b| b == b'\n') else { break };
            let mut l = [0u8; LINE_MAX];
            l[..nl].copy_from_slice(&self.line[..nl]);
            self.line.copy_within(nl + 1..self.len, 0);
            self.len -= nl + 1;
            self.command(now_ns, radio, &l[..nl], out);
            ran = true;
        }
        ran && self.due(now_ns).is_some()
    }

    fn command<R: Radio + ?Sized>(&mut self, now_ns: u64, radio: &mut R, line: &[u8], out: &mut dyn FnMut(&str)) {
        let mut reply = Reply::new();
        match self.dispatch(now_ns, radio, line, &mut reply) {
            Ok(Done::Reply) if reply.overflowed() => out(Reply::error(Error::ReplyTooLong).as_str()),
            Ok(Done::Reply) => out(reply.as_str()),
            Ok(Done::Deferred) => self.waiting = true,
            Ok(Done::Nothing) => {}
            Err(e) => out(Reply::error(e).as_str()),
        }
    }

    fn dispatch<R: Radio + ?Sized>(
        &mut self,
        now_ns: u64,
        radio: &mut R,
        line: &[u8],
        reply: &mut Reply,
    ) -> Result<Done, Error> {
        if line == [TOO_LONG] {
            return Err(Error::LineTooLong);
        }
        let line = line.strip_suffix(b"\r").unwrap_or(line);
        let line = core::str::from_utf8(line).map_err(|_| Error::Usage)?;
        let mut words = [""; ARGS_MAX];
        let mut n = 0;
        for w in line.split_ascii_whitespace() {
            *words.get_mut(n).ok_or(Error::Usage)? = w;
            n += 1;
        }
        // A blank line asks nothing, so it is not answered: a human at a
        // terminal pressing return should not desynchronise the replies.
        if n == 0 {
            return Ok(Done::Nothing);
        }
        let (verb, args) = (words[0], &words[1..n]);
        let t = radio.tables();
        let is = |v: &str| verb.eq_ignore_ascii_case(v);
        let key = |name: &str| {
            let id = t.lookup(Kind::Key, name).ok_or(Error::UnknownKey)?;
            if radio.supports(Kind::Key, id) { Ok(id) } else { Err(Error::Unsupported) }
        };
        if self.receive_only {
            let kind = if is("enc") { Kind::Encoder } else if is("pot") { Kind::Pot } else { Kind::Key };
            let control = args.first().and_then(|name| t.lookup(kind, name)).and_then(|id| match kind {
                Kind::Key => t.keys.get(id), Kind::Encoder => t.encoders.get(id), Kind::Pot => t.pots.get(id),
            }).copied();
            if !tx_guard::panel(verb, args, control) { return Err(Error::TxRefused); }
            // Never pursue an OFF state by pressing a transmit toggle: a
            // stale readback/racing request can turn it ON. Release only.
            if is("ptt") { return Ok(Done::Reply); }
        }


        if is("tx-safety") {
            want(args, 0, 0)?;
            let _ = tx_guard::log(reply);
        } else if is("list") {
            want(args, 0, 0)?;
            for (label, names) in [("keys", t.keys), ("encoders", t.encoders), ("pots", t.pots)] {
                let _ = write!(reply, " {label}=");
                for (i, k) in names.iter().enumerate() {
                    let _ = write!(reply, "{}{k}", if i > 0 { "," } else { "" });
                }
            }
        } else if is("key") {
            want(args, 2, 2)?;
            let id = key(args[0])?;
            let down = parse_level(args[1])?;
            self.cancel(Action::KeyUp(id as u8));
            radio.key(now_ns, id, down);
        } else if is("press") {
            want(args, 1, 2)?;
            let id = key(args[0])?;
            let ms = match args.get(1) {
                Some(s) => parse_u32(s)?,
                None => PRESS_MS,
            };
            self.set(Action::KeyUp(id as u8), now_ns, ms, false)?;
            radio.key(now_ns, id, true);
        } else if is("hold") && args.len() == 1 {
            let id = key(args[0])?;
            self.set(Action::KeyUp(id as u8), now_ns, HOLD_MS, true)?;
            radio.key(now_ns, id, true);
            return Ok(Done::Deferred);
        } else if is("enc") {
            want(args, 2, 3)?;
            let id = t.lookup(Kind::Encoder, args[0]).ok_or(Error::UnknownEncoder)?;
            if !radio.supports(Kind::Encoder, id) { return Err(Error::Unsupported); }
            let n = parse_i32(args[1])?;
            // Every count arrives anyway; `exact` is accepted so that
            // clients written for a build where it mattered still work.
            if args.get(2).is_some_and(|a| !a.eq_ignore_ascii_case("exact")) {
                return Err(Error::Usage);
            }
            // A bound on what a single command may owe the radio.
            if !(-1_000_000..=1_000_000).contains(&n) {
                return Err(Error::Range);
            }
            radio.turn(now_ns, id, n);
        } else if is("pot") {
            want(args, 2, 2)?;
            let id = t.lookup(Kind::Pot, args[0]).ok_or(Error::UnknownPot)?;
            if !radio.supports(Kind::Pot, id) { return Err(Error::Unsupported); }
            let v = parse_u32(args[1])?;
            let v = u8::try_from(v).map_err(|_| Error::Range)?;
            radio.pot(now_ns, id, v);
        } else if is("touch") || is("tap") {
            want(args, 2, if is("tap") { 3 } else { 2 })?;
            if !radio.supports_touch() { return Err(Error::Unsupported); }
            let (x, y) = (parse_i32(args[0])?, parse_i32(args[1])?);
            if is("tap") {
                let ms = match args.get(2) {
                    Some(s) => parse_u32(s)?,
                    None => TAP_MS,
                };
                self.set(Action::TouchUp, now_ns, ms, true)?;
                radio.touch(now_ns, Some((x, y)));
                return Ok(Done::Deferred);
            }
            radio.touch(now_ns, Some((x, y)));
        } else if is("release") {
            want(args, 0, 0)?;
            if !radio.supports_touch() { return Err(Error::Unsupported); }
            self.cancel(Action::TouchUp);
            radio.touch(now_ns, None);
        } else if is("power") {
            want(args, 1, 1)?;
            let id = t.power.ok_or(Error::Unsupported)?;
            if !radio.supports(Kind::Key, id as usize) { return Err(Error::Unsupported); }
            if parse_level(args[0])? {
                self.set(Action::KeyUp(id), now_ns, POWER_MAX_MS, false)?;
                radio.key(now_ns, id as usize, true);
            } else {
                self.cancel(Action::KeyUp(id));
                radio.key(now_ns, id as usize, false);
            }
        } else if is("ptt") {
            want(args, 1, 1)?;
            let id = t.transmit.ok_or(Error::Unsupported)?;
            if !radio.supports(Kind::Key, id as usize) { return Err(Error::Unsupported); }
            self.ptt_target = Some(parse_level(args[0])?);
            self.ptt_tries = 0;
            self.cancel(Action::PttCheck);
            self.ptt_check(now_ns, radio);
        } else if is("status") {
            want(args, 0, 0)?;
            let b = |v: bool| v as u8;
            let _ = write!(
                reply,
                " radio={} power-led={} ptt={} transmitting={} keys=",
                t.radio,
                b(radio.power_led()),
                b(radio.ptt()),
                b(radio.transmitting())
            );
            let mut any = false;
            for (i, k) in t.keys.iter().enumerate() {
                if radio.key_down(i) {
                    let _ = write!(reply, "{}{k}", if any { "," } else { "" });
                    any = true;
                }
            }
            if !any {
                let _ = reply.write_str("-");
            }
            let _ = match radio.touching() {
                Some((x, y)) => write!(reply, " touch={x},{y}"),
                None => reply.write_str(" touch=-"),
            };
            let _ = write!(reply, " vms={} tx-known={}", now_ns / NS_PER_MS, b(radio.tx_state_known()));
            let _ = write!(reply, " {}", radio.leds());
        } else {
            return match radio.radio_verb(now_ns, verb, args, reply) {
                Some(r) => r.map(|()| Done::Reply),
                None if is("hold") => Err(Error::Usage),
                None => Err(Error::UnknownCommand),
            };
        }
        Ok(Done::Reply)
    }

    /// Push the TRANSMIT toggle if the radio's state still differs from the
    /// target, and look again once the firmware has had time to react.
    fn ptt_check<R: Radio + ?Sized>(&mut self, now_ns: u64, radio: &mut R) {
        let Some(want) = self.ptt_target else { return };
        let Some(id) = radio.tables().transmit else { return };
        if radio.ptt() == want || self.ptt_tries >= PTT_TRIES {
            self.ptt_target = None;
            return;
        }
        // If no timer is free the push waits for the next look, rather
        // than pressing a key nothing would release.
        if self.set(Action::KeyUp(id), now_ns, PTT_PUSH_MS, false).is_ok() {
            radio.key(now_ns, id as usize, true);
            self.ptt_tries += 1;
        }
        let _ = self.set(Action::PttCheck, now_ns, PTT_PUSH_MS + PTT_SETTLE_MS, false);
    }

    /// Arm `action` for `ms` from now, replacing one already armed.
    fn set(&mut self, action: Action, now_ns: u64, ms: u32, reply: bool) -> Result<(), Error> {
        let slot = self
            .timers
            .iter()
            .position(|t| t.is_some_and(|t| t.action == action))
            .or_else(|| self.timers.iter().position(|t| t.is_none()))
            .ok_or(Error::Busy)?;
        self.timers[slot] = Some(Timer { due_ns: now_ns + ms as u64 * NS_PER_MS, action, reply });
        Ok(())
    }

    fn cancel(&mut self, action: Action) {
        for t in self.timers.iter_mut() {
            if t.is_some_and(|t| t.action == action && !t.reply) {
                *t = None;
            }
        }
    }
}

fn want(args: &[&str], min: usize, max: usize) -> Result<(), Error> {
    if (min..=max).contains(&args.len()) { Ok(()) } else { Err(Error::Usage) }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::string::{String, ToString};
    use std::vec::Vec;

    const MS: u64 = NS_PER_MS;

    static TABLES: Tables = Tables {
        radio: "mock",
        keys: &["TRANSMIT", "MENU", "M_SCOPE", "DELTA_TX", "POWER"],
        encoders: &["MAIN_DIAL", "MULTI"],
        pots: &["AF", "RF_SQL"],
        aliases: &[
            Alias { name: "SCOPE", kind: Kind::Key, id: 2 },
            Alias { name: "DTX", kind: Kind::Key, id: 3 },
            Alias { name: "DIAL", kind: Kind::Encoder, id: 0 },
            Alias { name: "RFSQL", kind: Kind::Pot, id: 1 },
        ],
        power: Some(4),
        transmit: Some(0),
    };

    /// A radio that records what it was told, and whose transmit state
    /// follows TRANSMIT presses only when `follows` says so.
    #[derive(Default)]
    struct Mock {
        log: Vec<(u64, String)>,
        down: [bool; 5],
        touch: Option<(u16, u16)>,
        ptt: bool,
        follows: bool,
    }

    impl Radio for Mock {
        fn tables(&self) -> &'static Tables {
            &TABLES
        }
        fn key(&mut self, now: u64, id: usize, down: bool) {
            if id == 0 && down && !self.down[0] && self.follows {
                self.ptt = !self.ptt;
            }
            self.down[id] = down;
            self.log.push((now / MS, std::format!("key {} {}", TABLES.keys[id], down as u8)));
        }
        fn key_down(&self, id: usize) -> bool {
            self.down[id]
        }
        fn turn(&mut self, now: u64, id: usize, n: i32) {
            self.log.push((now / MS, std::format!("turn {} {n}", TABLES.encoders[id])));
        }
        fn pot(&mut self, now: u64, id: usize, v: u8) {
            self.log.push((now / MS, std::format!("pot {} {v}", TABLES.pots[id])));
        }
        fn touch(&mut self, now: u64, at: Option<(i32, i32)>) {
            self.touch = at.map(|(x, y)| (x as u16, y as u16));
            self.log.push((now / MS, std::format!("touch {at:?}")));
        }
        fn touching(&self) -> Option<(u16, u16)> {
            self.touch
        }
        fn power_led(&self) -> bool {
            false
        }
        fn ptt(&self) -> bool {
            self.ptt
        }
        fn transmitting(&self) -> bool {
            self.ptt
        }
        fn radio_verb(&mut self, _: u64, verb: &str, args: &[&str], reply: &mut Reply) -> Option<Result<(), Error>> {
            (verb == "echo").then(|| {
                for a in args {
                    write!(reply, " {a}").map_err(|_| Error::ReplyTooLong)?;
                }
                Ok(())
            })
        }
    }

    struct Rig {
        c: Fpctl,
        r: Mock,
        now: u64,
        replies: Vec<String>,
    }

    impl Rig {
        fn new() -> Rig {
            Rig { c: Fpctl::new(), r: Mock::default(), now: 0, replies: Vec::new() }
        }
        fn send(&mut self, s: &str) -> usize {
            let replies = &mut self.replies;
            self.c.input(self.now, &mut self.r, s.as_bytes(), &mut |l| replies.push(l.to_string()))
        }
        /// One command, its reply.
        fn cmd(&mut self, s: &str) -> String {
            self.replies.clear();
            self.send(&std::format!("{s}\n"));
            assert_eq!(self.replies.len(), 1, "{s}: {:?}", self.replies);
            self.replies.pop().unwrap()
        }
        /// Run the clock to `t` ms, event by event.
        fn until(&mut self, t: u64) {
            while let Some(n) = self.c.next_event_ns().filter(|&n| n <= t * MS) {
                self.now = n.max(self.now);
                let replies = &mut self.replies;
                self.c.step(self.now, &mut self.r, &mut |l| replies.push(l.to_string()));
            }
            self.now = t * MS;
        }
        fn log(&mut self) -> Vec<(u64, String)> {
            core::mem::take(&mut self.r.log)
        }
    }

    fn ev(v: &[(u64, &str)]) -> Vec<(u64, String)> {
        v.iter().map(|&(t, s)| (t, s.to_string())).collect()
    }

    #[test]
    fn list_names_every_control_in_table_order() {
        let mut g = Rig::new();
        assert_eq!(
            g.cmd("list"),
            "ok keys=TRANSMIT,MENU,M_SCOPE,DELTA_TX,POWER encoders=MAIN_DIAL,MULTI pots=AF,RF_SQL"
        );
        assert_eq!(g.cmd("LIST extra"), "err usage");
    }

    #[test]
    fn names_fold_and_aliases_are_explicit() {
        let mut g = Rig::new();
        for name in ["M.SCOPE", "m_scope", "m-scope", "scope", "_m__scope_"] {
            assert_eq!(g.cmd(&std::format!("key {name} 1")), "ok", "{name}");
        }
        for name in ["ΔTX", "δtx", "delta-tx", "DTX", "DELTA_TX"] {
            assert_eq!(g.cmd(&std::format!("key {name} 1")), "ok", "{name}");
        }
        assert!(g.log().iter().all(|(_, s)| s == "key M_SCOPE 1" || s == "key DELTA_TX 1"));
        assert_eq!(g.cmd("key NOSUCH 1"), "err unknown key");
        assert_eq!(g.cmd("key MSCOPE 1"), "err unknown key", "a separator is not optional");
        assert_eq!(g.cmd("pot SQL 1"), "err unknown pot", "halves are not derived");
        assert_eq!(g.cmd("pot rf/sql 7"), "ok");
        assert_eq!(g.cmd("pot RFSQL 8"), "ok");
        assert_eq!(g.cmd("enc DIAL +3"), "ok");
        assert_eq!(g.cmd("enc MENU 3"), "err unknown encoder", "kinds are separate");
        assert_eq!(g.log(), ev(&[(0, "pot RF_SQL 7"), (0, "pot RF_SQL 8"), (0, "turn MAIN_DIAL 3")]));
    }

    #[test]
    fn arguments_are_checked() {
        let mut g = Rig::new();
        assert_eq!(g.cmd("frob"), "err unknown command");
        assert_eq!(g.cmd("key MENU 2"), "err usage");
        assert_eq!(g.cmd("key MENU"), "err usage");
        assert_eq!(g.cmd("pot AF 256"), "err range");
        assert_eq!(g.cmd("pot AF -1"), "err usage");
        assert_eq!(g.cmd("enc MULTI 3 roughly"), "err usage");
        assert_eq!(g.cmd("enc MULTI 3 EXACT"), "ok");
        assert_eq!(g.cmd("enc MULTI -2000000"), "err range");
        assert_eq!(g.cmd("touch 1"), "err usage");
        assert_eq!(g.cmd("hold 0d 3"), "err usage", "two arguments are neither hold");
        assert_eq!(g.cmd("hold 0d 3 100"), "err usage", "no byte-level hold on this radio");
        assert_eq!(g.cmd("echo a b"), "ok a b", "the radio's own verbs");
        assert!(g.log().iter().all(|(_, s)| s == "turn MULTI 3"));
    }

    #[test]
    fn press_releases_on_the_guest_clock_and_the_latest_command_wins() {
        let mut g = Rig::new();
        assert_eq!(g.cmd("press MENU"), "ok");
        g.until(299);
        assert!(g.r.down[1]);
        g.until(300);
        assert_eq!(g.log(), ev(&[(0, "key MENU 1"), (300, "key MENU 0")]));

        g.now = 1000 * MS;
        g.cmd("press MENU 50");
        g.now = 1020 * MS;
        g.cmd("press MENU 50"); // moves the release
        g.until(1060);
        assert!(g.r.down[1]);
        g.until(1070);
        assert!(!g.r.down[1]);

        g.now = 2000 * MS;
        g.cmd("press MENU 50");
        g.cmd("key MENU 1"); // keeps it down
        g.until(3000);
        assert!(g.r.down[1]);
    }

    #[test]
    fn hold_and_tap_reply_late_and_later_lines_wait() {
        let mut g = Rig::new();
        g.send("hold M.SCOPE\nlist\nstatus\n");
        assert!(g.replies.is_empty() && g.c.waiting());
        g.until(1499);
        assert!(g.replies.is_empty());
        g.until(1500);
        assert_eq!(g.replies.len(), 3);
        assert_eq!(g.replies[0], "ok");
        assert!(g.replies[1].starts_with("ok keys="));
        assert_eq!(g.replies[2], "ok radio=mock power-led=0 ptt=0 transmitting=0 keys=- touch=- vms=1500 tx-known=0 panel-v=1 leds=00 leds-known=00");

        g.replies.clear();
        g.send("tap 146 90\nhold MENU\nkey MENU 0\n");
        g.until(1600);
        assert!(g.replies.is_empty());
        g.until(1650);
        assert_eq!(g.replies, ["ok"]);
        g.until(1650 + 1500);
        assert_eq!(g.replies, ["ok", "ok", "ok"]);
        assert_eq!(
            g.log(),
            ev(&[
                (0, "key M_SCOPE 1"),
                (1500, "key M_SCOPE 0"),
                (1500, "touch Some((146, 90))"),
                (1650, "touch None"),
                (1650, "key MENU 1"),
                (3150, "key MENU 0"),
                (3150, "key MENU 0"),
            ])
        );
    }

    #[test]
    fn tap_with_ms_lifts_at_now_plus_ms_on_the_guest_clock() {
        let mut g = Rig::new();
        g.now = 2_000 * MS;
        g.send("tap 220 244 4000\n");
        // Down at once, the lift armed in a timer slot for now + MS of
        // guest time, and the reply deferred until it fires.
        assert_eq!(g.log(), ev(&[(2_000, "touch Some((220, 244))")]));
        assert_eq!(g.c.next_event_ns(), Some(6_000 * MS));
        assert!(g.replies.is_empty() && g.c.waiting());
        g.until(5_999);
        assert!(g.r.touch.is_some() && g.replies.is_empty(), "still held a tick early");
        g.until(6_000);
        assert_eq!(g.replies, ["ok"]);
        assert_eq!(g.log(), ev(&[(6_000, "touch None")]));
        assert_eq!(g.c.next_event_ns(), None);

        // The clock the lift is on is the one `step` is given: standing
        // still for the guest, the release stands still too, however many
        // calls go by.
        g.replies.clear();
        g.send("tap 10 20 1000\n");
        assert!(g.c.waiting());
        for _ in 0..5 {
            g.until(6_500);
        }
        assert!(g.r.touch.is_some() && g.replies.is_empty());
        g.until(7_000);
        assert_eq!(g.replies, ["ok"]);
        assert_eq!(g.log(), ev(&[(6_000, "touch Some((10, 20))"), (7_000, "touch None")]));

        // The plain form keeps its 150 ms; `touch` takes no length.
        g.send("tap 1 2\n");
        assert_eq!(g.c.next_event_ns(), Some(7_150 * MS));
        g.until(7_150);
        assert_eq!(g.cmd("touch 1 2 300"), "err usage");
        assert_eq!(g.cmd("tap 1 2 x"), "err usage");
        assert_eq!(g.cmd("tap 1 2 3 4"), "err usage");
    }

    #[test]
    fn status_reports_keys_and_touch() {
        let mut g = Rig::new();
        g.cmd("key menu 1");
        g.cmd("key dtx 1");
        g.cmd("touch 600 -3");
        g.now = 42 * MS;
        assert_eq!(
            g.cmd("status"),
            "ok radio=mock power-led=0 ptt=0 transmitting=0 keys=MENU,DELTA_TX touch=600,65533 vms=42 tx-known=0 panel-v=1 leds=00 leds-known=00"
        );
        g.cmd("release");
        assert!(g.cmd("status").contains(" touch=- "));
    }

    #[test]
    fn power_lets_go_by_itself() {
        let mut g = Rig::new();
        g.cmd("power 1");
        g.until(29_999);
        assert!(g.r.down[4]);
        g.until(30_000);
        assert!(!g.r.down[4]);
        g.cmd("power 1");
        g.now += 10 * MS;
        g.cmd("power 0");
        assert_eq!(g.c.next_event_ns(), None, "the 30 s timer went with it");
        assert_eq!(g.cmd("power 2"), "err usage");
    }

    #[test]
    fn ptt_pushes_only_while_the_state_differs() {
        let mut g = Rig::new();
        g.r.follows = true;
        assert_eq!(g.cmd("ptt 0"), "ok");
        g.until(5000);
        assert!(g.log().is_empty(), "ptt 0 in receive never keys");

        assert_eq!(g.cmd("ptt 1"), "ok");
        assert!(g.r.ptt);
        g.until(10_000);
        assert_eq!(g.log(), ev(&[(5000, "key TRANSMIT 1"), (5150, "key TRANSMIT 0")]));
        g.cmd("ptt 1");
        g.until(15_000);
        assert!(g.log().is_empty(), "already transmitting");

        // Ended elsewhere: the pursuit is over, nothing starts it again.
        g.r.ptt = false;
        g.until(20_000);
        assert!(g.log().is_empty());
        g.cmd("ptt 0");
        g.until(25_000);
        assert!(g.log().is_empty());
    }

    #[test]
    fn ptt_retries_a_missed_push_then_gives_up() {
        let mut g = Rig::new();
        g.cmd("ptt 1"); // a radio that ignores TRANSMIT
        g.until(60_000);
        let pushes: Vec<u64> =
            g.log().into_iter().filter(|(_, s)| s == "key TRANSMIT 1").map(|(t, _)| t).collect();
        assert_eq!(pushes, [0, 1150, 2300, 3450]);
        assert_eq!(g.c.next_event_ns(), None);
    }

    #[test]
    fn line_handling() {
        let mut g = Rig::new();
        // Split across writes, CRLF, blank lines unanswered.
        g.send("pot A");
        assert!(g.replies.is_empty());
        g.send("F 5\r\n\n   \nlist\n");
        assert_eq!(g.replies.len(), 2);
        assert_eq!(g.replies[0], "ok");
        // Too long: answered in its place.
        g.replies.clear();
        let long = "x".repeat(LINE_MAX + 100);
        g.send(&std::format!("{long}\nkey MENU 1\n"));
        assert_eq!(g.replies, ["err line too long", "ok"]);
        g.replies.clear();
        g.send(&std::format!("{}\n", "y".repeat(LINE_MAX)));
        assert_eq!(g.replies, ["err line too long"]);
        assert_eq!(g.cmd("key\u{ff}"), "err unknown command");
        assert_eq!(g.cmd("a b c d e f g h i"), "err usage");
    }

    #[test]
    fn a_full_buffer_behind_a_deferred_reply_pushes_back() {
        let mut g = Rig::new();
        g.send("hold MENU\n");
        let flood = "list\n".repeat(200);
        let took = g.send(&flood);
        assert!(took < flood.len() && took >= LINE_MAX - 5);
        g.until(1500);
        let rest = g.send(&flood[took..]);
        assert_eq!(rest, flood.len() - took);
        assert_eq!(g.replies.len(), 201, "every line answered once");
    }

    #[test]
    fn too_many_timed_presses_is_busy() {
        let mut g = Rig::new();
        g.c.timers = [Some(Timer { due_ns: u64::MAX, action: Action::KeyUp(0), reply: false }); TIMERS];
        assert_eq!(g.cmd("press MENU 5"), "err busy");
        assert!(!g.r.down[1], "a key nothing would release is not pressed");
        assert_eq!(g.cmd("press TRANSMIT 5"), "ok", "its own timer is reused");
    }

    #[test]
    fn fold_rejects_what_no_name_has() {
        let mut b = [0u8; NAME_MAX];
        assert_eq!(fold("p.amp/att", &mut b), Some(&b"P_AMP_ATT"[..]));
        assert_eq!(fold("---", &mut b), None);
        assert_eq!(fold("a€", &mut b), None);
        assert_eq!(fold(&"A".repeat(NAME_MAX + 1), &mut b), None);
        assert_eq!(parse_hex("d"), Ok(13));
        assert_eq!(parse_hex("0x1F"), Ok(31));
        assert_eq!(parse_hex("g"), Err(Error::Usage));
        assert_eq!(parse_i32("+50"), Ok(50));
        assert_eq!(parse_i32("-1050"), Ok(-1050));
    }
}
