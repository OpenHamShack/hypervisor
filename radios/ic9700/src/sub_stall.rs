//! TEST ONLY (`test-sub-stall`, QEMU RAM boots): hold the modelled SUB's
//! side of the link off for scheduled windows, to measure how long stock
//! E1.50 tolerates a silent SUB while receiving and while keyed.
//!
//! The hand-over software's TX safety layer wants a SUB liveness deadline taken from
//! stock rather than guessed (its own 2 s idle watchdog reproduced an old
//! dial-spin reset). Static reading (notes/ic9700-silent-sub-stock.md) found
//! no reply timeout in E1.50; this lets the emulator show what stock
//! actually does, keyed, when the SUB goes quiet for a given time.
//!
//! Two kinds of silence, because silicon has shown both:
//!
//! * `mute`: requests are still ACKed and frames still accepted, but the SUB
//!   offers nothing; queued replies go out when the window ends. That is the
//!   "ACKs everything, offers nothing" stall seen on a real radio.
//! * `dead`: no ACK at all (P0_5 stays high), so MAIN's own handshake
//!   timeout ends each attempt and nothing reaches the SUB. A crashed or
//!   held-in-reset SUB.
//!
//! Windows start `after` ms after each key-up tag frame (`FC 05 01 01`) the
//! SUB accepts, one length per key-up in order, so the script only has to
//! key and hold; and optionally once at a fixed guest time (`idle=S/MS`)
//! for the receive-idle case. Every accepted frame, every reply and every
//! window edge goes to control_trace as `subev` with its guest time, which
//! is what the gap and cadence figures are computed from. The front unit's
//! bytes to MAIN are timed the same way (`P`), because the front link has
//! no keep-alive either: a held key is silence on it. Letters: F frame
//! accepted, S reply sent, N request not ACKed, B/E window edges, P front.
//!
//! `mode=dead|mute;after=MS;len=A/B/C..;idle=S/MS`, from ICOM_HV_SUB_STALL
//! at build time. Nothing here touches TX: the model's TX sink and every
//! guard are unchanged, and keying itself still needs fw_try's QEMU-only
//! --allow-emulated-tx.

pub const MAX_LENS: usize = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Spec {
    pub dead: bool,
    pub after_ms: u64,
    pub lens_ms: [u64; MAX_LENS],
    pub n: usize,
    /// (guest seconds, length ms) of the one receive-idle window.
    pub idle: Option<(u64, u64)>,
}

pub const NONE: Spec = Spec { dead: false, after_ms: 300, lens_ms: [0; MAX_LENS], n: 0, idle: None };

fn num(s: &str) -> Option<u64> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) || s.len() > 9 { return None; }
    s.parse().ok()
}

/// None for anything malformed; fw_try checks the grammar before building.
pub fn parse(s: &str) -> Option<Spec> {
    let mut k = NONE;
    for item in s.split(';').filter(|i| !i.is_empty()) {
        let (key, v) = item.split_once('=')?;
        match key {
            "mode" => k.dead = match v { "dead" => true, "mute" => false, _ => return None },
            "after" => k.after_ms = num(v)?,
            "len" => {
                k.n = 0;
                for l in v.split('/') {
                    if k.n == MAX_LENS { return None; }
                    k.lens_ms[k.n] = num(l)?;
                    k.n += 1;
                }
            }
            "idle" => {
                let (a, b) = v.split_once('/')?;
                k.idle = Some((num(a)?, num(b)?));
            }
            _ => return None,
        }
    }
    Some(k)
}

pub fn built() -> Spec {
    match option_env!("ICOM_HV_SUB_STALL") {
        Some(s) if !s.is_empty() => parse(s).expect("ICOM_HV_SUB_STALL: mode=dead|mute;after=MS;len=A/B/..;idle=S/MS"),
        _ => NONE,
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Stall {
    pub spec: Spec,
    next: usize,
    keyups: u32,
    /// The scheduled window, [start, end) in guest ns, and its id.
    window: Option<(u64, u64, u8)>,
    idle_done: bool,
    active: bool,
}

/// `subev` payload: guest ns (LE u64), one event letter, then detail.
pub fn emit(now_ns: u64, ev: u8, detail: &[u8]) {
    let mut b = [0u8; 24];
    b[..8].copy_from_slice(&now_ns.to_le_bytes());
    b[8] = ev;
    let n = detail.len().min(b.len() - 9);
    b[9..9 + n].copy_from_slice(&detail[..n]);
    crate::control_trace::emit("subev", &b[..9 + n]);
}

/// `subwire` payload: guest ns (LE u64), direction (`M` MAIN->SUB frame as
/// the SUB accepted it, FE included; `S` the SUB's reply as clocked out,
/// escapes intact), then every byte. `subev` above truncates both to fit its
/// 24-byte row, which is enough for gap timing but not for a port team that
/// wants the actual frames both ways at key-up (16 Dec 2026). Same gate, so a
/// stall-free spec (`mode=mute`, no lengths) is a pure two-way frame log.
pub fn wire(now_ns: u64, dir: u8, bytes: &[u8]) {
    let mut b = [0u8; 9 + crate::subcpu::REPLY_MAX];
    b[..8].copy_from_slice(&now_ns.to_le_bytes());
    b[8] = dir;
    let n = bytes.len().min(b.len() - 9);
    b[9..9 + n].copy_from_slice(&bytes[..n]);
    crate::control_trace::emit("subwire", &b[..9 + n]);
}

impl Stall {
    pub fn new(spec: Spec) -> Self {
        Self { spec, next: 0, keyups: 0, window: None, idle_done: false, active: false }
    }

    /// A key-up tag frame was accepted: schedule the next length, if any.
    pub fn keyed(&mut self, now_ns: u64) {
        self.keyups += 1;
        if self.window.is_some() || self.next >= self.spec.n { return; }
        let start = now_ns + self.spec.after_ms * 1_000_000;
        let len = self.spec.lens_ms[self.next];
        self.window = Some((start, start + len * 1_000_000, self.next as u8 + 1));
        self.next += 1;
    }

    /// Whether the SUB is silent now. Emits `B`/`E` on the window's edges
    /// (detail: window id, then its length in ms as LE u32).
    pub fn silent(&mut self, now_ns: u64) -> bool {
        if !self.idle_done && self.window.is_none() {
            if let Some((at, len)) = self.spec.idle {
                let start = at * 1_000_000_000;
                if now_ns >= start {
                    self.idle_done = true;
                    self.window = Some((start, start + len * 1_000_000, 0));
                }
            }
        }
        let Some((start, end, id)) = self.window else { return false };
        let len = ((end - start) / 1_000_000) as u32;
        let mut d = [0u8; 5];
        d[0] = id;
        d[1..].copy_from_slice(&len.to_le_bytes());
        if now_ns >= end {
            if self.active { emit(now_ns, b'E', &d); }
            self.active = false;
            self.window = None;
            return false;
        }
        if now_ns >= start && !self.active {
            self.active = true;
            emit(now_ns, b'B', &d);
        }
        self.active
    }

    pub fn dead(&self) -> bool { self.spec.dead }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_the_grammar_and_rejects_the_rest() {
        let k = parse("mode=dead;after=250;len=20/40/2000;idle=120/30000").unwrap();
        assert!(k.dead);
        assert_eq!((k.after_ms, k.n, &k.lens_ms[..3], k.idle), (250, 3, &[20, 40, 2000][..], Some((120, 30000))));
        assert!(!parse("mode=mute").unwrap().dead);
        for bad in ["mode=slow", "len=1/x", "idle=5", "after=", "what=1", "len=1/1/1/1/1/1/1/1/1/1/1/1/1/1/1/1/1"] {
            assert_eq!(parse(bad), None, "{bad}");
        }
    }

    #[test]
    fn one_window_per_keyup_in_order_and_an_idle_window_by_time() {
        let mut s = Stall::new(parse("after=100;len=20/40;idle=1/5").unwrap());
        let ms = 1_000_000u64;
        assert!(!s.silent(999 * ms));
        assert!(s.silent(1000 * ms) && s.silent(1004 * ms) && !s.silent(1005 * ms), "idle window is [1 s, 1.005 s)");
        s.keyed(2000 * ms);
        assert!(!s.silent(2099 * ms) && s.silent(2100 * ms) && !s.silent(2120 * ms));
        s.keyed(3000 * ms);
        s.keyed(3001 * ms); // a second tag inside a pending window schedules nothing
        assert!(s.silent(3139 * ms) && !s.silent(3140 * ms));
        s.keyed(4000 * ms); // lengths used up
        assert!(!s.silent(4100 * ms));
    }
}
