//! The IC-7300's side of the shared front-panel control protocol
//! (`parts::fpctl`): its keys, encoders and pots, with the ids and aliases
//! icom-emu's README lists ("The front-panel control socket"), and the
//! actions behind them on the FrontPanel and Dsp models.
//!
//! Most keys are bits in the front unit's report (fp.py's table); two are
//! not. POWER is the radio's power switch and PTT the microphone's, and
//! neither goes through the front unit: on the board they are lines into
//! the main CPU. They are levels in [`Lines`], which the board glue owns
//! and will connect to its GPIO model; until it does, they are only state.
//!
//! The `ptt` verb pushes TRANSMIT, the front-panel toggle, rather than
//! holding the mic's PTT line: TRANSMIT is what the firmware treats as the
//! operator's transmit request from the panel, and the README describes
//! `ptt` that way. Its read-back is the DSP's view of the firmware's
//! command, `Dsp::ptt()` (set also when transmit is inhibited) and
//! `Dsp::transmitting()` (RF out).
//!
//! The byte-level verbs go to `FrontPanel::byte_verb`.

use crate::dsp::Dsp;
use crate::frontpanel::{FrontPanel, OFF_AF, OFF_DIAL, OFF_MULTI, OFF_PBT_IN, OFF_PBT_OUT, OFF_RF_SQL, OFF_TOUCH};
use parts::fpctl::{Alias, Error, Kind, Radio, Reply, Tables};

/// Where a key is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum At {
    /// Bit `.1` of report byte `.0`.
    Report(usize, u8),
    Power,
    MicPtt,
}

use At::Report as R;

/// The keys in `list` order, which is their ids. Report positions from
/// fp.py's table. Its note stands: which of M-CH UP/DN and MIC UP/DN is
/// which bit is not yet confirmed against a real panel.
const KEYS: [(&str, At); 34] = [
    ("TRANSMIT", R(0x0d, 0)),
    ("TUNER", R(0x0d, 1)),
    ("VOX_BK_IN", R(0x0d, 2)),
    ("MENU", R(0x0d, 3)),
    ("FUNCTION", R(0x0d, 4)),
    ("M_SCOPE", R(0x0d, 5)),
    ("QUICK", R(0x0d, 6)),
    ("XFC", R(0x0d, 7)),
    ("P_AMP_ATT", R(0x0e, 0)),
    ("NOTCH", R(0x0e, 1)),
    ("NB", R(0x0e, 2)),
    ("NR", R(0x0e, 3)),
    ("EXIT", R(0x0e, 4)),
    ("AUTO_TUNE", R(0x0e, 5)),
    ("SPEECH_LOCK", R(0x0e, 6)),
    ("MPAD", R(0x0e, 7)),
    ("A_B", R(0x0f, 0)),
    ("V_M", R(0x0f, 1)),
    ("M_CH_UP", R(0x0f, 2)),
    ("M_CH_DN", R(0x0f, 3)),
    ("RIT", R(0x0f, 4)),
    ("DELTA_TX", R(0x0f, 5)),
    ("CLEAR", R(0x0f, 6)),
    ("SPLIT", R(0x0f, 7)),
    ("MULTI_PUSH", R(0x10, 2)),
    ("PBT_CLR", R(0x10, 3)),
    ("EXT1", R(0x11, 5)),
    ("EXT2", R(0x11, 4)),
    ("EXT3", R(0x11, 3)),
    ("EXT4", R(0x11, 2)),
    ("MIC_UP", R(0x11, 7)),
    ("MIC_DN", R(0x11, 6)),
    ("POWER", At::Power),
    ("PTT", At::MicPtt),
];

const fn names<const N: usize>(t: &[(&'static str, At); N]) -> [&'static str; N] {
    let mut out = [""; N];
    let mut i = 0;
    while i < N {
        out[i] = t[i].0;
        i += 1;
    }
    out
}

static KEY_NAMES: [&str; KEYS.len()] = names(&KEYS);

/// Encoders in `list` order, with their report counters.
const ENCODERS: [(&str, usize); 4] =
    [("MAIN_DIAL", OFF_DIAL), ("MULTI", OFF_MULTI), ("PBT_IN", OFF_PBT_IN), ("PBT_OUT", OFF_PBT_OUT)];
static ENCODER_NAMES: [&str; 4] = ["MAIN_DIAL", "MULTI", "PBT_IN", "PBT_OUT"];

const POTS: [(&str, usize); 2] = [("AF", OFF_AF), ("RF_SQL", OFF_RF_SQL)];
static POT_NAMES: [&str; 2] = ["AF", "RF_SQL"];

const fn key(name: &str) -> u8 {
    let mut i = 0;
    while i < KEYS.len() {
        if eq(KEYS[i].0, name) {
            return i as u8;
        }
        i += 1;
    }
    panic!("no such key")
}

const fn eq(a: &str, b: &str) -> bool {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

const fn alias(name: &'static str, kind: Kind, id: u8) -> Alias {
    Alias { name, kind, id }
}

/// The README's list of other names. Each is a word of the full name a
/// user is likely to say alone; nothing is derived by splitting, so a word
/// shared by two controls (SQL, A, M) names neither. `TUNE` is AUTO TUNE,
/// the key with that word on its label, not TUNER, which already answers
/// to its own name.
static ALIASES: [Alias; 13] = [
    alias("SCOPE", Kind::Key, key("M_SCOPE")),
    alias("P_AMP", Kind::Key, key("P_AMP_ATT")),
    alias("ATT", Kind::Key, key("P_AMP_ATT")),
    alias("VOX", Kind::Key, key("VOX_BK_IN")),
    alias("BK_IN", Kind::Key, key("VOX_BK_IN")),
    alias("SPEECH", Kind::Key, key("SPEECH_LOCK")),
    alias("LOCK", Kind::Key, key("SPEECH_LOCK")),
    alias("TUNE", Kind::Key, key("AUTO_TUNE")),
    alias("DTX", Kind::Key, key("DELTA_TX")),
    alias("DIAL", Kind::Encoder, 0),
    alias("PBT_INNER", Kind::Encoder, 2),
    alias("PBT_OUTER", Kind::Encoder, 3),
    alias("RFSQL", Kind::Pot, 1),
];

pub static TABLES: Tables = Tables {
    radio: "ic7300",
    keys: &KEY_NAMES,
    encoders: &ENCODER_NAMES,
    pots: &POT_NAMES,
    aliases: &ALIASES,
    power: Some(key("POWER")),
    transmit: Some(key("TRANSMIT")),
};

/// The two controls that are lines into the main CPU, not front-unit
/// report bits. True = held.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Lines {
    pub power: bool,
    pub mic_ptt: bool,
}

/// The radio as the protocol sees it: borrowed for one call, so that the
/// board glue keeps owning its models.
pub struct Panel<'a> {
    pub fp: &'a mut FrontPanel,
    pub dsp: &'a Dsp,
    pub lines: &'a mut Lines,
    pub keyjack: &'a mut crate::keyjack::Jack,
}

impl Radio for Panel<'_> {
    fn tables(&self) -> &'static Tables {
        &TABLES
    }

    fn key(&mut self, now_ns: u64, id: usize, down: bool) {
        match KEYS[id].1 {
            At::Report(off, bit) => self.fp.key(now_ns, off, bit, down),
            At::Power => self.lines.power = down,
            At::MicPtt => self.lines.mic_ptt = down,
        }
    }

    fn key_down(&self, id: usize) -> bool {
        match KEYS[id].1 {
            At::Report(off, bit) => self.fp.report()[off] & (1 << bit) != 0,
            At::Power => self.lines.power,
            At::MicPtt => self.lines.mic_ptt,
        }
    }

    /// FrontPanel::turn spreads it so that every count arrives.
    fn turn(&mut self, now_ns: u64, id: usize, n: i32) {
        self.fp.turn(now_ns, ENCODERS[id].1, n);
    }

    fn pot(&mut self, now_ns: u64, id: usize, value: u8) {
        self.fp.pot(now_ns, POTS[id].1, value);
    }

    fn pot_value(&self, id: usize) -> Option<u8> {
        POTS.get(id).map(|p| self.fp.report()[p.1])
    }

    fn touch(&mut self, now_ns: u64, at: Option<(i32, i32)>) {
        self.fp.touch(now_ns, at);
    }

    fn touching(&self) -> Option<(u16, u16)> {
        let r = self.fp.report();
        (r[OFF_TOUCH] == 0).then(|| {
            (u16::from_be_bytes([r[0x14], r[0x15]]), u16::from_be_bytes([r[0x16], r[0x17]]))
        })
    }

    fn power_led(&self) -> bool {
        self.fp.power_led()
    }

    fn leds(&self) -> radio3d::leds::Leds { self.fp.leds() }

    fn ptt(&self) -> bool {
        self.dsp.ptt()
    }

    fn transmitting(&self) -> bool {
        self.dsp.transmitting()
    }

    fn tx_state_known(&self) -> bool {
        true
    }

    fn radio_verb(&mut self, now_ns: u64, verb: &str, args: &[&str], reply: &mut Reply) -> Option<Result<(), Error>> {
        if verb.eq_ignore_ascii_case("cw-jack") {
            use core::fmt::Write;
            self.keyjack.advance(now_ns);
            let result = match args {
                ["status"] => { self.keyjack.advance(now_ns);
                    let [tip, ring] = self.keyjack.state();
                    write!(reply, " now_ns={now_ns} seq={} tip={} ring={} queued={} applied={} max_late_ns={} expired={}",
                        self.keyjack.sequence(), tip as u8, ring as u8, self.keyjack.queued(),
                        self.keyjack.applied, self.keyjack.max_late_ns, self.keyjack.expired).map_err(|_| Error::ReplyTooLong)
                }
                ["release"] => { self.keyjack.release(); Ok(()) }
                ["ping"] => { self.keyjack.keepalive(now_ns); Ok(()) }
                ["edge", seq, at, tip, ring] => (|| {
                    let bit = |s: &str| match s { "0" => Ok(false), "1" => Ok(true), _ => Err(Error::Usage) };
                    self.keyjack.edge(now_ns, seq.parse().map_err(|_| Error::Usage)?,
                        at.parse().map_err(|_| Error::Usage)?, bit(tip)?, bit(ring)?)
                })(),
                _ => Err(Error::Usage),
            };
            return Some(result);
        }
        self.fp.byte_verb(now_ns, verb, args, reply)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::dsp::Config as DspConfig;
    use crate::frontpanel::Config as FpConfig;
    use parts::fpctl::Fpctl;
    use std::format;
    use std::string::{String, ToString};
    use std::vec::Vec;

    const MS: u64 = 1_000_000;

    /// The radio around the protocol: the panel and DSP models, and a
    /// stand-in for the firmware that reads the panel's frames off the wire
    /// into its copy of the report (the decoding is notes/front-panel-
    /// report.md's) and acts on TRANSMIT as the radio does: each push
    /// toggles transmit, which the firmware tells the DSP (command 0x01,
    /// bit 7 clear = PTT; 0x00 bit 23 = keyed).
    struct Rig {
        fp: FrontPanel,
        dsp: Dsp,
        lines: Lines,
        keyjack: crate::keyjack::Jack,
        ctl: Fpctl,
        now: u64,
        file: [u8; 32],
        frame: Vec<u8>,
        esc: bool,
        /// Every frame the firmware received: (ms, offset, data).
        frames: Vec<(u64, u8, Vec<u8>)>,
        replies: Vec<String>,
        fw_tx: bool,
        transmit_was: bool,
        transmit_pushes: u32,
    }

    impl Rig {
        fn new() -> Rig {
            let mut g = Rig {
                fp: FrontPanel::new(FpConfig::default()),
                dsp: Dsp::new(DspConfig::default()),
                lines: Lines::default(),
                keyjack: crate::keyjack::Jack::default(),
                ctl: Fpctl::new(),
                now: 0,
                file: [0; 32],
                frame: Vec::new(),
                esc: false,
                frames: Vec::new(),
                replies: Vec::new(),
                fw_tx: false,
                transmit_was: false,
                transmit_pushes: 0,
            };
            // The boot handshake, then the firmware tells the DSP "receive".
            for b in [0xfe, 0xf0, 0xfd, 0xfe, 0x01, 0x00, 0x00, 0xfd] {
                g.fp.cpu_write(0, b);
            }
            g.dsp_ptt(false);
            g.run(50);
            g.frames.clear();
            g
        }

        fn dsp_ptt(&mut self, on: bool) {
            self.dsp.command(if on { 0x0100_0009 } else { 0x0100_0089 });
            self.dsp.command(if on { 0x0080_0000 } else { 0x0000_0000 });
            // The DSP applies commands two link frames later.
            self.dsp.next_word();
            self.dsp.next_word();
        }

        fn led(&mut self, on: bool) {
            for b in [0xfe, 0x01, on as u8, 0x00, 0xfd] {
                self.fp.cpu_write(self.now, b);
            }
        }

        /// What happens at `self.now`: the protocol's timers, the panel's,
        /// the wire, the firmware.
        fn tick(&mut self) {
            let Rig { fp, dsp, lines, keyjack, ctl, replies, .. } = self;
            ctl.step(self.now, &mut Panel { fp, dsp, lines, keyjack }, &mut |l| replies.push(l.to_string()));
            self.fp.step(self.now);
            while let Some(b) = self.fp.take_byte(self.now) {
                self.rx(b);
            }
        }

        fn rx(&mut self, b: u8) {
            match b {
                0xfe => self.frame.clear(),
                0xfd => {
                    let o = self.frame[0] as usize;
                    if o < 0x20 {
                        self.file[o..o + self.frame.len() - 1].copy_from_slice(&self.frame[1..]);
                        self.frames.push((self.now / MS, o as u8, self.frame[1..].to_vec()));
                        let t = self.file[0x0d] & 1 != 0;
                        if t && !self.transmit_was {
                            self.transmit_pushes += 1;
                            self.fw_tx = !self.fw_tx;
                            let tx = self.fw_tx;
                            self.dsp_ptt(tx);
                        }
                        self.transmit_was = t;
                    }
                }
                0xff => self.esc = true,
                _ if self.esc => {
                    self.frame.push(b.wrapping_sub(0x10));
                    self.esc = false;
                }
                _ => self.frame.push(b),
            }
        }

        fn next_event(&self) -> Option<u64> {
            [self.fp.next_event_ns(), self.ctl.next_event_ns()].into_iter().flatten().min()
        }

        /// Run guest time to `ms`, event by event.
        fn run(&mut self, ms: u64) {
            self.tick();
            while let Some(t) = self.next_event().filter(|&t| t <= ms * MS) {
                self.now = t.max(self.now);
                self.tick();
            }
            self.now = self.now.max(ms * MS);
            self.tick();
        }

        fn send(&mut self, text: &str) {
            let Rig { fp, dsp, lines, keyjack, ctl, replies, .. } = self;
            let n = ctl.input(self.now, &mut Panel { fp, dsp, lines, keyjack }, text.as_bytes(), &mut |l| {
                replies.push(l.to_string())
            });
            assert_eq!(n, text.len());
            self.tick();
        }

        /// One command as fp.py sends it: the line, then block for the
        /// reply while the guest runs.
        fn cmd(&mut self, line: &str) -> String {
            self.replies.clear();
            self.send(&format!("{line}\n"));
            let give_up = self.now + 5000 * MS;
            while self.replies.is_empty() {
                let t = self.next_event().expect("a deferred reply has a timer");
                assert!(t < give_up, "{line}: no reply");
                self.run(t.div_ceil(MS));
            }
            assert_eq!(self.replies.len(), 1, "{line}");
            self.replies.pop().unwrap()
        }

        fn status(&mut self) -> std::collections::BTreeMap<String, String> {
            let r = self.cmd("status");
            r.split(' ').skip(1).filter_map(|kv| kv.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect()
        }

        fn ms(&self) -> u64 {
            self.now / MS
        }
    }

    #[test]
    fn list_matches_the_ids_clients_know() {
        let mut g = Rig::new();
        assert_eq!(
            g.cmd("list"),
            "ok keys=TRANSMIT,TUNER,VOX_BK_IN,MENU,FUNCTION,M_SCOPE,QUICK,XFC,P_AMP_ATT,NOTCH,NB,NR,\
             EXIT,AUTO_TUNE,SPEECH_LOCK,MPAD,A_B,V_M,M_CH_UP,M_CH_DN,RIT,DELTA_TX,CLEAR,SPLIT,\
             MULTI_PUSH,PBT_CLR,EXT1,EXT2,EXT3,EXT4,MIC_UP,MIC_DN,POWER,PTT \
             encoders=MAIN_DIAL,MULTI,PBT_IN,PBT_OUT pots=AF,RF_SQL"
        );
    }

    #[test]
    fn every_name_and_alias_reaches_its_report_bit() {
        let mut g = Rig::new();
        for (name, at) in KEYS {
            let At::Report(off, bit) = at else { continue };
            g.cmd(&format!("key {name} 1"));
            g.run(g.ms() + 200);
            assert_eq!(g.file[off] & (1 << bit), 1 << bit, "{name}");
            g.cmd(&format!("key {} 0", name.to_lowercase().replace('_', "-")));
            g.run(g.ms() + 200);
            assert_eq!(g.file[off], 0, "{name} released");
        }
        for (name, want) in [
            ("SCOPE", "M_SCOPE"),
            ("M.SCOPE", "M_SCOPE"),
            ("P.AMP", "P_AMP_ATT"),
            ("att", "P_AMP_ATT"),
            ("VOX", "VOX_BK_IN"),
            ("BK-IN", "VOX_BK_IN"),
            ("SPEECH", "SPEECH_LOCK"),
            ("lock", "SPEECH_LOCK"),
            ("TUNE", "AUTO_TUNE"),
            ("ΔTX", "DELTA_TX"),
            ("DTX", "DELTA_TX"),
            ("PBT.CLR", "PBT_CLR"),
            ("A/B", "A_B"),
            ("V/M", "V_M"),
            ("m-ch-up", "M_CH_UP"),
        ] {
            assert_eq!(g.cmd(&format!("key {name} 1")), "ok", "{name}");
            assert_eq!(g.status()["keys"], want, "{name}");
            g.cmd(&format!("key {want} 0"));
        }
        assert_eq!(g.cmd("key NOSUCH 1"), "err unknown key");
        assert_eq!(g.cmd("key MULTI 1"), "err unknown key", "the push is MULTI_PUSH");
    }

    #[test]
    fn led_status_is_firmware_output_even_when_rf_is_inactive() {
        let mut g = Rig::new();
        for value in [0, 1, 3, 5, 1, 0] {
            for byte in [0xfe, 1, value, 0xfd] { g.fp.cpu_write(g.now, byte); }
            let s = g.status();
            assert_eq!(s["panel-v"], "1");
            assert_eq!(s["leds"], format!("{value:02x}"));
            assert_eq!(s["leds-known"], "07");
            assert_eq!(s["ptt"], "0");
            assert_eq!(s["transmitting"], "0");
        }
    }

    #[test]
    fn status_from_the_models() {
        let mut g = Rig::new();
        g.run(1234);
        assert_eq!(
            g.cmd("status"),
            "ok radio=ic7300 power-led=0 ptt=0 transmitting=0 keys=- touch=- vms=1234 tx-known=1 panel-v=1 leds=00 leds-known=07"
        );
        g.led(true);
        g.cmd("key EXIT 1");
        g.cmd("touch 146 90");
        let s = g.status();
        assert_eq!((s["power-led"].as_str(), s["keys"].as_str(), s["touch"].as_str()), ("1", "EXIT", "146,90"));
        g.cmd("release");
        g.cmd("key exit 0");
        let s = g.status();
        assert_eq!((s["keys"].as_str(), s["touch"].as_str()), ("-", "-"));
    }

    /// fpctl_check.py's byte-level section, plus what webpanel.py does
    /// with `hold` and `bit` for a held key.
    #[test]
    fn byte_level_verbs() {
        let mut g = Rig::new();
        let r = g.cmd("get");
        assert_eq!((&r[..3], r.len()), ("ok ", 67));
        let bytes: Vec<u8> = (0..32).map(|i| u8::from_str_radix(&r[3 + 2 * i..5 + 2 * i], 16).unwrap()).collect();
        assert_eq!(bytes, g.fp.report());
        assert_eq!(&bytes[1..4], b"100");

        assert_eq!(g.cmd("w 1e 40"), "ok");
        assert_eq!(g.cmd("w 1e 4"), "err usage");
        assert_eq!(g.cmd("w 1f 0102"), "err range");
        assert_eq!(g.cmd("bit 40 0 1"), "err range");
        assert_eq!(g.cmd("bit d 8 1"), "err range");
        assert_eq!(g.cmd("add8 1b -3"), "ok");
        assert_eq!(g.cmd("add16 18 -2"), "ok");
        assert_eq!(g.cmd("add16 1f 1"), "err range");
        assert_eq!(g.cmd("add8 1d 300"), "ok");
        g.run(g.ms() + 100);
        assert_eq!(g.file[0x1e], 0x40);
        assert_eq!(g.file[0x1b], 0xfd);
        assert_eq!(&g.file[0x18..0x1a], [0xff, 0xfe]);
        assert_eq!(g.file[0x1d], 44, "add8 wraps mod 256");

        // hold: replies at once, the key goes on the guest's clock.
        assert_eq!(g.cmd("hold 0e 4 150"), "ok");
        assert_eq!(g.status()["keys"], "EXIT");
        let t0 = g.ms();
        g.run(t0 + 500);
        assert_eq!(g.status()["keys"], "-");
        let exit: Vec<(u64, u8)> =
            g.frames.iter().filter(|f| f.1 == 0x0e).map(|f| (f.0 - t0, f.2[0] & 0x10)).collect();
        assert_eq!(exit.iter().map(|e| e.1).collect::<Vec<_>>(), [0x10, 0]);
        assert!(exit[1].0 >= 150, "{exit:?}");

        // webpanel.py: a long safety hold when the finger lands, then a
        // short one for a quick lift, which moves the release sooner.
        g.cmd("hold d 3 30000");
        g.cmd("hold d 3 120");
        g.run(g.ms() + 300);
        assert_eq!(g.file[0x0d] & 8, 0);
        // A slow lift is a plain clear; pressing again later is not undone
        // by the stale safety hold.
        g.cmd("hold d 3 30000");
        g.run(g.ms() + 200);
        g.cmd("bit d 3 0");
        g.run(g.ms() + 200);
        g.cmd("bit d 3 1");
        g.run(g.ms() + 40_000);
        assert_eq!(g.file[0x0d] & 8, 8);
        g.cmd("bit d 3 0");

        // touch and release are the same verbs at both levels.
        g.cmd("touch 146 90");
        g.run(g.ms() + 200);
        assert_eq!(&g.file[0x13..0x18], [0, 0, 146, 0, 90]);
        g.cmd("release");
        g.run(g.ms() + 200);
        assert_eq!(g.file[0x13], 0xff);
    }

    #[test]
    fn byte_hold_slots_run_out_as_busy() {
        let mut g = Rig::new();
        for b in 0..8 {
            assert_eq!(g.cmd(&format!("hold 0d {b} 10000")), "ok");
        }
        assert_eq!(g.cmd("hold 0e 0 10000"), "err busy");
        assert_eq!(g.cmd("hold 0d 0 10"), "ok", "a held bit's own slot is reused");
    }

    #[test]
    fn encoders_deliver_every_count_within_the_clamp() {
        let mut g = Rig::new();
        let dial = |g: &Rig| u16::from_be_bytes([g.file[0x18], g.file[0x19]]);
        assert_eq!(g.cmd("enc main_dial 50"), "ok");
        g.run(g.ms() + 500);
        assert_eq!(dial(&g), 50);
        assert_eq!(g.cmd("enc MAIN_DIAL 1000 exact"), "ok");
        g.run(g.ms() + 1500);
        assert_eq!(dial(&g), 1050);
        // The firmware differences the counter between polls and clamps the
        // step at 255: no frame may jump further.
        let mut last = 0u16;
        for f in g.frames.iter().filter(|f| f.1 == 0x18) {
            let v = u16::from_be_bytes([f.2[0], f.2[1]]);
            assert!((v.wrapping_sub(last) as i16).unsigned_abs() <= 255, "{last} -> {v}");
            last = v;
        }
        g.cmd("enc DIAL -1050");
        g.run(g.ms() + 1500);
        assert_eq!(dial(&g), 0);

        g.cmd("enc PBT_IN 5");
        g.cmd("enc pbt-out -5");
        g.cmd("enc MULTI 3");
        g.cmd("enc PBT_INNER 1");
        g.run(g.ms() + 500);
        assert_eq!((g.file[0x1b], g.file[0x1c], g.file[0x1d]), (6, 0xfb, 3));
    }

    #[test]
    fn pots() {
        let mut g = Rig::new();
        g.cmd("pot AF 0");
        g.cmd("pot af 200");
        g.cmd("pot RF/SQL 255");
        g.cmd("pot RFSQL 100");
        g.run(g.ms() + 100);
        assert_eq!((g.file[0x1e], g.file[0x1f]), (200, 100));
        // And read back, for the 3D radio to draw.
        let Rig { fp, dsp, lines, keyjack, .. } = &mut g;
        let p = Panel { fp, dsp, lines, keyjack };
        assert_eq!((p.pot_value(0), p.pot_value(1), p.pot_value(2)), (Some(200), Some(100), None));
        assert_eq!(g.cmd("pot SQL 1"), "err unknown pot");
        assert_eq!(g.cmd("pot AF 256"), "err range");
    }

    #[test]
    fn press_hold_and_tap_on_the_guest_clock() {
        let mut g = Rig::new();
        let t0 = g.ms();
        assert_eq!(g.cmd("press MENU"), "ok");
        assert_eq!(g.ms(), t0, "press replies at once");
        g.run(t0 + 1000);
        let menu: Vec<(u64, u8)> = g.frames.iter().filter(|f| f.1 == 0x0d).map(|f| (f.0 - t0, f.2[0])).collect();
        assert_eq!(menu.len(), 2);
        assert_eq!((menu[0].1, menu[1].1), (8, 0));
        assert!((300..=302).contains(&menu[1].0), "{menu:?}");

        let t0 = g.ms();
        assert_eq!(g.cmd("hold M.SCOPE"), "ok");
        assert!(g.ms() - t0 >= 1500, "hold replies after the release");
        g.run(g.ms() + 200);
        let scope: Vec<u64> = g.frames.iter().filter(|f| f.1 == 0x0d && f.0 >= t0).map(|f| f.0 - t0).collect();
        assert!(scope.len() == 2 && scope[1] >= 1500, "{scope:?}");

        // Pipelined: the second command waits for the first's late reply.
        g.replies.clear();
        g.send("hold EXIT\nlist\n");
        assert!(g.replies.is_empty());
        g.run(g.ms() + 1600);
        assert_eq!(g.replies.len(), 2);
        assert_eq!(g.replies[0], "ok");
        assert!(g.replies[1].starts_with("ok keys="));

        let t0 = g.ms();
        assert_eq!(g.cmd("tap 146 90"), "ok");
        assert!(g.ms() - t0 >= 150);
        g.run(g.ms() + 200);
        let touch: Vec<u8> = g.frames.iter().filter(|f| f.1 == 0x13 && f.0 >= t0).map(|f| f.2[0]).collect();
        assert_eq!(touch, [0x00, 0xff], "a touch, then the lift");
    }

    #[test]
    fn ptt_follows_the_firmware_state() {
        let mut g = Rig::new();
        g.led(true);
        assert_eq!(g.cmd("ptt 0"), "ok");
        g.run(g.ms() + 1500);
        assert_eq!(g.transmit_pushes, 0, "ptt 0 in receive never keys");

        assert_eq!(g.cmd("ptt 1"), "ok");
        g.run(g.ms() + 3000);
        let s = g.status();
        assert_eq!((s["ptt"].as_str(), s["transmitting"].as_str()), ("1", "1"));
        assert_eq!(g.transmit_pushes, 1);
        assert!(g.dsp.ptt() && g.dsp.transmitting());

        g.cmd("ptt 1");
        g.run(g.ms() + 1500);
        assert_eq!(g.transmit_pushes, 1, "already transmitting");

        g.cmd("ptt 0");
        g.run(g.ms() + 3000);
        assert_eq!(g.status()["ptt"], "0");
        assert_eq!(g.transmit_pushes, 2);

        // Ended elsewhere (CI-V 1C 00 00): ptt 0 must not start it again.
        g.cmd("ptt 1");
        g.run(g.ms() + 3000);
        g.fw_tx = false;
        g.dsp_ptt(false);
        g.run(g.ms() + 1000);
        g.cmd("ptt 0");
        g.run(g.ms() + 2500);
        assert!(!g.dsp.ptt());
        assert_eq!(g.transmit_pushes, 3);
    }

    #[test]
    fn ptt_pushes_again_when_a_push_is_missed() {
        let mut g = Rig::new();
        // The firmware misses the first push (busy elsewhere): undo it
        // once it has arrived.
        g.cmd("ptt 1");
        g.run(g.ms() + 10);
        assert_eq!(g.transmit_pushes, 1);
        g.fw_tx = false;
        g.dsp_ptt(false);
        g.run(g.ms() + 5000);
        assert!(g.dsp.ptt());
        assert_eq!(g.transmit_pushes, 2);
    }

    #[test]
    fn power_and_mic_ptt_are_lines() {
        let mut g = Rig::new();
        assert_eq!(g.cmd("press POWER 1000"), "ok");
        assert!(g.lines.power);
        assert_eq!(g.status()["keys"], "POWER");
        g.run(g.ms() + 999);
        assert!(g.lines.power);
        g.run(g.ms() + 1);
        assert!(!g.lines.power);

        g.cmd("power 1");
        let t0 = g.ms();
        g.run(t0 + 29_999);
        assert!(g.lines.power);
        g.run(t0 + 30_000);
        assert!(!g.lines.power, "a held POWER lets go after 30 s");
        g.cmd("power 1");
        g.cmd("power 0");
        assert!(!g.lines.power);

        g.cmd("key PTT 1");
        assert_eq!(g.lines, Lines { power: false, mic_ptt: true });
        assert_eq!(g.status()["keys"], "PTT");
        g.cmd("key ptt 0");
        assert!(!g.lines.mic_ptt);
        assert!(g.frames.is_empty(), "neither line goes through the front unit");
    }

    /// What a pointer does, played the way the renderer plays it: steps
    /// through the face-on camera at 60 Hz into the gestures, whose lines
    /// are what core 0's fpctl receives. Each line goes to the rig and
    /// the guest runs on 50 ms, so the result is what the firmware sees.
    fn play(g: &mut Rig, steps: &'static [input::pointer::Step]) -> Vec<String> {
        use crate::model::{CONTROLS, SCREEN};
        use input::pointer::{Script, Source};
        let m = crate::demo::face_on();
        let mut s = Script::new(steps, &CONTROLS, &SCREEN);
        let mut gs = input::gesture::Gestures::new(&CONTROLS, &SCREEN);
        let mut lines = Vec::new();
        let mut now = 0;
        while !s.done() {
            let smp = s.sample(now, &m, (1920, 1080));
            let r = input::pick::ray(&m, (smp.x, smp.y), (1920, 1080));
            gs.frame(now, &smp, r.as_ref());
            gs.flush(|l| {
                lines.push(String::from_utf8(l.to_vec()).unwrap());
                true
            });
            now += 16;
        }
        for l in &lines {
            assert_eq!(g.cmd(l), "ok", "{l}");
        }
        g.run(g.ms() + 500);
        lines
    }

    /// The report bytes that differ between two copies of the firmware's.
    fn changed(a: &[u8; 32], b: &[u8; 32]) -> Vec<(usize, u8, u8)> {
        (0..32).filter(|&i| a[i] != b[i]).map(|i| (i, a[i], b[i])).collect()
    }

    /// A MULTI turn and a PBT turn reach different bytes, from a drag on
    /// the 3D radio and from a remote's `enc`. Written for a MULTI
    /// menu report (22 Nov 2026), where the renderer's encoder log showed
    /// MULTI and PBT_IN at the same count: the demo script turns each a
    /// quarter, so they are equal by coincidence, and this pins down that
    /// neither turn touches the other's counter. 0x1d is MULTI and 0x1b
    /// the inner PBT (notes/front-panel-report.md, icom-emu frontpanel.c).
    #[test]
    fn a_multi_turn_moves_only_the_multi_counter() {
        use input::pointer::{Aim, Step::*};
        static MULTI_TURN: [input::pointer::Step; 5] =
            [Move(Aim::Rim("MULTI", 90.0, 0.7), 300), Down, Circle("MULTI", 90.0, 90.0, 0.7, 700), Up, Wait(300)];
        static PBT_TURN: [input::pointer::Step; 5] =
            [Move(Aim::Rim("PBT_IN", 90.0, 0.7), 300), Down, Circle("PBT_IN", 90.0, 90.0, 0.7, 700), Up, Wait(300)];
        static MULTI_PUSH: [input::pointer::Step; 5] =
            [Move(Aim::Rim("MULTI", 45.0, 0.5), 300), Down, Wait(200), Up, Wait(300)];

        let mut g = Rig::new();
        let at = |g: &Rig| g.file;

        let before = at(&g);
        let lines = play(&mut g, &MULTI_TURN);
        assert!(lines.iter().all(|l| l.starts_with("enc MULTI ")), "{lines:?}");
        assert_eq!(changed(&before, &g.file), [(0x1d, 0, 6)], "a quarter of MULTI's 24 detents");

        let before = at(&g);
        let lines = play(&mut g, &PBT_TURN);
        assert!(lines.iter().all(|l| l.starts_with("enc PBT_IN ")), "{lines:?}");
        assert_eq!(changed(&before, &g.file), [(0x1b, 0, 6)]);

        // The push, without turning, is the key bit and nothing else: down
        // then up, so it shows only in the frames.
        let before = at(&g);
        g.frames.clear();
        let lines = play(&mut g, &MULTI_PUSH);
        assert_eq!(lines, ["press MULTI_PUSH"]);
        assert_eq!(changed(&before, &g.file), []);
        let pushes: Vec<(u8, u8)> = g.frames.iter().map(|f| (f.1, f.2[0])).collect();
        assert_eq!(pushes, [(0x10, 1 << 2), (0x10, 0)]);

        // The remote's path: `enc MULTI ±1` over tcp 7302 is the same line.
        for (n, want) in [(1, 7u8), (-1, 6), (-5, 1)] {
            let before = at(&g);
            assert_eq!(g.cmd(&format!("enc MULTI {n}")), "ok");
            g.run(g.ms() + 200);
            assert_eq!(changed(&before, &g.file), [(0x1d, before[0x1d], want)], "enc MULTI {n}");
        }
    }

    /// The AKP03E's table for this radio (input::deck): every line it can
    /// send, run through this radio's fpctl, is taken.
    #[test]
    fn the_stream_controllers_lines_are_all_taken() {
        let m = input::deck::for_radio(crate::NAME).expect("the IC-7300 has a deck table");
        let mut lines = Vec::new();
        input::deck::every_line(m, &mut |l| lines.push(String::from_utf8(l.to_vec()).unwrap()));
        assert!(lines.len() > 30, "{lines:?}");
        let mut g = Rig::new();
        for l in &lines {
            assert_eq!(g.cmd(l), "ok", "{l}");
        }
    }
}
