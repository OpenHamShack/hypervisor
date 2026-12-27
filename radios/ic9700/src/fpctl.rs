//! The IC-9700's side of the shared front-panel control protocol
//! (`parts::fpctl`): its keys, encoders and pots, with the ids icom-emu's
//! IC-9700 machine and its tools use (machines/ic9700/tools/panel.py's
//! KEYS, ENCODERS and POTS), so its clients run against the Pi unchanged.
//!
//! Key bits are the front unit's registers 0x0d-0x11, bit (reg - 0x0d) * 8
//! + n, as icom-emu's notes/front-panel.md maps them from the firmware's
//!   key table, and as a real IC-9700 sends them: every key from
//!   TRANSMIT (0x0d b0) to SUB knob push (0x10 b4) pressed in turn under
//!   the hand-over software (`listen scif4`, 2 Dec 2026) matched this table exactly
//!   (notes/ic9700-silicon.md). POWER is not a front-unit bit: on the radio it is PWRK, a
//!   line into the main CPU (P1_5 with IRQ5, active low), held in [`Lines`]
//!   for the board to apply.
//!
//! Transmit: nothing here models the radio's transmit state yet (the 7300's
//! DSP model reports it; the 9700's FPGA is not modelled that far), so
//! `ptt` and `transmitting` read false and the `ptt` verb gives up after
//! its few pushes of TRANSMIT.

use crate::frontpanel::{FrontPanel, NO_TOUCH, OFF_AF_MAIN, OFF_AF_SUB, OFF_DIAL, OFF_KEYS, OFF_MULTI, OFF_RF_SQL_MAIN, OFF_RF_SQL_SUB, OFF_TOUCH};
use parts::fpctl::{Alias, Error, Kind, Radio, Reply, Tables};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum At {
    /// Front key bit (0..39).
    Bit(u8),
    Power,
}

use At::Bit as B;

/// panel.py's KEYS, in its order, then POWER.
const KEYS: [(&str, At); 31] = [
    ("TRANSMIT", B(0)),
    ("CALL_DR", B(1)),
    ("VOX_BK_IN", B(2)),
    ("MENU", B(3)),
    ("FUNCTION", B(4)),
    ("M_SCOPE", B(5)),
    ("QUICK", B(6)),
    ("XFC", B(7)),
    ("P_AMP_ATT", B(8)),
    ("NOTCH", B(9)),
    ("NB", B(10)),
    ("NR", B(11)),
    ("EXIT", B(12)),
    ("SPEECH_LOCK", B(13)),
    ("AFC_AUTO_TUNE", B(14)),
    ("MEMO_PAD", B(15)),
    ("SCAN", B(16)),
    ("TONE", B(17)),
    ("A_B", B(18)),
    ("VFO_MEMORY", B(19)),
    ("SPLIT", B(20)),
    ("RIT", B(21)),
    ("KHZ_M_CH", B(22)),
    ("PBT", B(23)),
    ("MULTI_PUSH", B(26)),
    ("MAIN_PUSH", B(27)),
    ("SUB_PUSH", B(28)),
    ("MIC_DOWN", B(38)),
    ("MIC_UP", B(39)),
    ("POWER", At::Power),
    // DISPLAY IC501 P31, reported at in-reg10 bit0 (MAIN source 0x400).
    // Append to preserve existing control IDs. Receive-only fpctl refuses
    // assertion; host fixtures can inject it through the ordinary key API.
    ("MIC_PTT", B(24)),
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

const ENCODERS: [(&str, usize); 2] = [("MAIN_DIAL", OFF_DIAL), ("MULTI", OFF_MULTI)];
static ENCODER_NAMES: [&str; 2] = ["MAIN_DIAL", "MULTI"];
/// MAIN DIAL counts a detent: an `enc MAIN_DIAL N` is N detents, as in
/// icom-emu's front unit (one 20 kHz FM step each); MULTI is one a detent.
pub const DIAL_COUNTS_PER_DETENT: i32 = 12;

const POTS: [(&str, usize); 4] =
    [("AF_MAIN", OFF_AF_MAIN), ("RF_SQL_MAIN", OFF_RF_SQL_MAIN), ("AF_SUB", OFF_AF_SUB), ("RF_SQL_SUB", OFF_RF_SQL_SUB)];
static POT_NAMES: [&str; 4] = ["AF_MAIN", "RF_SQL_MAIN", "AF_SUB", "RF_SQL_SUB"];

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

/// Words of a full name a user is likely to say alone, and the 7300's
/// spellings where the 9700 has the same control under another name.
static ALIASES: [Alias; 12] = [
    alias("SCOPE", Kind::Key, key("M_SCOPE")),
    alias("P_AMP", Kind::Key, key("P_AMP_ATT")),
    alias("ATT", Kind::Key, key("P_AMP_ATT")),
    alias("VOX", Kind::Key, key("VOX_BK_IN")),
    alias("LOCK", Kind::Key, key("SPEECH_LOCK")),
    alias("SPEECH", Kind::Key, key("SPEECH_LOCK")),
    alias("MPAD", Kind::Key, key("MEMO_PAD")),
    alias("V_M", Kind::Key, key("VFO_MEMORY")),
    alias("MIC_DN", Kind::Key, key("MIC_DOWN")),
    alias("DIAL", Kind::Encoder, 0),
    alias("AF", Kind::Pot, 0),
    alias("RF_SQL", Kind::Pot, 1),
];

pub static TABLES: Tables = Tables {
    radio: "ic9700",
    keys: &KEY_NAMES,
    encoders: &ENCODER_NAMES,
    pots: &POT_NAMES,
    aliases: &ALIASES,
    power: Some(key("POWER")),
    transmit: Some(key("TRANSMIT")),
};

/// The controls that are lines into the main CPU. True = held.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Lines {
    pub power: bool,
    #[cfg(feature = "subcpu-real")]
    pub sub_inputs: crate::subcpu::Inputs,
    /// TEST ONLY (test-cwjack): key-jack contacts closed, bit0 tip, bit1
    /// ring, for the SUB model (subcpu-real has `sub_inputs` instead).
    #[cfg(all(feature = "test-cwjack", not(feature = "subcpu-real")))]
    pub key_jack: u8,
}

/// The radio as the protocol sees it, borrowed for one call.
pub struct Panel<'a> {
    pub fp: &'a mut FrontPanel,
    pub adc: &'a mut rza1::adc::Adc,
    pub lines: &'a mut Lines,
    pub capture: &'a mut crate::tx_capture::Capture,
}

fn bit(b: u8) -> (usize, u8) {
    (OFF_KEYS + (b / 8) as usize, b % 8)
}

impl Radio for Panel<'_> {
    fn tables(&self) -> &'static Tables {
        &TABLES
    }

    fn key(&mut self, now_ns: u64, id: usize, down: bool) {
        match KEYS[id].1 {
            At::Bit(b) => {
                let (off, n) = bit(b);
                self.fp.key(now_ns, off, n, down);
            }
            At::Power => self.lines.power = down,
        }
    }

    fn key_down(&self, id: usize) -> bool {
        match KEYS[id].1 {
            At::Bit(b) => {
                let (off, n) = bit(b);
                self.fp.report()[off] & (1 << n) != 0
            }
            At::Power => self.lines.power,
        }
    }

    fn turn(&mut self, now_ns: u64, id: usize, n: i32) {
        let (_, off) = ENCODERS[id];
        let n = if off == OFF_DIAL { n * DIAL_COUNTS_PER_DETENT } else { n };
        self.fp.turn(now_ns, off, n);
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
        let (x, y) = (u16::from_be_bytes([r[OFF_TOUCH], r[OFF_TOUCH + 1]]), u16::from_be_bytes([r[OFF_TOUCH + 2], r[OFF_TOUCH + 3]]));
        (x != NO_TOUCH).then_some((x, y))
    }

    /// Main has answered the front unit's identify: the radio is on.
    fn power_led(&self) -> bool {
        self.fp.booted()
    }

    fn ptt(&self) -> bool {
        false
    }

    fn transmitting(&self) -> bool {
        false
    }

    fn radio_verb(&mut self, now_ns: u64, verb: &str, args: &[&str], reply: &mut Reply) -> Option<Result<(), Error>> {
        #[cfg(feature = "subcpu-real")]
        if verb.eq_ignore_ascii_case("cw-jack") {
            return Some(match args {
                [mask] => match mask.parse::<u8>() {
                    Ok(mask @ 0..=3) => { self.lines.sub_inputs.key_down = [mask & 1 != 0, mask & 2 != 0]; Ok(()) }
                    _ => Err(Error::Range),
                },
                _ => Err(Error::Usage),
            });
        }
        // The SUB model's twin of the verb above. It reaches only the
        // contacts the SUB reports in byte 0x33; stock E1.50 then decides
        // (key type, break-in, keyer) exactly as it does for a real jack.
        #[cfg(all(feature = "test-cwjack", not(feature = "subcpu-real")))]
        if verb.eq_ignore_ascii_case("cw-jack") {
            return Some(match args {
                [mask] => match mask.parse::<u8>() {
                    Ok(mask @ 0..=3) => { self.lines.key_jack = mask; Ok(()) }
                    _ => Err(Error::Range),
                },
                _ => Err(Error::Usage),
            });
        }
        // Receive sensor inputs only; no sequencer, bias or output controls.
        if verb.eq_ignore_ascii_case("rx-adc") {
            return Some(match args {
                [vd, id] => match (vd.parse::<u16>(), id.parse::<u16>()) {
                    (Ok(vd @ 0..=1023), Ok(id @ 0..=1023)) => {
                        self.adc.set_channel(1, vd);
                        self.adc.set_channel(2, id);
                        Ok(())
                    }
                    _ => Err(Error::Range),
                },
                _ => Err(Error::Usage),
            });
        }
        if verb.eq_ignore_ascii_case("txcap") { return Some(self.capture.command(args, reply)); }
        if verb.eq_ignore_ascii_case("tx") && args == ["status"] {
            let _ = tx_guard::guest_tx_log(reply);
            return Some(Ok(()));
        }
        self.fp.byte_verb(now_ns, verb, args, reply)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::frontpanel::Config;
    use parts::fpctl::Fpctl;
    use std::string::String;
    use std::vec::Vec;

    fn run(cmds: &str) -> (Vec<String>, FrontPanel, Lines) {
        let mut fp = FrontPanel::new(Config::default());
        let mut lines = Lines::default();
        let mut ctl = Fpctl::new();
        let mut capture = crate::tx_capture::Capture::new();
        let mut out = Vec::new();
        let mut adc = rza1::adc::Adc::new();
        {
            let mut p = Panel { fp: &mut fp, lines: &mut lines, capture: &mut capture, adc: &mut adc };
            let mut reply = |r: &str| out.push(String::from(r));
            let took = ctl.input(0, &mut p, cmds.as_bytes(), &mut reply);
            assert_eq!(took, cmds.len());
        }
        (out, fp, lines)
    }

    #[test]
    fn keys_pots_and_power_by_panel_py_names() {
        #[allow(unused_mut)]
        let (r, mut fp, lines) = run("key MENU 1\npot AF_SUB 200\npower 1\nkey m.scope 1\n");
        assert!(r.iter().all(|l| l.starts_with("ok")), "{r:?}");
        #[cfg(feature = "frontcpu-real")]
        {
            // Host commands drive electrical inputs; let the stock scanner
            // finish initialization and its filter window before readback.
            for ms in 1..=400 {
                fp.step(ms * 1_000_000);
                while fp.take_byte(ms * 1_000_000).is_some() {}
            }
        }
        let rep = fp.report();
        assert_eq!(rep[0x0d] & 0x08, 0x08, "MENU is bit 3");
        assert_eq!(rep[0x0d] & 0x20, 0x20, "M.SCOPE is bit 5");
        assert_eq!(rep[0x1e], 200);
        assert!(lines.power);
    }

    #[test]
    fn list_names_everything() {
        let (r, _, _) = run("list\n");
        assert!(r[0].contains("MAIN_DIAL") && r[0].contains("RF_SQL_SUB") && r[0].contains("MIC_UP"), "{}", r[0]);
    }

    #[test]
    fn mic_contacts_use_front_bits_and_receive_only_ptt_now_reaches_the_panel() {
        assert_eq!(bit(match KEYS[key("MIC_PTT") as usize].1 { B(b) => b, _ => unreachable!() }), (0x10, 0));
        assert_eq!(bit(match KEYS[key("MIC_UP") as usize].1 { B(b) => b, _ => unreachable!() }), (0x11, 7));
        assert_eq!(bit(match KEYS[key("MIC_DOWN") as usize].1 { B(b) => b, _ => unreachable!() }), (0x11, 6));
        assert_eq!(key("POWER"), 29, "existing control IDs are stable");
        let mut fp = FrontPanel::new(Config::default());
        let mut lines = Lines::default();
        let mut capture = crate::tx_capture::Capture::new();
        let mut adc = rza1::adc::Adc::new();
        let mut panel = Panel { fp: &mut fp, lines: &mut lines, capture: &mut capture, adc: &mut adc };
        let mut ctl = Fpctl::receive_only();
        let mut replies = Vec::new();
        // TX gate removed (21 Dec 2026): MIC_PTT is a front-panel
        // report bit like any other key (At::Bit(24), not an FPGA/audio
        // line) - tx_guard::panel() admits it now, there is no RF output to
        // key.
        ctl.input(0, &mut panel, b"key MIC_PTT 1\nkey MIC_PTT 0\n", &mut |r| replies.push(String::from(r)));
        assert_eq!(replies, ["ok", "ok"], "{replies:?}");
        assert!(!panel.key_down(key("MIC_PTT") as usize));
    }

    /// The AKP03E's table for this radio (input::deck): every line it can
    /// send is taken by this radio's fpctl.
    #[test]
    fn the_stream_controllers_lines_are_all_taken() {
        let m = input::deck::for_radio(crate::NAME).expect("the IC-9700 has a deck table");
        let mut lines = Vec::new();
        input::deck::every_line(m, &mut |l| lines.push(String::from(core::str::from_utf8(l).unwrap())));
        assert!(lines.len() > 30);
        // A line at a time: fpctl's input buffer holds 512 bytes.
        for l in &lines {
            let (r, _, _) = run(&format!("{l}\n"));
            assert_eq!(r, ["ok"], "{l}");
        }
    }

    /// test-cwjack: the verb sets only the contact mask the board turns into
    /// the SUB model's byte 0x33; a mask outside the two contacts is refused.
    #[test]
    #[cfg(all(feature = "test-cwjack", not(feature = "subcpu-real")))]
    fn cw_jack_sets_only_the_two_sub_model_contacts() {
        for (mask, want) in [("1", 1u8), ("2", 2), ("3", 3), ("0", 0)] {
            let (r, _, lines) = run(&format!("cw-jack {mask}\n"));
            assert_eq!(r, ["ok"], "{mask}");
            assert_eq!(lines.key_jack, want);
            assert!(!lines.power);
        }
        for bad in ["cw-jack 4", "cw-jack", "cw-jack 1 1", "cw-jack -1"] {
            let (r, _, lines) = run(&format!("{bad}\n"));
            assert!(r.iter().all(|l| !l.starts_with("ok")), "{bad}: {r:?}");
            assert_eq!(lines.key_jack, 0);
        }
    }
}
