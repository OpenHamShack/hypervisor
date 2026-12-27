//! Protocol names copied from each radio's fpctl table. No radio crate or
//! firmware is linked into the host application.
pub struct Panel {
    pub keys: &'static [&'static str],
    pub encoders: &'static [&'static str],
    pub provisional: bool,
}

pub fn for_radio(radio: &str) -> Option<Panel> {
    let (keys, encoders): (&[&str], &[&str]) = match radio {
        "ic7300" => (
            &[
                "TRANSMIT",
                "TUNER",
                "VOX_BK_IN",
                "MENU",
                "FUNCTION",
                "M_SCOPE",
                "QUICK",
                "XFC",
                "P_AMP_ATT",
                "NOTCH",
                "NB",
                "NR",
                "EXIT",
                "AUTO_TUNE",
                "SPEECH_LOCK",
                "MPAD",
                "A_B",
                "V_M",
                "M_CH_UP",
                "M_CH_DN",
                "RIT",
                "DELTA_TX",
                "CLEAR",
                "SPLIT",
                "MULTI_PUSH",
                "PBT_CLR",
                "EXT1",
                "EXT2",
                "EXT3",
                "EXT4",
                "MIC_UP",
                "MIC_DN",
                "POWER",
                "PTT",
            ],
            &["MAIN_DIAL", "MULTI", "PBT_IN", "PBT_OUT"],
        ),
        "ic705" => (
            &[
                "PBT_PUSH",
                "MULTI_PUSH",
                "RIT_DTX",
                "MENU",
                "AF_RF_SQL_PUSH",
                "CALL_DR",
                "VOX_BK_IN",
                "FUNCTION",
                "M_SCOPE",
                "QUICK",
                "EXIT",
                "SPEECH_LOCK",
                "AUTO_TUNE",
                "SCAN",
                "MPAD",
                "XFC",
                "POWER",
                "PTT",
            ],
            &["MAIN_DIAL", "PBT", "AF_RF_SQL", "MULTI"],
        ),
        "ic9700" => (
            &[
                "TRANSMIT",
                "CALL_DR",
                "VOX_BK_IN",
                "MENU",
                "FUNCTION",
                "M_SCOPE",
                "QUICK",
                "XFC",
                "P_AMP_ATT",
                "NOTCH",
                "NB",
                "NR",
                "EXIT",
                "SPEECH_LOCK",
                "AFC_AUTO_TUNE",
                "MEMO_PAD",
                "SCAN",
                "TONE",
                "A_B",
                "VFO_MEMORY",
                "SPLIT",
                "RIT",
                "KHZ_M_CH",
                "PBT",
                "MULTI_PUSH",
                "MAIN_PUSH",
                "SUB_PUSH",
                "MIC_DOWN",
                "MIC_UP",
                "POWER",
            ],
            &["MAIN_DIAL", "MULTI"],
        ),
        "ic7610" => (
            &[
                "POWER",
                "TRANSMIT",
                "TIMER",
                "TUNER",
                "NB",
                "NR",
                "MENU",
                "M_SCOPE",
                "MP_W",
                "MP_R",
                "AUTO_TUNE",
                "QUICK",
                "EXIT",
                "REC",
                "PLAY",
                "SPEECH_LOCK",
                "BAND_1_8",
                "BAND_3_5",
                "BAND_7",
                "BAND_10",
                "BAND_14",
                "BAND_18",
                "BAND_21",
                "BAND_24",
                "BAND_28",
                "BAND_50",
                "GENE",
                "SPLIT",
                "DUAL_W",
                "MAIN_SUB",
                "XFC",
                "CHANGE",
                "FILTER",
                "APF_TPF",
                "RIT",
                "DELTA_TX",
                "CLEAR",
                "MUTE_MAIN",
                "MUTE_SUB",
                "PBT_CLR",
                "MULTI_PUSH",
            ],
            &["MAIN_DIAL", "MULTI", "PBT_IN", "PBT_OUT", "RIT_DELTA_TX"],
        ),
        _ => return None,
    };
    Some(Panel {
        keys,
        encoders,
        provisional: radio == "ic7610",
    })
}

/// Use the shared host policy for the panel send boundary and its UI.
pub fn refused(name: &str) -> bool {
    !tx_guard::panel("press", &[name], Some(name))
}

/// Firmware outputs received from the read-only control-port snapshot.
pub fn parse_leds(reply: &str) -> std::io::Result<radio3d::leds::Leds> {
    use crate::image::invalid;
    use radio3d::leds::{CHANNELS, Leds};
    if reply.split_ascii_whitespace().next() != Some("ok") { return Err(invalid("Panel status unavailable")); }
    let field = |key: &str| -> std::io::Result<&str> {
        let mut values = reply.split_ascii_whitespace().filter_map(|s| s.strip_prefix(key));
        let value = values.next().ok_or_else(|| invalid("Incomplete panel status"))?;
        if values.next().is_some() { return Err(invalid("Duplicate panel field")); }
        Ok(value)
    };
    if field("panel-v=")? != "1" { return Err(invalid("Unsupported panel status version")); }
    let hex = |key| -> std::io::Result<u8> {
        let v = field(key)?;
        if v.len() != 2 || !v.bytes().all(|b| b.is_ascii_hexdigit()) { return Err(invalid("Invalid panel mask")); }
        u8::from_str_radix(v,16).map_err(|_| invalid("Invalid panel mask"))
    };
    let (on, known) = (hex("leds=")?, hex("leds-known=")?);
    if known & !CHANNELS != 0 || on & !known != 0 { return Err(invalid("Invalid panel channels")); }
    if field("radio=")? != "ic7300" {
        if on == 0 && known == 0 { return Ok(Leds::UNKNOWN); }
        return Err(invalid("Panel output is for another radio"));
    }
    Ok(Leds { on, known })
}

#[derive(Default)]
pub struct Indicators {
    state: radio3d::leds::Leds,
    at: Option<std::time::Instant>,
}
impl Indicators {
    pub fn accept(&mut self, state: radio3d::leds::Leds, at: std::time::Instant) {
        self.state = state; self.at = Some(at);
    }
    pub fn current(&self, now: std::time::Instant) -> radio3d::leds::Leds {
        if self.at.is_some_and(|at| now.saturating_duration_since(at) < std::time::Duration::from_secs(2)) {
            self.state
        } else { radio3d::leds::Leds::UNKNOWN }
    }
}

#[cfg(test)]
mod led_tests {
    use super::*;
    use radio3d::leds::Leds;
    #[test]
    fn versioned_status_requires_complete_unambiguous_fields() {
        for mask in [0,1,3,5,7] {
            assert_eq!(parse_leds(&format!("ok radio=ic7300 panel-v=1 leds={mask:02x} leds-known=07 extra=future")).unwrap(), Leds::ic7300(mask));
        }
        for bad in ["ok power-led=1", "ok radio=ic7300 panel-v=2 leds=03 leds-known=07",
            "ok radio=ic7300 panel-v=1 leds=05", "ok radio=ic7300 panel-v=1 leds=05 leds-known=00",
            "ok radio=ic705 panel-v=1 leds=05 leds-known=07", "ok radio=ic7300 panel-v=1 leds=05 leds=03 leds-known=07",
            "ok radio=ic7300 panel-v=1 leds=ff leds-known=ff", "err unavailable"] {
            assert!(parse_leds(bad).is_err(), "{bad}");
        }
        assert_eq!(parse_leds("ok radio=unknown panel-v=1 leds=00 leds-known=00").unwrap(), Leds::UNKNOWN);
    }
    #[test]
    fn a_failed_or_stale_poll_clears_the_lamps() {
        let now=std::time::Instant::now(); let mut s=Indicators::default();
        assert_eq!(s.current(now), Leds::UNKNOWN);
        s.accept(Leds::ic7300(5),now);
        assert_eq!(s.current(now).on,5);
        assert_eq!(s.current(now+std::time::Duration::from_secs(2)),Leds::UNKNOWN);
        s.accept(Leds::UNKNOWN,now);
        assert_eq!(s.current(now),Leds::UNKNOWN);
    }
}
