use super::*;
struct RadioInfo;
impl core::fmt::Display for RadioInfo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        crate::wifi_radio::info(f)
    }
}
impl Ctl {
    pub(super) fn radio_info(&self, s: &mut tcp::Socket<'_>) {
        let (mut tag, mut radio) = ([0; 64], [0; 64]);
        let tn = ctl::TAG.get(&mut tag);
        let rn = ctl::RADIO.get(&mut radio);
        let t = core::str::from_utf8(&tag[..tn]).unwrap_or("?");
        let r = core::str::from_utf8(&radio[..rn]).unwrap_or("?");
        let (_, fl) = ctl::FLASH.get();
        let (_, el) = ctl::EEPROM.get();
        let sd = ctl::SD_STATE.load(Ordering::Acquire);
        let sd_word = match sd {
            0 => "none",
            x if x & ctl::SD_IN != 0 => "in",
            _ => "out",
        };
        let g = |i: usize| ctl::LCD_GEOM[i].load(Ordering::Relaxed);
        Self::reply(
            s,
            format_args!(
                "ok tag={t} radio={r} flash={fl} eeprom={el} sd={sd_word}:{} flashlog={},{} lcd={},{},{}{} pidebug={}\n",
                sd & 0x3fff_ffff,
                ctl::FLASH_ERASES.load(Ordering::Relaxed),
                ctl::FLASH_PROGRAMS.load(Ordering::Relaxed),
                g(0),
                g(1),
                g(2),
                RadioInfo,
                cfg!(feature="pidebug") as u8
            ),
        );
    }
}
