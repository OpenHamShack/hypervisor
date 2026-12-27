//! Runtime receive-chain calibration and telemetry shared by cores 0 and 3.
//! Offsets are tenths of dB on the relative model scale, not antenna power.
use core::sync::atomic::{AtomicI32, Ordering};
static CAL: [AtomicI32; 4] = [const { AtomicI32::new(-300) }; 4];
pub static LEVEL_DBM10: AtomicI32 = AtomicI32::new(i32::MIN);
/// Runtime info publishes the native label; card inventory uses its slug.
/// The picker must keep the generic receive response.
pub fn ic7300_receive_model(radio: &str) -> bool {
    radio.eq_ignore_ascii_case("IC-7300") || radio.eq_ignore_ascii_case("ic7300")
}
pub fn calibration(radio: &str) -> i32 {
    input::tiles::find(radio).map_or(-300, |i| CAL[i].load(Ordering::Acquire))
}
pub fn set(radio: &str, value: &str) -> Result<(), &'static str> {
    let i = input::tiles::find(radio).ok_or("unknown radio")?;
    let db10 = value
        .parse::<i32>()
        .ok()
        .filter(|v| (-2000..=1000).contains(v))
        .ok_or("calibration must be -2000..1000 tenths of dB")?;
    CAL[i].store(db10, Ordering::Release);
    Ok(())
}
pub fn append(out: &mut impl core::fmt::Write) -> core::fmt::Result {
    let mut radio = [0; 64];
    let n = crate::ctl::RADIO.get(&mut radio);
    let radio = core::str::from_utf8(&radio[..n]).unwrap_or("unknown");
    let state = match crate::links::rf_owner() {
        crate::links::RF_FILE => "playing",
        crate::links::RF_NETWORK => "network",
        _ => "stopped",
    };
    write!(out, " live_radio={radio} state={state}")?;
    let level = LEVEL_DBM10.load(Ordering::Acquire);
    if state != "stopped" && level != i32::MIN {
        write!(out, " level_dbm10={level}")?;
    }
    for (i, r) in input::tiles::RADIOS.iter().enumerate() {
        write!(out, " cal{i}={}", calibration(r.name))?;
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    #[test]
    fn native_labels_and_card_names_select_7300_response() {
        assert!(super::ic7300_receive_model(ic7300::NAME));
        assert!(super::ic7300_receive_model(input::tiles::RADIOS[0].name));
        assert!(!super::ic7300_receive_model("picker"));
        assert!(!super::ic7300_receive_model(input::tiles::RADIOS[1].label));
    }
    #[test]
    fn runtime_calibration_validates_before_changing_a_radio() {
        assert!(super::set("ic7610", "-427").is_ok());
        assert_eq!(super::calibration("ic7610"), -427);
        assert!(super::set("ic7610", "1001").is_err());
        assert!(super::set("ic7610", "-20\nrf off").is_err());
        assert!(super::set("other", "0").is_err());
        assert_eq!(super::calibration("ic7610"), -427);
        super::set("ic7610", "-300").unwrap();
    }
}
