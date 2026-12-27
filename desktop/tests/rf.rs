mod support;
use icom_hv_desktop::rf::{Model, Receiver, Source};
#[test]
fn sources_and_calibration_drive_the_control_port_per_radio() {
    let path = "Kiwi/20m CW.wav";
    let raw = format!(
        "ok rf0=1:{} rf1=0: rf2=0: rf3=2:{} live_radio=ic7300 state=network level_dbm10=-735 cal0=-300 cal1=-310 cal2=-320 cal3=-330\n",
        icom_hv_desktop::wifi::hex(b"kiwi:direct.example:8073"),
        icom_hv_desktop::wifi::hex(path.as_bytes())
    );
    let (client, server) = support::control(vec![
        ("rf status".into(), raw),
        ("rf ic9700 off".into(), "ok saved\n".into()),
        (
            "rf ic7300 kiwi kiwi:direct.example:8073".into(),
            "ok saved; external bridge required\n".into(),
        ),
        (format!("rf ic9700 iq {path}"), "ok saved\n".into()),
        (
            "rf ic7300 calibration -427".into(),
            "ok runtime calibration updated\n".into(),
        ),
        ("rf ic9700 calibration -427".into(), "err old host\n".into()),
    ]);
    let m = Model::refresh(&client).unwrap();
    assert_eq!(
        m.radios[0].source,
        Source::Kiwi("kiwi:direct.example:8073".into())
    );
    assert_eq!(m.radios[3].source, Source::Iq(path.into()));
    assert_eq!(m.level, Some(-735));
    assert_eq!(m.radios[1].calibration, Some(-310));
    assert_eq!(m.state, "network");
    Model::select(&client, "ic9700", &Source::Off).unwrap();
    Model::select(&client, "ic7300", &m.radios[0].source).unwrap();
    Model::select(&client, "ic9700", &Source::Iq(path.into())).unwrap();
    Model::calibrate(&client, "ic7300", -427).unwrap();
    assert!(Model::calibrate(&client, "ic9700", -427).is_err());
    assert!(Model::select(&client, "ic7300", &Source::Iq("a\nrf off".into())).is_err());
    assert!(Model::calibrate(&client, "ic7300", 1001).is_err());
    server.join().unwrap();
    assert!(Model::parse("ok rf0=1:zz").is_err());
    assert_eq!(
        Model::parse("ok rf0=0:").unwrap().radios[0].calibration,
        None
    );
}
#[test]
fn directory_reuses_kiwi_json_with_search_favourites_and_band_filtering() {
    let rows = Receiver::parse_list(&serde_json::json!({"receivers":[{"source":"kiwi:direct:8073","name":"GM8XBZ Scotland","loc":"Argyll","favourite":true,"usable":true,"bands_hz":[[0,30000000]]}]})).unwrap();
    assert!(rows[0].search.contains("argyll"));
    assert!(rows[0].favourite);
    assert!(rows[0].covers("ic7300"));
    assert!(!rows[0].covers("ic9700"));
}
