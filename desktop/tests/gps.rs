mod support;
use icom_hv_desktop::{client::Info, gps::Model};
#[test]
fn gps_panel_tracks_fix_loss_time_source_and_the_data_jack() {
    let (client, server) = support::control(
        [
            "ok gps=fix sats=12 grid=IO86JA clock_source=gps data9700=enabled\n",
            "ok gps=nofix sats=3 grid=------ clock_source=ntp data9700=off\n",
            "ok gps=none sats=0 grid=------ clock_source=none data9700=no-device\n",
            "err GPS not built\n",
        ]
        .map(|s| ("gps status".into(), s.into()))
        .to_vec(),
    );
    let m = Model::refresh(&client).unwrap();
    assert_eq!(m.fix, "fix");
    assert_eq!(m.satellites, Some(12));
    assert_eq!(m.grid, "IO86JA");
    assert_eq!(m.utc_source, "gps");
    assert_eq!(m.data_feed, "enabled");
    let m = Model::refresh(&client).unwrap();
    assert_eq!(m.grid, "—");
    assert_eq!(m.utc_source, "ntp");
    assert_eq!(m.data_feed, "off");
    let m = Model::refresh(&client).unwrap();
    assert_eq!(m.fix, "none");
    assert_eq!(m.data_feed, "no-device");
    assert!(Model::refresh(&client).is_err());
    server.join().unwrap();
    let info = Info::parse(
        "ok tag=old radio=ic9700 lcd=1,1,3 gps=fix sats=8 grid=IO86JA clock_source=ntp".into(),
    )
    .unwrap();
    assert_eq!(
        Model::from_info(&info).unwrap().data_feed,
        "not reported by this host"
    );
}
