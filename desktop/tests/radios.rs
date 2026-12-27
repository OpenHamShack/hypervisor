mod support;
use icom_hv_desktop::{client::Info, image::crc32, radio::Tile};
#[test]
fn experimental_7610_tile_tracks_card_and_running_image_status() {
    let data = "ic7610.img 10 00000000\nic7300.img 20 00000000\n";
    let (client, server) = support::control(vec![
        (
            "card ls radios".into(),
            format!("ok {} {:08x}\n{data}", data.len(), crc32(data.as_bytes())),
        ),
        (
            "info".into(),
            "ok tag=experimental-7610 radio=ic7610 lcd=800,480,2400\n".into(),
        ),
    ]);
    let tiles = Tile::refresh(&client).unwrap();
    let t = &tiles[3];
    assert!(t.experimental);
    assert!(t.on_card);
    assert!(t.running);
    assert!(!t.launchable);
    assert!(t.label.contains("Experimental"));
    assert!(t.status.contains("experimental-7610"));
    assert!(t.status.contains("800 × 480"));
    assert!(tiles[0].launchable);
    server.join().unwrap();
    let picker = Info::parse("ok tag=picker radio=picker lcd=1,1,3".into()).unwrap();
    assert_eq!(
        Tile::all(Some(&[]), Some(&picker))[3].status,
        "Image missing from card"
    );
    assert!(
        Tile::all(Some(&["ic7610".into()]), Some(&picker))[3]
            .status
            .contains("Experimental")
    );
}

#[test]
fn worker_lists_real_card_format_in_picker_and_every_radio_with_per_connection_auth() {
    use icom_hv_desktop::{
        radio::CardRadios,
        worker::{Event, Worker},
    };
    use std::time::Duration;
    let data = b"# radios: free 100 of 200 bytes\nic7300.img 10 12345678\nic7300.eep 4 00000000\nic9700.img 20 12345678\nic705.img 30 12345678\nic7610.img 40 12345678\nic7610.eep 4 00000000\n";
    for radio in ["picker", "ic7300", "ic9700", "ic705", "ic7610"] {
        for pin in ["", "test-passphrase"] {
            let info = format!("ok tag=card-{radio} radio={radio} lcd=0,0,0\n");
            let payload = [
                format!("ok {} {:08x}\n", data.len(), crc32(data)).as_bytes(),
                data,
            ]
            .concat();
            let (client, server) = support::control_authenticated(
                vec![
                    ("info".into(), info.as_bytes().to_vec()),
                    ("card ls radios".into(), payload),
                ],
                pin,
            );
            let worker = Worker::start(client);
            let mut cache = CardRadios::default();
            loop {
                if let Event::Radios(result) =
                    worker.events.recv_timeout(Duration::from_secs(4)).unwrap()
                {
                    cache.accept(result);
                    break;
                }
            }
            worker.stop();
            server.join().unwrap();
            assert!(cache.error.is_empty(), "{}", cache.error);
            let info = Info::parse(info.trim().into()).unwrap();
            assert!(
                Tile::all(cache.names.as_deref(), Some(&info))
                    .iter()
                    .all(|t| t.on_card)
            );
        }
    }
}

#[test]
fn failed_listing_is_unknown_and_preserves_last_success_until_disconnect() {
    use icom_hv_desktop::radio::CardRadios;
    let info = Info::parse("ok tag=test radio=ic7610 lcd=1,1,3".into()).unwrap();
    let mut cache = CardRadios::default();
    cache.accept(Err("card unavailable".into()));
    let tiles = Tile::all(cache.names.as_deref(), Some(&info));
    assert!(tiles[0].status.contains("unknown"));
    assert!(!tiles[0].launchable);
    cache.accept(Ok(vec!["ic7300".into()]));
    cache.accept(Err("CRC mismatch".into()));
    assert!(Tile::all(cache.names.as_deref(), Some(&info))[0].launchable);
    assert_eq!(cache.error, "CRC mismatch");
    cache.accept(Ok(vec![])); // A successful empty listing really is empty.
    assert_eq!(
        Tile::all(cache.names.as_deref(), Some(&info))[0].status,
        "Image missing from card"
    );
    assert!(cache.error.is_empty());
    cache = CardRadios::default(); // Disconnect / another board drops the cache.
    assert!(cache.names.is_none());
}

#[test]
fn bad_crc_and_auth_failure_reach_the_card_model_as_errors() {
    use icom_hv_desktop::radio::CardRadios;
    for response in ["ok 1 00000000\nx", "err authentication required\n"] {
        let (client, server) = support::control(vec![("card ls radios".into(), response.into())]);
        let mut cache = CardRadios::default();
        cache.accept(client.radios().map_err(|e| e.to_string()));
        assert!(cache.names.is_none());
        assert!(!cache.error.is_empty());
        server.join().unwrap();
    }
}

#[test]
fn experimental_7610_can_be_picked_when_its_image_is_on_the_card() {
    use icom_hv_desktop::radio;
    let info = Info::parse("ok tag=picker radio=picker lcd=1,1,3".into()).unwrap();
    assert!(Tile::all(Some(&["ic7610".into()]), Some(&info))[3].launchable);
    let (client, server) = support::control(vec![
        (
            "info".into(),
            "ok tag=picker radio=picker lcd=1,1,3\n".into(),
        ),
        ("pick ic7610".into(), "ok pick ic7610 requested\n".into()),
        (
            "info".into(),
            "ok tag=card-ic7610 radio=ic7610 lcd=1,1,3\n".into(),
        ),
    ]);
    assert_eq!(
        radio::switch(&client, "ic7610", std::time::Duration::from_secs(2), |_| {})
            .unwrap()
            .radio,
        "ic7610"
    );
    server.join().unwrap();
}
