use c55x::{board::Ic9700, sar::Conversion};

fn request(channel: u8) -> Conversion {
    Conversion {
        channel,
        pin_control: 0x3100,
        gpo_control: 0,
    }
}

#[test]
fn nominal_straps_and_external_drive_use_the_selected_reference() {
    let mut board = Ic9700::default();
    for channel in 2..=5 {
        assert_eq!(board.sar_sample(request(channel)), Ok(0));
    }
    board.dv_mat_microvolts = [400_000, 650_000, 1_300_000, 2_000_000];
    assert_eq!(board.sar_sample(request(2)), Ok(315));
    assert_eq!(board.sar_sample(request(3)), Ok(512));
    assert_eq!(board.sar_sample(request(4)), Ok(1023));
    assert_eq!(board.sar_sample(request(5)), Ok(1023));
    board.sar_reference_microvolts = 2_000_000;
    assert_eq!(board.sar_sample(request(3)), Ok(332));
}

#[test]
fn unknown_board_routes_fail_instead_of_returning_a_strap() {
    let mut board = Ic9700::default();
    assert!(board.sar_sample(request(1)).is_err());
    let mut r = request(2);
    r.pin_control ^= 0x100;
    assert!(board.sar_sample(r).is_err());
    r = request(2);
    r.gpo_control = 0x10;
    assert!(board.sar_sample(r).is_err());
    board.sar_reference_microvolts = 0;
    assert!(board.sar_sample(request(2)).is_err());
}
