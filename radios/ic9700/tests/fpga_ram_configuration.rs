//! Synthetic transport/strapping witnesses only; no vendor configuration bytes.
use ic9700::cpld::{
    ram_config::{
        ClockOwner, Qualifications, RamConfiguration, Refusal, Status, Transport, BOARD_MSEL,
    },
    Cpld,
};

const IMAGE: &[u8] = &[0xa5, 0x3c, 0x81];
const QUALIFIED: Qualifications = Qualifications {
    flash_isolated: true,
    timing_and_alignment: true,
};

fn consume(load: &mut RamConfiguration<'_>, clock: ClockOwner) -> Vec<u8> {
    let mut bytes = Vec::new();
    let mut byte = 0;
    let mut bits = 0;
    while let Some(bit) = load.clock_bit(clock).unwrap() {
        byte = (byte << 1) | u8::from(bit);
        bits += 1;
        if bits == 8 {
            bytes.push(byte);
            byte = 0;
            bits = 0;
        }
    }
    assert_eq!(bits, 0);
    bytes
}

#[test]
fn as_straps_refuse_arm_master_and_missing_slave() {
    for transport in [
        Transport::ArmSpibscDualMaster,
        Transport::PassiveSerialMaster,
    ] {
        assert!(matches!(
            RamConfiguration::begin(0b10010, transport, QUALIFIED, IMAGE),
            Err(Refusal::SchemeMismatch)
        ));
    }
    assert!(matches!(
        RamConfiguration::begin(0b10010, Transport::ArmSpiSlave, QUALIFIED, IMAGE),
        Err(Refusal::NoSlaveOnBoardPins)
    ));
}

#[test]
fn external_as_requires_independent_isolation_and_timing() {
    for (q, expected) in [
        (Qualifications::default(), Refusal::FlashNotIsolated),
        (
            Qualifications {
                flash_isolated: true,
                timing_and_alignment: false,
            },
            Refusal::TimingUnqualified,
        ),
    ] {
        assert!(
            matches!(RamConfiguration::begin(0b10010, Transport::ExternalAsResponder, q, IMAGE),
            Err(error) if error == expected)
        );
    }
    for straps in [0b10010, 0b10011] {
        let mut load =
            RamConfiguration::begin(straps, Transport::ExternalAsResponder, QUALIFIED, IMAGE)
                .unwrap();
        assert_eq!(load.status(), Status::default());
        assert_eq!(load.clock_bit(ClockOwner::Fpga), Err(Refusal::InReset));
        load.release_nconfig();
        assert_eq!(load.finish(true), Err(Refusal::ImageIncomplete));
        assert_eq!(consume(&mut load, ClockOwner::Fpga), IMAGE);
        assert_eq!(
            load.status(),
            Status {
                nstatus: true,
                conf_done: false
            }
        );
        load.finish(true).unwrap();
        assert_eq!(
            load.status(),
            Status {
                nstatus: true,
                conf_done: true
            }
        );
        assert_eq!(
            load.clock_bit(ClockOwner::Fpga),
            Err(Refusal::AlreadyComplete)
        );
        load.assert_nconfig();
        assert_eq!(load.status(), Status::default());
    }
}

#[test]
fn installed_ps_and_standard_por_accept_arm_and_reject_as_responder() {
    assert!(matches!(
        RamConfiguration::begin(
            BOARD_MSEL,
            Transport::ArmSpibscSingleMaster,
            QUALIFIED,
            IMAGE
        ),
        Err(Refusal::WrongDataPin)
    ));
    for straps in [BOARD_MSEL, 0b10001] {
        assert!(matches!(
            RamConfiguration::begin(straps, Transport::ExternalAsResponder, QUALIFIED, IMAGE),
            Err(Refusal::SchemeMismatch)
        ));
        for transport in [
            Transport::ArmSpibscDualMaster,
            Transport::PassiveSerialMaster,
        ] {
            let mut load = RamConfiguration::begin(straps, transport, QUALIFIED, IMAGE).unwrap();
            load.release_nconfig();
            assert_eq!(consume(&mut load, ClockOwner::Arm), IMAGE);
            load.finish(true).unwrap();
            assert!(load.status().conf_done);
        }
    }
}

#[test]
fn wrong_clock_or_bad_image_never_sets_done_and_reset_restarts_at_byte_zero() {
    let mut load =
        RamConfiguration::begin(BOARD_MSEL, Transport::PassiveSerialMaster, QUALIFIED, IMAGE)
            .unwrap();
    load.release_nconfig();
    assert_eq!(
        load.clock_bit(ClockOwner::Fpga),
        Err(Refusal::WrongClockOwner)
    );
    assert_eq!(load.status(), Status::default());
    assert_eq!(load.finish(true), Err(Refusal::ImageRejected));
    load.assert_nconfig();
    load.release_nconfig();
    assert_eq!(consume(&mut load, ClockOwner::Arm), IMAGE);
    assert_eq!(load.finish(false), Err(Refusal::ImageRejected));
    assert_eq!(load.status(), Status::default());
    load.assert_nconfig();
    load.release_nconfig();
    assert_eq!(consume(&mut load, ClockOwner::Arm), IMAGE);
    load.finish(true).unwrap();
}

#[test]
fn jtag_is_independent_of_as_ps_fpp_selection_but_invalid_straps_are_refused() {
    for straps in [BOARD_MSEL, 0b10010, 0b10100, 0b00000] {
        let mut load =
            RamConfiguration::begin(straps, Transport::ExternalJtag, QUALIFIED, IMAGE).unwrap();
        load.release_nconfig();
        assert_eq!(consume(&mut load, ClockOwner::ExternalJtag), IMAGE);
        load.finish(true).unwrap();
    }
    for (straps, bytes, expected) in [
        (0b11111, IMAGE, Refusal::InvalidStraps),
        (BOARD_MSEL, &[][..], Refusal::EmptyImage),
    ] {
        assert!(
            matches!(RamConfiguration::begin(straps, Transport::ExternalJtag, QUALIFIED, bytes),
            Err(error) if error == expected)
        );
    }
}

#[test]
fn refused_ram_attempt_does_not_prevent_existing_stock_read_handoff() {
    let mut cpld = Cpld::new();
    cpld.write(2, 1);
    cpld.write(12, 0x40);
    assert_eq!(cpld.configs, 1);
    cpld.write(12, 0);
    cpld.write(2, 0);
    assert_eq!(cpld.read(8, false) & 0x38, 0);
    assert!(matches!(
        RamConfiguration::begin(
            BOARD_MSEL,
            Transport::PassiveSerialMaster,
            Qualifications::default(),
            IMAGE
        ),
        Err(Refusal::FlashNotIsolated)
    ));
    // Existing CPLD handshake only. Real recovery additionally requires the
    // stock held-CS READ03/address100000 and pin release (native witness).
    cpld.write(2, 1);
    assert_eq!(cpld.read(8, false) & 0x38, 0x10);
    cpld.write(12, 0x40);
    assert_eq!(cpld.read(8, false) & 0x38, 0x38);
    cpld.write(12, 0);
    assert_eq!(cpld.configs, 2);
}

#[test]
fn rbf_lsb_first_matches_already_reversed_flash_bytes() {
    let rbf = [0x96, 0xe1];
    let stored = [0x69, 0x87];
    let mut load =
        RamConfiguration::begin_rbf(BOARD_MSEL, Transport::PassiveSerialMaster, QUALIFIED, &rbf)
            .unwrap();
    load.release_nconfig();
    assert_eq!(consume(&mut load, ClockOwner::Arm), stored);
    load.finish(true).unwrap();
    load.assert_nconfig();
    load.release_nconfig();
    assert_eq!(consume(&mut load, ClockOwner::Arm), stored);
    let mut flash_order = RamConfiguration::begin(
        BOARD_MSEL,
        Transport::PassiveSerialMaster,
        QUALIFIED,
        &stored,
    )
    .unwrap();
    flash_order.release_nconfig();
    assert_eq!(consume(&mut flash_order, ClockOwner::Arm), stored);
}
