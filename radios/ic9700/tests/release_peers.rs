//! Release-specific identities must survive reset without opening TX paths.
// These read the version frame the stub DSP builds. Under dsp-c5517 the
// native peer answers from IC331's firmware instead (0xff with none).
#![cfg(not(feature = "dsp-c5517"))]
use ic9700::board::Board;
use rza1::spi::SpiTarget;

fn versions(aux: &[&'static [u8]]) -> (u32, u32, Vec<u8>, Vec<u8>) {
    let mut board = Board::new(&[], 0, aux);
    let fpga = board.parts.fpga.read(0x7f0, 4);
    let public = board.parts.fpga.read(0x7f4, 4);
    board.parts.dsp.set_reset(false);
    let initial: Vec<_> = (0..23).map(|_| board.parts.dsp.transfer(0, 0xff)).collect();
    board.parts.dsp.set_reset(true);
    board.parts.dsp.set_reset(false);
    let reset: Vec<_> = (0..23).map(|_| board.parts.dsp.transfer(0, 0xff)).collect();
    assert_eq!(initial, reset, "reset must preserve the configured cohort");
    assert_eq!(&initial[18..22], &[0; 4]);
    (fpga, public, initial[2..10].to_vec(), initial[10..18].to_vec())
}

#[test]
fn available_release_cohorts_report_both_internal_and_public_identities() {
    assert_eq!(versions(&[&[], b"IHV97VER3.51-0003.25"]),
               (0x0033_3235, 0x0031_3037, b"1.06-000".to_vec(), b"3.51-000".to_vec()));
    assert_eq!(versions(&[&[], b"IHV97VER3.62-0003.27"]), versions(&[]));
}

#[test]
fn absent_truncated_unrecognized_and_mixed_metadata_preserve_default_identity() {
    let default = versions(&[]);
    for metadata in [b"".as_slice(), b"IHV97VER", b"not-release-metadata!",
                     b"IHV97VER3.51-0003.27", b"IHV97VER9.99-0009.99"] {
        assert_eq!(versions(&[&[], metadata]), default);
    }
}

fn sub_reply(metadata: &'static [u8]) -> Vec<u8> {
    let mut board = Board::new(&[], 0, &[&[], metadata]);
    let sub = &mut board.parts.sub;
    sub.request(1, false);
    for byte in [0xfc, 6, 0x78, 0xfe] { sub.cpu_byte(byte); }
    sub.request(2, true);
    sub.step(10_000_000);
    let mut out = [0; ic9700::subcpu::REPLY_MAX];
    let n = sub.send_now(10_000_000, false, &mut out);
    assert!(n > 0);
    out[..n].to_vec()
}

#[test]
fn regional_metadata_changes_the_identity_letter_and_the_version_diodes() {
    let e = sub_reply(b"IHV97VER3.62-0003.272.10-E00");
    let j = sub_reply(b"IHV97VER3.62-0003.272.10-J00");
    assert!(e.windows(6).any(|s| s == b"210E00"));
    assert!(j.windows(6).any(|s| s == b"210J00"));
    assert_eq!(e.len(), j.len());
    // The identity letter, and the version diodes the reply carries: a new
    // radio on an E release is European, on a J release Japanese (none set).
    let diodes = ic9700::board::EUR_ID_MATRIX.iter().filter(|&&b| b != 0).count();
    assert_eq!(e.iter().zip(&j).filter(|(a,b)| a != b).count(), 1 + diodes);
    assert_eq!(e, sub_reply(b"IHV97VER3.62-0003.27"), "legacy metadata keeps the global identity");
    assert_eq!(versions(&[&[], b"IHV97VER3.62-0003.272.10-J00"]), versions(&[]));
}

/// What a host that runs any official update does (apps/emulator, from the
/// update header): the same identities as the matching metadata record,
/// and any other well-formed release's own.
#[test]
fn release_units_set_after_construction_match_the_metadata_record() {
    let set = |dsp: &str, fpga: &str, region: &str| {
        let mut board = Board::new(&[], 0, &[]);
        board.set_release_units(dsp, fpga, region);
        board
    };
    let read = |board: &mut Board| {
        let fpga = board.parts.fpga.read(0x7f0, 4);
        board.parts.dsp.set_reset(false);
        let status: Vec<_> = (0..23).map(|_| board.parts.dsp.transfer(0, 0xff)).collect();
        (fpga, status[10..18].to_vec())
    };
    assert_eq!(read(&mut set("3.51-000", "3.25", "2.10-E00")), {
        let mut b = Board::new(&[], 0, &[&[], b"IHV97VER3.51-0003.25"]);
        read(&mut b)
    });
    assert_eq!(read(&mut set("3.13-000", "3.11", "2.10-E00")), (0x0033_3131, b"3.13-000".to_vec()));
}
