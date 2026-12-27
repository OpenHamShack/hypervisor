//! Compile with a signed picker identity, then run this ignored gate explicitly:
//! ICOM_HV_UPDATE_GENERATION=1 ICOM_HV_UPDATE_RELEASE=1 cargo test ...
//!   --features self-update --test signed_upload -- --ignored
#![cfg(feature = "self-update")]
use bcm2710_net::{radios, update_identity, upload};

struct Untouched;
impl fatfs::BlockDevice for Untouched {
    fn sectors(&self) -> u64 { panic!("signed bank touched by legacy upload") }
    fn read(&mut self, _: u64, _: &mut [u8]) -> fatfs::Result<()> { panic!("legacy read") }
    fn write(&mut self, _: u64, _: &[u8]) -> fatfs::Result<()> { panic!("legacy write") }
}

#[test]
#[ignore = "requires baked nonzero ICOM_HV_UPDATE_RELEASE and self-update"]
fn signed_picker_refuses_both_upload_paths_before_io() {
    assert_ne!(update_identity::RELEASE, 0, "build with a signed picker identity");
    let reason = "signed radio banks are immutable; install a release";
    assert_eq!(radios::put(Untouched, "ic7300", &[0; 16]), Err(reason));
    assert_eq!(radios::put_stream(Untouched, "ic7300", 16,
        |_, _| panic!("stream consumed for signed bank")), Err(reason));
    let mut staging = [0; 16];
    assert_eq!(upload::put_target(Untouched, upload::Target::Image("ic7300"),
        16, 0, &mut staging, || 0), (0, Err(reason)));
    assert_eq!(staging, [0; 16]);
}
