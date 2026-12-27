mod common;
use fatfs::{BlockDevice, Error, Volume, write_guard::WriteGuard};

#[test]
fn read_write_flush_and_readback_errors_lock_writes_across_remounts() {
    for cause in 0..4 {
        struct Dev { d: common::Sparse, cause: usize, armed: bool }
        impl BlockDevice for Dev {
            fn sectors(&self) -> u64 { self.d.sectors() }
            fn read(&mut self, at: u64, b: &mut [u8]) -> fatfs::Result<()> {
                if self.armed && self.cause == 0 { return Err(Error::Io); }
                self.d.read(at, b)
            }
            fn write(&mut self, at: u64, b: &[u8]) -> fatfs::Result<()> {
                if self.armed && self.cause == 1 { return Err(Error::Io); }
                self.d.write(at, b)
            }
            fn flush(&mut self) -> fatfs::Result<()> {
                if self.armed && self.cause == 2 { return Err(Error::Io); }
                Ok(())
            }
        }
        let mut dev = Dev { d: common::fat32(131072), cause, armed: true };
        let mut guard = WriteGuard::new(&mut dev);
        let mut b = [0; 512];
        match cause {
            0 => assert_eq!(guard.read(0, &mut b), Err(Error::Io)),
            1 => assert_eq!(guard.write(0, &b), Err(Error::Io)),
            2 => assert_eq!(guard.flush(), Err(Error::Io)),
            _ => {
                let Volume::Fat(mut f) = Volume::open(&mut guard).unwrap() else { panic!() };
                f.device().verification_failed();
            }
        }
        assert!(guard.locked());
        // Remounts cannot replace the outer guard or clear its latch.
        if cause != 0 { Volume::open(&mut guard).unwrap(); }
        for _ in 0..20 { assert_eq!(guard.write(0, &b), Err(Error::WriteLocked)); }
    }
}

#[test]
fn a_fat_readback_mismatch_latches_the_same_guard_through_partition_adapters() {
    struct LostWrite(common::Sparse);
    impl BlockDevice for LostWrite {
        fn sectors(&self) -> u64 { self.0.sectors() }
        fn read(&mut self, at: u64, b: &mut [u8]) -> fatfs::Result<()> { self.0.read(at, b) }
        fn write(&mut self, _: u64, _: &[u8]) -> fatfs::Result<()> { Ok(()) }
    }
    let mut guard = WriteGuard::new(LostWrite(common::fat32(131072)));
    let Volume::Fat(mut f) = Volume::open(&mut guard).unwrap() else { panic!() };
    assert_eq!(f.write_stream_verified("probe.img", 65536, |_, b| { b.fill(0x38); Ok(()) }), Err(Error::Verify));
    drop(f);
    assert!(guard.locked());
    assert_eq!(guard.write(0, &[0; 512]), Err(Error::WriteLocked));
    Volume::open(&mut guard).unwrap();
}
