#[path = "common/boot_volume.rs"]
mod boot;
use boot::{Disk, FREE, IMAGE};
use fatfs::{BlockDevice, Error, SECTOR, Volume};

struct Cut<'a> { disk: &'a mut Disk, left: usize, mismatch: bool, hit: bool }
impl BlockDevice for Cut<'_> {
    fn sectors(&self) -> u64 { self.disk.sectors() }
    fn read(&mut self, lba: u64, bytes: &mut [u8]) -> fatfs::Result<()> {
        self.disk.read(lba, bytes)?;
        if self.hit && self.mismatch { bytes[0] ^= 1; }
        Ok(())
    }
    fn write(&mut self, lba: u64, bytes: &[u8]) -> fatfs::Result<()> {
        for (i, b) in bytes.chunks(SECTOR).enumerate() {
            if self.left == 0 {
                self.hit = true;
                // Simulate a torn write to the sector being transferred.
                self.disk.0[(lba as usize + i) * SECTOR..][..73].fill(0xde);
                return if self.mismatch { Ok(()) } else { Err(Error::Io) };
            }
            self.disk.write(lba + i as u64, b)?;
            self.left -= 1;
        }
        Ok(())
    }
}
fn send(dev: impl BlockDevice, data: &[u8], cancel: bool) -> fatfs::Result<()> {
    let Volume::Fat(mut f) = Volume::open(dev)? else { panic!() };
    f.write_stream_verified("radios/ic7300.img", data.len(), |off, bytes| {
        if cancel && bytes.is_empty() { return Err(Error::Invalid); }
        bytes.copy_from_slice(&data[off..off + bytes.len()]);
        Ok(())
    })
}
#[test]
fn errors_at_every_block_of_first_multiblock_write_leave_all_metadata_and_files_identical() {
    let data = vec![0x83; IMAGE];
    for fat16 in [true, false] {
        let mut disk = Disk::layout(fat16, FREE);
        let free = disk.free();
        let before = disk.0.clone();
        for block in 0..128 {
            let mut cut = Cut { disk: &mut disk, left: block, mismatch: false, hit: false };
            assert_eq!(send(&mut cut, &data, false), Err(Error::Io));
            assert!(cut.hit);
            disk.assert_unpublished(&before);
            assert_eq!(disk.free(), free);
        }
        // Also fail in later chunks and at the very last sector, and test
        // acknowledged bad data separately from a driver-reported failure.
        for block in [128, 257, IMAGE.div_ceil(SECTOR) - 1] {
            for mismatch in [false, true] {
                let mut cut = Cut { disk: &mut disk, left: block, mismatch, hit: false };
                assert_eq!(send(&mut cut, &data, false), Err(if mismatch { Error::Verify } else { Error::Io }));
                assert!(cut.hit);
                disk.assert_unpublished(&before);
                assert_eq!(disk.free(), free);
            }
        }
        assert_eq!(send(&mut disk, &data, true), Err(Error::Invalid));
        disk.assert_unpublished(&before);
        assert_eq!(disk.free(), free);
        send(&mut disk, &data, false).unwrap();
        assert_eq!(disk.bytes("radios/ic7300.img"), data);
        assert_eq!(disk.free(), free);
        // Allocation, publication and retirement may alter FAT/FSInfo, but
        // neither BPB nor FAT sector zero (old boot chains) may be written.
        let base = boot::FIRST * SECTOR;
        assert_eq!(&disk.0[base..base + SECTOR], &before[base..base + SECTOR]);
        let reserved = u16::from_le_bytes(before[base + 14..base + 16].try_into().unwrap()) as usize;
        let at = base + reserved * SECTOR;
        assert_eq!(&disk.0[at..at + SECTOR], &before[at..at + SECTOR]);
    }
}

#[test]
fn failures_during_metadata_publication_preserve_every_unrelated_file_and_its_structure() {
    // Failures here are whole-sector errors (including between FAT mirrors),
    // not tears of a shared metadata sector. Unreferenced allocated clusters
    // and an old/new target entry are permitted; unrelated entries/chains/data
    // are byte-identical, without attempting writes to repair a failed card.
    struct PublishCut<'a> { disk: &'a mut Disk, left: usize, data_sectors: usize, hit: bool }
    impl BlockDevice for PublishCut<'_> {
        fn sectors(&self) -> u64 { self.disk.sectors() }
        fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> { self.disk.read(lba, b) }
        fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
            if self.data_sectors > 0 {
                self.data_sectors -= b.len() / SECTOR;
                return self.disk.write(lba, b);
            }
            if self.left == 0 { self.hit = true; return Err(Error::Io); }
            self.left -= 1;
            self.disk.write(lba, b)
        }
    }
    let data = vec![0x83; IMAGE];
    for fat16 in [true, false] {
        let original = Disk::layout(fat16, FREE);
        let base = boot::FIRST * SECTOR;
        let word = |at| u16::from_le_bytes(original.0[base + at..base + at + 2].try_into().unwrap()) as usize;
        let long = |at| u32::from_le_bytes(original.0[base + at..base + at + 4].try_into().unwrap()) as usize;
        let reserved = word(14);
        let fat_len = if fat16 { word(22) } else { long(36) };
        let width = if fat16 { 2 } else { 4 };
        let data_start = reserved + 2 * fat_len + (word(17) * 32).div_ceil(SECTOR);
        let spc = original.0[base + 13] as usize;
        let fat_start = base + reserved * SECTOR;
        let target = original.0.windows(11).position(|w| w == b"IC7300  IMG").unwrap();
        let mut protected = vec![true; original.0.len() / SECTOR];
        for (lba, keep) in protected.iter_mut().enumerate().skip(boot::FIRST + data_start) {
            let c = (lba - boot::FIRST - data_start) / spc + 2;
            let at = fat_start + c * width;
            *keep = original.0[at..at + width].iter().any(|&b| b != 0);
        }
        // Each metadata write boundary: a 5 MB chain exceeds the 64-sector
        // cache on FAT32, and retirement evicts metadata a second time.
        for cut in 0..400 {
            let mut disk = Disk(original.0.clone());
            let mut dev = PublishCut { disk: &mut disk, left: cut, data_sectors: IMAGE.div_ceil(SECTOR), hit: false };
            let result = send(&mut dev, &data, false);
            let hit = dev.hit;
            for (lba, &keep) in protected.iter().enumerate() {
                if !keep { continue; }
                let at = lba * SECTOR;
                if (fat_start..fat_start + 2 * fat_len * SECTOR).contains(&at) {
                    let index = (at - fat_start) % (fat_len * SECTOR) / width;
                    for off in (0..SECTOR).step_by(width) {
                        let c = index + off / width;
                        let was = &original.0[fat_start + c * width..fat_start + (c + 1) * width];
                        // New allocations and retirement of the target may
                        // differ, but every other allocated FAT entry must match.
                        let old_target = u16::from_le_bytes(original.0[target + 26..target + 28].try_into().unwrap()) as usize
                            | (u16::from_le_bytes(original.0[target + 20..target + 22].try_into().unwrap()) as usize) << 16;
                        if c >= old_target && c < old_target + IMAGE.div_ceil(spc * SECTOR) { continue; }
                        if was.iter().any(|&b| b != 0) {
                            assert_eq!(&disk.0[at + off..at + off + width], was, "FAT entry {c} cut {cut}");
                        }
                    }
                } else {
                    let ignored = if (at..at + SECTOR).contains(&target) { Some((target, target + 32)) }
                        else if !fat16 && at == base + SECTOR { Some((at + 488, at + 496)) }
                        else { None };
                    if let Some((a, b)) = ignored {
                        assert_eq!(&disk.0[at..a], &original.0[at..a], "sector {lba} cut {cut}");
                        assert_eq!(&disk.0[b..at + SECTOR], &original.0[b..at + SECTOR], "sector {lba} cut {cut}");
                    } else {
                        assert_eq!(&disk.0[at..at + SECTOR], &original.0[at..at + SECTOR], "sector {lba} cut {cut}");
                    }
                }
            }
            if !hit { result.unwrap(); break; }
            assert_eq!(result, Err(Error::Io));
            assert!(cut < 399, "did not cover the full publication/retirement sequence");
        }
    }
}
