//! Synthetic reproduction of the coordinator's small shared boot partition.
#![allow(dead_code)]
use fatfs::{BlockDevice, Error, Part, Result, Volume, SECTOR};

pub const FIRST: usize = 2048;
pub const TOTAL: u64 = 66_059_264;
pub const FREE: u64 = 13_943_296;
pub const IMAGE: usize = 5_194_672;
pub const RADIOS: [(&str, usize); 4] = [
    ("ic7300", IMAGE), ("ic9700", 8_570_000),
    ("ic705", 9_390_000), ("ic7610", 12_700_000),
];
pub struct Disk(pub Vec<u8>);
impl BlockDevice for Disk {
    fn sectors(&self) -> u64 { (self.0.len() / SECTOR) as u64 }
    fn read(&mut self, lba: u64, bytes: &mut [u8]) -> Result<()> {
        let at = lba as usize * SECTOR;
        bytes.copy_from_slice(self.0.get(at..at + bytes.len()).ok_or(Error::Io)?);
        Ok(())
    }
    fn write(&mut self, lba: u64, bytes: &[u8]) -> Result<()> {
        let at = lba as usize * SECTOR;
        self.0.get_mut(at..at + bytes.len()).ok_or(Error::Io)?.copy_from_slice(bytes);
        Ok(())
    }
}
impl Disk {
    pub fn layout(fat16: bool, free: u64) -> Self {
        // Both geometries have exactly 129022 data sectors. The real BPB
        // has not been supplied; cover FAT16/1KiB and FAT32/512B clusters.
        let count = if fat16 { 129564 } else { 131102 };
        let free = if fat16 { free / 1024 * 1024 } else { free };
        let mut d = Self(vec![0; (FIRST + count) * SECTOR]);
        fatfs::format::format(&mut Part { dev: &mut d, first: FIRST as u64, count: count as u64 },
            &fatfs::format::Options { spc: if fat16 { 2 } else { 1 }, fat16,
                label: *b"PUTSAFETY  ", serial: 17, hidden: FIRST as u32 }).unwrap();
        d.0[510..512].copy_from_slice(&[0x55, 0xaa]);
        d.0[450] = if fat16 { 0x0e } else { 0x0c };
        d.0[454..458].copy_from_slice(&(FIRST as u32).to_le_bytes());
        d.0[458..462].copy_from_slice(&(count as u32).to_le_bytes());
        let mut f = d.mount();
        f.preserve_boot_state();
        f.write("config.txt", b"kernel=zboot.bin\ninitramfs picker.bin followkernel\n").unwrap();
        for (name, size) in [("start4.elf", 4 << 20), ("fixup4.dat", 8192),
            ("zboot.bin", 256 << 10), ("picker.bin", 1 << 20), ("picker.old", 1 << 20),
            ("PI400.STA", 1024)] {
            f.write(name, &vec![0x47; size]).unwrap();
        }
        f.mkdir("radios").unwrap();
        for (i, (name, len)) in RADIOS.iter().enumerate() {
            f.write(&format!("radios/{name}.img"), &vec![0x70 + i as u8; *len]).unwrap();
            f.write(&format!("radios/{name}.eep"), &vec![0x30 + i as u8; 2048]).unwrap();
            f.write(&format!("radios/{name}.boots"), &[0x21; 512]).unwrap();
        }
        assert_eq!(f.total_bytes(), TOTAL);
        let remaining = f.free_bytes().unwrap();
        f.write("extras.bin", &vec![0x55; (remaining - free) as usize]).unwrap();
        assert_eq!(f.free_bytes().unwrap(), free);
        drop(f);
        d
    }
    pub fn mount(&mut self) -> fatfs::fat::Fat<Part<&mut Self>> {
        match Volume::open(self).unwrap() { Volume::Fat(f) => f, _ => panic!("not FAT") }
    }
    pub fn bytes(&mut self, path: &str) -> Vec<u8> {
        Volume::open(self).unwrap().read(path, 32 << 20).unwrap()
    }
    pub fn free(&mut self) -> u64 { self.mount().free_bytes().unwrap() }
    /// All preexisting metadata and allocated data sectors must be identical.
    /// Free data sectors are scratch until publication and may have changed.
    pub fn assert_unpublished(&self, before: &[u8]) {
        let base = FIRST * SECTOR;
        let b = &before[base..];
        let u16at = |at| u16::from_le_bytes(b[at..at + 2].try_into().unwrap()) as usize;
        let u32at = |at| u32::from_le_bytes(b[at..at + 4].try_into().unwrap()) as usize;
        let spc = b[13] as usize;
        let reserved = u16at(14);
        let fat16 = u16at(22) != 0;
        let fat_len = if fat16 { u16at(22) } else { u32at(36) };
        let start = reserved + b[16] as usize * fat_len + (u16at(17) * 32).div_ceil(SECTOR);
        let entry = if fat16 { 2 } else { 4 };
        for lba in 0..before.len() / SECTOR {
            let allocated = if lba < FIRST + start { true } else {
                let c = (lba - FIRST - start) / spc + 2;
                let at = base + reserved * SECTOR + c * entry;
                before[at..at + entry].iter().any(|&v| v != 0)
            };
            if allocated {
                let at = lba * SECTOR;
                assert_eq!(&self.0[at..at + SECTOR], &before[at..at + SECTOR], "changed preexisting sector {lba}");
            }
        }
    }
}
