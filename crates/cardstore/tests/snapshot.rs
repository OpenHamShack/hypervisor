#![cfg(feature = "snapshot")]
use cardstore::{
    ops::Disk,
    snapshot::{Area, MIN_SECTORS, PART_TYPE},
};
use hv_core::snapshot::{Read, Result};

#[derive(Clone)]
struct Card {
    bytes: Vec<u8>,
    writes: usize,
    fail: Option<usize>,
}
impl Card {
    fn new() -> Self {
        let mut c = Self {
            bytes: vec![0; (MIN_SECTORS as usize + 4096) * 512],
            writes: 0,
            fail: None,
        };
        c.bytes[510..512].copy_from_slice(&[0x55, 0xaa]);
        c.bytes[450] = PART_TYPE;
        c.bytes[454..458].copy_from_slice(&2048u32.to_le_bytes());
        c.bytes[458..462].copy_from_slice(&(MIN_SECTORS as u32).to_le_bytes());
        c
    }
}
impl Disk for Card {
    fn sectors(&self) -> u64 {
        self.bytes.len() as u64 / 512
    }
    fn read(&mut self, s: u64, b: &mut [u8]) -> Result<()> {
        let p = s as usize * 512;
        b.copy_from_slice(self.bytes.get(p..p + b.len()).ok_or("read bounds")?);
        Ok(())
    }
    fn write(&mut self, s: u64, b: &[u8]) -> Result<()> {
        if self.fail == Some(self.writes) {
            return Err("injected power cut");
        }
        self.writes += 1;
        let p = s as usize * 512;
        self.bytes
            .get_mut(p..p + b.len())
            .ok_or("write bounds")?
            .copy_from_slice(b);
        Ok(())
    }
}
#[test]
fn publication_survives_every_write_boundary_and_never_uses_other_partitions() {
    let mut c = Card::new();
    let area = Area::locate(&mut c).unwrap().unwrap();
    let image = [17; 32];
    let data = vec![0xa5; 70001];
    let original = c.bytes[..2048 * 512].to_vec();
    area.save(&mut c, image, |w| w.bytes(b"previous snapshot"))
        .unwrap();
    c.writes = 0;
    let mut complete = c.clone();
    area.save(&mut complete, image, |w| w.bytes(&data)).unwrap();
    for cut in 0..complete.writes {
        let mut d = c.clone();
        d.fail = Some(cut);
        assert!(area.save(&mut d, image, |w| w.bytes(&data)).is_err());
        let old = area.latest(&mut d).unwrap().unwrap();
        assert_eq!(old.generation, 1);
        let mut r = area.open(&mut d, old, image).unwrap();
        let mut b = [0; 17];
        r.bytes(&mut b).unwrap();
        r.finish().unwrap();
        assert_eq!(&b, b"previous snapshot");
        assert_eq!(d.bytes[..2048 * 512], original);
    }
    let record = area.latest(&mut complete).unwrap().unwrap();
    assert_eq!(record.generation, 2);
    assert!(matches!(
        area.open(&mut complete, record, [18; 32]),
        Err("snapshot image hash differs")
    ));
    let mut r = area.open(&mut complete, record, image).unwrap();
    let mut out = vec![0; data.len()];
    r.bytes(&mut out).unwrap();
    r.finish().unwrap();
    assert_eq!(out, data);
    complete.bytes[((area.start + record.bank * (area.sectors / 2) + 1) * 512 + 99) as usize] ^= 1;
    assert!(matches!(
        area.open(&mut complete, record, image),
        Err("snapshot body hash differs")
    ));
}
#[test]
fn invalid_and_overlapping_partition_tables_are_never_written() {
    let mut c = Card::new();
    c.bytes[466] = 0x0c;
    c.bytes[470..474].copy_from_slice(&2049u32.to_le_bytes());
    c.bytes[474..478].copy_from_slice(&100u32.to_le_bytes());
    assert!(Area::locate(&mut c).is_err());
    assert_eq!(c.writes, 0);
    c.bytes[466] = 0;
    c.bytes[458..462].copy_from_slice(&1u32.to_le_bytes());
    assert!(Area::locate(&mut c).is_err());
}
