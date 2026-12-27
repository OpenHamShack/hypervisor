//! exFAT images built in the tests, from the specification (Microsoft,
//! 2019), with nothing taken from the crate under test: a mistake shared
//! by the reader and the writer of an image would otherwise pass.
//!
//! A tree of `Node`s is laid out bottom-up: children's clusters first, then
//! their directory, the root last. System structures (bitmap, up-case
//! table, root) and FAT-chained streams get real FAT chains; NoFatChain
//! streams get deliberate garbage in their FAT entries, which a reader must
//! ignore.
#![allow(dead_code)]

use super::common::Sparse;
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// NoFatChain: one run of clusters, FAT entries left as garbage.
    Contiguous,
    /// FAT-chained, every cluster one apart from the next (a free cluster
    /// in each gap), so nothing can be read as a run by accident.
    Fragmented,
    /// FAT-chained but adjacent, as a PC writes a file it later appended.
    Chained,
}

pub enum Node {
    File { name: String, data: Vec<u8>, layout: Layout, valid: Option<u64> },
    Dir { name: String, children: Vec<Node>, layout: Layout },
    /// Entries put into the directory as given (deleted sets, damaged
    /// ones, vendor entries).
    Raw(Vec<[u8; 32]>),
}

pub fn file(name: &str, data: Vec<u8>, layout: Layout) -> Node {
    Node::File { name: name.into(), data, layout, valid: None }
}
pub fn dir(name: &str, layout: Layout, children: Vec<Node>) -> Node {
    Node::Dir { name: name.into(), children, layout }
}

/// The specification's entry-set checksum, written out as it gives it.
pub fn spec_set_checksum(set: &[[u8; 32]]) -> u16 {
    let mut sum: u16 = 0;
    for (i, e) in set.iter().enumerate() {
        for (k, &b) in e.iter().enumerate() {
            if i == 0 && (k == 2 || k == 3) {
                continue;
            }
            sum = (if sum & 1 != 0 { 0x8000u16 } else { 0 }).wrapping_add(sum >> 1).wrapping_add(b as u16);
        }
    }
    sum
}

/// The up-case mapping the test images carry: ASCII and Latin-1 letters.
pub fn upcase_of(u: u16) -> u16 {
    match u {
        0x61..=0x7A => u - 0x20,
        0xE0..=0xFE if u != 0xF7 => u - 0x20,
        _ => u,
    }
}

/// The table compressed as the specification allows: a run of units that
/// map to themselves as 0xFFFF and its length.
fn upcase_table() -> Vec<u8> {
    let mut out: Vec<u16> = Vec::new();
    let mut u = 0u32;
    while u < 0x100 {
        let mut run = 0;
        while u + run < 0x100 && upcase_of((u + run) as u16) == (u + run) as u16 {
            run += 1;
        }
        if run >= 2 {
            out.push(0xFFFF);
            out.push(run as u16);
            u += run;
        } else {
            out.push(upcase_of(u as u16));
            u += 1;
        }
    }
    out.extend([0xFFFF, 0xFF00]);
    out.iter().flat_map(|v| v.to_le_bytes()).collect()
}

fn table_checksum(b: &[u8]) -> u32 {
    b.iter().fold(0u32, |s, &x| (if s & 1 != 0 { 0x8000_0000u32 } else { 0 }).wrapping_add(s >> 1).wrapping_add(x as u32))
}

fn name_hash(units: &[u16]) -> u16 {
    let mut h: u16 = 0;
    for &u in units {
        for b in upcase_of(u).to_le_bytes() {
            h = (if h & 1 != 0 { 0x8000u16 } else { 0 }).wrapping_add(h >> 1).wrapping_add(b as u16);
        }
    }
    h
}

/// A File entry set: File, Stream Extension, File Name entries.
pub fn file_set(name: &str, dir: bool, first: u32, len: u64, valid: u64, contiguous: bool) -> Vec<[u8; 32]> {
    let units: Vec<u16> = name.encode_utf16().collect();
    assert!(!units.is_empty() && units.len() <= 255);
    let names = units.len().div_ceil(15);
    let mut set = vec![[0u8; 32]; 2 + names];
    set[0][0] = 0x85;
    set[0][1] = (1 + names) as u8;
    set[0][4..6].copy_from_slice(&(if dir { 0x10u16 } else { 0x20 }).to_le_bytes());
    let s = &mut set[1];
    s[0] = 0xC0;
    s[1] = (first != 0) as u8 | if contiguous { 2 } else { 0 };
    s[3] = units.len() as u8;
    s[4..6].copy_from_slice(&name_hash(&units).to_le_bytes());
    s[8..16].copy_from_slice(&valid.to_le_bytes());
    s[20..24].copy_from_slice(&first.to_le_bytes());
    s[24..32].copy_from_slice(&len.to_le_bytes());
    for (i, chunk) in units.chunks(15).enumerate() {
        let e = &mut set[2 + i];
        e[0] = 0xC1;
        for (k, u) in chunk.iter().enumerate() {
            e[2 + k * 2..4 + k * 2].copy_from_slice(&u.to_le_bytes());
        }
    }
    let sum = spec_set_checksum(&set);
    set[0][2..4].copy_from_slice(&sum.to_le_bytes());
    set
}

pub struct Options {
    /// Sectors per cluster, as a shift (0 = 512-byte clusters).
    pub spc_shift: u8,
    pub clusters: u32,
    /// Where the volume starts on the device (an MBR goes before it).
    pub first: u64,
    pub mbr: bool,
    pub label: Option<String>,
    pub upcase: bool,
    /// Set the bitmap's bits past the last cluster, which a reader must
    /// not count.
    pub junk_tail_bits: bool,
}

impl Default for Options {
    fn default() -> Self {
        Options { spc_shift: 0, clusters: 4093, first: 0, mbr: false, label: Some("Stick".into()), upcase: true, junk_tail_bits: true }
    }
}

pub struct Image {
    pub dev: Sparse,
    /// Clusters marked in use in the bitmap.
    pub used: u32,
    pub cluster_bytes: u64,
    /// Every sector holding metadata (boot region, FAT, directories,
    /// bitmap): where the corruption tests aim.
    pub meta: Vec<u64>,
}

struct Builder {
    o: Options,
    dev: Sparse,
    fat_offset: u64,
    fat_len: u64,
    heap: u64,
    cb: u64,
    next: u32,
    fat: BTreeMap<u32, u32>,
    bitmap: Vec<u8>,
    meta: Vec<u64>,
}

impl Builder {
    fn lba(&self, c: u32) -> u64 {
        self.o.first + self.heap + ((c as u64 - 2) << self.o.spc_shift)
    }

    fn mark(&mut self, c: u32) {
        self.bitmap[(c - 2) as usize / 8] |= 1 << ((c - 2) % 8);
    }

    /// Clusters for `len` bytes (at least one when `at_least_one`), laid
    /// out as asked; their FAT entries written to suit.
    fn alloc(&mut self, len: u64, layout: Layout, at_least_one: bool) -> Vec<u32> {
        let mut n = len.div_ceil(self.cb) as u32;
        if at_least_one {
            n = n.max(1);
        }
        let mut cs = Vec::new();
        for _ in 0..n {
            let c = self.next;
            assert!(c < self.o.clusters + 2, "image too small");
            cs.push(c);
            self.mark(c);
            self.next += if layout == Layout::Fragmented { 2 } else { 1 };
        }
        for (i, &c) in cs.iter().enumerate() {
            let v = match layout {
                // Anything at all: pointing elsewhere, free, or the bad mark.
                Layout::Contiguous => [0x0000_0000, 0xDEAD_BEEF, 3, 0xFFFF_FFF7][i % 4],
                _ => cs.get(i + 1).copied().unwrap_or(0xFFFF_FFFF),
            };
            self.fat.insert(c, v);
        }
        cs
    }

    fn write(&mut self, cs: &[u32], data: &[u8], meta: bool) {
        let spc = 1u64 << self.o.spc_shift;
        for (i, &c) in cs.iter().enumerate() {
            for s in 0..spc {
                let off = (i as u64 * spc + s) as usize * 512;
                let lba = self.lba(c) + s;
                if meta {
                    self.meta.push(lba);
                }
                if off >= data.len() {
                    continue;
                }
                let mut sec = [0u8; 512];
                let end = (off + 512).min(data.len());
                sec[..end - off].copy_from_slice(&data[off..end]);
                self.dev.put(lba, &sec);
            }
        }
    }

    /// A directory's entries, its children laid out first. Returns its
    /// clusters and length in bytes.
    fn directory(&mut self, children: &mut [Node], layout: Layout, prefix: Vec<[u8; 32]>) -> (Vec<u32>, u64) {
        let mut entries = prefix;
        for child in children.iter_mut() {
            match child {
                Node::File { name, data, layout, valid } => {
                    let cs = self.alloc(data.len() as u64, *layout, false);
                    self.write(&cs, data, false);
                    let first = cs.first().copied().unwrap_or(0);
                    let len = data.len() as u64;
                    entries.extend(file_set(name, false, first, len, valid.unwrap_or(len), *layout == Layout::Contiguous));
                }
                Node::Dir { name, children, layout } => {
                    let (cs, len) = self.directory(children, *layout, Vec::new());
                    let first = cs.first().copied().unwrap_or(0);
                    entries.extend(file_set(name, true, first, len, len, *layout == Layout::Contiguous));
                }
                Node::Raw(es) => entries.extend(es.iter().copied()),
            }
        }
        if entries.is_empty() {
            // An empty directory may own no clusters at all.
            return (Vec::new(), 0);
        }
        let bytes: Vec<u8> = entries.iter().flatten().copied().collect();
        let cs = self.alloc(bytes.len() as u64, layout, true);
        self.write(&cs, &bytes, true);
        let len = cs.len() as u64 * self.cb;
        (cs, len)
    }
}

pub fn build(o: Options, mut root: Vec<Node>) -> Image {
    let cb = 512u64 << o.spc_shift;
    let fat_offset = 24u64;
    let fat_len = ((o.clusters as u64 + 2) * 4).div_ceil(512);
    // The heap starts on a cluster boundary, as formatters put it.
    let spc = 1u64 << o.spc_shift;
    let heap = (fat_offset + fat_len).div_ceil(spc) * spc;
    let volume = heap + o.clusters as u64 * spc;
    let mut b = Builder {
        dev: Sparse::new(o.first + volume),
        fat_offset,
        fat_len,
        heap,
        cb,
        next: 2,
        fat: BTreeMap::new(),
        bitmap: vec![0u8; (o.clusters as usize).div_ceil(8)],
        meta: Vec::new(),
        o,
    };

    let bitmap_cs = b.alloc(b.bitmap.len() as u64, Layout::Chained, true);
    let table = upcase_table();
    let upcase_cs = if b.o.upcase { b.alloc(table.len() as u64, Layout::Chained, true) } else { Vec::new() };
    if b.o.upcase {
        b.write(&upcase_cs.clone(), &table, true);
    }

    let mut prefix = Vec::new();
    if let Some(label) = b.o.label.clone() {
        let units: Vec<u16> = label.encode_utf16().collect();
        let mut e = [0u8; 32];
        e[0] = 0x83;
        e[1] = units.len() as u8;
        for (k, u) in units.iter().enumerate() {
            e[2 + k * 2..4 + k * 2].copy_from_slice(&u.to_le_bytes());
        }
        prefix.push(e);
    }
    let mut e = [0u8; 32];
    e[0] = 0x81;
    e[20..24].copy_from_slice(&bitmap_cs[0].to_le_bytes());
    e[24..32].copy_from_slice(&(b.bitmap.len() as u64).to_le_bytes());
    prefix.push(e);
    if b.o.upcase {
        let mut e = [0u8; 32];
        e[0] = 0x82;
        e[4..8].copy_from_slice(&table_checksum(&table).to_le_bytes());
        e[20..24].copy_from_slice(&upcase_cs[0].to_le_bytes());
        e[24..32].copy_from_slice(&(table.len() as u64).to_le_bytes());
        prefix.push(e);
    }
    let (root_cs, _) = b.directory(&mut root, Layout::Chained, prefix);

    let used = b.bitmap.iter().map(|x| x.count_ones()).sum::<u32>();
    if b.o.junk_tail_bits && !b.o.clusters.is_multiple_of(8) {
        let last = b.bitmap.len() - 1;
        b.bitmap[last] |= 0xFF << (b.o.clusters % 8);
    }
    let bm = b.bitmap.clone();
    b.write(&bitmap_cs, &bm, true);

    // The FAT: media and end marks, then every entry set above.
    let first = b.o.first;
    b.fat.insert(0, 0xFFFF_FFF8);
    b.fat.insert(1, 0xFFFF_FFFF);
    let mut sectors: BTreeMap<u64, [u8; 512]> = BTreeMap::new();
    for (&c, &v) in &b.fat {
        let s = sectors.entry(first + fat_offset + c as u64 / 128).or_insert([0; 512]);
        let at = (c % 128) as usize * 4;
        s[at..at + 4].copy_from_slice(&v.to_le_bytes());
    }
    for (lba, s) in sectors {
        b.dev.put(lba, &s);
    }
    b.meta.extend((first + fat_offset..first + fat_offset + fat_len).take(64));

    // The boot region, and its backup: boot sector, eight extended boot
    // sectors (signature only), OEM and reserved, then the checksum sector.
    let mut boot = [0u8; 512];
    boot[..3].copy_from_slice(&[0xEB, 0x76, 0x90]);
    boot[3..11].copy_from_slice(b"EXFAT   ");
    boot[64..72].copy_from_slice(&first.to_le_bytes());
    boot[72..80].copy_from_slice(&volume.to_le_bytes());
    boot[80..84].copy_from_slice(&(fat_offset as u32).to_le_bytes());
    boot[84..88].copy_from_slice(&(fat_len as u32).to_le_bytes());
    boot[88..92].copy_from_slice(&(heap as u32).to_le_bytes());
    boot[92..96].copy_from_slice(&b.o.clusters.to_le_bytes());
    boot[96..100].copy_from_slice(&root_cs[0].to_le_bytes());
    boot[100..104].copy_from_slice(&0x1234_ABCDu32.to_le_bytes());
    boot[104..106].copy_from_slice(&0x0100u16.to_le_bytes());
    boot[108] = 9;
    boot[109] = b.o.spc_shift;
    boot[110] = 1;
    boot[111] = 0x80;
    boot[112] = (used as u64 * 100 / b.o.clusters as u64) as u8;
    boot[510] = 0x55;
    boot[511] = 0xAA;
    let mut region = vec![[0u8; 512]; 11];
    region[0] = boot;
    for s in region.iter_mut().take(9).skip(1) {
        s[510] = 0x55;
        s[511] = 0xAA;
    }
    let mut sum = 0u32;
    for (i, s) in region.iter().enumerate() {
        for (k, &x) in s.iter().enumerate() {
            if i == 0 && (k == 106 || k == 107 || k == 112) {
                continue;
            }
            sum = (if sum & 1 != 0 { 0x8000_0000u32 } else { 0 }).wrapping_add(sum >> 1).wrapping_add(x as u32);
        }
    }
    let mut check = [0u8; 512];
    for k in 0..128 {
        check[k * 4..k * 4 + 4].copy_from_slice(&sum.to_le_bytes());
    }
    for copy in [0u64, 12] {
        for (i, s) in region.iter().enumerate() {
            b.dev.put(first + copy + i as u64, s);
        }
        b.dev.put(first + copy + 11, &check);
    }
    b.meta.push(first);

    if b.o.mbr {
        let mut m = [0u8; 512];
        let e = &mut m[446..462];
        e[4] = 0x07;
        e[8..12].copy_from_slice(&(first as u32).to_le_bytes());
        e[12..16].copy_from_slice(&(volume as u32).to_le_bytes());
        m[510] = 0x55;
        m[511] = 0xAA;
        b.dev.put(0, &m);
    }
    Image { dev: b.dev, used, cluster_bytes: cb, meta: b.meta }
}
