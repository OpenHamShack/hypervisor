//! A disk walker independent of fatfs, including its entry-set/name hash
//! implementations. It permits lost allocations only after a power cut.
#![allow(dead_code)]
use super::common::Sparse;
use super::exfat_image::{spec_set_checksum, upcase_of};
use std::collections::{BTreeMap, BTreeSet};
fn u16at(b: &[u8], n: usize) -> u16 {
    u16::from_le_bytes(b[n..n + 2].try_into().unwrap())
}
fn u32at(b: &[u8], n: usize) -> u32 {
    u32::from_le_bytes(b[n..n + 4].try_into().unwrap())
}
fn u64at(b: &[u8], n: usize) -> u64 {
    u64::from_le_bytes(b[n..n + 8].try_into().unwrap())
}
#[derive(Clone, Debug)]
pub struct Stream {
    pub contiguous: bool,
    pub clusters: Vec<u32>,
    pub created: u32,
    pub modified: u32,
}
struct Walker<'a> {
    d: &'a Sparse,
    heap: u64,
    fat: u64,
    count: u32,
    spc: u64,
    bitmap: Vec<u8>,
    owners: BTreeMap<u32, String>,
    streams: BTreeMap<String, Stream>,
    allow_duplicates: bool,
    cut: bool,
}
impl Walker<'_> {
    fn next(&self, c: u32) -> u32 {
        u32at(&self.d.sector(self.fat + c as u64 / 128), (c % 128) as usize * 4)
    }
    fn chain(&self, first: u32, contiguous: bool, len: Option<u64>) -> Vec<u32> {
        if first == 0 {
            assert_eq!(len, Some(0));
            return vec![];
        }
        let need = len.map(|n| n.div_ceil(self.spc * 512));
        let mut out = vec![];
        let mut seen = BTreeSet::new();
        let mut c = first;
        loop {
            assert!((2..self.count + 2).contains(&c), "out of range {c}");
            assert!(seen.insert(c), "loop {c}");
            out.push(c);
            if contiguous {
                if Some(out.len() as u64) == need {
                    break;
                }
                c += 1;
            } else {
                let n = self.next(c);
                if n == u32::MAX {
                    break;
                }
                // A cut before publishing a larger size can leave a tail.
                c = n;
            }
            assert!(out.len() <= self.count as usize);
        }
        if let Some(n) = need {
            assert!(out.len() as u64 >= n, "short chain");
            if !self.cut {
                assert_eq!(out.len() as u64, n, "long chain");
            }
        }
        out
    }
    fn bytes(&self, cs: &[u32]) -> Vec<u8> {
        let mut out = vec![];
        for &c in cs {
            for s in 0..self.spc {
                out.extend(self.d.sector(self.heap + (c as u64 - 2) * self.spc + s));
            }
        }
        out
    }
    fn own(&mut self, cs: &[u32], name: &str) {
        for &c in cs {
            assert!(self.bitmap[(c - 2) as usize / 8] & (1 << ((c - 2) % 8)) != 0, "{name}: references free cluster {c}");
            if let Some(old) = self.owners.insert(c, name.into()) {
                assert!(self.allow_duplicates, "{name} cross-linked with {old} at {c}");
            }
        }
    }
    fn directory(&mut self, cs: Vec<u32>, prefix: &str, depth: u32) {
        assert!(depth < 40);
        let bytes = self.bytes(&cs);
        let entries: Vec<[u8; 32]> = bytes.chunks_exact(32).map(|x| x.try_into().unwrap()).collect();
        let mut i = 0;
        while i < entries.len() {
            let e = entries[i];
            if e[0] == 0 {
                break;
            }
            if e[0] != 0x85 {
                i += 1;
                continue;
            }
            let end = i + 1 + e[1] as usize;
            assert!(end <= entries.len());
            let set = &entries[i..end];
            if u16at(&e, 2) != spec_set_checksum(set) {
                assert!(self.cut, "bad checksum in {prefix}");
                i = end;
                continue;
            }
            let s = set[1];
            assert_eq!(s[0], 0xC0);
            let units: Vec<u16> = set[2..].iter().flat_map(|e| (0..15).map(move |k| u16at(e, 2 + 2 * k))).take(s[3] as usize).collect();
            assert_eq!(units.len(), s[3] as usize);
            let hash = units.iter().flat_map(|&u| upcase_of(u).to_le_bytes()).fold(0u16, |h, b| h.rotate_right(1).wrapping_add(b as u16));
            assert_eq!(hash, u16at(&s, 4), "name hash");
            let name = String::from_utf16(&units).unwrap();
            let path = format!("{prefix}{name}");
            let len = u64at(&s, 24);
            assert!(u64at(&s, 8) <= len, "VDL > length");
            let contiguous = s[1] & 2 != 0;
            let cs = self.chain(u32at(&s, 20), contiguous, Some(len));
            self.own(&cs, &path);
            if e[4] & 0x10 != 0 {
                self.directory(cs.clone(), &format!("{path}/"), depth + 1);
            }
            self.streams.insert(path, Stream { contiguous, clusters: cs, created: u32at(&e, 8), modified: u32at(&e, 12) });
            i = end;
        }
    }
}
pub fn check(d: &Sparse, cut: bool, allow_duplicates: bool) -> BTreeMap<String, Stream> {
    let b = d.sector(0);
    let mut w = Walker {
        d,
        heap: u32at(&b, 88) as u64,
        fat: u32at(&b, 80) as u64,
        count: u32at(&b, 92),
        spc: 1 << b[109],
        bitmap: vec![],
        owners: BTreeMap::new(),
        streams: BTreeMap::new(),
        allow_duplicates,
        cut,
    };
    let root = w.chain(u32at(&b, 96), false, None);
    let bytes = w.bytes(&root);
    let mut system = vec![];
    for e in bytes.chunks_exact(32) {
        if e[0] == 0 {
            break;
        }
        if e[0] == 0x81 || e[0] == 0x82 {
            let cs = w.chain(u32at(e, 20), false, Some(u64at(e, 24)));
            if e[0] == 0x81 {
                w.bitmap = w.bytes(&cs);
            }
            system.push(cs);
        }
    }
    w.own(&root, "<root>");
    for cs in system {
        w.own(&cs, "<system>");
    }
    w.directory(root, "", 0);
    if !cut {
        for c in 2..w.count + 2 {
            let allocated = w.bitmap[(c - 2) as usize / 8] & (1 << ((c - 2) % 8)) != 0;
            assert_eq!(allocated, w.owners.contains_key(&c), "lost allocation at {c}");
        }
    }
    w.streams
}
