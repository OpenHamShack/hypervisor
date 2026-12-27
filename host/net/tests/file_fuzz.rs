//! Synthetic card inputs, including CRC-correct corruptions so fuzzing gets
//! beyond the checksum gate. Sparse cards have strict I/O budgets.
#[path = "../../../crates/fatfs/tests/common/mod.rs"]
mod common;
use cardstore::{
    bootstate,
    settings::{BYTES, Rf, Settings, Text},
};
use fatfs::{
    BlockDevice,
    ab::{Card, abi},
};
use zboot_slots::slots::{self, Image as PiImage, State as PiState};

fn seal(b: &mut [u8]) {
    let end = b.len() - 4;
    let crc = hv_core::crc32::update(0, &b[..end]);
    b[end..].copy_from_slice(&crc.to_le_bytes());
}
fn check_settings(b: &[u8]) {
    if let Ok(s) = Settings::decode(b) {
        assert!(s.validate().is_ok());
        let encoded = s.encode().unwrap();
        assert!(Settings::decode(&encoded).unwrap() == s);
        let _ = s.startup_radio();
        // Exercise the consumers that index host/radio tables.
        #[cfg(feature = "pi400")]
        let _ = bcm2710_net::settings::public(&s);
    }
}
#[test]
fn settings_lengths_fields_text_padding_and_extensions() {
    let mut s = Settings::default();
    s.access = 1;
    s.pin = Text::new("invented PIN 42").unwrap();
    s.ip[1] = Some(cardstore::settings::static_ip("10.44.0.2/24", "10.44.0.1", "0.0.0.0").unwrap());
    s.rf[3] = Rf {
        kind: 2,
        source: Text::new("recordings/invented.wav").unwrap(),
    };
    let seed = s.encode().unwrap();
    for len in 0..BYTES {
        assert!(Settings::decode(&seed[..len]).is_err());
    }
    let mut extended = seed.to_vec();
    extended.push(0);
    assert!(Settings::decode(&extended).is_err());
    for at in 8..BYTES - 4 {
        for value in [0, 1, 0x7f, 0xff] {
            let mut b = seed;
            b[at] = value;
            seal(&mut b);
            check_settings(&b);
        }
    }
    let mut rng = common::Rng(0x7a05_0123_abcd_9876);
    for _ in 0..1024 {
        let mut b = seed;
        let at = 8 + rng.below((BYTES - 12) as u64) as usize;
        let n = (1 + rng.below(64) as usize).min(BYTES - 4 - at);
        for v in &mut b[at..at + n] {
            *v = rng.next() as u8;
        }
        seal(&mut b);
        check_settings(&b);
    }
    let mut b = seed;
    b[BYTES - 5] = 1;
    seal(&mut b);
    assert!(
        Settings::decode(&b).is_err(),
        "unknown extension must fail closed"
    );
}

fn zero_state() -> bootstate::State {
    bootstate::State {
        sequence: u64::MAX,
        active: 0,
        trying: Some(1),
        attempts: 1,
        rolled_back: false,
        floor: 0,
    }
}
fn pi_state() -> PiState {
    PiState {
        sequence: u64::MAX,
        trial: true,
        attempts: 1,
        rolled_back: false,
        current: PiImage { len: 16, crc: 42 },
        previous: PiImage { len: 8, crc: 7 },
    }
}
fn loader_state() -> abi::State {
    abi::State::initial(abi::Image { len: 16, crc: 42 })
}

#[test]
fn all_zboot_record_fields_crc_correct_damage_and_selection() {
    let seeds = [
        zero_state().encode(),
        pi_state().encode(),
        loader_state().encode(),
    ];
    for seed in seeds {
        for at in 0..512 {
            let mut torn = seed;
            torn[at] ^= 1;
            assert!(bootstate::State::decode(&torn).is_none());
            assert!(PiState::decode(&torn).is_none());
            assert!(abi::State::decode(&torn).is_none());
            for value in [0, 1, 3, 0x7f, 0xff] {
                let mut b = seed;
                b[at] = value;
                seal(&mut b);
                if let Some(s) = bootstate::State::decode(&b) {
                    assert_eq!(bootstate::State::decode(&s.encode()), Some(s));
                    assert!(s.active < 2 && s.trying.is_none_or(|t| t < 2 && t != s.active));
                    let _ = s.confirm(1);
                }
                if let Some(s) = PiState::decode(&b) {
                    assert_eq!(PiState::decode(&s.encode()), Some(s));
                    let _ = slots::plan(Some(s), Some(s.current));
                }
                if let Some(s) = abi::State::decode(&b) {
                    assert_eq!(abi::State::decode(&s.encode()), Some(s));
                    let (slot, next) = s.boot();
                    assert!(slot < 2);
                    let _ = next.confirm(slot, next.sequence);
                }
                let _ = bootstate::select(&b, &seed);
                let _ = slots::select(&b, &seed);
                let _ = abi::select(&b, &seed);
            }
        }
    }
    let zero = zero_state().encode();
    for len in 0..512 {
        assert_eq!(bootstate::State::decode(&zero[..len]), None);
    }
    assert_eq!(bootstate::State::decode(&[0; 513]), None);
    for (a, b, want) in [
        (u64::MAX, 0, Some(1)),
        (0, u64::MAX, Some(0)),
        (0, 1 << 63, None),
        (7, 7, Some(0)),
    ] {
        let x = bootstate::State {
            sequence: a,
            ..zero_state()
        }
        .encode();
        let y = bootstate::State {
            sequence: b,
            ..zero_state()
        }
        .encode();
        assert_eq!(bootstate::select(&x, &y).map(|v| v.0), want);
        let x = PiState {
            sequence: a,
            ..pi_state()
        }
        .encode();
        let y = PiState {
            sequence: b,
            ..pi_state()
        }
        .encode();
        assert_eq!(slots::select(&x, &y).ok().map(|v| v.0), want);
        let x = abi::State {
            sequence: a,
            ..loader_state()
        }
        .encode();
        let y = abi::State {
            sequence: b,
            ..loader_state()
        }
        .encode();
        assert_eq!(abi::select(&x, &y).ok().map(|v| v.0), want);
    }
    // Equal sequence, different valid contents is ambiguous, never chosen.
    assert!(
        bootstate::select(
            &zero,
            &bootstate::State {
                floor: 1,
                ..zero_state()
            }
            .encode()
        )
        .is_none()
    );
    assert!(
        slots::select(
            &pi_state().encode(),
            &PiState {
                rolled_back: true,
                ..pi_state()
            }
            .encode()
        )
        .is_err()
    );
    assert!(
        abi::select(
            &loader_state().encode(),
            &abi::State {
                active: 1,
                ..loader_state()
            }
            .encode()
        )
        .is_err()
    );
}

const ROOT: u64 = 602;
const FIRST_STATE: u64 = ROOT + 1;
const LAST_STATE: u64 = ROOT + 2;
/// A minimal FAT32 card, generated from documented filesystem fields.
fn card(pi: bool) -> common::Sparse {
    let mut d = common::Sparse::new(70001);
    let mut mbr = [0; 512];
    mbr[450] = 0x0c;
    mbr[454..458].copy_from_slice(&1u32.to_le_bytes());
    mbr[458..462].copy_from_slice(&70000u32.to_le_bytes());
    mbr[510..].copy_from_slice(&[0x55, 0xaa]);
    d.put(0, &mbr);
    let mut bpb = [0; 512];
    bpb[0] = 0xeb;
    bpb[11..13].copy_from_slice(&512u16.to_le_bytes());
    bpb[13] = 1;
    bpb[14] = 1;
    bpb[16] = 1;
    bpb[32..36].copy_from_slice(&70000u32.to_le_bytes());
    bpb[36..40].copy_from_slice(&600u32.to_le_bytes());
    bpb[44..48].copy_from_slice(&2u32.to_le_bytes());
    bpb[510..].copy_from_slice(&[0x55, 0xaa]);
    d.put(1, &bpb);
    let mut fat = [0; 512];
    for (cluster, next) in [
        (0, 0x0fff_fff8u32),
        (1, 0x0fff_ffff),
        (2, 0x0fff_ffff),
        (3, 4),
        (4, 0x0fff_ffff),
    ] {
        fat[cluster * 4..cluster * 4 + 4].copy_from_slice(&next.to_le_bytes());
    }
    d.put(2, &fat);
    let mut root = [0; 512];
    root[..11].copy_from_slice(if pi { b"PI400   STA" } else { b"BOOTSTATE  " });
    root[11] = 0x20;
    root[26] = 3;
    root[28..32].copy_from_slice(&1024u32.to_le_bytes());
    d.put(ROOT, &root);
    let record = if pi {
        pi_state().encode()
    } else {
        loader_state().encode()
    };
    d.put(FIRST_STATE, &record);
    d.put(LAST_STATE, &record);
    d
}
struct Budget {
    disk: common::Sparse,
    reads: usize,
    fail_at: Option<usize>,
}
impl BlockDevice for Budget {
    fn sectors(&self) -> u64 {
        self.disk.sectors()
    }
    fn read(&mut self, lba: u64, bytes: &mut [u8]) -> fatfs::Result<()> {
        self.reads += 1;
        assert!(self.reads <= 600, "state reader I/O budget exhausted");
        assert!(
            lba.checked_add(bytes.len().div_ceil(512) as u64)
                .is_some_and(|end| end <= self.sectors()),
            "out of range device access"
        );
        if self.fail_at == Some(self.reads) {
            return Err(fatfs::Error::Io);
        }
        self.disk.read(lba, bytes)
    }
    fn write(&mut self, _: u64, _: &[u8]) -> fatfs::Result<()> {
        panic!("a state read must not write");
    }
}
fn read_state(disk: common::Sparse, pi: bool, fail_at: Option<usize>) -> bool {
    let disk = Budget {
        disk,
        reads: 0,
        fail_at,
    };
    if pi {
        slots::Sd::open(disk)
            .and_then(|mut sd| sd.state())
            .is_ok_and(|s| s.is_some())
    } else {
        abi::Fat::open(Card(disk))
            .and_then(|mut fat| fat.state())
            .is_ok()
    }
}
fn put_word(d: &mut common::Sparse, sector: u64, at: usize, value: u32) {
    let mut b = d.sector(sector);
    b[at..at + 4].copy_from_slice(&value.to_le_bytes());
    d.put(sector, &b);
}

#[test]
fn state_file_reader_checks_lengths_chains_aliases_bounds_and_io_failures() {
    for pi in [false, true] {
        let seed = card(pi);
        assert!(
            read_state(seed.snapshot(), pi, None),
            "synthetic seed pi={pi}"
        );
        for size in [0, 1, 511, 512, 513, 1023, 1025, u32::MAX] {
            let mut d = seed.snapshot();
            put_word(&mut d, ROOT, 28, size);
            assert!(!read_state(d, pi, None), "size={size} pi={pi}");
        }
        for cluster in [0, 1, u32::MAX] {
            let mut d = seed.snapshot();
            let mut b = d.sector(ROOT);
            b[26..28].copy_from_slice(&(cluster as u16).to_le_bytes());
            b[20..22].copy_from_slice(&((cluster >> 16) as u16).to_le_bytes());
            d.put(ROOT, &b);
            assert!(!read_state(d, pi, None));
        }
        for next in [0, 1, 3, 0x0fff_fff7, 0x0fff_ffff] {
            let mut d = seed.snapshot();
            put_word(&mut d, 2, 12, next);
            assert!(!read_state(d, pi, None), "FAT next={next} pi={pi}");
        }
        let mut duplicate = seed.snapshot();
        let mut b = duplicate.sector(ROOT);
        let entry = b[..32].to_vec();
        b[32..64].copy_from_slice(&entry);
        duplicate.put(ROOT, &b);
        assert!(!read_state(duplicate, pi, None));
        // A directory without an end marker that points back to itself.
        let mut cycle = seed.snapshot();
        let mut b = cycle.sector(ROOT);
        for e in b.chunks_mut(32) {
            e.fill(0);
            e[0] = 0xe5;
        }
        cycle.put(ROOT, &b);
        put_word(&mut cycle, 2, 8, 2);
        assert!(!read_state(cycle, pi, None));
        // CRC failure in either copy falls back; both bad refuses state.
        for mask in 1..=3 {
            let mut d = seed.snapshot();
            for (bit, sector) in [(1, FIRST_STATE), (2, LAST_STATE)] {
                if mask & bit != 0 {
                    let mut b = d.sector(sector);
                    b[508] ^= 1;
                    d.put(sector, &b);
                }
            }
            assert_eq!(read_state(d, pi, None), mask != 3);
        }
        // Stop at each I/O in the successful path; no writes or retries.
        for read in 1..=8 {
            let _ = read_state(seed.snapshot(), pi, Some(read));
        }
        // Structured sector mutations also reach MBR/BPB/directory validation.
        let mut rng = common::Rng(0x7305_ffff_0123_4567);
        for _ in 0..1024 {
            let mut d = seed.snapshot();
            let sector = [0, 1, 2, ROOT, FIRST_STATE, LAST_STATE][rng.below(6) as usize];
            let mut b = d.sector(sector);
            b[rng.below(512) as usize] ^= rng.next() as u8;
            if sector >= FIRST_STATE {
                seal(&mut b);
            }
            d.put(sector, &b);
            let _ = read_state(d, pi, None);
        }
    }
}
