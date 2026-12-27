//! Synthetic memory only: identical guest addresses have different backing.
use super::*;
use hv_core::diagnostics::Snapshot;
use std::{cell::RefCell, rc::Rc, vec};

#[test]
fn dual_guest_configuration_reads_captures_and_correlated_trace() {
    COUNT.store(2, Release);
    FREQ.store(1000, Release);
    let backing = [vec![0x11u8; 64], vec![0x22u8; 64]];
    for id in 0..2 {
        RAM[id].set(backing[id].as_ptr() as usize, 64);
        let mut s = Snapshot { ticks: 100, ..Snapshot::default() };
        s.r[15] = 0x1000 + id as u32 * 4;
        GUESTS[id].snapshot.store(s);
        configure(parse(&format!("watch write 0x1000 1 dump {id}")).unwrap(), 100).unwrap();
        configure(parse(&format!("capture {id}")).unwrap(), 100).unwrap();
    }
    let guests = String::from_utf8(answer(Command::Guests, 100).unwrap()).unwrap();
    assert!(guests.contains("guest=0 name=Main core=0 vmid=1"));
    assert!(guests.contains("guest=1 name=D2 core=1 vmid=2"));
    assert_eq!(answer(Command::Ram(0, 8, 4), 100).unwrap(), [0x11; 4]);
    assert_eq!(answer(Command::Ram(1, 8, 4), 100).unwrap(), [0x22; 4]);
    assert!(answer(Command::Ram(1, 63, 2), 100).is_err());
    for id in 0..2 {
        let regs = String::from_utf8(answer(Command::Regs(Some(id)), 100).unwrap()).unwrap();
        assert!(regs.contains(&format!("guest={id} ")));
        assert!(!regs.contains(&format!("guest={} ", 1 - id)));
        assert_eq!(GUESTS[id].capture.swap(0, AcqRel), 5);
    }
    configure(Command::Clear(1), 100).unwrap();
    assert_ne!(GUESTS[0].watches[0].load(Acquire), 0);
    assert_eq!(GUESTS[1].watches[0].load(Acquire), 0);
    assert_eq!(GUESTS[0].watch_generation.load(Acquire), 1);
    assert_eq!(GUESTS[1].watch_generation.load(Acquire), 2);
    // Same filter/window on both, merged in counter order regardless of guest.
    configure(parse("trace mmio 0x3000 16 2").unwrap(), 100).unwrap();
    for (guest, ticks, addr) in [(0, 120, 0x3004), (1, 110, 0x3008), (1, 130, 0x4000)] {
        event(guest, Record { guest: guest as u8, core: guest as u8, ticks, addr,
            kind: 2, width: 4, ..Record::default() });
    }
    let both = answer(Command::TraceRead(None), 150).unwrap();
    assert_eq!(u32::from_le_bytes(both[32..36].try_into().unwrap()), 2);
    assert_eq!((both[48], both[80]), (1, 0));
    let peer = answer(Command::TraceRead(Some(1)), 150).unwrap();
    assert_eq!(peer.len(), 40 + 32);
    assert_eq!(peer[48], 1);
    trace_action(false, 150); // Same operation used by owner-core PC/watch hits.
    for g in &GUESTS { assert_eq!(g.trace_until.load(Acquire), 0); }
    trace_action(true, 200);
    for g in &GUESTS { assert_eq!(g.trace_until.load(Acquire), 2200); }
    // Capture mailboxes and counters belong to the selected guest.
    GUESTS[1].dump.state.store(2, Release);
    let dumps = String::from_utf8(answer(Command::Dumps, 200).unwrap()).unwrap();
    assert!(dumps.contains("guest=0 queued=0"));
    assert!(dumps.contains("guest=1 queued=2"));
    COUNT.store(1, Release);
    for c in [Command::Regs(Some(1)), Command::Ram(1, 0, 4), Command::Capture(1),
        Command::TraceRead(Some(1)), Command::Clear(1)] {
        assert!(answer(c, 200).is_err());
    }
    COUNT.store(0, Release);
}

#[derive(Clone)]
struct Disk(Rc<RefCell<Vec<u8>>>);
impl fatfs::BlockDevice for Disk {
    fn sectors(&self) -> u64 { (self.0.borrow().len() / 512) as u64 }
    fn read(&mut self, lba: u64, out: &mut [u8]) -> fatfs::Result<()> {
        let b = self.0.borrow();
        let at = lba as usize * 512;
        out.copy_from_slice(b.get(at..at + out.len()).ok_or(fatfs::Error::Io)?);
        Ok(())
    }
    fn write(&mut self, lba: u64, data: &[u8]) -> fatfs::Result<()> {
        let mut b = self.0.borrow_mut();
        let at = lba as usize * 512;
        b.get_mut(at..at + data.len()).ok_or(fatfs::Error::Io)?.copy_from_slice(data);
        Ok(())
    }
}
#[test]
fn dump_files_remount_and_rotate_independently_for_both_guests() {
    let mut disk = Disk(Rc::new(RefCell::new(vec![0; 8 << 20])));
    fatfs::format::format(&mut disk, &fatfs::format::Options {
        spc: 1, fat16: true, label: *b"DEBUG TEST ", serial: 1, hidden: 0,
    }).unwrap();
    for sequence in 0..18u8 {
        for id in 0..2 {
            let mut bytes = Vec::from(*b"IHVDMP1\0");
            bytes.extend_from_slice(&1000u64.to_le_bytes());
            bytes.extend_from_slice(&(sequence as u64).to_le_bytes());
            bytes.extend_from_slice(&(id as u32).to_le_bytes());
            bytes.extend_from_slice(&5u32.to_le_bytes());
            let name = persist(disk.clone(), id, &bytes).unwrap();
            let mut fs = fatfs::Volume::open(disk.clone()).unwrap();
            assert_eq!(fs.read(&name, DUMP_SIZE).unwrap(), bytes);
        }
    }
    let mut fs = fatfs::Volume::open(disk).unwrap();
    let files = fs.read_dir("debug/dumps").unwrap();
    assert_eq!(files.len(), 32);
    for id in 0..2 {
        assert_eq!(files.iter().filter(|e| e.name.starts_with(&format!("g{id}-"))).count(), 16);
        assert!(fs.read(&format!("debug/dumps/g{id}-00000000.bin"), DUMP_SIZE).is_err());
        assert_eq!(fs.read(&format!("debug/dumps/g{id}-00000017.bin"), DUMP_SIZE).unwrap()[24], id);
    }
}
