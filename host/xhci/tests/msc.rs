//! The USB stick's Bulk-Only Transport (msc.rs) against a model stick:
//! a disk in memory behind the two bulk pipes, which checks every
//! Command Block Wrapper as the specification lays it out (signature,
//! tag, length, direction, LUN, command length) and answers with data and
//! a Command Status Wrapper, as a stick does. The model can be told to
//! misbehave the ways sticks do - UNIT ATTENTION after power, a stalled
//! data stage, a status that is not one, a status sent in place of the
//! data, a first unit with no medium - and each test runs the driver's
//! own recovery against it.

use std::collections::VecDeque;
use vl805::msc::{Bot, Fault, Transport, SECTOR};
use vl805::xhci::Error;

#[derive(Default)]
struct Stick {
    disk: Vec<u8>,
    /// LUNs - 1, and the units with no medium.
    max_lun: u8,
    empty_luns: Vec<u8>,
    /// What the device will send on bulk IN next.
    queue: VecDeque<Result<Vec<u8>, Error>>,
    sense: [u8; 3],
    unit_attention: u32,
    stall_next_data: bool,
    garble_next_status: bool,
    status_instead_of_data: bool,
    /// Every command block received, and the class resets and halts cleared.
    commands: Vec<Vec<u8>>,
    resets: u32,
    halts: Vec<bool>,
    writes: u32,
    /// A phase the driver must keep to: a CBW only when nothing is owed.
    owed: usize,
    pending_write: Option<(u32,usize,usize)>,
    fail_write: bool,
    short_cbw: bool,
    bad_residue: bool,
    fail_flush: bool,
}

impl Stick {
    fn new(sectors: usize) -> Stick {
        let disk = (0..sectors * SECTOR).map(|k| (k / SECTOR) as u8 ^ (k % 251) as u8).collect();
        Stick { disk, ..Default::default() }
    }

    fn csw(tag: u32, residue: u32, status: u8) -> Vec<u8> {
        let mut c = b"USBS".to_vec();
        c.extend_from_slice(&tag.to_le_bytes());
        c.extend_from_slice(&residue.to_le_bytes());
        c.push(status);
        c
    }

    fn fail(&mut self, tag: u32, key: u8, asc: u8) {
        self.sense = [key, asc, 0];
        self.queue.push_back(Ok(Self::csw(tag, 0, 1)));
    }
}

impl Transport for Stick {
    fn bulk_out(&mut self, d: &[u8]) -> Result<usize, Error> {
        if self.short_cbw { self.short_cbw = false; return Ok(30); }
        if let Some((tag,lba,n))=self.pending_write.take() {
            assert_eq!(d.len(),n);
            if self.fail_write {self.fail_write=false;return Err(Error::Transaction);}
            self.disk[lba*SECTOR..lba*SECTOR+n].copy_from_slice(d);
            self.queue.push_back(Ok(Self::csw(tag,0,0)));self.owed=self.queue.len();return Ok(n);
        }
        assert_eq!(self.owed, 0, "a CBW while the last command's IN stages are still owed");
        assert_eq!(d.len(), 31, "a CBW is 31 bytes");
        assert_eq!(&d[..4], b"USBC");
        let tag = u32::from_le_bytes(d[4..8].try_into().unwrap());
        let len = u32::from_le_bytes(d[8..12].try_into().unwrap()) as usize;
        let (flags, lun, cb_len) = (d[12], d[13], d[14] as usize);
        assert!((1..=16).contains(&cb_len));
        assert!(lun <= self.max_lun);
        assert!(len == 0 || flags == if matches!(d[15],0x2a|0x8a){0}else{0x80});
        let cb = d[15..15 + cb_len].to_vec();
        self.commands.push(cb.clone());
        let data: Option<Vec<u8>> = match cb[0] {
            0x00 => {
                if self.empty_luns.contains(&lun) {
                    self.fail(tag, 2, 0x3A);
                    return Ok(31);
                }
                if self.unit_attention > 0 {
                    self.unit_attention -= 1;
                    self.fail(tag, 6, 0x28);
                    return Ok(31);
                }
                None
            }
            0x12 => {
                let mut q = vec![0u8; 36];
                q[4] = 31;
                q[8..16].copy_from_slice(b"SanDisk ");
                q[16..32].copy_from_slice(b"Ultra Fit       ");
                Some(q)
            }
            0x03 => {
                let mut s = vec![0u8; 18];
                s[0] = 0x70;
                s[2] = self.sense[0];
                s[12] = self.sense[1];
                s[13] = self.sense[2];
                Some(s)
            }
            0x25 => {
                if self.empty_luns.contains(&lun) {
                    self.fail(tag, 2, 0x3A);
                    return Ok(31);
                }
                let last = (self.disk.len() / SECTOR - 1) as u32;
                let mut c = last.to_be_bytes().to_vec();
                c.extend_from_slice(&512u32.to_be_bytes());
                Some(c)
            }
            0x28 => {
                let lba = u32::from_be_bytes(cb[2..6].try_into().unwrap()) as usize;
                let n = u16::from_be_bytes([cb[7], cb[8]]) as usize;
                assert_eq!(n * SECTOR, len, "the CBW's length is the command's");
                Some(self.disk[lba * SECTOR..(lba + n) * SECTOR].to_vec())
            }
            0x2a | 0x8a => {
                self.writes+=1;
                let (at,count)=if cb[0]==0x2a {(u32::from_be_bytes(cb[2..6].try_into().unwrap())as usize,u16::from_be_bytes(cb[7..9].try_into().unwrap())as usize)}else{(u64::from_be_bytes(cb[2..10].try_into().unwrap())as usize,u32::from_be_bytes(cb[10..14].try_into().unwrap())as usize)};
                assert_eq!(count*SECTOR,len);self.pending_write=Some((tag,at,len));return Ok(31);
            }
            0x35 => {
                self.writes+=1;
                if self.fail_flush { self.fail(tag, 5, 0x20); return Ok(31); }
                None
            }
            op => panic!("unexpected command {op:#04x}"),
        };
        if self.status_instead_of_data && data.is_some() && cb[0] == 0x28 {
            self.status_instead_of_data = false;
            self.sense = [3, 0x11, 0]; // unrecovered read error
            self.queue.push_back(Ok(Self::csw(tag, len as u32, 1)));
            return Ok(31);
        }
        if let Some(mut d) = data {
            d.truncate(len);
            let n = d.len();
            if self.stall_next_data {
                self.stall_next_data = false;
                self.queue.push_back(Err(Error::Stall));
                self.queue.push_back(Ok(Self::csw(tag, len as u32, 1)));
                self.sense = [4, 0x44, 0];
                return Ok(31);
            }
            self.queue.push_back(Ok(d));
            self.queue.push_back(Ok(Self::csw(tag, (len - n) as u32, 0)));
        } else {
            self.queue.push_back(Ok(Self::csw(tag, 0, 0)));
        }
        if self.garble_next_status {
            self.garble_next_status = false;
            let last = self.queue.back_mut().unwrap().as_mut().unwrap();
            last[0] = b'X';
        }
        self.owed = self.queue.len();
        Ok(31)
    }

    fn bulk_in(&mut self, b: &mut [u8]) -> Result<usize, Error> {
        let Some(next) = self.queue.pop_front() else { panic!("an IN with nothing owed") };
        self.owed = self.queue.len();
        let d = next?;
        let n = d.len().min(b.len());
        b[..n].copy_from_slice(&d[..n]);
        if self.bad_residue && n == 13 && &b[..4] == b"USBS" {
            self.bad_residue = false;
            b[8..12].copy_from_slice(&u32::MAX.to_le_bytes());
        }
        Ok(n)
    }

    fn clear_halt(&mut self, input: bool) -> Result<(), Error> {
        self.halts.push(input);
        Ok(())
    }

    fn mass_storage_reset(&mut self) -> Result<(), Error> {
        self.pending_write=None;
        self.resets += 1;
        self.queue.clear();
        self.owed = 0;
        Ok(())
    }

    fn max_lun(&mut self) -> u8 {
        self.max_lun
    }

    fn delay_us(&mut self, _: u64) {}
}

#[test]
fn a_stick_starts_through_unit_attention_and_says_what_it_is() {
    let mut s = Stick::new(2048);
    s.unit_attention = 2;
    let b = Bot::start(&mut s).unwrap();
    assert_eq!(b.blocks, 2048);
    let mut name = [0u8; 25];
    let n = b.name(&mut name);
    assert_eq!(&name[..n], b"SanDisk Ultra Fit");
    let ops: Vec<u8> = s.commands.iter().map(|c| c[0]).collect();
    // INQUIRY, TEST UNIT READY failing twice with its sense read, then
    // passing, READ CAPACITY.
    assert_eq!(ops, vec![0x12, 0x00, 0x03, 0x00, 0x03, 0x00, 0x25]);
    assert_eq!(s.writes, 0);
}

#[test]
fn reads_are_whole_sectors_at_most_64_kb_a_command() {
    let mut s = Stick::new(4096);
    let mut b = Bot::start(&mut s).unwrap();
    let mut buf = vec![0u8; 200 * SECTOR];
    b.read(&mut s, 1000, &mut buf).unwrap();
    assert_eq!(buf, s.disk[1000 * SECTOR..1200 * SECTOR]);
    let reads: Vec<(u32, u16)> = s
        .commands
        .iter()
        .filter(|c| c[0] == 0x28)
        .map(|c| (u32::from_be_bytes(c[2..6].try_into().unwrap()), u16::from_be_bytes([c[7], c[8]])))
        .collect();
    assert_eq!(reads, vec![(1000, 128), (1128, 72)]);
    // Past the end is refused before anything is sent.
    let before = s.commands.len();
    assert!(matches!(b.read(&mut s, 4095, &mut [0u8; 1024]), Err(Fault::Failed { key: 5, .. })));
    assert_eq!(s.commands.len(), before);
    assert_eq!(s.writes, 0, "never a write to the firmware stick");
}

#[test]
fn a_stalled_data_stage_is_cleared_the_status_read_and_the_read_retried() {
    let mut s = Stick::new(1024);
    let mut b = Bot::start(&mut s).unwrap();
    s.stall_next_data = true;
    let mut buf = vec![0u8; 4 * SECTOR];
    b.read(&mut s, 8, &mut buf).unwrap();
    assert_eq!(buf, s.disk[8 * SECTOR..12 * SECTOR]);
    assert_eq!(s.halts, vec![true], "the IN pipe's halt cleared, nothing else");
    assert_eq!(s.resets, 0, "a stall is not a reset");
}

#[test]
fn a_status_that_is_not_one_resets_the_stick_and_the_command_runs_again() {
    let mut s = Stick::new(1024);
    let mut b = Bot::start(&mut s).unwrap();
    s.garble_next_status = true;
    let mut buf = vec![0u8; SECTOR];
    b.read(&mut s, 3, &mut buf).unwrap();
    assert_eq!(buf, s.disk[3 * SECTOR..4 * SECTOR]);
    assert_eq!(s.resets, 1);
    assert_eq!(s.halts, vec![true, false], "both pipes after the class reset (5.3.4)");
    assert_eq!(b.resets, 1);
}

#[test]
fn a_status_in_place_of_the_data_is_the_commands_answer() {
    let mut s = Stick::new(1024);
    let mut b = Bot::start(&mut s).unwrap();
    s.status_instead_of_data = true;
    let mut buf = vec![0u8; 2 * SECTOR];
    // The first try fails with the sense the stick gave; the retry reads.
    b.read(&mut s, 5, &mut buf).unwrap();
    assert_eq!(buf, s.disk[5 * SECTOR..7 * SECTOR]);
    assert_eq!(s.resets, 0, "a CSW in the data stage is still in step");
}

#[test]
fn a_card_reader_uses_the_unit_with_a_medium() {
    let mut s = Stick::new(512);
    s.max_lun = 1;
    s.empty_luns = vec![0];
    let b = Bot::start(&mut s).unwrap();
    assert_eq!((b.lun, b.blocks), (1, 512));
    s.empty_luns = vec![0, 1];
    assert_eq!(Bot::start(&mut s), Err(Fault::NoMedium));
}

#[test]
fn boot_stick_write_changes_only_its_lbas_and_flushes_and_never_retries_ambiguous_data() {
    let mut stick=Stick::new(512);let mut bot=Bot::start(&mut stick).unwrap();let before=stick.disk.clone();
    let bytes=vec![0x77;65*512];bot.write(&mut stick,13,&bytes).unwrap();bot.synchronize(&mut stick).unwrap();
    assert_eq!(&stick.disk[..13*512],&before[..13*512]);assert_eq!(&stick.disk[13*512..78*512],&bytes);assert_eq!(&stick.disk[78*512..],&before[78*512..]);assert_eq!(stick.commands.last().unwrap()[0],0x35);
    let writes=stick.commands.iter().filter(|c|c[0]==0x2a).count();stick.fail_write=true;assert!(bot.write(&mut stick,20,&[0x33;512]).is_err());
    assert_eq!(stick.commands.iter().filter(|c|c[0]==0x2a).count(),writes+1);
    let commands=stick.commands.len();assert!(bot.write(&mut stick,512,&[0;512]).is_err());assert_eq!(commands,stick.commands.len());
}

#[test]
fn malformed_wrappers_lock_card_writes_but_leave_diagnostic_reads() {
    for short in [true, false] {
        let mut stick = Stick::new(512);
        let mut bot = Bot::start(&mut stick).unwrap();
        let mut io = vl805::msc::Io::new();
        stick.short_cbw = short;
        stick.bad_residue = !short;
        assert!(io.read(&mut bot, &mut stick, 0, &mut [0; 512]).is_err());
        assert!(io.locked());
        let count = stick.commands.len();
        assert_eq!(io.write(&mut bot, &mut stick, 1, &[0; 512]), Err(Fault::WriteLocked));
        assert_eq!(io.flush(&mut bot, &mut stick), Err(Fault::WriteLocked));
        assert_eq!(count, stick.commands.len());
        io.read(&mut bot, &mut stick, 0, &mut [0; 512]).unwrap();
        assert_eq!(stick.resets, 1);
        assert!(io.locked());
    }
}

#[test]
fn refusing_cache_flush_or_an_ambiguous_write_is_permanent_until_reboot() {
    for flush in [true, false] {
        let mut stick = Stick::new(512);
        let mut bot = Bot::start(&mut stick).unwrap();
        let mut io = vl805::msc::Io::new();
        if flush {
            stick.fail_flush = true;
            assert!(io.flush(&mut bot, &mut stick).is_err());
        } else {
            stick.fail_write = true;
            assert!(io.write(&mut bot, &mut stick, 2, &[1; 512]).is_err());
        }
        let count = stick.commands.len();
        assert_eq!(io.write(&mut bot, &mut stick, 2, &[2; 512]), Err(Fault::WriteLocked));
        assert_eq!(count, stick.commands.len());
        io.read(&mut bot, &mut stick, 2, &mut [0; 512]).unwrap();
    }
}
