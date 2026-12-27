//! Immutable FAT allocation, fixed raw banks. Shared by hv and the boot loader.
//! No allocation, directory writes, copying current into rollback, or config edits.
use crate::slots::{Image, Installed, Result};
use crate::{HEADER_LEN, Handoff, MAGIC, MAX_LEN, Source};
use fatfs::{
    BlockDevice, SECTOR,
    crc::{crc32, update},
    layout::{Extent, Layout},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    pub sequence: u64,
    pub active: u8,
    pub trial: Option<u8>,
    pub attempted: bool,
    pub images: [Image; 2],
}
impl State {
    pub fn initial(image: Image) -> Self {
        Self {
            sequence: 0,
            active: 0,
            trial: None,
            attempted: false,
            images: [image, Image::NONE],
        }
    }
    pub fn encode(self) -> [u8; SECTOR] {
        let mut b = [0; SECTOR];
        b[..8].copy_from_slice(b"IHVSWCH2");
        b[8..16].copy_from_slice(&self.sequence.to_le_bytes());
        b[16] = self.active;
        b[17] = self.trial.unwrap_or(255);
        b[18] = self.attempted as u8;
        for (i, h) in self.images.iter().enumerate() {
            b[24 + i * 8..28 + i * 8].copy_from_slice(&h.len.to_le_bytes());
            b[28 + i * 8..32 + i * 8].copy_from_slice(&h.crc.to_le_bytes());
        }
        let crc = crc32(&b[..508]);
        b[508..].copy_from_slice(&crc.to_le_bytes());
        b
    }
    pub fn decode(b: &[u8; SECTOR]) -> Option<Self> {
        if &b[..8] != b"IHVSWCH2"
            || b[16] > 1
            || ![0, 1, 255].contains(&b[17])
            || b[17] == b[16]
            || b[18] > 1
            || (b[17] == 255 && b[18] != 0)
            || b[19..24].iter().chain(&b[40..508]).any(|&v| v != 0)
            || crc32(&b[..508]) != u32::from_le_bytes(b[508..].try_into().ok()?)
        {
            return None;
        }
        let images = core::array::from_fn(|i| Image {
            len: u32::from_le_bytes(b[24 + i * 8..28 + i * 8].try_into().unwrap()),
            crc: u32::from_le_bytes(b[28 + i * 8..32 + i * 8].try_into().unwrap()),
        });
        if images.iter().any(|h| h.len as usize > MAX_LEN)
            || images[b[16] as usize].is_none()
            || (b[17] != 255 && images[b[17] as usize].is_none())
        {
            return None;
        }
        Some(Self {
            sequence: u64::from_le_bytes(b[8..16].try_into().ok()?),
            active: b[16],
            trial: (b[17] != 255).then_some(b[17]),
            attempted: b[18] != 0,
            images,
        })
    }
    pub fn status(self) -> crate::slots::State {
        let current = self.trial.unwrap_or(self.active) as usize;
        crate::slots::State {
            sequence: self.sequence,
            trial: self.trial.is_some(),
            attempts: self.attempted as u8,
            rolled_back: false,
            current: self.images[current],
            previous: self.images[1 - current],
        }
    }
}
#[derive(Clone, Copy)]
pub struct Stored {
    pub state: State,
    copy: usize,
}
fn io<T>(r: fatfs::Result<T>) -> Result<T> {
    r.map_err(fatfs::Error::describe)
}
pub struct Bank<D> {
    dev: D,
    layout: Layout,
}
impl<D: BlockDevice> Bank<D> {
    pub fn open(mut dev: D) -> Result<Self> {
        let layout = io(Layout::read(&mut dev))?;
        Ok(Self { dev, layout })
    }
    pub fn state(&mut self) -> Result<Stored> {
        let mut b = [[0; SECTOR]; 2];
        for (i, s) in b.iter_mut().enumerate() {
            io(self.dev.read(self.layout.state.first + i as u64, s))?;
        }
        let (copy, state) = match (State::decode(&b[0]), State::decode(&b[1])) {
            (Some(a), Some(b)) => {
                let d = b.sequence.wrapping_sub(a.sequence);
                if d == 1 << 63 || (d == 0 && a != b) {
                    return Err("ambiguous picker state");
                }
                if d != 0 && d < 1 << 63 {
                    (1, b)
                } else {
                    (0, a)
                }
            }
            (Some(a), None) => (0, a),
            (None, Some(b)) => (1, b),
            _ => return Err("no valid picker state"),
        };
        Ok(Stored { copy, state })
    }
    fn save(&mut self, stored: Stored, mut next: State) -> Result<Stored> {
        next.sequence = stored
            .state
            .sequence
            .checked_add(1)
            .ok_or("picker sequence exhausted")?;
        let bytes = next.encode();
        let lba = self.layout.state.first + (1 - stored.copy) as u64;
        io(self.dev.boot_write(lba, &bytes))?;
        io(self.dev.flush())?;
        let mut b = [0; SECTOR];
        io(self.dev.read(lba, &mut b))?;
        if b != bytes {
            self.dev.poison();
            return Err("picker marker mismatch; writes disabled until reboot");
        }
        Ok(Stored {
            state: next,
            copy: 1 - stored.copy,
        })
    }
    /// Load a framed program from an immutable extent. Verify before the caller
    /// enters it; a failed candidate may have partially filled the destination.
    fn load_extent(
        &mut self,
        e: Extent,
        image: Image,
        mut sink: impl FnMut(usize, &[u8]) -> Result<()>,
    ) -> Result<()> {
        if image.is_none()
            || image.len as usize > MAX_LEN
            || image.len as u64 + HEADER_LEN as u64 > e.count * 512
        {
            return Err("picker extent length");
        }
        let total = image.len as usize + HEADER_LEN;
        let mut crc = 0;
        let mut b = [0; SECTOR];
        for index in 0..total.div_ceil(SECTOR) {
            io(self.dev.read(e.first + index as u64, &mut b))?;
            let end = (total - index * SECTOR).min(SECTOR);
            let start = if index == 0 {
                if b[..4] != MAGIC
                    || b[4..8] != image.len.to_le_bytes()
                    || b[8..12] != image.crc.to_le_bytes()
                {
                    self.dev.poison();
                    return Err("picker frame header; writes disabled until reboot");
                }
                HEADER_LEN
            } else {
                0
            };
            let bytes = &b[start..end];
            crc = update(crc, bytes);
            sink(index * SECTOR + start - HEADER_LEN, bytes)?;
        }
        if crc != image.crc {
            self.dev.poison();
            return Err("picker CRC mismatch; writes disabled until reboot");
        }
        Ok(())
    }
    /// Read-only CRC validation of every populated bank plus immutable recovery.
    /// The observer is never poisoned by a CRC discrepancy.
    // CRC inspection batches sectors; a command per 512 bytes would make an
    // every-boot check needlessly slow on SD/USB. No destination allocation.
    fn verify_extent(&mut self, e: Extent, image: Image) -> Result<()> {
        if image.is_none()
            || image.len as usize > MAX_LEN
            || image.len as u64 + HEADER_LEN as u64 > e.count * 512
        {
            return Err("picker extent length");
        }
        let total = image.len as usize + HEADER_LEN;
        let mut b = [0; 16 * 1024];
        let mut at = 0;
        let mut crc = 0;
        while at < total {
            let end = (total - at).min(b.len());
            let sectors = end.div_ceil(512);
            io(self
                .dev
                .read(e.first + (at / 512) as u64, &mut b[..sectors * 512]))?;
            let start = if at == 0 {
                if b[..4] != MAGIC
                    || b[4..8] != image.len.to_le_bytes()
                    || b[8..12] != image.crc.to_le_bytes()
                {
                    return Err("picker frame header");
                }
                HEADER_LEN
            } else {
                0
            };
            crc = update(crc, &b[start..end]);
            at += end;
        }
        if crc != image.crc {
            return Err("picker CRC mismatch");
        }
        Ok(())
    }
    /// No allocation or writes, usable by zboot before recording a trial.
    pub fn quick_images(&mut self) -> u32 {
        let Ok(mut b) = Bank::open(fatfs::check::ReadOnly(&mut self.dev)) else {
            return 1;
        };
        let mut flags = 0;
        for i in 0..2 {
            let mut sector = [0; SECTOR];
            if b.dev.read(b.layout.state.first + i, &mut sector).is_err()
                || State::decode(&sector).is_none()
            {
                flags |= 16 << i;
            }
        }
        match b.state() {
            Ok(s) => {
                for i in 0..2 {
                    if !s.state.images[i].is_none()
                        && b.verify_extent(b.layout.slots[i], s.state.images[i])
                            .is_err()
                    {
                        flags |= 2 << i;
                    }
                }
            }
            Err(_) => flags |= 1,
        }
        if b.verify_extent(
            b.layout.recovery,
            Image {
                len: b.layout.recovery_len,
                crc: b.layout.recovery_crc,
            },
        )
        .is_err()
        {
            flags |= 8;
        }
        flags
    }
    pub fn check_images(&mut self) -> alloc::vec::Vec<alloc::string::String> {
        match Bank::open(fatfs::check::ReadOnly(&mut self.dev)) {
            Ok(mut b) => b.inspect_images(),
            Err(e) => alloc::vec![alloc::format!("picker layout: {e}")],
        }
    }
    fn inspect_images(&mut self) -> alloc::vec::Vec<alloc::string::String> {
        let mut issues = alloc::vec::Vec::new();
        for i in 0..2 {
            let mut sector = [0; SECTOR];
            if self
                .dev
                .read(self.layout.state.first + i, &mut sector)
                .is_err()
                || State::decode(&sector).is_none()
            {
                issues.push(alloc::format!("picker state copy {} damaged", i));
            }
        }
        match self.state() {
            Ok(s) => {
                for i in 0..2 {
                    if !s.state.images[i].is_none()
                        && self
                            .verify_extent(self.layout.slots[i], s.state.images[i])
                            .is_err()
                    {
                        issues.push(alloc::format!("picker bank {} CRC/header", i));
                    }
                }
            }
            Err(e) => issues.push(alloc::format!("picker state: {e}")),
        }
        if self
            .verify_extent(
                self.layout.recovery,
                Image {
                    len: self.layout.recovery_len,
                    crc: self.layout.recovery_crc,
                },
            )
            .is_err()
        {
            issues.push(alloc::string::String::from("recovery picker CRC/header"));
        }
        issues
    }
    fn same(&mut self, e: Extent, image: Image, program: &[u8]) -> bool {
        if image.len as usize != program.len() || crc32(program) != image.crc {
            return false;
        }
        self.load_extent(e, image, |off, b| {
            if program.get(off..off + b.len()) == Some(b) {
                Ok(())
            } else {
                Err("different")
            }
        })
        .is_ok()
    }
    /// Never overwrites the last confirmed bank, even after a failed trial.
    pub fn install(&mut self, program: &[u8]) -> Result<Installed> {
        self.install_mode(program, false)
    }
    /// USB's loader is read-only: the installer records the sole attempt and
    /// hands this exact image through the reset mailbox. A power cut before
    /// handover conservatively abandons the trial.
    pub fn install_external(&mut self, program: &[u8]) -> Result<Installed> {
        self.install_mode(program, true)
    }
    fn install_mode(&mut self, program: &[u8], external: bool) -> Result<Installed> {
        if program.is_empty() || program.len() > MAX_LEN {
            return Err("bad picker length");
        }
        let stored = self.state()?;
        let s = stored.state;
        if s.trial.is_some() {
            return Err("picker trial pending; confirm or reboot before installing");
        }
        let active = s.active as usize;
        if self
            .load_extent(self.layout.slots[active], s.images[active], |_, _| Ok(()))
            .is_err()
        {
            self.dev.poison();
            return Err(
                "confirmed picker unreadable; writes disabled until reboot; use offline recovery",
            );
        }
        let image = Image {
            len: program.len() as u32,
            crc: crc32(program),
        };
        if self.same(self.layout.slots[active], s.images[active], program) {
            return Ok(Installed {
                changed: false,
                image,
                previous: s.images[1 - active],
                sequence: s.sequence,
            });
        }
        // An I/O error during duplicate detection must never lead to a write.
        // Card's sticky device latch enforces this across all subsequent calls.
        let e = self.layout.slots[1 - active];
        let total = HEADER_LEN + program.len();
        if total as u64 > e.count * 512 {
            return Err("picker bank too small; offline reflash required");
        }
        for index in 0..total.div_ceil(SECTOR) {
            let mut b = [0; SECTOR];
            let start = if index == 0 {
                b[..4].copy_from_slice(&MAGIC);
                b[4..8].copy_from_slice(&image.len.to_le_bytes());
                b[8..12].copy_from_slice(&image.crc.to_le_bytes());
                HEADER_LEN
            } else {
                0
            };
            let off = index * SECTOR + start - HEADER_LEN;
            let n = (program.len() - off).min(SECTOR - start);
            b[start..start + n].copy_from_slice(&program[off..off + n]);
            io(self.dev.boot_write(e.first + index as u64, &b))?;
        }
        io(self.dev.flush())?;
        if !self.same(e, image, program) {
            self.dev.poison();
            return Err("picker read-back mismatch; writes disabled until reboot");
        }
        let mut next = s;
        next.trial = Some((1 - active) as u8);
        next.attempted = external;
        next.images[1 - active] = image;
        let saved = self.save(stored, next)?;
        Ok(Installed {
            changed: true,
            image,
            previous: s.images[active],
            sequence: saved.state.sequence,
        })
    }
    /// A USB trial can only arrive through the single-use verified RAM mailbox.
    pub fn external_handoff(&mut self, image: Image) -> Result<Option<Handoff>> {
        let s = self.state()?.state;
        Ok(
            (s.attempted && s.trial.is_some_and(|t| s.images[t as usize] == image)).then_some(
                Handoff {
                    source: Source::Trial,
                    sequence: s.sequence,
                },
            ),
        )
    }

    pub fn settle_external_rollback(&mut self) -> Result<()> {
        let stored = self.state()?;
        let mut s = stored.state;
        if s.trial.is_some() && s.attempted {
            s.trial = None;
            s.attempted = false;
            self.save(stored, s)?;
        }
        Ok(())
    }
    pub fn confirm(&mut self, sequence: u64) -> Result<bool> {
        let stored = self.state()?;
        let mut s = stored.state;
        if s.sequence != sequence || !s.attempted {
            return Ok(false);
        }
        let Some(slot) = s.trial else {
            return Ok(false);
        };
        // A client cannot confirm unreadable bytes as the new recovery root.
        self.load_extent(
            self.layout.slots[slot as usize],
            s.images[slot as usize],
            |_, _| Ok(()),
        )?;
        s.active = slot;
        s.trial = None;
        s.attempted = false;
        self.save(stored, s)?;
        Ok(true)
    }
    /// Exactly the selection path linked into the loader and exercised on host.
    pub fn boot(&mut self, sink: impl FnMut(usize, &[u8]) -> Result<()>) -> Result<Handoff> {
        self.boot_status(sink, |_| {})
    }
    pub fn boot_status(
        &mut self,
        mut sink: impl FnMut(usize, &[u8]) -> Result<()>,
        mut status: impl FnMut(&'static str),
    ) -> Result<Handoff> {
        status("loading picker");
        if let Ok(stored) = self.state() {
            let mut s = stored.state;
            if let Some(trial) = s.trial {
                if !s.attempted {
                    let mut attempted = s;
                    attempted.attempted = true;
                    if let Ok(saved) = self.save(stored, attempted)
                        && self
                        .load_extent(
                            self.layout.slots[trial as usize],
                            s.images[trial as usize],
                            &mut sink,
                        )
                        .is_ok()
                    {
                        return Ok(Handoff {
                            source: Source::Trial,
                            sequence: saved.state.sequence,
                        });
                    }
                }
                status("rolling back to the previous picker");
                // Failure or a reset without confirmation retires this trial.
                s.trial = None;
                s.attempted = false;
                // Use the newest peer if attempt publication succeeded.
                if let Ok(now) = self.state() {
                    let _ = self.save(now, s);
                }
            }
            let active = s.active as usize;
            if self
                .load_extent(self.layout.slots[active], s.images[active], &mut sink)
                .is_ok()
            {
                return Ok(Handoff {
                    source: Source::Card,
                    sequence: 0,
                });
            }
            status("card problem: rolling back to the previous picker");
            // A previously confirmed other bank remains useful after current
            // corruption. Never boot an unconfirmed trial through this path.
            if stored.state.trial.is_none()
                && self
                    .load_extent(
                        self.layout.slots[1 - active],
                        s.images[1 - active],
                        &mut sink,
                    )
                    .is_ok()
            {
                return Ok(Handoff {
                    source: Source::Card,
                    sequence: 0,
                });
            }
        }
        status("card problem: loading recovery picker");
        self.recover(&mut sink)
    }
    pub fn recover(&mut self, sink: impl FnMut(usize, &[u8]) -> Result<()>) -> Result<Handoff> {
        self.load_extent(
            self.layout.recovery,
            Image {
                len: self.layout.recovery_len,
                crc: self.layout.recovery_crc,
            },
            sink,
        )?;
        Ok(Handoff {
            source: Source::Recovery,
            sequence: 0,
        })
    }
}
