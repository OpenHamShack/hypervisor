//! RX210 E2 DataFlash and its FCU (R01UH0037EJ0150 sections 40 and 41): the
//! 8 KiB data area, the registers that guard it, and the FCU command
//! sequences that program, erase and blank-check it. The Front CPU program
//! keeps the touch screen calibration here (notes/ic7610-front-cpu.md),
//! written by SET > Others > Touch Screen Calibration, so this is what
//! makes a calibration survive a power cycle.
//!
//! The FCU is modelled by its documented behaviour, not by running its
//! firmware: the program copies Renesas's FCU firmware from the firmware
//! area to FCU RAM as the manual requires, and the model only checks that
//! the whole 8 KiB was written before it accepts a command. The firmware
//! area reads as erased - its contents are Renesas's and not needed here.
//!
//! Not modelled, because the program has not been seen to use them: ROM
//! programming (FENTRY0; counted in `rom_pe` so a probe can see it is
//! asked for), P/E suspend and resume (logged as `unmodelled` and
//! otherwise ignored), and the lock-bit read mode's undefined data.
//! Operations take the manual's typical times at FCLK = 32 MHz (section
//! 42.11, table 42.82), during which FRDY reads 0.
extern crate std;
use std::{boxed::Box, vec, vec::Vec};

pub const DATA_BYTES: usize = 0x2000;
/// FCU RAM, 007F 8000h..007F 9FFFh, and the FCU firmware area it is
/// loaded from, FEFF E000h..FEFF FFFFh (figure 40.11).
pub const FCU_RAM: u32 = 0x007f_8000;
pub const FCU_RAM_BYTES: usize = 0x2000;
pub const FCU_FIRMWARE: u32 = 0xfeff_e000;

const FMODR: u32 = 0x7f_c402;
const FASTAT: u32 = 0x7f_c410;
const FAEINT: u32 = 0x7f_c411;
const FRDYIE: u32 = 0x7f_c412;
const DFLRE0: u32 = 0x7f_c440;
const DFLWE0: u32 = 0x7f_c450;
const FCURAME: u32 = 0x7f_c454;
const FSTATR0: u32 = 0x7f_ffb0;
const FSTATR1: u32 = 0x7f_ffb1;
const FENTRYR: u32 = 0x7f_ffb2;
const FPROTR: u32 = 0x7f_ffb4;
const FRESETR: u32 = 0x7f_ffb6;
const FCMDR: u32 = 0x7f_ffba;
const FCPSR: u32 = 0x7f_ffc8;
const DFLBCCNT: u32 = 0x7f_ffca;
const FPESTAT: u32 = 0x7f_ffcc;
const DFLBCSTAT: u32 = 0x7f_ffce;
const PCKAR: u32 = 0x7f_ffe8;

// FSTATR0 (40.2.6) and FASTAT (41.2.2) bits.
const FRDY: u8 = 0x80;
const ILGLERR: u8 = 0x40;
const ERSERR: u8 = 0x20;
const PRGERR: u8 = 0x10;
const FCUERR: u8 = 0x80;
const CMDLK: u8 = 0x10;
const DFLAE: u8 = 0x08;
const DFLRPE: u8 = 0x02;
const DFLWPE: u8 = 0x01;
/// The FASTAT bits that are violations, cleared by writing 0 after a 1.
const VIOLATIONS: u8 = 0x80 | DFLAE | DFLRPE | DFLWPE;
const FENTRYD: u8 = 0x80;

// Typical times at FCLK = 32 MHz, table 42.82 (NDPEC <= 100). Blank
// check has only a maximum, so that is used. tPCKA is given only at 25
// MHz (figure 40.12); the program runs FCLK at 32 MHz, near enough.
const T_DP2: u64 = 160_000;
const T_DP8: u64 = 170_000;
const T_DE128: u64 = 2_800_000;
const T_DBC2: u64 = 35_000;
const T_DBC2K: u64 = 2_500_000;
const T_PCKA: u64 = 120_000;

/// What the FCU does with reads of the data area (41.6.1).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    Normal,
    Status,
    LockBit,
}

/// Where a multi-cycle command has got to.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Seq {
    Idle,
    /// 71h received: a lock bit read mode transition, or the first cycle
    /// of a blank check if D0h follows.
    Blank,
    /// E9h, then 03h, three 0F0Fh words and D0h; the count of cycles done.
    Pcka(u8),
    /// E8h received; the word count comes next.
    Program,
    /// Words collected so far for an N-word programming command.
    Words { n: u8, at: Option<u32>, got: u8, data: [u16; 4] },
    /// 20h received; D0h at the block comes next.
    Erase,
}

pub struct Fcu {
    pub data: Box<[u8]>,
    ram: Box<[u8]>,
    /// Which FCU RAM bytes have been written since reset, as the program
    /// copies the firmware in.
    loaded: Box<[u64]>,
    fmodr: u8,
    fastat: u8,
    faeint: u8,
    frdyie: u8,
    dflre0: u8,
    dflwe0: u8,
    fcurame: u8,
    fstatr0: u8,
    fstatr1: u8,
    fentryr: u8,
    /// FPROTCN (40.2.10): cancels ROM lock-bit protection; the data
    /// area has no lock bits, so it changes nothing here.
    fprotr: u8,
    fcmdr: u16,
    fcpsr: u8,
    dflbccnt: u16,
    fpestat: u8,
    dflbcstat: u8,
    pckar: u8,
    mode: Mode,
    seq: Seq,
    /// Guest ns the operation in progress finishes.
    busy_until: Option<u64>,
    /// Times the program asked for ROM P/E mode, which is not modelled.
    pub rom_pe: u32,
    /// Commands the model accepted but does not implement (suspend,
    /// resume), as the byte written.
    pub unmodelled: Vec<u8>,
    /// Data flash programming and erase operations completed, for tests
    /// and probes.
    pub writes: u32,
}

impl Fcu {
    pub fn new() -> Self {
        let mut f = Self {
            data: vec![0xff; DATA_BYTES].into_boxed_slice(),
            ram: vec![0; FCU_RAM_BYTES].into_boxed_slice(),
            loaded: vec![0; FCU_RAM_BYTES / 64].into_boxed_slice(),
            fmodr: 0,
            fastat: 0,
            faeint: 0,
            frdyie: 0,
            dflre0: 0,
            dflwe0: 0,
            fcurame: 0,
            fstatr0: 0,
            fstatr1: 0,
            fentryr: 0,
            fprotr: 0,
            fcmdr: 0,
            fcpsr: 0,
            dflbccnt: 0,
            fpestat: 0,
            dflbcstat: 0,
            pckar: 0,
            mode: Mode::Normal,
            seq: Seq::Idle,
            busy_until: None,
            rom_pe: 0,
            unmodelled: Vec::new(),
            writes: 0,
        };
        f.reset();
        f
    }
    /// A chip reset: every register to its reset value and the FCU RAM
    /// unloaded; the data area keeps its contents (it is flash).
    pub fn reset(&mut self) {
        self.fmodr = 0;
        self.fastat = 0;
        self.faeint = 0x9b;
        self.frdyie = 0;
        self.dflre0 = 0;
        self.dflwe0 = 0;
        self.fcurame = 0;
        self.loaded.fill(0);
        self.fcu_reset();
    }
    /// FRESETR.FRESET (40.2.11): the FCU's own registers and state, but
    /// not the read/write enables or the FCU RAM.
    fn fcu_reset(&mut self) {
        self.fstatr0 = FRDY;
        self.fstatr1 = 0;
        self.fentryr = 0;
        self.fprotr = 0;
        self.fcmdr = 0xffff;
        self.fcpsr = 0;
        self.dflbccnt = 0;
        self.fpestat = 0;
        self.dflbcstat = 0;
        self.pckar = 0;
        self.mode = Mode::Normal;
        self.seq = Seq::Idle;
        self.busy_until = None;
    }

    pub fn owns(addr: u32) -> bool {
        matches!(addr,
            FMODR | FASTAT | FAEINT | FRDYIE
            | DFLRE0..=0x7f_c441 | DFLWE0..=0x7f_c451 | FCURAME..=0x7f_c455
            | FSTATR0..=0x7f_ffb5 | FRESETR..=0x7f_ffb7 | FCMDR..=0x7f_ffbb
            | FCPSR..=0x7f_ffcf | PCKAR..=0x7f_ffe9)
    }

    fn ready(&self, now: u64) -> bool {
        self.busy_until.is_none_or(|t| t <= now)
    }
    /// When the operation in progress ends, if the program asked for the
    /// FRDYI interrupt then.
    pub fn deadline(&self) -> Option<u64> {
        self.busy_until.filter(|_| self.frdyie & 1 != 0)
    }
    /// Bring the FCU up to `now`; true if an operation just finished with
    /// FRDYIE set, which requests FRDYI (an edge interrupt).
    pub fn sync(&mut self, now: u64) -> bool {
        match self.busy_until {
            Some(t) if t <= now => {
                self.busy_until = None;
                self.frdyie & 1 != 0
            }
            _ => false,
        }
    }
    fn locked(&self) -> bool {
        self.fstatr0 & (ILGLERR | ERSERR | PRGERR) != 0
            || self.fstatr1 & FCUERR != 0
            || self.fastat & (DFLAE | DFLRPE | DFLWPE) != 0
    }
    /// FIFERR's level (41.7.2): command lock or a violation whose enable
    /// bit in FAEINT is set.
    pub fn fiferr(&self) -> bool {
        let status = self.fastat & VIOLATIONS | if self.locked() { CMDLK } else { 0 };
        status & self.faeint != 0
    }
    fn fstatr0(&self, now: u64) -> u8 {
        self.fstatr0 & !FRDY | if self.ready(now) { FRDY } else { 0 }
    }
    fn illegal(&mut self) {
        self.fstatr0 |= ILGLERR;
        self.mode = Mode::Status;
        self.seq = Seq::Idle;
    }
    fn violation(&mut self, bit: u8) {
        self.fastat |= bit;
        self.illegal();
    }

    pub fn read(&mut self, addr: u32, now: u64) -> u8 {
        let hi = addr & 1 != 0;
        let half = |v: u16| if hi { (v >> 8) as u8 } else { v as u8 };
        match addr {
            FMODR => self.fmodr,
            FASTAT => self.fastat & VIOLATIONS | if self.locked() { CMDLK } else { 0 },
            FAEINT => self.faeint,
            FRDYIE => self.frdyie,
            // The key byte reads 0 (write data is not retained).
            DFLRE0 => self.dflre0,
            DFLWE0 => self.dflwe0,
            FCURAME => self.fcurame,
            FSTATR0 => self.fstatr0(now),
            FSTATR1 => self.fstatr1,
            FENTRYR => self.fentryr,
            FPROTR => self.fprotr,
            FCMDR..=0x7f_ffbb => half(self.fcmdr),
            FCPSR => self.fcpsr,
            DFLBCCNT..=0x7f_ffcb => half(self.dflbccnt),
            FPESTAT => self.fpestat,
            DFLBCSTAT => self.dflbcstat,
            PCKAR => self.pckar,
            _ => 0,
        }
    }
    /// A byte write to a register: the key-protected ones need a 16-bit
    /// write, and FENTRYR treats a byte write as a request to leave
    /// E2 DataFlash P/E mode (41.2.6).
    pub fn write8(&mut self, addr: u32, v: u8, now: u64) {
        match addr {
            FMODR => self.fmodr = v & 0x10,
            FASTAT => self.fastat &= v | !VIOLATIONS,
            FAEINT => self.faeint = v & 0x9b,
            FRDYIE => self.frdyie = v & 1,
            FENTRYR..=0x7f_ffb3 => self.leave_dataflash_pe(),
            FPROTR..=0x7f_ffb5 => self.fprotr = 0,
            FCPSR => self.fcpsr = v & 1,
            DFLBCCNT => self.dflbccnt = self.dflbccnt & 0xff00 | v as u16,
            0x7f_ffcb => self.dflbccnt = (self.dflbccnt & 0xff | (v as u16) << 8) & 0x87ff,
            PCKAR => self.pckar = v,
            _ => {}
        }
        let _ = now;
    }
    pub fn write16(&mut self, addr: u32, v: u16, now: u64) {
        let [lo, key] = v.to_le_bytes();
        match addr {
            DFLRE0 if key == 0x2d => self.dflre0 = lo & 0x0f,
            DFLWE0 if key == 0x1e => self.dflwe0 = lo & 0x0f,
            FCURAME if key == 0xc4 => self.fcurame = lo & 1,
            FENTRYR => self.write_fentryr(key, lo, now),
            FPROTR => self.fprotr = u8::from(key == 0x55 && lo & 1 != 0 && self.fentryr != 0),
            FRESETR if key == 0xcc => {
                if lo & 1 != 0 {
                    self.fcu_reset();
                }
            }
            DFLBCCNT => self.dflbccnt = v & 0x87ff,
            PCKAR => self.pckar = lo,
            DFLRE0 | DFLWE0 | FCURAME | FRESETR => {}
            _ => {
                self.write8(addr, lo, now);
                self.write8(addr + 1, key, now);
            }
        }
    }
    fn write_fentryr(&mut self, key: u8, lo: u8, now: u64) {
        // 41.2.6: only with the key and FRDY = 1; from any non-zero value
        // a write goes back to 0000h first, so entering a mode needs two.
        if key != 0xaa {
            return self.leave_dataflash_pe();
        }
        if !self.ready(now) {
            return;
        }
        if self.fentryr != 0 {
            self.fentryr = 0;
            self.fprotr = 0;
            return;
        }
        let v = lo & 0x83;
        if v.count_ones() > 1 {
            self.fstatr0 |= ILGLERR;
            return;
        }
        if v & 3 != 0 {
            self.rom_pe += 1;
        }
        self.fentryr = v;
        self.mode = Mode::Normal;
        self.seq = Seq::Idle;
    }

    fn leave_dataflash_pe(&mut self) {
        self.fentryr &= !FENTRYD;
        if self.fentryr == 0 {
            self.fprotr = 0;
        }
    }

    /// The FCU RAM, which the program fills from the firmware area.
    pub fn ram_read(&self, off: usize) -> u8 {
        if self.fcurame & 1 != 0 { self.ram[off] } else { 0 }
    }
    pub fn ram_write(&mut self, off: usize, v: u8) {
        if self.fcurame & 1 != 0 {
            self.ram[off] = v;
            self.loaded[off / 64] |= 1 << (off % 64);
        }
    }
    fn firmware_loaded(&self) -> bool {
        self.loaded.iter().all(|&w| w == u64::MAX)
    }

    /// A CPU read of the data area at offset `off`.
    pub fn read_data(&mut self, off: usize, now: u64) -> u8 {
        if self.fentryr & 3 != 0 {
            self.violation(DFLAE);
            return 0xff;
        }
        if self.fentryr & FENTRYD != 0 {
            return match self.mode {
                Mode::Status => self.fstatr0(now),
                Mode::LockBit => 0xff,
                Mode::Normal => {
                    self.violation(DFLAE);
                    0xff
                }
            };
        }
        if self.dflre0 >> (off / 0x800) & 1 == 0 {
            self.violation(DFLRPE);
            return 0xff;
        }
        // Erased cells read as undefined on the chip (41.6.4 (4)); FFh
        // is what an erased block is taken to hold everywhere else here.
        self.data[off]
    }

    /// A byte written to the data area: an FCU command cycle.
    pub fn write_data8(&mut self, off: usize, v: u8, now: u64) {
        if !self.writable() {
            return;
        }
        if !self.ready(now) {
            // Only suspend is accepted while busy; anything else locks
            // the FCU and the operation carries on (41.7.2).
            if v == 0xb0 {
                self.unmodelled.push(v);
            } else {
                self.fstatr0 |= ILGLERR;
            }
            return;
        }
        if self.locked() && v != 0x50 {
            self.fstatr0 |= ILGLERR;
            return;
        }
        if !self.firmware_loaded() {
            // The FCU runs from its RAM; with none there the model takes
            // it as an FCU error, which FRESET and a fresh copy recover.
            self.fstatr1 |= FCUERR;
            self.mode = Mode::Status;
            return;
        }
        match (self.seq, v) {
            (Seq::Pcka(1), 0x03) => self.seq = Seq::Pcka(2),
            (Seq::Pcka(5), 0xd0) => {
                if !(4..=32).contains(&self.pckar) {
                    return self.illegal();
                }
                self.start(now, T_PCKA * 25 / 32);
                self.command(0xe9);
            }
            (Seq::Program, 1 | 4) => self.seq = Seq::Words { n: v, at: None, got: 0, data: [0xffff; 4] },
            (Seq::Words { n, at: Some(at), got, data }, 0xd0) if got == n => {
                self.program(at as usize, &data[..n as usize], now);
                self.command(0xe8);
            }
            (Seq::Erase, 0xd0) => {
                let block = off & !0x7f;
                if !self.write_enabled(block) {
                    return self.violation(DFLWPE);
                }
                self.data[block..block + 0x80].fill(0xff);
                self.writes += 1;
                self.start(now, T_DE128);
                self.fcmdr = 0xd020;
            }
            (Seq::Blank, 0xd0) => {
                self.blank_check(off, now);
                self.fcmdr = 0xd071;
            }
            (Seq::Idle | Seq::Blank, _) => self.first_cycle(v),
            _ => self.illegal(),
        }
    }
    fn first_cycle(&mut self, v: u8) {
        self.seq = Seq::Idle;
        match v {
            0xff => self.mode = Mode::Normal,
            0x70 => self.mode = Mode::Status,
            0x71 => {
                self.mode = Mode::LockBit;
                self.seq = Seq::Blank;
            }
            0xe9 => self.seq = Seq::Pcka(1),
            0xe8 => self.seq = Seq::Program,
            0x20 => self.seq = Seq::Erase,
            0x50 => {
                // ILGLERR clears only once FASTAT's violations are gone
                // (FASTAT = 10h), 40.2.6.
                self.fstatr0 &= !(ERSERR | PRGERR);
                if self.fastat & VIOLATIONS == 0 {
                    self.fstatr0 &= !ILGLERR;
                }
                self.mode = Mode::Status;
            }
            0xb0 | 0xd0 => {
                self.unmodelled.push(v);
                self.mode = Mode::Status;
            }
            _ => return self.illegal(),
        }
        if v != 0xe9 && v != 0xe8 && v != 0x20 {
            self.command(v);
        }
    }
    /// A word written to the data area: data cycles of programming and
    /// peripheral clock notification.
    pub fn write_data16(&mut self, off: usize, v: u16, now: u64) {
        if !self.writable() {
            return;
        }
        if !self.ready(now) || self.locked() {
            self.fstatr0 |= ILGLERR;
            return;
        }
        match self.seq {
            Seq::Pcka(n @ 2..=4) if v == 0x0f0f => self.seq = Seq::Pcka(n + 1),
            Seq::Words { n, at, got, mut data } if got < n => {
                // The first word gives the start: even for two bytes, a
                // multiple of eight for eight (41.6.4 (2)).
                let at = match at {
                    Some(a) => a,
                    None if off % (2 * n as usize) == 0 => off as u32,
                    None => return self.illegal(),
                };
                data[got as usize] = v;
                self.seq = Seq::Words { n, at: Some(at), got: got + 1, data };
            }
            _ => self.illegal(),
        }
    }
    /// Commands reach the FCU only in E2 DataFlash P/E mode; any other
    /// write to the area is an access violation (41.2.2, DFLAE).
    fn writable(&mut self) -> bool {
        if self.fentryr != FENTRYD {
            self.violation(DFLAE);
            return false;
        }
        true
    }
    fn write_enabled(&self, off: usize) -> bool {
        self.dflwe0 >> (off / 0x800) & 1 != 0
    }
    fn program(&mut self, at: usize, words: &[u16], now: u64) {
        if !self.write_enabled(at) {
            return self.violation(DFLWPE);
        }
        // Flash only clears bits; programming over data that is not
        // erased is prohibited (table 42.80 note 1) and is taken here to
        // give the AND of old and new.
        for (i, w) in words.iter().enumerate() {
            for (j, b) in w.to_le_bytes().into_iter().enumerate() {
                self.data[at + 2 * i + j] &= b;
            }
        }
        self.writes += 1;
        self.start(now, if words.len() == 1 { T_DP2 } else { T_DP8 });
    }
    fn blank_check(&mut self, off: usize, now: u64) {
        let block = off & !0x7ff;
        let (range, t) = if self.dflbccnt & 0x8000 != 0 {
            (block..block + 0x800, T_DBC2K)
        } else {
            let at = block + (self.dflbccnt & 0x7fe) as usize;
            (at..at + 2, T_DBC2)
        };
        self.dflbcstat = u8::from(self.data[range].iter().any(|&b| b != 0xff));
        self.start(now, t);
    }
    fn start(&mut self, now: u64, ns: u64) {
        self.busy_until = Some(now + ns);
        self.mode = Mode::Status;
        self.seq = Seq::Idle;
    }
    /// FCMDR after a command (table 40.3): the last command byte, and the
    /// one before it.
    fn command(&mut self, cmd: u8) {
        self.fcmdr = (cmd as u16) << 8 | self.fcmdr >> 8;
    }
}

#[cfg(test)]
mod tests {
    //! Register sequences from the manual's flowcharts (figures 40.11,
    //! 40.12, 41.5, 41.6); nothing from a firmware.
    use super::*;

    const US: u64 = 1_000;

    /// Reset, then the start of figure 40.10: firmware into FCU RAM, read
    /// and write enables, E2 DataFlash P/E mode, clock notification.
    fn ready_fcu() -> Fcu {
        let mut f = Fcu::new();
        f.write16(FCURAME, 0xc401, 0);
        for i in 0..FCU_RAM_BYTES {
            f.ram_write(i, 0);
        }
        f.write16(FCURAME, 0xc400, 0);
        f.write16(DFLRE0, 0x2d0f, 0);
        f.write16(DFLWE0, 0x1e0f, 0);
        f.write16(FENTRYR, 0xaa80, 0);
        f.write8(PCKAR, 32, 0);
        f.write_data8(0, 0xe9, 0);
        f.write_data8(0, 0x03, 0);
        for _ in 0..3 {
            f.write_data16(0, 0x0f0f, 0);
        }
        f.write_data8(0, 0xd0, 0);
        assert_eq!(f.read(FSTATR0, 0) & FRDY, 0, "busy notifying the clock");
        assert_eq!(f.read(FSTATR0, T_PCKA), FRDY);
        f
    }
    fn wait(f: &mut Fcu, now: u64) -> u8 {
        f.read(FSTATR0, now)
    }
    fn leave(f: &mut Fcu) {
        f.write16(FENTRYR, 0xaa00, u64::MAX / 2);
    }

    #[test]
    fn programming_takes_its_time_and_only_clears_bits() {
        let mut f = ready_fcu();
        let t = 1_000 * US;
        // 8-byte programming at 0x10 (figure 41.5).
        f.write_data8(0x10, 0xe8, t);
        f.write_data8(0x10, 0x04, t);
        for w in [0x3412, 0x7856, 0xbc9a, 0xf0de] {
            f.write_data16(0x10, w, t);
        }
        f.write_data8(0x10, 0xd0, t);
        assert_eq!(wait(&mut f, t + T_DP8 - 1) & FRDY, 0);
        assert_eq!(wait(&mut f, t + T_DP8), FRDY);
        // In status read mode the data area reads FSTATR0.
        assert_eq!(f.read_data(0x10, t + T_DP8), FRDY);
        // Two more bytes over them: only cleared bits take.
        f.write_data8(0x10, 0xe8, t + T_DP8);
        f.write_data8(0x10, 0x01, t + T_DP8);
        f.write_data16(0x10, 0x00ff, t + T_DP8);
        f.write_data8(0x10, 0xd0, t + T_DP8);
        leave(&mut f);
        assert_eq!(f.read(FENTRYR, 0), 0);
        let read: Vec<u8> = (0x10..0x18).map(|o| f.read_data(o, u64::MAX / 2)).collect();
        assert_eq!(read, [0x12, 0, 0x56, 0x78, 0x9a, 0xbc, 0xde, 0xf0]);
        assert_eq!(f.read(FASTAT, 0), 0, "no violations, no command lock");
    }

    #[test]
    fn erase_clears_one_128_byte_block_and_blank_check_sees_it() {
        let mut f = ready_fcu();
        f.data[0x7e..0x82].fill(0);
        let t = 1_000 * US;
        f.write_data8(0x80, 0x20, t);
        f.write_data8(0x85, 0xd0, t);
        assert_eq!(wait(&mut f, t + T_DE128) & (FRDY | ERSERR), FRDY);
        assert_eq!(&f.data[0x7e..0x82], [0, 0, 0xff, 0xff]);
        // Blank check of 2 bytes at block start + DFLBCCNT (figure 41.6).
        let mut t = t + T_DE128;
        f.write8(FMODR, 0x10, t);
        for (bcadr, written) in [(0x7e, 1), (0x80, 0)] {
            f.write16(DFLBCCNT, bcadr, t);
            f.write_data8(0, 0x71, t);
            f.write_data8(0, 0xd0, t);
            assert_eq!(wait(&mut f, t + T_DBC2), FRDY);
            assert_eq!(f.read(DFLBCSTAT, t), written, "BCADR {bcadr:#x}");
            t += T_DBC2;
        }
        assert_eq!(f.read(FCMDR + 1, t), 0xd0);
        assert_eq!(f.read(FCMDR, t), 0x71);
    }

    #[test]
    fn protection_and_bad_sequences_lock_the_fcu_until_cleared() {
        let mut f = ready_fcu();
        let t = 1_000 * US;
        // Block DB16..31 (0x800..) not enabled for programming.
        f.write16(DFLWE0, 0x1e01, t);
        f.write_data8(0x800, 0x20, t);
        f.write_data8(0x800, 0xd0, t);
        assert_eq!(f.read(FASTAT, t), CMDLK | DFLWPE);
        assert_ne!(f.read(FSTATR0, t) & ILGLERR, 0);
        // Locked: an erase is refused even where it is allowed.
        f.data[0] = 0;
        f.write_data8(0, 0x20, t);
        f.write_data8(0, 0xd0, t);
        assert_eq!(f.data[0], 0);
        // A status clear alone leaves ILGLERR while FASTAT holds a violation.
        f.write_data8(0, 0x50, t);
        assert_ne!(f.read(FSTATR0, t) & ILGLERR, 0);
        let v = f.read(FASTAT, t);
        f.write8(FASTAT, v & !DFLWPE, t);
        assert_eq!(f.read(FASTAT, t), CMDLK);
        f.write_data8(0, 0x50, t);
        assert_eq!(f.read(FASTAT, t), 0);
        // Programming with a word count other than 1 or 4.
        f.write_data8(0, 0xe8, t);
        f.write_data8(0, 0x02, t);
        assert_ne!(f.read(FSTATR0, t) & ILGLERR, 0);
        f.write_data8(0, 0x50, t);
        // Writing the area outside P/E mode is an access violation.
        leave(&mut f);
        f.write_data8(0, 0xe8, t);
        assert_eq!(f.read(FASTAT, t), CMDLK | DFLAE);
    }

    #[test]
    fn without_firmware_in_fcu_ram_no_command_runs() {
        let mut f = Fcu::new();
        f.write16(DFLWE0, 0x1e0f, 0);
        f.write16(FENTRYR, 0xaa80, 0);
        f.data[0] = 0;
        f.write_data8(0, 0x20, 0);
        f.write_data8(0, 0xd0, 0);
        assert_eq!(f.data[0], 0);
        assert_eq!(f.read(FSTATR1, 0), FCUERR);
        // FRESET clears the error and drops P/E mode.
        f.write16(FRESETR, 0xcc01, 0);
        f.write16(FRESETR, 0xcc00, 0);
        assert_eq!((f.read(FSTATR1, 0), f.read(FENTRYR, 0)), (0, 0));
    }

    #[test]
    fn fentryr_needs_its_key_a_word_write_and_a_pass_through_zero() {
        let mut f = ready_fcu();
        assert_eq!(f.read(FENTRYR, 0), FENTRYD);
        // FPROTR takes its own key, and only while in a P/E mode.
        f.write16(FPROTR, 0x5501, T_PCKA);
        assert_eq!(f.read(FPROTR, 0), 1);
        // From a non-zero value any keyed write returns to 0000h first.
        f.write16(FENTRYR, 0xaa01, T_PCKA);
        assert_eq!((f.read(FENTRYR, 0), f.read(FPROTR, 0)), (0, 0));
        f.write16(FPROTR, 0x5501, T_PCKA);
        assert_eq!(f.read(FPROTR, 0), 0, "FPROTR outside P/E mode");
        f.write16(FENTRYR, 0xaa80, T_PCKA);
        assert_eq!(f.read(FENTRYR, 0), FENTRYD);
        f.write8(FENTRYR, 0x80, T_PCKA);
        assert_eq!(f.read(FENTRYR, 0), 0, "a byte write leaves P/E mode");
        f.write16(FENTRYR, 0x5580, T_PCKA);
        assert_eq!(f.read(FENTRYR, 0), 0, "wrong key");
        f.write16(FENTRYR, 0xaa81, T_PCKA);
        assert_ne!(f.read(FSTATR0, T_PCKA) & ILGLERR, 0, "two modes at once");
        f.write16(FENTRYR, 0xaa01, T_PCKA);
        assert_eq!(f.rom_pe, 1, "ROM P/E is counted, not modelled");
        // Reset keeps the data and nothing else.
        f.data[5] = 0x42;
        f.reset();
        assert_eq!((f.read(FENTRYR, 0), f.read(FAEINT, 0), f.data[5]), (0, 0x9b, 0x42));
    }
}

