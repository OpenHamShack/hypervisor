//! The BCM2711's RNG200, for secret randomness: the Wi-Fi host
//! supplicant's nonces (host/cyw43 hostsup.rs) are derived from a seed
//! taken here.
//!
//! The sibling kernel's kernel/src/hwrng.rs `rng200` (same owner), proven on this
//! board; its sources are FreeBSD's BSD-2-Clause bcm2835_rng.c, which
//! drives this block as its "bcm2838" configuration (enable is CTRL bit 0,
//! the FIFO's word count the low byte at 0x24, the words at 0x20), and the
//! address the Pi 400's device tree gives (`rng@7e104000`). The health
//! checks are its own: a word of 0 or all-ones, or one equal to any of the
//! last sixteen, latches a fault and disables the block, and the first 256
//! words after every enable are read, checked and thrown away, so nothing
//! the FIFO held from before (the firmware's, or a previous image's) is
//! ever used.

pub const CTRL: usize = 0;
pub const DATA: usize = 0x20;
pub const COUNT: usize = 0x24;
const ENABLE: u32 = 1;
const COUNT_MASK: u32 = 0xff;
pub const WARMUP_WORDS: u32 = 256;

pub trait Registers {
    fn read(&mut self, offset: usize) -> u32;
    fn write(&mut self, offset: usize, value: u32);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    Stuck,
    Repeated,
    Timeout,
}

pub struct Rng200<R> {
    regs: R,
    previous: [u32; 16],
    count: usize,
    next: usize,
    warmup: u32,
    fault: Option<Fault>,
}

impl<R: Registers> Rng200<R> {
    pub const fn new(regs: R) -> Self {
        Self { regs, previous: [0; 16], count: 0, next: 0, warmup: WARMUP_WORDS, fault: None }
    }

    /// Stop then start the block, changing no bit of CTRL but the enable;
    /// the warm-up starts again.
    pub fn enable(&mut self) {
        let ctrl = self.regs.read(CTRL) & !ENABLE;
        self.regs.write(CTRL, ctrl);
        self.warmup = WARMUP_WORDS;
        if self.fault.is_none() {
            self.regs.write(CTRL, ctrl | ENABLE);
        }
    }

    fn fail(&mut self, fault: Fault) -> Fault {
        self.fault = Some(fault);
        let ctrl = self.regs.read(CTRL);
        self.regs.write(CTRL, ctrl & !ENABLE);
        fault
    }

    /// One word at most, read only when the FIFO holds one; None while
    /// empty or warming up.
    pub fn poll(&mut self) -> Result<Option<u32>, Fault> {
        if let Some(f) = self.fault {
            return Err(f);
        }
        if self.regs.read(COUNT) & COUNT_MASK == 0 {
            return Ok(None);
        }
        let word = self.regs.read(DATA);
        if word == 0 || word == u32::MAX {
            return Err(self.fail(Fault::Stuck));
        }
        if self.previous[..self.count].contains(&word) {
            return Err(self.fail(Fault::Repeated));
        }
        self.previous[self.next] = word;
        self.next = (self.next + 1) % self.previous.len();
        self.count = (self.count + 1).min(self.previous.len());
        if self.warmup > 0 {
            self.warmup -= 1;
            return Ok(None);
        }
        Ok(Some(word))
    }

    /// Fill `out` with words, giving up after `polls` empty reads.
    pub fn fill(&mut self, out: &mut [u8], mut polls: u32) -> Result<(), Fault> {
        for chunk in out.chunks_mut(4) {
            let w = loop {
                if let Some(w) = self.poll()? {
                    break w;
                }
                polls = polls.checked_sub(1).ok_or_else(|| self.fail(Fault::Timeout))?;
            };
            chunk.copy_from_slice(&w.to_le_bytes()[..chunk.len()]);
        }
        Ok(())
    }
}

/// The block itself, at EL2's identity map.
#[cfg(target_arch = "aarch64")]
pub struct Mmio;

#[cfg(target_arch = "aarch64")]
impl Registers for Mmio {
    fn read(&mut self, offset: usize) -> u32 {
        crate::rd(crate::PERIPH + 0x10_4000 + offset)
    }
    fn write(&mut self, offset: usize, value: u32) {
        crate::wr(crate::PERIPH + 0x10_4000 + offset, value)
    }
}

/// `out.len()` secret bytes from the hardware, or why not. Enables the
/// block (its warm-up included); at the RNG200's rate this takes a few
/// milliseconds.
#[cfg(target_arch = "aarch64")]
pub fn secure_fill(out: &mut [u8]) -> Result<(), Fault> {
    let mut r = Rng200::new(Mmio);
    r.enable();
    r.fill(out, 50_000_000)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A FIFO that always holds a word, from a counter-driven sequence
    /// unless `script` says otherwise.
    struct Fake {
        ctrl: u32,
        next: u32,
        script: Vec<u32>,
        empty: bool,
    }
    impl Registers for Fake {
        fn read(&mut self, o: usize) -> u32 {
            match o {
                CTRL => self.ctrl,
                COUNT => (!self.empty && self.ctrl & ENABLE != 0) as u32,
                DATA => {
                    if !self.script.is_empty() {
                        return self.script.remove(0);
                    }
                    self.next = self.next.wrapping_mul(2_654_435_761).wrapping_add(12_345);
                    self.next
                }
                _ => 0,
            }
        }
        fn write(&mut self, o: usize, v: u32) {
            if o == CTRL {
                self.ctrl = v;
            }
        }
    }

    fn fake() -> Fake {
        Fake { ctrl: 0xff00, next: 1, script: Vec::new(), empty: false }
    }

    #[test]
    fn nothing_is_credited_before_the_warmup_and_ctrl_keeps_its_other_bits() {
        let mut r = Rng200::new(fake());
        r.enable();
        assert_eq!(r.regs.ctrl, 0xff01);
        for _ in 0..WARMUP_WORDS {
            assert_eq!(r.poll(), Ok(None));
        }
        assert!(matches!(r.poll(), Ok(Some(_))));
    }

    #[test]
    fn a_stuck_word_latches_a_fault_and_disables_the_block() {
        let mut f = fake();
        f.script = vec![5, 0];
        let mut r = Rng200::new(f);
        r.enable();
        assert_eq!(r.poll(), Ok(None));
        assert_eq!(r.poll(), Err(Fault::Stuck));
        assert_eq!(r.regs.ctrl & ENABLE, 0);
        assert_eq!(r.poll(), Err(Fault::Stuck));
        let mut out = [0; 8];
        assert_eq!(r.fill(&mut out, 10), Err(Fault::Stuck));
    }

    #[test]
    fn a_repeat_within_sixteen_words_is_a_fault() {
        let mut f = fake();
        f.script = vec![7, 8, 9, 8];
        let mut r = Rng200::new(f);
        r.enable();
        for _ in 0..3 {
            assert_eq!(r.poll(), Ok(None));
        }
        assert_eq!(r.poll(), Err(Fault::Repeated));
    }

    #[test]
    fn fill_gives_up_on_an_empty_fifo() {
        let mut f = fake();
        f.empty = true;
        let mut r = Rng200::new(f);
        r.enable();
        let mut out = [0; 4];
        assert_eq!(r.fill(&mut out, 100), Err(Fault::Timeout));
    }

    #[test]
    fn fill_fills_after_the_warmup() {
        let mut r = Rng200::new(fake());
        r.enable();
        let mut out = [0u8; 32];
        r.fill(&mut out, 1000).unwrap();
        assert!(out.iter().any(|&b| b != 0));
    }
}
