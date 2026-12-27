//! Bounded first-access diagnostics for accepted but incomplete registers.
//! Counts are optional; runtime diagnostics never include private payloads.

#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Count {
    pub reads: u32,
    pub writes: u32,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Accesses<const N: usize> { #[cfg(feature = "fpga-trace")] pub first: [[First; 2]; N],
    // One byte per register, with a separate bit for each bus direction.
    seen: [u8; N],
    pub first_stub: bool,
    #[cfg(feature = "fpga-trace")]
    pub counts: [Count; N],
}

impl<const N: usize> Accesses<N> {
    pub const fn new() -> Self {
        Self {
            seen: [0; N], #[cfg(feature = "fpga-trace")] first: [[First::EMPTY; 2]; N],
            first_stub: false,
            #[cfg(feature = "fpga-trace")]
            counts: [Count { reads: 0, writes: 0 }; N],
        }
    }

    pub fn record(&mut self, index: usize, write: bool, stub: bool) {
        self.first_stub = false;
        let Some(seen) = self.seen.get_mut(index) else { return; };
        #[cfg(feature = "fpga-trace")]
        {
            let c = &mut self.counts[index];
            let counter = if write { &mut c.writes } else { &mut c.reads };
            *counter = counter.saturating_add(1);
        }
        let bit = if write { 2 } else { 1 };
        if stub && *seen & bit == 0 {
            self.first_stub = true;
            *seen |= bit;
        }
    }
}

impl<const N: usize> Default for Accesses<N> {
    fn default() -> Self { Self::new() }
}

/// Host-only metadata. Width zero means no CPU context has been observed.
#[cfg(feature = "fpga-trace")]
#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct First {
    pub pc: u32,
    pub width: u8,
    pub phase: u8,
    pub incomplete: bool,
}
#[cfg(feature = "fpga-trace")]
impl First {
    const EMPTY: Self = Self { pc: 0, width: 0, phase: 0, incomplete: false };
}
#[cfg(feature = "fpga-trace")]
impl<const N: usize> Accesses<N> {
    /// Called by the CPU bus adapter immediately after record(). Never takes
    /// a register value; DMA and host-internal accesses have no guest PC.
    pub fn context(&mut self, index: usize, write: bool, pc: u32, width: u8, phase: u8) {
        let Some(pair) = self.first.get_mut(index) else { return; };
        let first = &mut pair[write as usize];
        if first.width == 0 {
            *first = First { pc, width, phase, incomplete: self.seen[index] & (1 << write as u8) != 0 };
        }
    }
}
