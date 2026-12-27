//! External receive-safe serial wires. Physical endpoints: IC-9700 service
//! manual MAIN sheet 10-9; E1.50 SCIF5 setup 0x200309c0. See serial notes.
use rza1::fifo::Fifo;
pub const BYTES: usize = 4096;
pub const DATA_FUNCTION: u32 = 0x2048_1250;
pub const DATA_CIV: u8 = 4;

#[derive(Clone, Copy)]
pub enum Port { Remote, Data }
impl Port {
    pub const fn index(self) -> usize { match self { Self::Remote => 0, Self::Data => 1 } }
    pub const fn scif(self) -> usize { match self { Self::Remote => 2, Self::Data => 5 } }
    pub const ALL: [Self; 2] = [Self::Remote, Self::Data];
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Wire {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    guard: tx_guard::CivStream,
    pub(crate) input: Fifo<BYTES>,
    pub(crate) output: Fifo<BYTES>,
    pub from_cpu: u64,
    pub to_cpu: u64,
}
impl Wire {
    pub const fn new() -> Self { Self { guard: tx_guard::CivStream::new(), input: Fifo::new(), output: Fifo::new(), from_cpu: 0, to_cpu: 0 } }
    pub fn room(&self) -> usize { BYTES - self.input.len() }
    pub fn feed(&mut self, data: &[u8]) -> usize {
        self.guard.feed(data, 0xa2, self.room(), |frame| {
            for &b in frame { assert!(self.input.push(b)); }
        })
    }
    pub(crate) fn clear_input(&mut self) {
        self.guard = tx_guard::CivStream::new(); self.input.clear();
    }
    pub fn session(&mut self) {
        self.guard = tx_guard::CivStream::new();
        self.input.clear(); self.output.clear();
    }
    pub fn take(&mut self) -> Option<u8> { self.output.pop() }
}
