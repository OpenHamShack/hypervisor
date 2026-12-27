//! CS1 scope SRAM and the two sequence nibbles used by 9700E150.
//! See notes/ic9700.md, "Scope and meter from the SDR chain".
pub const BINS: usize = 475;
pub const DMA_BYTES: usize = 476;

/// The control word (+0x800/+0xc00), as far as E1.50's use and a real
/// IC-9700 settle it (notes/ic9700-silicon.md, "The scope"):
/// - E1.50 writes 0x2 while its scope is not shown and, bringing it up,
///   0x26 then 0x20 (under hv's scope-trace: bit 2 a restart pulse,
///   bits 5-6 averaging 1). So bit 1 is "scope off" and bit 0, which it
///   never set, is not "enable" (inferred: the UI's HOLD).
/// - On the radio, control 0x28 gave rows with levels at about 8.3 a
///   second and control 1 all-zero rows at about 29 a second: rows flow
///   with bit 1 clear, bit 0 blanks them, and speed 0 and 1 (bits 3-4)
///   are those two cadences. Speeds 2 and 3 are unmeasured (assumed 4
///   and 2 rows a second). Until 2 December hv took bit 0 as enable and
///   assumed 25/15/10/5 rows a second, so stock E1.50's scope (0x20)
///   drew nothing here.
pub const CONTROL_HOLD: u32 = 1 << 0;
pub const CONTROL_OFF: u32 = 1 << 1;
pub const CONTROL_RESTART: u32 = 1 << 2;
/// Rows a second for speed 0..3 (see above: 0 and 1 measured).
pub const ROWS_PER_SECOND: [u32; 4] = [29, 8, 4, 2];

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Scope {
    pub regs: [u32; 4],
    pub(crate) display_bias_hz: i32,
    data: [u8; DMA_BYTES],
    ready: bool,
    pub rows: u64,
    pub cpu_bytes: u64,
    pub dma_bytes: u64,
}
impl Scope {
    pub fn new() -> Self {
        Self {
            // The reset value is unknown; off, as E1.50 leaves it.
            regs: [CONTROL_OFF, 0, 0, 0],
            display_bias_hz: 0,
            data: [0; DMA_BYTES],
            ready: false,
            rows: 0,
            cpu_bytes: 0,
            dma_bytes: 0,
        }
    }
    /// Rows are acquired (bit 1, "off", clear).
    pub fn enabled(&self) -> bool {
        self.regs[0] & CONTROL_OFF == 0
    }
    /// Rows are published all zero (bit 0).
    pub fn held(&self) -> bool {
        self.regs[0] & CONTROL_HOLD != 0
    }
    /// The row cadence the speed field (bits 3-4) selects.
    pub fn rows_per_second(&self) -> u32 {
        ROWS_PER_SECOND[((self.regs[0] >> 3) & 3) as usize]
    }
    /// Normal receive selection composed by stock 9700E150 at 2010367c.
    /// Other selectors are special acquisition paths; do not alias them.
    pub fn receiver(&self) -> Option<u8> {
        match self.regs[0] >> 30 { 0 => Some(0), 1 => Some(1), _ => None }
    }
    pub fn centre_hz(&self) -> i64 {
        self.regs[1] as i64
    }
    /// The acquisition centre includes the SSB/passband correction. The
    /// CPU labels the completed magnitudes on this separate display axis.
    pub fn display_centre_hz(&self) -> i64 {
        self.centre_hz() - i64::from(self.display_bias_hz)
    }
    /// Firmware writes twice the selected +/- span divided by 100.
    pub fn span_hz(&self) -> u32 {
        self.regs[2].saturating_mul(100).max(1)
    }
    pub fn write(&mut self, reg: usize, value: u32) {
        if self.regs[reg] != value || reg == 0 && value & CONTROL_RESTART != 0 {
            self.ready = false;
        }
        self.regs[reg] = value;
    }
    pub(crate) fn set_display_bias(&mut self, bias: i32) {
        if self.display_bias_hz != bias { self.ready = false; }
        self.display_bias_hz = bias;
    }
    pub fn status(&self) -> u32 {
        // Silicon echoes the command in its original order. E1.50 puts
        // its packed state byte's high nibble in command bits 3:0 and its
        // low nibble in 11:8; the reader compares that same arrangement.
        // Pending acquisition keeps the row tag unequal until publication.
        // An idle/off unit has no acquisition pending (command 0 reads 0).
        self.regs[3] ^ if self.enabled() && !self.ready { 1 } else { 0 }
    }
    pub fn publish(&mut self, row: &[u8; BINS]) {
        // A ready row belongs to the reader until it advances its tags.
        if self.enabled() && !self.ready {
            self.data[..BINS].copy_from_slice(row);
            self.data[BINS] = 0;
            self.rows += 1;
            self.ready = true;
        }
    }
    pub fn off(&mut self) {
        self.data.fill(0);
        self.ready = false;
    }
    pub fn read_bytes(&mut self, off: usize, out: &mut [u8], dma: bool) -> bool {
        let Some(data) = self.data.get(off..off.saturating_add(out.len())) else {
            return false;
        };
        out.copy_from_slice(data);
        if dma {
            self.dma_bytes += out.len() as u64;
        } else {
            self.cpu_bytes += out.len() as u64;
        }
        true
    }
}
