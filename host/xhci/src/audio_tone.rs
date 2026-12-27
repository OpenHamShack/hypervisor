//! Integer sine source at 48 kHz, peak 8191 (-12 dBFS), before USB conversion.
//! Independent of PcmSink, AF gain, squelch and the radio's ring.
pub struct Tone { hz: u32, phase: u32 }
impl Tone {
    pub const fn new() -> Self { Self { hz: 0, phase: 0 } }
    pub fn set(&mut self, hz: u32) -> Result<bool, &'static str> {
        if hz != 0 && !(20..=20_000).contains(&hz) { return Err("use tone 20..20000|off"); }
        let changed = self.hz != hz;
        if changed { self.hz = hz; self.phase = 0; }
        Ok(changed)
    }
    pub fn hz(&self) -> u32 { self.hz }
    pub fn sample(&mut self) -> i16 {
        let index = (self.phase >> 24) as usize;
        let fraction = ((self.phase >> 8) & 65535) as i32;
        let a = sine(index) as i32;
        let b = sine((index + 1) & 255) as i32;
        let value = a + (b - a) * fraction / 65536;
        self.phase = self.phase.wrapping_add(((self.hz as u64 * (1u64 << 32)) / 48_000) as u32);
        value as i16
    }
}
impl Default for Tone { fn default() -> Self { Self::new() } }
fn sine(index: usize) -> i16 {
    let quadrant = index / 64;
    let offset = index % 64;
    let value = QUARTER[if quadrant & 1 == 0 { offset } else { 64 - offset }];
    if quadrant >= 2 { -value } else { value }
}
const QUARTER: [i16; 65] = [
    0, 201, 402, 603, 803, 1003, 1202, 1400, 1598, 1795, 1990, 2185, 2378, 2569, 2759, 2948, 3135, 3319, 3502, 3683, 3861, 4037, 4211, 4382, 4551, 4716, 4879, 5039, 5196, 5350, 5501, 5648, 5792, 5932, 6069, 6202, 6332, 6457, 6579, 6697, 6811, 6920, 7026, 7127, 7224, 7316, 7405, 7488, 7567, 7642, 7712, 7778, 7838, 7894, 7946, 7992, 8034, 8070, 8102, 8129, 8152, 8169, 8181, 8189, 8191
];
