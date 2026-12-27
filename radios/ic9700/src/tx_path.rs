//! Host evidence only: requested values observed BEFORE refusal, never readback
//! or output state. Not serialized in guest snapshots. The standalone hv owns
//! all calls on its VM core; no reference to this state crosses a callback.
use core::fmt::{self, Write};

// transmit-sequence/x-mailbox: common TX words and mixed route words.
// Reserved/never-written words remain null, not fabricated zeroes.
pub const CS1: &[u32] = &[
    0x400, 0x404, 0x488, 0x500, 0x504, 0x588,
    0x600, 0x604, 0x610, 0x614, 0x618, 0x620, 0x640, 0x644, 0x648,
    0x680, 0x684, 0x688, 0x68c, 0x690, 0x694, 0x698, 0x69c, 0x6a0,
    0x6c0, 0x6c4, 0x6c8, 0x6cc, 0x6d0, 0x6d4, 0x6d8, 0x6dc, 0x6e0,
    0x700, 0x704, 0x738,
];
pub const DMA: &[u32] = &[0, 4, 8, 0xc, 0x10, 0x14, 0x2c, 0x30, 0x38, 0x3c];
pub const SSIF: &[u32] = &[0, 0x10, 0x24]; // CR, FCR, TDM; no data/FIFO reads

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Levels {
    pub words: u64,
    pub samples: u64,
    pub nonzero: u64,
    pub peak: u32,
    pub sum_squares: u128,
}
impl Levels {
    pub fn add(&mut self, slot: u32, slots: u32, words: &[u32]) {
        self.words += words.len() as u64;
        if slots == 0 { return; }
        for (i, word) in words.iter().enumerate() {
            // Left PCM24 slot on each 96-kHz frame. The 48-kHz logical
            // samples repeat in alternate frames; count both, explicitly.
            if (slot as usize + i) % slots as usize != 0 { continue; }
            let value = (*word as i32) >> 8;
            let magnitude = value.unsigned_abs();
            self.samples += 1;
            self.nonzero += (value != 0) as u64;
            self.peak = self.peak.max(magnitude);
            self.sum_squares += (magnitude as u128) * (magnitude as u128);
        }
    }
}

#[derive(Clone)]
pub struct Observer {
    pub cs1: [Option<u32>; CS1.len()],
    pub cpld: [Option<u32>; 2],
    // CS2 +0xe ("Ce", notes/ic9700-reference/cs2-cpld.md): bits 0:2 are the
    // legal DSP boot-source select (idle/MSTB/PASTB/DSTB); bits 3:7 have no
    // documented role here and a correct read-modify-write should leave
    // them exactly as they were. `ce_bits37_stable` starts true and goes
    // false the moment a later write's bits 3:7 differ from the previous
    // observed write's - the OHS FM TX image's own scan says they don't.
    pub ce: Option<u32>,
    pub ce_bits37_stable: bool,
    pub select: [Option<u32>; 2],
    pub dac: [Option<u32>; 3], // encoded words, channels 6,7,8
    pub sub: [Option<u32>; 19],
    pub dsp_mode: [Option<u32>; 6], // op01 operating cache (not SYS +620)
    pub dsp_opcodes: [u64; 256],
    pub ssif: [Option<u32>; SSIF.len()],
    pub dma: [Option<u32>; DMA.len()],
    pub dmars: Option<u32>,
    pub levels: Levels,
    pub commits: u64,
    pub last_commit_ns: u64,
    pub malformed: u64,
}
impl Default for Observer { fn default() -> Self { Self::new() } }
impl Observer {
    pub const fn new() -> Self {
        Self { cs1: [None; CS1.len()], cpld: [None; 2], ce: None, ce_bits37_stable: true,
            select: [None; 2],
            dac: [None; 3], sub: [None; 19], dsp_mode: [None; 6], dsp_opcodes: [0; 256],
            ssif: [None; SSIF.len()], dma: [None; DMA.len()], dmars: None,
            levels: Levels { words: 0, samples: 0, nonzero: 0, peak: 0, sum_squares: 0 },
            commits: 0, last_commit_ns: 0, malformed: 0 }
    }
    pub fn store(&mut self, addr: u32, size: u8, value: u32, ns: u64) {
        let off = addr.wrapping_sub(0x0400_0000);
        if let Some(i) = CS1.iter().position(|&o| off & !3 == o) {
            merge(&mut self.cs1[i], addr, size, value, &mut self.malformed);
        }
        if off == 0x73c && size == 4 {
            self.commits += 1;
            self.last_commit_ns = ns;
        }
        for (i, address) in [0x0800_0000, 0x0800_0002].into_iter().enumerate() {
            if addr == address {
                if size == 1 { self.cpld[i] = Some(value & 255); }
                else { self.malformed += 1; }
            }
        }
        if addr == 0x0800_000e {
            if size == 1 {
                let byte = value & 255;
                if let Some(previous) = self.ce {
                    if (previous ^ byte) & 0xf8 != 0 { self.ce_bits37_stable = false; }
                }
                self.ce = Some(byte);
            } else { self.malformed += 1; }
        }
        if let Some(i) = SSIF.iter().position(|&o| addr & !3 == 0xe820_b000 + o) {
            merge(&mut self.ssif[i], addr, size, value, &mut self.malformed);
        }
        if let Some(i) = DMA.iter().position(|&o| addr & !3 == 0xe820_0100 + o) {
            merge(&mut self.dma[i], addr, size, value, &mut self.malformed);
        }
        // DMARS2 low half is ch4; ch5 shares the upper half.
        if addr == 0xfcfe_1008 && matches!(size, 2 | 4) { self.dmars = Some(value & 0xffff); }
    }
    pub fn wire(&mut self, kind: &str, p: &[u8]) {
        match kind {
            "serial" => {
                if p.len() != 7 || p[2] != 0 { self.malformed += 1; return; }
                let v = u32::from_le_bytes(p[3..7].try_into().unwrap());
                match (p[0], p[1]) {
                    (1, 16) => self.select[0] = Some(v & 0xffff),
                    (2, 8) => self.select[1] = Some(v & 255),
                    (4, 12) => {
                        let channel = ((v >> 8) as u8).reverse_bits() >> 4;
                        if (7..=9).contains(&channel) { self.dac[channel as usize - 7] = Some(v & 0xfff); }
                    }
                    _ => {},
                }
            }
            "sub" if p.starts_with(&[0xfb, 1]) => self.sub.fill(Some(0)),
            "sub" if p.first() == Some(&0xfc) => {
                if p.len() < 3 || p[1] as usize + p.len() - 2 > self.sub.len() {
                    self.malformed += 1; return;
                }
                for (i, b) in p[2..].iter().enumerate() { self.sub[p[1] as usize + i] = Some(*b as u32); }
            }
            "dsp" => {
                // DvDsp validates/removes the FF wire terminator before
                // emitting this event. The opcode and payload remain.
                if p.is_empty() { self.malformed += 1; return; }
                self.dsp_opcodes[p[0] as usize] += 1;
                if p[0] == 0 && p.len() == 1 { self.dsp_mode.fill(Some(0)); }
                if p[0] == 1 && matches!(p.len(), 6 | 7) {
                    for (out, b) in self.dsp_mode.iter_mut().zip(&p[1..]) { *out = Some(*b as u32); }
                }
            }
            _ => {},
        }
    }
    pub fn json(&self, out: &mut impl Write, phase: &str, ns: u64) -> fmt::Result {
        write!(out, "{{\"phase\":\"{phase}\",\"ns\":{ns},\"semantics\":\"attempted-before-refusal\",\"state\":{{\"cs1\":{{")?;
        for (i, (&off, value)) in CS1.iter().zip(self.cs1.iter()).enumerate() {
            if i != 0 { out.write_char(',')?; }
            write!(out, "\"{off:03x}\":")?; number(out, *value)?;
        }
        out.write_str("},\"select\":")?; array(out, &self.select)?;
        out.write_str(",\"dac678_words\":")?; array(out, &self.dac)?;
        out.write_str(",\"cpld_c0_c2\":")?; array(out, &self.cpld)?;
        out.write_str(",\"cpld_0e\":")?; number(out, self.ce)?;
        write!(out, ",\"cpld_0e_bits37_stable\":{}", self.ce_bits37_stable)?;
        out.write_str(",\"sub_control\":")?; array(out, &self.sub)?;
        out.write_str(",\"dsp_operating\":")?; array(out, &self.dsp_mode)?;
        out.write_str(",\"ssif0\":")?; array(out, &self.ssif)?;
        out.write_str(",\"dma4\":")?; array(out, &self.dma)?;
        out.write_str(",\"dmars4\":")?; number(out, self.dmars)?;
        out.write_str(",\"mic_umods\":")?; number(out, self.select[0].map(|v| (v >> 8) & 1))?;
        write!(out, "}},\"evidence\":{{\"commits\":{},\"last_commit_ns\":{},\"malformed\":{},\"dsp_opcodes\":{{", self.commits, self.last_commit_ns, self.malformed)?;
        let mut comma = false;
        for (opcode, count) in self.dsp_opcodes.iter().enumerate().filter(|(_, n)| **n != 0) {
            if comma { out.write_char(',')?; } comma = true;
            write!(out, "\"{opcode:02x}\":{count}")?;
        }
        let l = self.levels;
        write!(out, "}},\"dr_mod\":{{\"words\":{},\"samples\":{},\"nonzero\":{},\"peak_pcm24\":{},\"sum_squares\":{},\"sample_rate\":96000}},\"dr_amod\":null}}}}",
            l.words, l.samples, l.nonzero, l.peak, l.sum_squares)
    }
}
fn merge(out: &mut Option<u32>, addr: u32, size: u8, value: u32, bad: &mut u64) {
    let shift = (addr & 3) * 8;
    if !matches!(size, 1 | 2 | 4) || (addr & 3) + size as u32 > 4 { *bad += 1; return; }
    let mask = u32::MAX >> ((4 - size as u32) * 8);
    if size == 4 { *out = Some(value); }
    else if let Some(old) = *out { *out = Some((old & !(mask << shift)) | ((value & mask) << shift)); }
    // Partial store without the rest of a word cannot establish its value.
}
fn number(out: &mut impl Write, value: Option<u32>) -> fmt::Result {
    match value { Some(v) => write!(out, "{v}"), None => out.write_str("null") }
}
fn array(out: &mut impl Write, values: &[Option<u32>]) -> fmt::Result {
    out.write_char('[')?;
    for (i, value) in values.iter().enumerate() {
        if i != 0 { out.write_char(',')?; } number(out, *value)?;
    }
    out.write_char(']')
}

static mut OBSERVER: Observer = Observer::new();
// hv has one VM owner; the lock also makes the optional host-test hooks
// safe when independent peripheral tests execute on different threads.
static LOCK: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
fn with(f: impl FnOnce(&mut Observer)) {
    use core::sync::atomic::Ordering::{Acquire, Release, Relaxed};
    while LOCK.compare_exchange_weak(false, true, Acquire, Relaxed).is_err() { core::hint::spin_loop(); }
    struct Unlock;
    impl Drop for Unlock { fn drop(&mut self) { LOCK.store(false, Release); } }
    let _unlock = Unlock;
    unsafe { f(&mut *(&raw mut OBSERVER)); }
}
pub fn store(addr: u32, size: u8, value: u32, ns: u64) { with(|o| o.store(addr, size, value, ns)); }
pub fn wire(kind: &str, bytes: &[u8]) { with(|o| o.wire(kind, bytes)); }
pub fn samples(slot: u32, slots: u32, words: &[u32]) { with(|o| o.levels.add(slot, slots, words)); }
pub fn dump(out: &mut impl Write, phase: &str, ns: u64) -> fmt::Result {
    let mut result = Ok(());
    with(|o| { result = o.json(out, phase, ns); o.levels = Levels::default(); });
    result
}

// The OHS console already reserves RS for host controls. This one-slot
// mailbox asks hv to print evidence on its own UART, never on guest SCIF0.
// No request can set a guest register, key state or modulation sample.
static REQUEST: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub fn request(args: &[&str]) -> Result<(), parts::fpctl::Error> {
    use parts::fpctl::Error;
    let code = match args {
        ["info"] => 1, ["pre"] => 2, ["keyed"] => 3, ["restore"] => 4, ["probe"] => 5,
        ["wait", ms] => {
            let ms = ms.parse::<u32>().map_err(|_| Error::Usage)?;
            if !(1..=5000).contains(&ms) { return Err(Error::Usage); }
            0x10000 | ms
        }
        _ => return Err(Error::Usage),
    };
    REQUEST.compare_exchange(0, code, core::sync::atomic::Ordering::Release,
        core::sync::atomic::Ordering::Relaxed).map(|_| ()).map_err(|_| Error::Usage)
}
pub fn take_request() -> u32 { REQUEST.swap(0, core::sync::atomic::Ordering::Acquire) }

// Bounded JSON evidence download, using the same generation/chunk discipline
// as txcap. QEMU OHS reserves PL011 for RF, so hv logs are retained rather
// than printed there. Never multiplex JSON onto that RF wire.
struct Artifact { bytes: [u8; 4096], len: usize, generation: u64 }
static mut ARTIFACT: Artifact = Artifact { bytes: [0; 4096], len: 0, generation: 0 };
static WAITING: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
pub fn waiting(on: bool) { WAITING.store(on, core::sync::atomic::Ordering::Release); }
pub fn publish(bytes: &[u8]) {
    assert!(bytes.len() <= 4096);
    with(|_| unsafe {
        let a = &mut *(&raw mut ARTIFACT);
        a.bytes[..bytes.len()].copy_from_slice(bytes); a.len = bytes.len();
        a.generation = a.generation.saturating_add(1);
    });
}
pub fn control(args: &[&str], out: &mut parts::fpctl::Reply) -> Result<(), parts::fpctl::Error> {
    use parts::fpctl::Error;
    let offset = match args {
        ["status"] => None,
        ["read", offset] => Some(offset.parse::<usize>().map_err(|_| Error::Usage)?),
        _ => { request(args)?; let _ = write!(out, " txpath queued=1"); return Ok(()); }
    };
    let mut result = Ok(());
    with(|_| unsafe {
        let a = &*(&raw const ARTIFACT);
        if let Some(offset) = offset {
            if offset >= a.len { result = Err(Error::Usage); return; }
            let _ = write!(out, " offset={offset} data=");
            for b in &a.bytes[offset..(offset+128).min(a.len)] { let _ = write!(out, "{b:02x}"); }
        }
        let active = WAITING.load(core::sync::atomic::Ordering::Acquire)
            || REQUEST.load(core::sync::atomic::Ordering::Acquire) != 0;
        let _ = write!(out, " txpath=1 generation={} length={} active={} semantics=attempted-before-refusal",
            a.generation, a.len, active as u8);
    });
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reserved_host_commands_cannot_forward_keying_or_arbitrary_register_requests() {
        use parts::fpctl::Reply;
        let _ = take_request();
        for args in [&["key", "on"][..], &["write", "04000600", "1"], &["wait", "5001"]] {
            assert!(request(args).is_err());
            assert_eq!(take_request(), 0);
        }
        let mut control = crate::tx_capture::ConsoleControl::new();
        let mut capture = crate::tx_capture::Capture::new();
        let mut reply = Reply::new();
        for b in b"tx.key on\n" { assert_eq!(control.feed(*b, &mut capture, &mut reply), (true, false)); }
        assert_eq!(take_request(), 0);
        for b in b"\x1etxpath keyed\n" { let _ = control.feed(*b, &mut capture, &mut reply); }
        assert_eq!(take_request(), 3);
        assert!(reply.as_str().contains("txpath queued=1"));
    }
    #[cfg(feature = "tx-trace")]
    #[test]
    fn isolated_matrix_ingress_accepts_only_named_settings_and_read_only_data_query() {
        use crate::board::trace_body_allowed as allowed;
        assert!(allowed(&[0x1a, 6]));
        assert!(allowed(&[0x14, 0x0a, 1, 0x28]));
        for value in [0, 3, 5] { assert!(allowed(&[0x1a, 5, 1, 0x15, value])); }
        for bytes in [&[0x1a, 6, 1][..], &[0x1a, 5, 1, 0x15, 2], &[0x1c, 0, 2],
            &[0x14, 0x0a, 1, 0x29], &[0x1a, 5, 1, 0x16, 3]] { assert!(!allowed(bytes)); }
    }
    #[test]
    fn requested_words_survive_refusal_and_partial_writes_preserve_lanes() {
        let mut o = Observer::new();
        o.store(0x04000620, 4, 0x010c0003, 1);
        o.store(0x04000621, 1, 0x12, 2);
        assert_eq!(o.cs1[11], Some(0x010c1203));
        o.store(0x04000623, 2, 0, 3);
        assert_eq!(o.malformed, 1);
        o.wire("serial", &[4, 12, 0, 0x42, 1, 0, 0]); // channel7
        assert_eq!(o.dac[1], Some(0x142));
        o.wire("sub", &[0xfc, 5, 1, 1]);
        assert_eq!(&o.sub[5..7], &[Some(1), Some(1)]);
        o.wire("sub", &[0xfc, 5, 0, 0]);
        assert_eq!(&o.sub[5..7], &[Some(0), Some(0)]);
        o.store(0x0400073c, 4, 15, 99);
        assert_eq!((o.commits, o.last_commit_ns), (1, 99));
    }
    #[test]
    fn ce_select_byte_flags_when_bits_3_7_do_not_survive_a_later_write() {
        let mut o = Observer::new();
        o.store(0x0800000e, 2, 0x82, 1); // wrong width: never establishes state
        assert_eq!((o.ce, o.malformed), (None, 1));
        o.store(0x0800000e, 1, 0x82, 2); // select=2 (PASTB), bits 3:7 = 0x80
        assert_eq!((o.ce, o.ce_bits37_stable), (Some(0x82), true));
        o.store(0x0800000e, 1, 0x81, 3); // select changes to 1 (MSTB); 0x80 held
        assert!(o.ce_bits37_stable);
        o.store(0x0800000e, 1, 0x01, 4); // same select, but bits 3:7 now zeroed
        assert_eq!((o.ce, o.ce_bits37_stable), (Some(1), false));
    }
    #[test]
    fn levels_are_signed_pcm24_and_exclude_right_slot_without_retaining_content() {
        let mut l = Levels::default();
        l.add(0, 2, &[0x7fffff00, 0x7fffff00, 0x80000000, 0]);
        assert_eq!((l.words, l.samples, l.nonzero, l.peak), (4, 2, 2, 8388608));
        assert_eq!(l.sum_squares, 8388607u128.pow(2) + 8388608u128.pow(2));
    }
    #[test]
    fn invalid_transports_do_not_establish_state_and_dsp_records_keep_short_tail() {
        let mut o = Observer::new();
        o.wire("serial", &[1, 16, 1, 0, 0, 0, 0]);
        o.wire("sub", &[0xfc, 18, 1, 2]);
        assert_eq!(o.malformed, 2);
        assert_eq!(o.select, [None; 2]);
        o.wire("dsp", &[0]);
        o.wire("dsp", &[1, 2, 3, 4, 5, 6, 7]);
        o.wire("dsp", &[1, 8, 9, 10, 11, 12]);
        assert_eq!(o.dsp_mode, [Some(8), Some(9), Some(10), Some(11), Some(12), Some(7)]);
        let mut json = std::string::String::new();
        o.json(&mut json, "pre", 10).unwrap();
        assert!(json.contains("\"dr_amod\":null"));
    }
}
