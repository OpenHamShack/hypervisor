//! Read-only release/AIS handling. No firmware bytes or fixtures belong here.
use std::{collections::BTreeMap, fs, path::Path};

#[path = "clock.rs"]
pub mod clock;
pub struct Section {
    pub address: u32,
    pub data: Vec<u8>,
}
pub struct Image {
    #[allow(dead_code)]
    pub rom_functions: Vec<clock::RomFunction>,
    pub flash: Option<Vec<u8>>,
    pub configuration: Option<std::ops::Range<usize>>,
    pub entry: u32,
    pub sections: Vec<Section>,
    pub initial: BTreeMap<u32, u8>,
}
fn word(b: &[u8], p: usize) -> Result<u32, String> {
    Ok(u32::from_le_bytes(
        b.get(p..p.checked_add(4).ok_or("offset overflow")?)
            .ok_or("truncated word")?
            .try_into()
            .unwrap(),
    ))
}
fn take<'a>(b: &'a [u8], p: &mut usize, n: usize) -> Result<&'a [u8], String> {
    let end = p.checked_add(n).ok_or("offset overflow")?;
    let out = b.get(*p..end).ok_or("truncated payload")?;
    *p = end;
    Ok(out)
}
fn next(b: &[u8], p: &mut usize) -> Result<u32, String> {
    let v = word(b, *p)?;
    *p += 4;
    Ok(v)
}
pub fn decompress(b: &[u8], n: usize) -> Result<Vec<u8>, String> {
    if n > 32 * 1024 * 1024 {
        return Err("decompressed component too large".into());
    }
    let mut out = Vec::with_capacity(n);
    let mut ring = [0u8; 4096];
    let mut r = 0xfee;
    let mut p = 0;
    let mut flags = 0u16;
    while out.len() < n {
        flags >>= 1;
        if flags & 0x100 == 0 {
            flags = take(b, &mut p, 1)?[0] as u16 | 0xff00;
        }
        if flags & 1 != 0 {
            let v = take(b, &mut p, 1)?[0];
            out.push(v);
            ring[r] = v;
            r = (r + 1) & 4095;
        } else {
            let pair = take(b, &mut p, 2)?;
            let off = pair[0] as usize | ((pair[1] as usize & 0xf0) << 4);
            let count = (pair[1] & 15) as usize + 3;
            if out.len() + count > n {
                return Err("LZSS token exceeds declared length".into());
            }
            for k in 0..count {
                let v = ring[(off + k) & 4095];
                out.push(v);
                ring[r] = v;
                r = (r + 1) & 4095;
            }
        }
    }
    if p != b.len() {
        return Err("trailing compressed bytes".into());
    }
    Ok(out)
}
/// Generation-1 release fields are documented in ref/firmware.md and the
/// repository's own IC-7300 codec. Components are raw LZSS, without a prefix.
/// Digests are skipped here, not authenticated; verify the release separately.
#[allow(dead_code)]
pub fn release_program(b: &[u8]) -> Result<Vec<u8>, String> {
    if b.get(..4) != Some(b"3wfU") || b.len() < 44 {
        return Err("not a generation-1 release".into());
    }
    let mut off = 44usize;
    for field in [0x10, 0x14, 0x1c, 0x24] {
        let n = word(b, field)? as usize;
        let body = take(b, &mut off, n)?;
        take(b, &mut off, 16)?;
        if field == 0x14 {
            return decompress(body, word(b, 0x18)? as usize);
        }
    }
    Err("missing DSP program".into())
}
/// IC902 layout from our ref/firmware.md: decompressed components, including
/// their version tags, at the documented flash offsets. Gaps stay erased.
/// Nothing extracted is written to disk. No bitstream or ADPCM interpretation.
pub fn release_flash(b: &[u8]) -> Result<Vec<u8>, String> {
    if b.get(..4) != Some(b"3wfU") || b.len() < 44 {
        return Err("not a generation-1 release".into());
    }
    let mut flash = vec![0xff; c674x::spi::FLASH_BYTES];
    let mut off = 44;
    take(b, &mut off, word(b, 0x10)? as usize)?;
    take(b, &mut off, 16)?;
    let mut components = Vec::new();
    for (field, start, end) in [
        (0x14, 0, 0x50000),
        (0x1c, 0x50000, 0x100000),
        (0x24, 0x100000, c674x::spi::FLASH_BYTES),
    ] {
        let n = word(b, field + 4)? as usize;
        if n > end - start {
            return Err("component overlaps IC902 partition".into());
        }
        let body = take(b, &mut off, word(b, field)? as usize)?;
        take(b, &mut off, 16)?;
        components.push((start, decompress(body, n)?));
    }
    if take(b, &mut off, 2)? != [0x37, 0x65] || off != b.len() {
        return Err("invalid release trailer/extent".into());
    }
    for (start, component) in components {
        flash[start..start + component.len()].copy_from_slice(&component);
    }
    Ok(flash)
}
pub fn ais(b: &[u8]) -> Result<Image, String> {
    if word(b, 0)? != 0x41504954 {
        return Err("not a TI AIS script".into());
    }
    let mut p = 4;
    let mut sections: Vec<Section> = Vec::new();
    let mut rom_functions = Vec::new();
    loop {
        match next(b, &mut p)? {
            0x58535963 => {} // Sequential Read Enable (SPRABB1C section 4.8)
            0x5853590d => {
                let f = next(b, &mut p)?;
                let bytes = take(b, &mut p, (f >> 16) as usize * 4)?;
                rom_functions.push(clock::RomFunction {
                    index: f as u16,
                    args: bytes
                        .chunks_exact(4)
                        .map(|b| u32::from_le_bytes(b.try_into().unwrap()))
                        .collect(),
                });
            }
            0x58535901 => {
                let address = canonical(next(b, &mut p)?);
                let n = next(b, &mut p)? as usize;
                let end = address
                    .checked_add(u32::try_from(n).map_err(|_| "section size overflow")?)
                    .ok_or("address overflow")?;
                if sections
                    .iter()
                    .any(|s| address < s.address + s.data.len() as u32 && s.address < end)
                {
                    return Err("overlapping AIS sections".into());
                }
                let data = take(b, &mut p, n)?.to_vec();
                take(b, &mut p, (4 - n % 4) % 4)?;
                sections.push(Section { address, data });
            }
            0x58535906 => {
                let entry = next(b, &mut p)?;
                let image = Image {
                    rom_functions,
                    flash: None,
                    configuration: None,
                    entry,
                    sections,
                    initial: BTreeMap::new(),
                };
                if image.byte(entry).is_none() {
                    return Err("entry is not loaded".into());
                }
                return Ok(image);
            }
            cmd => return Err(format!("unsupported AIS command {cmd:#x}")),
        }
    }
}
pub fn canonical(a: u32) -> u32 {
    if (0x00800000..0x00840000).contains(&a) {
        a + 0x11000000
    } else {
        a
    }
}
impl Image {
    pub fn read(path: &Path) -> Result<Self, String> {
        let b = fs::read(path).map_err(|e| e.to_string())?;
        if b.starts_with(b"3wfU") {
            Self::release(&b)
        } else {
            ais(&b)
        }
    }
    pub fn release(b: &[u8]) -> Result<Self, String> {
        let flash = release_flash(b)?;
        let mut image = ais(&flash)?;
        // The component has a leading decimal version tag; determine its
        // extent from the input, never embed a release's tag/length values.
        let start = 0x100000;
        let end = start + word(b, 0x28)? as usize;
        let tag = flash[start..end]
            .iter()
            .take_while(|b| b.is_ascii_digit())
            .count();
        if tag == 0 || start + tag == end {
            return Err("invalid FPGA version prefix".into());
        }
        image.configuration = Some(start + tag..end);
        image.flash = Some(flash);
        Ok(image)
    }
    /// Recognize complete COFF .cinit sections by their documented record
    /// grammar. This is a static initial-memory view, not simulated writes.
    pub fn coff_initializers(&mut self) -> Result<usize, String> {
        let mut count = 0;
        for s in &self.sections {
            let mut p = 0;
            let mut records = Vec::new();
            let mut valid = true;
            while p + 4 <= s.data.len() {
                let n = word(&s.data, p)? as usize;
                if n == 0 {
                    p += 4;
                    break;
                }
                if p + 8 > s.data.len() || n > s.data.len() - p - 8 {
                    valid = false;
                    break;
                }
                let a = canonical(word(&s.data, p + 4)?);
                if !(0x11800000..0x11840000).contains(&a) || n > 0x11840000 - a as usize {
                    valid = false;
                    break;
                }
                records.push((a, &s.data[p + 8..p + 8 + n]));
                p = (p + 8 + n + 7) & !7;
            }
            if valid && p == s.data.len() && records.len() >= 2 {
                for (a, b) in records {
                    count += 1;
                    for (n, v) in b.iter().enumerate() {
                        self.initial.insert(a + n as u32, *v);
                    }
                }
            }
        }
        Ok(count)
    }
    pub fn initial_word(&self, a: u32) -> Option<u32> {
        let mut bytes = [0; 4];
        for (n, b) in bytes.iter_mut().enumerate() {
            let p = canonical(a.checked_add(n as u32)?);
            *b = self.initial.get(&p).copied().or_else(|| self.byte(p))?;
        }
        Some(u32::from_le_bytes(bytes))
    }
    pub fn byte(&self, address: u32) -> Option<u8> {
        let address = canonical(address);
        self.sections.iter().find_map(|s| {
            s.data
                .get(address.checked_sub(s.address)? as usize)
                .copied()
        })
    }
    pub fn fetch(&self, address: u32) -> Result<c674x::FetchPacket, c674x::DecodeError> {
        let mut b = [0; 32];
        for (n, v) in b.iter_mut().enumerate() {
            *v = self
                .byte((address & !31).wrapping_add(n as u32))
                .ok_or(c674x::DecodeError::Truncated { needed: 32 })?;
        }
        c674x::FetchPacket::from_le_bytes(address & !31, &b)
    }
    pub fn packet(&self, address: u32) -> Result<Vec<c674x::Slot>, c674x::DecodeError> {
        let mut out = Vec::new();
        let mut next = address;
        let mut header = false;
        for n in 0..8 {
            let slot = self.fetch(next)?.at(next)?;
            header |= slot.header.is_some();
            if n == 7 && header {
                return Err(c674x::DecodeError::TooManyParallel);
            }
            out.push(slot);
            next = slot.next_address;
            if !slot.parallel {
                return Ok(out);
            }
        }
        Err(c674x::DecodeError::TooManyParallel)
    }
}
