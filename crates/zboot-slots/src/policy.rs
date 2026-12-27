//! Loader-to-hv boot-medium policy. Kept outside the existing handoff ABI.
use fatfs::crc::crc32;
pub const ADDRESS: usize = 0x70060;
pub const LEN: usize = 32;
pub const SD: u32 = 1;
pub const NETWORK: u32 = 2;
pub const USB: u32 = 4;
pub fn medium_name(medium: u32) -> &'static str {
    match medium { SD => "sd", NETWORK => "network", USB => "usb", _ => "unknown" }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    pub medium: u32,
    pub id: u64,
}
impl Policy {
    pub fn encode(self) -> [u8; LEN] {
        let mut b = [0; LEN];
        b[..8].copy_from_slice(b"IHVMODE2");
        b[8..12].copy_from_slice(&self.medium.to_le_bytes());
        b[16..24].copy_from_slice(&self.id.to_le_bytes());
        let crc = crc32(&b[..28]);
        b[28..].copy_from_slice(&crc.to_le_bytes());
        b
    }
    pub fn decode(b: &[u8; LEN]) -> Option<Self> {
        if &b[..8] != b"IHVMODE2"
            || b[12..16].iter().chain(&b[24..28]).any(|&v| v != 0)
            || crc32(&b[..28]) != u32::from_le_bytes(b[28..].try_into().ok()?)
        {
            return None;
        }
        Some(Self {
            medium: u32::from_le_bytes(b[8..12].try_into().ok()?),
            id: u64::from_le_bytes(b[16..24].try_into().ok()?),
        })
    }
}
pub fn current() -> Option<Policy> {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    {
        let mut b = [0; LEN];
        for (i, v) in b.iter_mut().enumerate() {
            *v = unsafe { ((ADDRESS + i) as *const u8).read_volatile() };
        }
        Policy::decode(&b)
    }
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    {
        None
    }
}
/// Bounded FDT token parser: only /chosen/bootloader/boot-mode is trusted.
/// Missing/malformed properties mean unknown medium, hence read-only SD.
pub fn boot_mode(fdt: &[u8]) -> Option<u32> {
    fn be(b: &[u8], at: usize) -> Option<u32> {
        Some(u32::from_be_bytes(b.get(at..at + 4)?.try_into().ok()?))
    }
    if be(fdt, 0)? != 0xd00dfeed {
        return None;
    }
    let total = be(fdt, 4)? as usize;
    if total > fdt.len() || total > 2 << 20 {
        return None;
    }
    let strings_at = be(fdt, 12)? as usize;
    let strings_len = be(fdt, 32)? as usize;
    let strings = fdt.get(strings_at..strings_at.checked_add(strings_len)?)?;
    let at = be(fdt, 8)? as usize;
    let size = be(fdt, 36)? as usize;
    let tokens = fdt.get(at..at.checked_add(size)?)?;
    let mut pos = 0;
    let mut depth: usize = 0;
    let mut chosen = None;
    let mut loader = None;
    while pos < tokens.len() {
        let token = be(tokens, pos)?;
        pos += 4;
        match token {
            1 => {
                let tail = tokens.get(pos..)?;
                let len = tail.iter().position(|&v| v == 0)?;
                let name = &tail[..len];
                depth += 1;
                if depth == 2 && name == b"chosen" {
                    chosen = Some(depth);
                }
                if depth == 3 && chosen == Some(2) && name == b"bootloader" {
                    loader = Some(depth);
                }
                pos = (pos + len + 1).checked_add(3)? & !3;
            }
            2 => {
                if loader == Some(depth) {
                    loader = None;
                }
                if chosen == Some(depth) {
                    chosen = None;
                }
                depth = depth.checked_sub(1)?;
            }
            3 => {
                let len = be(tokens, pos)? as usize;
                let off = be(tokens, pos + 4)? as usize;
                pos += 8;
                let name = strings.get(off..)?.split(|&v| v == 0).next()?;
                let data = tokens.get(pos..pos.checked_add(len)?)?;
                if loader == Some(depth) && name == b"boot-mode" && len == 4 {
                    return be(data, 0);
                }
                pos = pos.checked_add(len)?.checked_add(3)? & !3;
            }
            4 => {}
            9 => return None,
            _ => return None,
        }
    }
    None
}
