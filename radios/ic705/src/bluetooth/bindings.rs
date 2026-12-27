//! Stock E1.40 instruction locations, not a copy of its protocol constants.
//! Only ARM MOV/CMP-immediate operands are read. No guest code is changed.
use hv_core::mmio::GuestMem;

#[derive(Clone, Copy)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Bindings {
    pub tag: u8,
    pub ready: u8,
    pub init: u8,
    pub enable: u8,
    pub search: u8,
    pub stop: u8,
    pub search_end: u8,
    pub pairs: u8,
    pub link: u8,
    pub counts: u8,
    pub info: u8,
    pub name: u8,
    pub configure: u8,
    pub version: u8,
    pub data_mode: u8,
    pub profile_mask: u8,
}

impl Bindings {
    pub fn load(mem: &mut dyn GuestMem) -> Option<Self> {
        // Check the ARM instruction class as well as the operand. An unknown
        // firmware must not accidentally become a device with guessed commands.
        fn imm(mem: &mut dyn GuestMem, at: u32, class: u32) -> Option<u8> {
            let mut b = [0; 4];
            mem.read(at, &mut b).ok()?;
            let w = u32::from_le_bytes(b);
            if w & 0xffff_0f00 != class {
                return None;
            }
            Some(w as u8)
        }
        fn mov(mem: &mut dyn GuestMem, at: u32) -> Option<u8> {
            imm(mem, at, 0xe3a0_0000)
        }
        let b = Self {
            tag: mov(mem, 0x2001_6e28)?,
            ready: imm(mem, 0x2001_58a8, 0xe350_0000)?,
            init: mov(mem, 0x2001_6e1c)?,
            enable: mov(mem, 0x2001_6dd8)?,
            search: mov(mem, 0x2001_6d88)?,
            stop: mov(mem, 0x2001_6d44)?,
            search_end: mov(mem, 0x2001_6d88)?.checked_add(1)?,
            pairs: mov(mem, 0x2001_6a28)?,
            link: mov(mem, 0x2001_697c)?,
            counts: mov(mem, 0x2001_68f4)?,
            info: mov(mem, 0x2001_686c)?,
            name: mov(mem, 0x2001_67ec)?,
            configure: mov(mem, 0x2001_673c)?,
            version: mov(mem, 0x2001_6938)?,
            data_mode: mov(mem, 0x2001_6390)?,
            profile_mask: mov(mem, 0x2001_61c8)?,
        };
        // Reject aliases and framing bytes; no partial binding is installed.
        let ids = [
            b.ready,
            b.init,
            b.enable,
            b.search,
            b.stop,
            b.search_end,
            b.pairs,
            b.link,
            b.counts,
            b.info,
            b.name,
            b.configure,
            b.version,
            b.data_mode,
            b.profile_mask,
        ];
        for (i, &id) in ids.iter().enumerate() {
            if id >= 0xfa || ids[..i].contains(&id) {
                return None;
            }
        }
        (b.tag < 0xfa).then_some(b)
    }
}
