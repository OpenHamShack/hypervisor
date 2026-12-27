//! The identity registers, decoded as Mesa decodes them
//! (`src/broadcom/common/v3d_device_info.c`, MIT): the core's IDENT0 and
//! IDENT1 give the version, the VPM size and the QPU count; the hub's
//! IDENT3 the revision. The TMU and semaphore counts and the hub's core
//! count are the register header's fields (LICENSES/v3d42-hardware-
//! facts.txt).

/// IDENT0's low three bytes read "V3D" on the Zero (0x02443356 is 'V',
/// '3', 'D', 2), and Mesa takes the major version from the top byte, so a
/// 4.2 core should read 0x04443356. The magic is what the register scan
/// looks for: a register block that answers with its own name.
pub const MAGIC: u32 = 0x0044_3356;
pub const MAGIC_MASK: u32 = 0x00FF_FFFF;
/// The hub names itself differently: "VHUB", seen on the Pi 400 on 12
/// November at 0xFEC0_0008, the third word of its block (the two before
/// it read 0xf and 0x45). Mesa's HUB_IDENT1..3 follow it.
pub const HUB_MAGIC: u32 = 0x4255_4856;

pub fn is_core_magic(w: u32) -> bool {
    w & MAGIC_MASK == MAGIC
}
pub fn is_hub_magic(w: u32) -> bool {
    w == HUB_MAGIC
}

/// What a core's IDENT0/IDENT1 say.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Core {
    /// Major * 10 + minor: 42 for the Pi 4 family.
    pub version: u32,
    pub vpm_bytes: u32,
    pub slices: u32,
    pub qpus_per_slice: u32,
    pub tmus: u32,
    pub semaphores: u32,
}

impl Core {
    pub fn decode(ident0: u32, ident1: u32) -> Option<Core> {
        if ident0 & MAGIC_MASK != MAGIC {
            return None;
        }
        let major = (ident0 >> 24) & 0xFF;
        let minor = ident1 & 0xF;
        Some(Core {
            version: major * 10 + minor,
            vpm_bytes: ((ident1 >> 28) & 0xF) * 8192,
            slices: (ident1 >> 4) & 0xF,
            qpus_per_slice: (ident1 >> 8) & 0xF,
            tmus: (ident1 >> 12) & 0xF,
            semaphores: (ident1 >> 16) & 0xFF,
        })
    }

    pub fn qpus(&self) -> u32 {
        self.slices * self.qpus_per_slice
    }
}

/// What the hub's IDENT3 says.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hub {
    pub revision: u32,
    pub compat_revision: u32,
    /// From IDENT1 and IDENT2: cores, and whether an MMU is fitted.
    pub cores: u32,
    pub with_mmu: bool,
}

impl Hub {
    pub fn decode(ident1: u32, ident2: u32, ident3: u32) -> Hub {
        Hub { revision: (ident3 >> 8) & 0xFF, compat_revision: (ident3 >> 16) & 0xFF, cores: (ident1 >> 8) & 0xF, with_mmu: ident2 & (1 << 8) != 0 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_a_pi4_shaped_core() {
        // 'V3D' with major 4; minor 2, 2 slices of 4 QPUs, VPM 16 KB.
        // What the Pi 400 read: 0x81001422.
        let c = Core::decode(0x0444_3356, 0x8100_1422).unwrap();
        assert_eq!(c, Core { version: 42, vpm_bytes: 65536, slices: 2, qpus_per_slice: 4, tmus: 1, semaphores: 0 });
        assert_eq!(c.qpus(), 8);
    }

    #[test]
    fn the_zero_decodes_as_two_point_one_and_junk_as_nothing() {
        let c = Core::decode(0x0244_3356, 1 | (3 << 4) | (4 << 8) | (1 << 28)).unwrap();
        assert_eq!(c.version, 21);
        assert_eq!(c.qpus(), 12);
        assert!(Core::decode(0, 0).is_none());
        assert!(Core::decode(0xFFFF_FFFF, 0).is_none());
    }

    #[test]
    fn hub_revision_fields() {
        // The Pi 400's hub: IDENT1 0x000e1124, IDENT2 0x100, IDENT3 0xe00.
        assert_eq!(Hub::decode(0x000E_1124, 0x0000_0100, 0x0000_0E00), Hub { revision: 14, compat_revision: 0, cores: 1, with_mmu: true });
    }
}
