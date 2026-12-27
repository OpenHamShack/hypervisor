//! Release-specific observation addresses, never guest patches.
//!
//! E1.41 moves the bring-up call sites by 0x28 and SUB transport by 0x40.
//! The status mirror and version-string RAM allocations stay fixed. See
//! notes/ic705-v141.md for the instruction-level comparison and its limits.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Release {
    E140,
    E141,
}

impl Release {
    /// Build identifiers are metadata, not an authentication check. Unknown
    /// images get no probes: observing an old address could invent success.
    pub fn identify(image: &[u8]) -> Option<Self> {
        // Both releases put the build identifier at main + 0x4e.
        let has = |tag: &[u8]| image.get(0x4e..0x4e + tag.len()) == Some(tag);
        match (has(b"AVSX4075 V4.52-E00"), has(b"AVSX4075 V4.61-E00")) {
            (true, false) => Some(Self::E140),
            (false, true) => Some(Self::E141),
            _ => None,
        }
    }

    pub fn probes(self) -> &'static [(u32, &'static str)] {
        match self {
            Self::E140 => crate::PROBES,
            Self::E141 => PROBES_E141,
        }
    }

    /// Select diagnostics from the currently installed observation sites.
    pub fn from_first_probe(addr: u32) -> Option<Self> {
        [Self::E140, Self::E141].into_iter().find(|r| r.probes()[0].0 == addr)
    }

    pub fn report_memory(self) -> &'static [(u32, u32, &'static str)] {
        match self {
            Self::E140 => crate::REPORT_MEMORY,
            Self::E141 => &[
                (0x2049_9553, 54, "sub CPU status mirror"),
                (0x203e_1b30, 64, "version strings (S2)"),
                (0x2038_0afe, 1, "WLAN manager busy byte"),
            ],
        }
    }
}

#[cfg(not(feature = "subcpu-stress"))]
const PROBES_E141: &[(u32, &str)] = &[
    (0x2007_b844, "radio-side bring-up starts"),
    (0x2007_b324, "FPGA configuration starts"),
    (0x2007_b32c, "IF DSP slave boot starts"),
    (0x2007_b848, "radio-side bring-up returned"),
    (0x2007_b998, "version checks start"),
    (0x2007_b99c, "version checks returned"),
];

#[cfg(feature = "subcpu-stress")]
const PROBES_E141: &[(u32, &str)] = &[
    (0x2007_b848, "radio-side bring-up returned"),
    (0x2007_b99c, "version checks returned"),
    (0x2004_3150, "version error dialog"),
    (0x2012_0a90, "sub CPU handshake failed"),
    (0x2012_1368, "sub CPU version data-ready timeout"),
    (0x2012_15dc, "sub CPU sensor data-ready timeout"),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_and_misplaced_metadata_cannot_borrow_release_probes() {
        fn image(tag: &[u8]) -> std::vec::Vec<u8> {
            let mut image = std::vec![0; 0x4e];
            image.extend_from_slice(tag);
            image
        }
        assert_eq!(Release::identify(b""), None);
        assert_eq!(Release::identify(&image(b"AVSX4075 V4.61-E00")), Some(Release::E141));
        assert_eq!(Release::identify(&image(b"AVSX4075 V4.52-E00")), Some(Release::E140));
        assert_eq!(Release::identify(b"AVSX4075 V4.61-E00"), None);
        assert_eq!(Release::identify(&image(b"AVSX4075 V4.61-J00")), None);
        for release in [Release::E140, Release::E141] {
            assert_eq!(Release::from_first_probe(release.probes()[0].0), Some(release));
        }
        assert_eq!(Release::from_first_probe(0), None);
    }
}
