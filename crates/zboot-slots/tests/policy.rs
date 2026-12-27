use zboot_slots::{
    Handoff, Source,
    policy::{self, Policy},
};
#[cfg(not(target_os = "none"))]
#[test]
fn userspace_does_not_read_the_physical_boot_policy() {
    assert_eq!(policy::current(), None);
}

fn dtb(path: &[&str], mode: u32) -> Vec<u8> {
    fn word(b: &mut Vec<u8>, v: u32) {
        b.extend_from_slice(&v.to_be_bytes());
    }
    fn node(b: &mut Vec<u8>, name: &str) {
        word(b, 1);
        b.extend_from_slice(name.as_bytes());
        b.push(0);
        while !b.len().is_multiple_of(4) {
            b.push(0);
        }
    }
    let mut tokens = Vec::new();
    node(&mut tokens, "");
    for p in path {
        node(&mut tokens, p);
    }
    word(&mut tokens, 3);
    word(&mut tokens, 4);
    word(&mut tokens, 0);
    word(&mut tokens, mode);
    for _ in 0..=path.len() {
        word(&mut tokens, 2);
    }
    word(&mut tokens, 9);
    let names = b"boot-mode\0";
    let total = 40 + tokens.len() + names.len();
    let mut b = Vec::new();
    for n in [
        0xd00dfeed,
        total as u32,
        40,
        (40 + tokens.len()) as u32,
        0,
        17,
        16,
        0,
        names.len() as u32,
        tokens.len() as u32,
    ] {
        word(&mut b, n);
    }
    b.extend_from_slice(&tokens);
    b.extend_from_slice(names);
    b
}
#[test]
fn chosen_boot_medium_is_bounded_and_path_specific() {
    for medium in [policy::SD, policy::NETWORK, policy::USB] {
        let b = dtb(&["chosen", "bootloader"], medium);
        assert_eq!(policy::boot_mode(&b), Some(medium));
        for n in 0..b.len() {
            assert_eq!(policy::boot_mode(&b[..n]), None);
        }
    }
    for path in [
        &["bootloader"][..],
        &["other", "bootloader"],
        &["chosen", "other"],
    ] {
        assert_eq!(policy::boot_mode(&dtb(path, 4)), None);
    }
}
#[test]
fn policy_and_recovery_handoff_detect_every_single_byte_mutation() {
    let p = Policy {
        medium: policy::USB,
        id: 0x123456789,
    };
    let b = p.encode();
    assert_eq!(Policy::decode(&b), Some(p));
    for i in 0..b.len() {
        let mut bad = b;
        bad[i] ^= 1;
        assert_eq!(Policy::decode(&bad), None);
    }
    let h = Handoff {
        source: Source::Recovery,
        sequence: 0,
    };
    assert_eq!(Handoff::decode(&h.encode()), Some(h));
}
