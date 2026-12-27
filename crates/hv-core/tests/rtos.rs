#![cfg(feature = "rtos")]
use hv_core::rtos::*;
use sha2::{Digest, Sha256};

const BASE: u32 = 0x1000;
fn put(b: &mut [u8], a: u32, v: u32) {
    let o = (a - BASE) as usize;
    b[o..o + 4].copy_from_slice(&v.to_le_bytes());
}
fn half(b: &mut [u8], a: u32, v: u16) {
    let o = (a - BASE) as usize;
    b[o..o + 2].copy_from_slice(&v.to_le_bytes());
}
fn byte(b: &mut [u8], a: u32, v: u8) {
    b[(a - BASE) as usize] = v;
}
fn fixture() -> (Vec<u8>, Vec<u8>, Vec<u8>) {
    let image = b"synthetic executable, no firmware".to_vec();
    let mut desc = vec![0; HEADER + 12];
    desc[..8].copy_from_slice(b"IHVRTX01");
    desc[8..40].copy_from_slice(&Sha256::digest(&image));
    let fields = [
        BASE,
        image.len() as u32,
        BASE,
        0x5000,
        0x1100,
        3,
        0x1120,
        0x1140,
        0x1160,
        0x1180,
        0x1300,
        128,
        1000,
        1,
        0xcccccccc,
        1,
        2,
        0,
    ];
    for (i, v) in fields.iter().enumerate() {
        desc[40 + i * 4..44 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    for (i, v) in [0x1500u32, 0x1600, 0x1640].iter().enumerate() {
        desc[HEADER + i * 4..HEADER + 4 + i * 4].copy_from_slice(&v.to_le_bytes());
    }
    let mut mem = vec![0; 0x5000];
    mem[..image.len()].copy_from_slice(&image);
    for (i, a) in [0x1200, 0x1240, 0x1280, 0x1300].into_iter().enumerate() {
        byte(&mut mem, a + 1, [2, 8, 8, 1][i]);
        byte(&mut mem, a + 2, 7 - i as u8);
        byte(&mut mem, a + 3, if i == 3 { 255 } else { i as u8 + 1 });
        put(&mut mem, a + 36, 4);
        half(&mut mem, a + 38, 128);
        let stack = 0x2000 + i as u32 * 0x100;
        put(&mut mem, a + 40, stack + 96);
        put(&mut mem, a + 44, stack);
        put(&mut mem, a + 48, BASE + 4);
        for off in (0..128).step_by(4) {
            put(
                &mut mem,
                stack + off,
                if off == 0 {
                    0xe25a2ea5
                } else if off < 80 {
                    0xcccccccc
                } else {
                    0
                },
            );
        }
    }
    put(&mut mem, 0x1100, 0x1200);
    put(&mut mem, 0x1104, 0x1240);
    put(&mut mem, 0x1108, 0x1280);
    put(&mut mem, 0x1120, 0x1200);
    // The second waiter links to the first waiter, not directly to the queue.
    put(&mut mem, 0x1248, 0x1500);
    put(&mut mem, 0x1244, 0x1280);
    put(&mut mem, 0x1288, 0x1240);
    byte(&mut mem, 0x1500, 1);
    put(&mut mem, 0x1504, 0x1240);
    half(&mut mem, 0x150c, 2);
    half(&mut mem, 0x150e, 4);
    put(&mut mem, 0x1180, 0x1600);
    for (a, definition, status, delta, period) in
        [(0x1600, 0x1700, 2, 9, 50), (0x1640, 0x1720, 1, 0, 0)]
    {
        byte(&mut mem, a + 4, status);
        byte(&mut mem, a + 5, 1);
        half(&mut mem, a + 8, delta);
        half(&mut mem, a + 10, period);
        put(&mut mem, a + 16, definition);
        put(&mut mem, definition, BASE + 8);
        put(&mut mem, definition + 4, a);
    }
    (desc, mem, image)
}
fn render(desc: &[u8], mem: &[u8]) -> Result<String> {
    let mut out = String::new();
    report(
        Descriptor::parse(desc)?,
        &SliceMemory {
            base: BASE,
            bytes: mem,
        },
        &mut out,
    )?;
    Ok(out)
}

#[test]
fn synthetic_tasks_queues_timers_and_painted_stack() {
    let (d, m, image) = fixture();
    assert!(Descriptor::parse(&d).unwrap().matches(BASE, &image));
    let out = render(&d, &m).unwrap();
    assert_eq!(out.matches("blocked=message:0x00001500").count(), 2);
    assert_eq!(
        out.matches("high_water_used=48 free_min=76 (paint)")
            .count(),
        4
    );
    assert!(out.contains("queue cb=0x00001500 depth=4 count=2"));
    assert!(out.contains("state=active periodic=true period_ticks=50"));
    assert!(out.contains("due_ticks=9"));
    assert!(out.contains("state=stopped"));
    assert!(out.contains("id=255"));
}
#[test]
fn hash_binding_and_descriptor_bounds() {
    let (mut d, _, image) = fixture();
    let desc = Descriptor::parse(&d).unwrap();
    assert!(!desc.matches(BASE + 4, &image));
    assert!(!desc.matches(BASE, b"other image"));
    for n in [0, 7, 39, 111, d.len() - 1] {
        assert!(Descriptor::parse(&d[..n]).is_err());
    }
    d[40 + 4 * 4..44 + 4 * 4].copy_from_slice(&u32::MAX.to_le_bytes());
    assert!(Descriptor::parse(&d).is_err());
}
#[test]
fn corrupt_wait_ready_timer_and_stack_pointers_are_bounded() {
    let (d, m, _) = fixture();
    for (a, p) in [
        (0x1248, 0x1280),
        (0x1144, 0x1800),
        (0x1600, 0x1600),
        (0x122c, u32::MAX),
    ] {
        let mut bad = m.clone();
        put(&mut bad, a, p);
        assert!(render(&d, &bad).is_err(), "{a:x}");
    }
    let mut bad = m.clone();
    half(&mut bad, 0x150c, 5);
    assert!(render(&d, &bad).is_err());
}
#[test]
fn unpainted_stacks_events_delays_and_missing_tasks() {
    let (mut d, mut m, _) = fixture();
    d[40 + 13 * 4..44 + 13 * 4].copy_from_slice(&0u32.to_le_bytes());
    byte(&mut m, 0x1241, 5);
    half(&mut m, 0x125a, 0x55);
    byte(&mut m, 0x1281, 3);
    half(&mut m, 0x1294, 25);
    let text = render(&d, &m).unwrap();
    assert!(text.contains("blocked=events:0x0055"));
    assert!(text.contains("delta_ticks=25"));
    assert!(text.contains("high_water_used=unknown"));
    assert!(text.contains("saved_sp_used=32"));
    put(&mut m, 0x1104, 0);
    assert!(render(&d, &m).unwrap().contains("tasks=3"));
    put(&mut m, 0x1120, 0);
    assert!(render(&d, &m).is_err());
}
#[test]
fn independent_guests_never_share_an_address_space() {
    let (d, first, _) = fixture();
    let mut second = first.clone();
    half(&mut second, 0x150c, 1);
    assert!(render(&d, &first).unwrap().contains("count=2"));
    assert!(render(&d, &second).unwrap().contains("count=1"));
}
