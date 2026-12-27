#![cfg(feature = "snapshot")]
use hv_core::{
    mmio::{Ctx, GuestMem},
    snapshot::{Result, State, Write},
};
use ic7610::board::{Board, CS2_BASE, CS2_SIZE};
use rza1::map;
struct Bytes(Vec<u8>);
impl Write for Bytes {
    fn bytes(&mut self, b: &[u8]) -> Result<()> {
        self.0.extend_from_slice(b);
        Ok(())
    }
}
fn encode(b: &Board) -> Vec<u8> {
    let mut w = Bytes(vec![]);
    b.save(&mut w).unwrap();
    w.0
}
#[derive(Clone)]
struct Memory {
    ram: Vec<u8>,
    cs2: Vec<u8>,
}
impl GuestMem for Memory {
    fn read(&mut self, a: u32, b: &mut [u8]) -> core::result::Result<(), ()> {
        let (data, off) = if a.wrapping_sub(CS2_BASE) < CS2_SIZE as u32 {
            (&self.cs2, a - CS2_BASE)
        } else {
            (&self.ram, a.wrapping_sub(map::RAM_BASE))
        };
        b.copy_from_slice(data.get(off as usize..off as usize + b.len()).ok_or(())?);
        Ok(())
    }
    fn write(&mut self, a: u32, b: &[u8]) -> core::result::Result<(), ()> {
        let (data, off) = if a.wrapping_sub(CS2_BASE) < CS2_SIZE as u32 {
            (&mut self.cs2, a - CS2_BASE)
        } else {
            (&mut self.ram, a.wrapping_sub(map::RAM_BASE))
        };
        data.get_mut(off as usize..off as usize + b.len())
            .ok_or(())?
            .copy_from_slice(b);
        Ok(())
    }
}
#[test]
fn paired_boards_restore_pending_cs2_strobe_and_independent_soc_state() {
    let mut main = Box::new(Board::new(&[], 0, &[]));
    main.use_shared_cs2();
    let mut sub = Box::new(Board::new_display());
    let mut mem = Memory {
        ram: vec![0; 4096],
        cs2: vec![0; CS2_SIZE],
    };
    let ctx = Ctx { now_ns: 123_000 };
    // Stop with a published command and no consumer service yet. There is
    // one physical mailbox in the saved boundary, not one per guest.
    main.write(&ctx, CS2_BASE + 0x4c, 1, 2, &mut mem).unwrap();
    main.write(&ctx, CS2_BASE + 0x4d, 1, 1, &mut mem).unwrap();
    for v in [0xfe, 0xf0] {
        main.write(&ctx, 0xe800_b803, 1, v, &mut mem).unwrap();
    }
    for (b, v) in [(&mut main, 37), (&mut sub, 91)] {
        b.write(&ctx, map::OSTM0_BASE, 4, v, &mut mem).unwrap();
        b.write(&ctx, map::OSTM0_BASE + 0x14, 1, 1, &mut mem)
            .unwrap();
    }
    main.civ_feed(&[0xfe, 0xfe]);
    let a = encode(&main);
    let s = encode(&sub);
    let shared = mem.cs2.clone();
    let mut restored_main = Box::new(Board::new(&[], 1, &[]));
    restored_main.use_shared_cs2();
    let mut restored_sub = Box::new(Board::new_display());
    restored_main.load(&mut &a[..]).unwrap();
    restored_sub.load(&mut &s[..]).unwrap();
    let mut restored_mem = mem.clone();
    restored_mem.cs2 = shared;
    assert_eq!(encode(&restored_main), a);
    assert_eq!(encode(&restored_sub), s);
    for dt in [0, 1000, 50_000, 1_000_000] {
        let ctx = Ctx {
            now_ns: ctx.now_ns + dt,
        };
        for (m, d, ram) in [
            (&mut main, &mut sub, &mut mem),
            (&mut restored_main, &mut restored_sub, &mut restored_mem),
        ] {
            d.run_due(&ctx, ram);
            assert_eq!(d.read(&ctx, CS2_BASE + 0x4c, 1, ram).unwrap().0, 2);
            d.write(&ctx, CS2_BASE + 0x4d, 1, 0, ram).unwrap();
            m.run_due(&ctx, ram);
            m.write(&ctx, 0xe800_b803, 1, 0xfd, ram).unwrap();
        }
        assert_eq!(main.next_event_ns(), restored_main.next_event_ns());
        assert_eq!(sub.next_event_ns(), restored_sub.next_event_ns());
        assert_eq!(encode(&main), encode(&restored_main));
        assert_eq!(encode(&sub), encode(&restored_sub));
        assert_eq!(mem.cs2, restored_mem.cs2);
    }
    assert_ne!(main.next_event_ns(), sub.next_event_ns());
    main.snapshot_ready().unwrap();
    sub.snapshot_ready().unwrap();
    for n in [0, 4, s.len() - 1] {
        assert!(restored_sub.load(&mut &s[..n]).is_err());
    }
}
