#![cfg(feature = "guest-ohs")]
use hv_core::mmio::{Ctx, GuestMem};
use ic9700::{
    board::{Board, CS1_BASE, CS2_BASE},
    guest_rx, receive,
};

struct NoFirmwareRam;
impl GuestMem for NoFirmwareRam {
    fn read(&mut self, addr: u32, _: &mut [u8]) -> Result<(), ()> {
        panic!("non-Icom guest RAM tap at {addr:08x}")
    }
    fn write(&mut self, _: u32, _: &[u8]) -> Result<(), ()> {
        Err(())
    }
}

#[test]
fn committed_af_and_scope_axes_never_read_icom_ram() {
    let mut b = Board::new(&[], 0, &[]);
    let ctx = Ctx { now_ns: 10_000_000 };
    let mut mem = NoFirmwareRam;
    b.write(&ctx, CS1_BASE + guest_rx::AF, 4, 200 | (7 << 8), &mut mem);
    assert_eq!(b.parts.audio.af(0), 0);
    b.write(&ctx, CS1_BASE + 0x73c, 4, 1, &mut mem);
    b.run_due(&ctx, &mut mem);
    assert_eq!((b.parts.audio.af(0), b.parts.audio.af(1)), (200, 7));
    b.parts.fpga.scopes[0].write(1, 145_500_000);
    receive::sync_scope_axes(&mut b.parts.fpga, &mut mem);
    assert_eq!(b.parts.fpga.scopes[0].display_centre_hz(), 145_500_000);
    // Audited stock destinations, synthetic level: not an established AF map.
    b.write(&ctx, CS1_BASE + 0x684, 4, 255, &mut mem);
    b.write(&ctx, CS1_BASE + 0x73c, 4, 2, &mut mem);
    assert_eq!(b.parts.audio.af(0), 200);
    b.write(&ctx, CS1_BASE + guest_rx::AF, 1, 0, &mut mem);
    b.write(&ctx, CS1_BASE + 0x73c, 4, 3, &mut mem);
    assert_eq!(b.parts.audio.af(0), 200, "32-bit ABI only");
    b.write(&ctx, CS2_BASE + 2, 1, 1, &mut mem);
    b.write(&ctx, CS2_BASE + 2, 1, 0, &mut mem);
    assert_eq!(b.parts.fpga.guest_rx.af(0), 0);
    assert_eq!(b.parts.audio.af(0), 0);
}

/// After E1.50 has run (it configured the FPGA) the speaker's AF follows
/// Icom's RAM; once the hand-over hook has the CPU it keeps Icom's last
/// level with the gates open whatever Icom's squelch did, until the guest
/// commits its own level or closes a gate (a real IC-9700, 2 Dec 2026).
#[test]
fn the_receive_chain_carries_on_past_the_hand_over_until_the_guest_mutes() {
    struct IcomRam(u8);
    impl GuestMem for IcomRam {
        fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()> {
            if addr == ic9700::AF_LEVELS { out.fill(self.0); Ok(()) } else { Err(()) }
        }
        fn write(&mut self, _: u32, _: &[u8]) -> Result<(), ()> { Err(()) }
    }
    let mut b = Board::new(&[], 0, &[]);
    let mut t = 0;
    let mut step = |b: &mut Board, mem: &mut IcomRam| { t += 20_000_000; b.run_due(&Ctx { now_ns: t }, mem); };
    let mut icom = IcomRam(120);
    // E1.50's FPGA configuration, then its squelch closed (gate 0).
    let c = Ctx { now_ns: 0 };
    for (o, v) in [(2, 1), (2, 0), (2, 1), (0xc, 0x40)] { b.write(&c, CS2_BASE + o, 1, v, &mut icom); }
    b.read(&c, CS1_BASE + 0x7ec, 4, &mut icom); // E1.50 reads the "Icom" identity
    b.write(&c, CS1_BASE + 0x738, 4, 0, &mut icom);
    step(&mut b, &mut icom);
    assert_eq!(b.parts.audio.af(0), 120, "Icom's AF while Icom runs");
    assert!(!b.parts.audio.gate(0), "Icom's squelch closed");
    // Icom's own mailbox commits leave its level alone.
    b.write(&c, CS1_BASE + 0x73c, 4, 1, &mut icom);
    assert_eq!(b.parts.audio.af(0), 120);
    b.icom_handed_over();
    assert!(b.parts.audio.gate(0) && b.parts.audio.gate(1), "the FPGA does not squelch: open");
    icom.0 = 7; // the guest's own data now, not Icom's AF
    step(&mut b, &mut icom);
    assert_eq!(b.parts.audio.af(0), 120, "Icom's last level stays");
    // The guest mutes MAIN with the gate.
    b.write(&c, CS1_BASE + 0x738, 4, 0x100, &mut icom);
    assert!(!b.parts.audio.gate(0) && b.parts.audio.gate(1));
    // And its own level takes over at its commit.
    b.write(&c, CS1_BASE + guest_rx::AF, 4, 33, &mut icom);
    b.write(&c, CS1_BASE + 0x73c, 4, 2, &mut icom);
    assert_eq!(b.parts.audio.af(0), 33);
}
