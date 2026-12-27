//! What a CS1 read returns after the ARM's own write, pinned to what a real
//! IC-9700 returned (silicon readbacks, 3-14 Dec 2026). The evidence table,
//! and why several apparent mismatches were not mismatches, is in
//! notes/ic9700-fpga-regs.md, "CS1 readback from silicon (15 Dec)".
//!
//! One rule covers every word with silicon evidence: mailbox X (+0x400..
//! +0x73c) is RAM, and the ARM reads back the last word it wrote. These tests
//! are here so that a later "status register" or "16-bit bus" theory has to
//! argue with the silicon vectors rather than quietly replace them.
use ic9700::fpga::Fpga;

/// M1's readback dumps print `address/width:bytes`, bytes in ascending
/// address order. `04000440/4:00002780` is the word 0x80270000, not 0x2780:
/// misreading this notation is where "+440 reads 00002780" came from.
fn dump(bytes: &str) -> u32 {
    assert_eq!(bytes.len(), 8);
    let b: Vec<u8> = (0..4).map(|i| u8::from_str_radix(&bytes[2 * i..2 * i + 2], 16).unwrap()).collect();
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

#[test]
fn the_dump_notation_is_little_endian_bytes() {
    assert_eq!(dump("00002780"), 0x8027_0000);
    assert_eq!(dump("00800000"), 0x0000_8000);
    assert_eq!(dump("000c0000"), 0x0000_0c00);
    assert_eq!(dump("01000000"), 0x0000_0001);
    assert_eq!(dump("49636f6d"), u32::from_le_bytes(*b"Icom"));
}

/// Rule "latch": stock E1.50's own FM writes (hv regcat, 2 m and 70 cm) and
/// the words silicon returned for them - attach dumps of pusher runs
/// a2b76474/f4336c86/fae93201 (70 cm) and 04680210/119152d5/6c8c472b (2 m),
/// plus the dv.probe readback of 14 Dec (+404/+444/+620). Each reads back as
/// written, before and after the commit, including +404 bit 15 and the
/// +620 TX-bank word that hv's guard refuses to act on.
#[test]
fn mailbox_words_read_back_as_silicon_returned_them() {
    let silicon: [(u32, u32, &str); 7] = [
        (0x420, 0x0000_0000, "00000000"), // 2 m: ADC-input bit clear
        (0x440, 0x8027_0000, "00002780"),
        (0x444, 0x0000_0c00, "000c0000"),
        (0x404, 0x0000_8000, "00800000"), // dv.probe "+404=00008000"
        (0x620, 0x010c_0003, "03000c01"), // dv.probe "+620=010c0003"
        (0x520, 0x0000_0000, "00000000"),
        (0x420, 0x0000_8000, "00800000"), // 70 cm: bit 15 set
    ];
    for commit in [false, true] {
        let mut f = Fpga::new("327");
        for &(off, written, read) in &silicon {
            f.write(off, written);
            if commit { f.write(0x73c, 1); }
            let want = dump(read);
            assert_eq!(want, written, "the silicon word is the written word");
            assert_eq!(f.read(off, 4), want, "+{off:03x} (commit={commit})");
        }
    }
}

/// The CS1 bus is 16 bits wide, so a word read is two halfword reads, low
/// address first. That composes to the same little-endian word: there is no
/// halfword swap to model, and partial reads are the matching lanes.
#[test]
fn sixteen_bit_lanes_compose_without_a_swap() {
    let mut f = Fpga::new("327");
    f.write(0x440, 0x8027_0000);
    assert_eq!(f.read(0x440, 2) | f.read(0x442, 2) << 16, f.read(0x440, 4));
    assert_eq!((f.read(0x442, 2), f.read(0x443, 1)), (0x8027, 0x80));
    f.write(0x738, 0x0201);
    assert_eq!((f.read(0x738, 2), f.read(0x739, 1)), (0x0201, 0x02));
}

/// Rule "latch" for +738, and why silicon never shows stock's 0x200. Stock
/// (hv regcat, E1.50, SUB off) ends its gate writes at 0x200 - the SUB
/// processing mute - and its RAM shadow 0x204b71d4 keeps 0x200. But M1's
/// hand-over path then writes +738 = 0 itself (hv ohs-store log, pc
/// 0x200453b4, before M1's first poll) and M1 later read-modify-writes bit 0
/// with its own squelch. So the attach dumps pair shadow 0x200 with live 0,
/// and shadow 0x201 with live 1, on silicon and in hv alike: a latch of the
/// last writer, not a register that drops bit 9. Whether bits 1/9 survive a
/// read is NOT established - no silicon read followed a write with them set.
#[test]
fn audio_gate_reads_the_last_writer_including_the_hand_over() {
    let mut f = Fpga::new("327");
    for v in [0x0, 0x2, 0x202, 0x200] { f.write(0x738, v); } // stock's boot run
    assert_eq!(f.read(0x738, 4), 0x200, "stock's rest word, unconfirmed on silicon for bit 9");
    f.write(0x738, 0); // M1's hand-over path
    assert_eq!(f.read(0x738, 4), dump("00000000"), "silicon attach: shadow 0x200, live 0");
    let live = f.read(0x738, 4);
    f.write(0x738, (live & !1) | 1); // M1 opens MAIN with its squelch
    assert_eq!(f.read(0x738, 4), dump("01000000"), "silicon attach: shadow 0x201, live 1");
    assert!(f.gate_open(0) && !f.gate_open(1));
}

/// Commit and acknowledgement (silicon CommitAck checks, e.g. 3/3 at
/// a2b76474's attach; census 3 Dec): +73c reads back the word written, +7e8
/// the acknowledged nibble, +7ec the identity.
#[test]
fn commit_word_echoes_and_the_ack_follows_it() {
    let mut f = Fpga::new("327");
    f.write(0x73c, 3);
    assert_eq!((f.read(0x73c, 4), f.read(0x7e8, 4)), (3, dump("03000000")));
    assert_eq!(f.read(0x7ec, 4), dump("49636f6d"));
}

/// Words the soft CPU owns in the same RAM keep its value, not the ARM's:
/// +720/+724 are the MAIN/SUB frequency copies (silicon census: MAIN in
/// integer Hz). +728, the third copy (TX), has no silicon read and no
/// reader in stock; hv still echoes the ARM's word there. Flagged UNKNOWN
/// in the notes: change it only with a silicon read.
#[test]
fn soft_cpu_words_are_not_arm_echoes_and_728_stays_flagged() {
    let mut f = Fpga::new("327");
    f.set_rf_tuned([Some(145_300_000), None]);
    f.write(0x720, 0x1234);
    f.write(0x724, 0x5678);
    assert_eq!((f.read(0x720, 4), f.read(0x724, 4)), (145_300_000, 0));
    f.write(0x728, 0x9abc);
    assert_eq!(f.read(0x728, 4), 0x9abc, "UNKNOWN on silicon: today's echo, pinned so a change is deliberate");
}
