//! The GENET driver against a model of the MAC and its PHY
//! (support/genet_model.rs): bring-up, the PHY found and negotiated, the
//! link followed into the MAC, frames out through the transmit ring and in
//! through the receive ring, both rings full and wrapping their 16-bit
//! indices, and the cache maintenance the board needs and QEMU never
//! checks.

include!("support/genet_model.rs");

use genet::{Delay, Error, Genet, Link};

type Driver<'a> = Genet<'a, Fake, Fake, Fake>;

fn up<'a>(fake: &'a Fake, mem: &'a mut genet::Memory) -> Driver<'a> {
    zeroed_through_cache(fake, mem);
    Genet::new(fake, fake, fake, BASE, mem, MAC).expect("bring-up")
}

fn linked<'a>(fake: &'a Fake, mem: &'a mut genet::Memory) -> Driver<'a> {
    let mut g = up(fake, mem);
    fake.plug(Partner::GIGABIT);
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 1000, full: true }));
    g
}

fn frame(dst: [u8; 6], len: usize, seed: u8) -> Vec<u8> {
    let mut f = vec![0u8; len];
    f[..6].copy_from_slice(&dst);
    f[6..12].copy_from_slice(&[2, 0, 0, 0, 0, 9]);
    f[12] = 0x08;
    for (i, b) in f[14..].iter_mut().enumerate() {
        *b = seed.wrapping_add(i as u8);
    }
    f
}

#[test]
#[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
fn bring_up_follows_freebsds_order_and_leaves_the_mac_ready() {
    let fake = Fake::new();
    let mut mem = memory();
    let g = up(&fake, &mut mem);
    let info = g.info();
    assert_eq!(g.delay(), genet::BOARD_DELAY);
    assert_eq!((info.major, info.minor), (5, 0));
    assert_eq!(info.phy_addr, 1);
    assert_eq!(info.phy_id, 0x600d_84a2);
    drop(g);
    let st = fake.st.borrow();
    assert_eq!(st.log, vec!["umac reset"]);
    let r = |o: usize| *st.regs.get(&o).unwrap_or(&0);
    assert_eq!(r(reg::SYS_PORT_CTRL), bit::PORT_MODE_EXT_GPHY);
    assert_eq!(r(reg::SYS_RBUF_FLUSH_CTRL), 0, "flush released");
    // Our address, as gen_set_enaddr packs it.
    assert_eq!(r(reg::UMAC_MAC0), 0xdca6_3201);
    assert_eq!(r(reg::UMAC_MAC1), 0x0203);
    // Broadcast and our own address in the first two perfect filters,
    // and only those two enabled (bits 16 and 15).
    assert_eq!((r(reg::mdf_addr0(0)), r(reg::mdf_addr1(0))), (0xffff, 0xffff_ffff));
    assert_eq!((r(reg::mdf_addr0(1)), r(reg::mdf_addr1(1))), (0xdca6, 0x3201_0203));
    assert_eq!(r(reg::UMAC_MDF_CTRL), 0x18000);
    let cmd = r(reg::UMAC_CMD);
    assert_eq!(cmd & (bit::CMD_TXEN | bit::CMD_RXEN), bit::CMD_TXEN | bit::CMD_RXEN);
    assert_eq!(cmd & (bit::CMD_PROMISC | bit::CMD_SW_RESET | bit::CMD_LCL_LOOP_EN), 0);
    assert_eq!(r(reg::UMAC_MAX_FRAME_LEN), 1536);
    assert_eq!(r(reg::RBUF_CTRL) & (bit::RBUF_ALIGN_2B | bit::RBUF_64B_EN), bit::RBUF_ALIGN_2B);
    assert_eq!(r(reg::TBUF_CTRL) & bit::RBUF_64B_EN, 0, "no transmit status blocks");
    assert_eq!(r(reg::INTRL2_CPU_SET_MASK), 0xffff_ffff, "polled: every interrupt masked");
    // Every receive descriptor has its own 64-byte-aligned buffer.
    for i in 0..genet::RING {
        let a = (r(reg::rx_desc(i) + reg::DESC_ADDR_LO) as u64 | (r(reg::rx_desc(i) + reg::DESC_ADDR_HI) as u64) << 32) as usize;
        assert_eq!(a, mem.rx[i].0.as_ptr() as usize);
        assert_eq!(a % 64, 0);
    }
    // The PHY: powered up, full-duplex modes advertised, negotiation
    // restarted, and not reset (its strapped delays are kept).
    assert_eq!(st.phy.anar, mii::ANAR_SELECTOR_8023 | mii::ANAR_100_FD | mii::ANAR_10_FD);
    assert_eq!(st.phy.gbcr, mii::GBCR_1000_FD);
    assert_eq!(st.phy.bmcr & (mii::BMCR_POWER_DOWN | mii::BMCR_AN_ENABLE), mii::BMCR_AN_ENABLE);
    assert_eq!(st.phy.an_restarts, 1);
    assert_eq!(st.phy.resets, 0);
}

#[test]
fn a_block_that_is_not_genet_v5_is_refused() {
    let fake = Fake::new();
    fake.st.borrow_mut().regs.insert(reg::SYS_REV_CTRL, 0);
    let mut mem = memory();
    assert_eq!(Genet::new(&fake, &fake, &fake, BASE, &mut mem, MAC).err(), Some(Error::NotGenet(0)));
    fake.st.borrow_mut().regs.insert(reg::SYS_REV_CTRL, 4 << 24);
    assert_eq!(Genet::new(&fake, &fake, &fake, BASE, &mut mem, MAC).err(), Some(Error::NotGenet(4 << 24)));
}

#[test]
fn the_phy_is_found_wherever_it_answers() {
    for at in [0u8, 1, 7, 31] {
        let fake = Fake::with_phy_at(at);
        let mut mem = memory();
        assert_eq!(up(&fake, &mut mem).info().phy_addr, at);
    }
    let fake = Fake::with_phy_at(40); // answers nowhere
    let mut mem = memory();
    assert_eq!(Genet::new(&fake, &fake, &fake, BASE, &mut mem, MAC).err(), Some(Error::NoPhy));
}

#[test]
fn the_link_is_followed_into_the_macs_speed_and_rgmii_block() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = up(&fake, &mut mem);
    assert_eq!(g.poll_link(), Ok(Link::Down));
    assert_eq!(g.send(&frame([0xff; 6], 60, 0)), Err(Error::NoLink));

    fake.plug(Partner::GIGABIT);
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 1000, full: true }));
    let oob = fake.reg(reg::EXT_RGMII_OOB_CTRL);
    assert_eq!(oob & (bit::OOB_RGMII_LINK | bit::OOB_RGMII_MODE_EN | bit::OOB_DISABLE), bit::OOB_RGMII_LINK | bit::OOB_RGMII_MODE_EN);
    assert_eq!(oob & bit::OOB_ID_MODE_DISABLE, match genet::BOARD_DELAY {
        Delay::MacIdMode => 0,
        Delay::NoIdMode => bit::OOB_ID_MODE_DISABLE,
    });
    assert_eq!(fake.reg(reg::UMAC_CMD) & bit::CMD_SPEED_MASK, 2 << bit::CMD_SPEED_SHIFT);
    assert_eq!(fake.reg(reg::UMAC_CMD) & (bit::CMD_TXEN | bit::CMD_RXEN), bit::CMD_TXEN | bit::CMD_RXEN);

    // Cable out (the latched-low bit is read through), a 100 Mb/s switch in.
    fake.unplug();
    assert_eq!(g.poll_link(), Ok(Link::Down));
    fake.plug(Partner::FAST);
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 100, full: true }));
    assert_eq!(fake.reg(reg::UMAC_CMD) & bit::CMD_SPEED_MASK, 1 << bit::CMD_SPEED_SHIFT);
    g.send(&frame([0xff; 6], 60, 1)).unwrap();
    assert_eq!(fake.st.borrow().wire.len(), 1);
    assert_eq!(fake.st.borrow().garbled, 0);

    // Half duplex is not advertised, so a half-duplex-only partner gives
    // no link rather than a link that loses frames.
    fake.unplug();
    fake.plug(Partner::HALF_ONLY);
    assert_eq!(g.poll_link(), Ok(Link::Down));
    assert_eq!(g.counts().link_changes, 4);
}

#[test]
fn a_speed_change_not_yet_polled_garbles_until_poll_link_sets_the_mac() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    fake.unplug();
    fake.plug(Partner::FAST);
    g.send(&frame([0xff; 6], 60, 0)).unwrap();
    assert_eq!(fake.st.borrow().garbled, 1, "MAC still at 1000 on a 100 link");
    g.poll_link().unwrap();
    g.send(&frame([0xff; 6], 60, 0)).unwrap();
    assert_eq!(fake.st.borrow().wire.len(), 1);
}

#[test]
fn the_rgmii_delay_split_can_be_changed_on_a_live_link() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    g.set_delay(Delay::NoIdMode);
    assert_ne!(fake.reg(reg::EXT_RGMII_OOB_CTRL) & bit::OOB_ID_MODE_DISABLE, 0);
    g.set_delay(Delay::MacIdMode);
    assert_eq!(fake.reg(reg::EXT_RGMII_OOB_CTRL) & bit::OOB_ID_MODE_DISABLE, 0);
    assert_eq!(fake.reg(reg::UMAC_CMD) & bit::CMD_SPEED_MASK, 2 << bit::CMD_SPEED_SHIFT, "speed kept");
}

#[test]
fn frames_reach_the_wire_whole_and_runts_are_padded() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    let arp = frame([0xff; 6], 42, 3);
    let full = frame([0x10, 0x20, 0x30, 0x40, 0x50, 0x60], 1514, 7);
    g.send(&arp).unwrap();
    g.send(&full).unwrap();
    assert_eq!(g.send(&frame([0xff; 6], 1515, 0)), Err(Error::Length));
    assert_eq!(g.send(&[0u8; 13]), Err(Error::Length));
    let st = fake.st.borrow();
    assert_eq!(st.wire.len(), 2);
    let mut padded = arp.clone();
    padded.resize(60, 0);
    assert_eq!(st.wire[0], padded);
    assert_eq!(st.wire[1], full);
    assert_eq!(st.garbled, 0);
    drop(st);
    let c = g.counts();
    assert_eq!((c.tx_frames, c.tx_bytes), (2, 60 + 1514));
}

#[test]
fn a_full_transmit_ring_refuses_until_the_mac_catches_up() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    fake.st.borrow_mut().tx_hold = true;
    for k in 0..genet::RING {
        g.send(&frame([0xff; 6], 60, k as u8)).unwrap();
    }
    assert_eq!(g.tx_pending() as usize, genet::RING);
    assert_eq!(g.send(&frame([0xff; 6], 60, 0)), Err(Error::Full));
    assert_eq!(g.counts().tx_full, 1);
    fake.release_tx();
    assert_eq!(g.tx_pending(), 0);
    let st = fake.st.borrow();
    assert_eq!(st.wire.len(), genet::RING);
    for (k, f) in st.wire.iter().enumerate() {
        assert_eq!(*f, frame([0xff; 6], 60, k as u8), "frame {k} in order");
    }
    drop(st);
    g.send(&frame([0xff; 6], 60, 0)).unwrap();
}

#[test]
fn transmit_carries_on_across_the_16_bit_index_wrap() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    let n = 65536 + 700;
    for k in 0..n {
        g.send(&frame([0xff; 6], 60 + k % 7, k as u8)).unwrap();
        if k % 4096 == 0 {
            fake.st.borrow_mut().wire.clear();
        }
    }
    let st = fake.st.borrow();
    assert_eq!(st.garbled, 0);
    assert_eq!(*st.wire.last().unwrap(), frame([0xff; 6], 60 + (n - 1) % 7, (n - 1) as u8));
    assert_eq!(st.tx_cons, (n % 65536) as u16);
}

#[test]
fn frames_for_us_and_broadcasts_arrive_and_others_are_filtered() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    let mut out = [0u8; 2048];
    assert_eq!(g.recv(&mut out), None);
    let b = frame([0xff; 6], 342, 1); // a DHCP offer, say
    let u = frame(MAC, 1514, 2);
    let other = frame([0x02, 9, 9, 9, 9, 9], 100, 3);
    assert!(fake.deliver(&b));
    assert!(!fake.deliver(&other));
    assert!(fake.deliver(&u));
    let n = g.recv(&mut out).unwrap();
    assert_eq!(&out[..n], &b[..]);
    let n = g.recv(&mut out).unwrap();
    assert_eq!(&out[..n], &u[..]);
    assert_eq!(g.recv(&mut out), None);
    let st = fake.st.borrow();
    assert_eq!(st.rx_filtered, 1);
    assert_eq!(st.stale_reads, 0, "every buffer invalidated before it was read");
    drop(st);
    let c = g.counts();
    assert_eq!((c.rx_frames, c.rx_bytes, c.rx_errors), (2, 342 + 1514, 0));
}

#[test]
fn nothing_is_received_before_the_link_or_after_quiesce() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = up(&fake, &mut mem);
    assert!(!fake.deliver(&frame([0xff; 6], 60, 0)), "no link");
    fake.plug(Partner::GIGABIT);
    g.poll_link().unwrap();
    assert!(fake.deliver(&frame([0xff; 6], 60, 0)));
    g.stop();
    assert!(!fake.deliver(&frame([0xff; 6], 60, 0)), "receive engine stopped");
    assert_eq!(fake.reg(reg::UMAC_CMD) & (bit::CMD_TXEN | bit::CMD_RXEN), 0);
    assert_eq!(g.send(&frame([0xff; 6], 60, 0)), Err(Error::NoLink));
}

#[test]
fn a_full_receive_ring_drops_at_the_mac_and_recovers() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    for k in 0..genet::RING {
        assert!(fake.deliver(&frame(MAC, 64 + k % 50, k as u8)), "frame {k}");
    }
    assert!(!fake.deliver(&frame(MAC, 64, 0)));
    assert_eq!(fake.st.borrow().rx_dropped_full, 1);
    let mut out = [0u8; 2048];
    for k in 0..genet::RING {
        let n = g.recv(&mut out).unwrap();
        assert_eq!(&out[..n], &frame(MAC, 64 + k % 50, k as u8)[..], "frame {k} in order");
    }
    assert_eq!(g.recv(&mut out), None);
    assert!(fake.deliver(&frame(MAC, 64, 0)));
    assert!(g.recv(&mut out).is_some());
    assert_eq!(fake.st.borrow().stale_reads, 0);
}

#[test]
fn receive_carries_on_across_the_16_bit_index_wrap() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    let mut out = [0u8; 2048];
    for k in 0..(65536 + 900usize) {
        // Bursts of three, read back one call at a time.
        let burst = if k % 3 == 0 { 3 } else { 0 };
        for j in 0..burst {
            assert!(fake.deliver(&frame(MAC, 60 + (k + j) % 11, (k + j) as u8)));
        }
        if let Some(n) = g.recv(&mut out) {
            assert_eq!(n, 60 + k % 11);
            assert_eq!(out[14], k as u8);
        } else {
            panic!("frame {k} missing");
        }
    }
    assert_eq!(fake.st.borrow().stale_reads, 0);
}

#[test]
fn an_errored_or_oversized_frame_is_skipped_and_the_next_one_arrives() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    // Longer than a buffer: the MAC spreads it over two descriptors.
    assert!(fake.deliver(&frame(MAC, genet::BUF + 100, 0)));
    // One whose descriptor the MAC marks in error.
    assert!(fake.deliver(&frame(MAC, 80, 1)));
    let prod = fake.reg(reg::rx_ring(genet::QUEUE) + reg::RX_PROD_INDEX) as usize;
    let d = reg::rx_desc((prod - 1) % genet::RING) + reg::DESC_STATUS;
    let s = fake.reg(d);
    fake.st.borrow_mut().regs.insert(d, s | bit::RX_DESC_ERROR);
    let good = frame(MAC, 99, 2);
    assert!(fake.deliver(&good));
    let mut out = [0u8; 2048];
    let n = g.recv(&mut out).unwrap();
    assert_eq!(&out[..n], &good[..]);
    assert_eq!(g.counts().rx_errors, 3, "two pieces and the errored one");
    assert_eq!(g.recv(&mut out), None);
}

#[test]
fn a_frame_longer_than_the_callers_buffer_is_cut_to_fit() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    let f = frame(MAC, 600, 5);
    assert!(fake.deliver(&f));
    let mut small = [0u8; 100];
    assert_eq!(g.recv(&mut small), Some(100));
    assert_eq!(&small[..], &f[..100]);
}

#[test]
fn the_firmwares_mac_words_read_in_wire_order() {
    // The firmware's answer is the six bytes in memory order, so word 0
    // holds the first four little-endian.
    assert_eq!(genet::mac_from_words([0x0132_a6dc, 0x0302]), Some([0xdc, 0xa6, 0x32, 0x01, 0x02, 0x03]));
    assert_eq!(genet::mac_from_words([0, 0]), None);
    assert_eq!(genet::mac_from_words([0x0000_0001, 0]), None, "group address");
}

#[test]
#[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
fn quiesce_needs_no_driver() {
    let fake = Fake::new();
    let mut mem = memory();
    let g = linked(&fake, &mut mem);
    drop(g);
    genet::quiesce(&fake, BASE);
    assert_eq!(fake.reg(reg::RX_DMA_CTRL) & bit::DMA_EN, 0);
    assert_eq!(fake.reg(reg::TX_DMA_CTRL) & bit::DMA_EN, 0);
    assert!(!fake.deliver(&frame([0xff; 6], 60, 0)));
}

fn expire_gigabit(fake: &Fake, g: &mut Driver<'_>) -> genet::Fallback {
    fake.now.set(fake.now.get() + genet::GIGABIT_RX_TIMEOUT_US);
    assert_eq!(g.poll_link(), Ok(Link::Down));
    let report = g.take_fallback().expect("one fallback event");
    assert_eq!(fake.st.borrow().phy.gbcr, 0);
    report
}

fn complete_fallback(g: &mut Driver<'_>) {
    // The restart deliberately presents two polls of link loss. Neither
    // may restore gigabit advertisement or restart AN a second time.
    assert_eq!(g.poll_link(), Ok(Link::Down));
    assert_eq!(g.poll_link(), Ok(Link::Down));
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 100, full: true }));
}

#[test]
fn gigabit_without_rx_falls_back_once_and_stays_at_100() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    fake.st.borrow_mut().tx_hold = true;
    g.send(&frame([0xff; 6], 60, 0)).unwrap();
    fake.now.set(fake.now.get() + genet::GIGABIT_RX_TIMEOUT_US - 100);
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 1000, full: true }));
    assert_eq!(g.take_fallback(), None, "not before the deadline");
    fake.now.set(fake.now.get() + 100);
    assert_eq!(g.poll_link(), Ok(Link::Down));
    let report = g.take_fallback().unwrap();
    assert!(report.waited_us >= genet::GIGABIT_RX_TIMEOUT_US);
    assert_eq!((report.rx_frames, report.rx_errors, report.tx_frames, report.tx_pending), (0, 0, 1, 1));
    assert_eq!(g.take_fallback(), None, "the event is consumed once");
    assert_eq!(g.send(&frame([0xff; 6], 60, 0)), Err(Error::NoLink));
    {
        let st = fake.st.borrow();
        assert_eq!(&st.phy.writes[st.phy.writes.len() - 3..], &[
            (mii::ANAR, mii::ANAR_SELECTOR_8023 | mii::ANAR_100_FD | mii::ANAR_10_FD),
            (mii::GBCR, 0),
            (mii::BMCR, mii::BMCR_AN_ENABLE | mii::BMCR_RESTART_AN),
        ]);
    }
    complete_fallback(&mut g);
    assert_eq!(fake.reg(reg::UMAC_CMD) & bit::CMD_SPEED_MASK, 1 << bit::CMD_SPEED_SHIFT);
    fake.release_tx();
    g.send(&frame([0xff; 6], 60, 1)).unwrap();
    assert_eq!(fake.st.borrow().wire.len(), 2, "the queued and new frames leave at 100");
    for _ in 0..3 {
        fake.now.set(fake.now.get() + 10 * genet::GIGABIT_RX_TIMEOUT_US);
        assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 100, full: true }));
        assert_eq!(g.take_fallback(), None);
    }
    assert_eq!(fake.st.borrow().phy.an_restarts, 2, "initial AN and exactly one fallback");
    assert_eq!(fake.st.borrow().phy.gbcr, 0);
}

#[test]
fn one_valid_received_frame_keeps_gigabit_for_the_lifetime_of_the_link() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    assert!(fake.deliver(&frame(MAC, 60, 0)));
    assert_eq!(g.recv(&mut [0u8; 2048]), Some(60));
    for _ in 0..3 {
        fake.now.set(fake.now.get() + 10 * genet::GIGABIT_RX_TIMEOUT_US);
        assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 1000, full: true }));
        assert_eq!(g.take_fallback(), None);
    }
    assert_eq!(fake.st.borrow().phy.an_restarts, 1);
    assert_eq!(fake.st.borrow().phy.gbcr, mii::GBCR_1000_FD);
}

#[test]
fn a_later_link_drop_restores_gigabit_and_allows_one_new_trial() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    expire_gigabit(&fake, &mut g);
    complete_fallback(&mut g);
    fake.unplug();
    assert_eq!(g.poll_link(), Ok(Link::Down));
    assert_eq!(fake.st.borrow().phy.gbcr, mii::GBCR_1000_FD);
    assert_eq!(fake.st.borrow().phy.an_restarts, 3);
    fake.plug(Partner::GIGABIT);
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 1000, full: true }));
    expire_gigabit(&fake, &mut g);
    complete_fallback(&mut g);
    assert_eq!(fake.st.borrow().phy.an_restarts, 4);
}

#[test]
fn a_healthy_links_rx_and_elapsed_time_do_not_carry_into_a_new_link() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    assert!(fake.deliver(&frame(MAC, 60, 0)));
    assert_eq!(g.recv(&mut [0u8; 2048]), Some(60));
    fake.now.set(fake.now.get() + 10 * genet::GIGABIT_RX_TIMEOUT_US);
    g.poll_link().unwrap();
    fake.unplug();
    assert_eq!(g.poll_link(), Ok(Link::Down));
    fake.plug(Partner::GIGABIT);
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 1000, full: true }));
    fake.now.set(fake.now.get() + genet::GIGABIT_RX_TIMEOUT_US - 100);
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 1000, full: true }));
    assert_eq!(g.take_fallback(), None);
    let report = expire_gigabit(&fake, &mut g);
    assert_eq!(report.rx_frames, 0, "only RX on the current link counts");
}

#[test]
fn rx_errors_and_short_descriptors_do_not_count_as_valid_traffic() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    assert!(fake.deliver(&frame(MAC, 60, 0)));
    let d = reg::rx_desc(0) + reg::DESC_STATUS;
    let status = fake.reg(d);
    fake.st.borrow_mut().regs.insert(d, status | bit::RX_DESC_ERROR);
    let mut short = frame(MAC, 60, 0);
    short.truncate(13);
    assert!(fake.deliver(&short));
    assert_eq!(g.recv(&mut [0u8; 2048]), None);
    g.send(&frame([0xff; 6], 60, 0)).unwrap();
    fake.st.borrow_mut().tx_hold = true;
    for _ in 0..genet::RING {
        g.send(&frame([0xff; 6], 60, 0)).unwrap();
    }
    assert_eq!(g.send(&frame([0xff; 6], 60, 0)), Err(Error::Full));
    let report = expire_gigabit(&fake, &mut g);
    assert_eq!((report.rx_frames, report.rx_errors), (0, 2));
    assert_eq!((report.tx_frames, report.tx_full, report.tx_pending), (257, 1, 256));
}

#[test]
fn fast_and_ten_megabit_links_never_trigger_the_watchdog() {
    for partner in [Partner::FAST, Partner { fd1000: false, fd100: false, hd100: false, fd10: true }] {
        let fake = Fake::new();
        let mut mem = memory();
        let mut g = up(&fake, &mut mem);
        fake.plug(partner);
        let link = g.poll_link().unwrap();
        assert!(matches!(link, Link::Up { mbps: 10 | 100, .. }));
        fake.now.set(fake.now.get() + 10 * genet::GIGABIT_RX_TIMEOUT_US);
        assert_eq!(g.poll_link(), Ok(link));
        assert_eq!(g.take_fallback(), None);
        assert_eq!(fake.st.borrow().phy.an_restarts, 1);
    }
}

#[test]
fn latched_loss_finishes_fast_fallback_and_detects_a_later_cable_bounce() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    expire_gigabit(&fake, &mut g);
    // AN finishes entirely between polls: only the first BMSR read is low.
    fake.st.borrow_mut().phy.an_down_reads = 0;
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 100, full: true }));
    assert_eq!(fake.st.borrow().phy.an_restarts, 2);
    fake.unplug();
    fake.plug(Partner::GIGABIT);
    assert_eq!(g.poll_link(), Ok(Link::Down));
    assert_eq!(fake.st.borrow().phy.gbcr, mii::GBCR_1000_FD);
    // The new gigabit AN also finishes between polls.
    fake.st.borrow_mut().phy.an_down_reads = 0;
    assert_eq!(g.poll_link(), Ok(Link::Up { mbps: 1000, full: true }));
    assert_eq!(fake.st.borrow().phy.an_restarts, 3);
}

#[test]
fn stale_link_up_after_restart_does_not_end_the_renegotiation_guard() {
    let fake = Fake::new();
    let mut mem = memory();
    let mut g = linked(&fake, &mut mem);
    expire_gigabit(&fake, &mut g);
    {
        let mut st = fake.st.borrow_mut();
        st.phy.an_down_reads = 0;
        st.phy.link_latched_low = false;
    }
    assert_eq!(g.poll_link(), Ok(Link::Down), "wait for evidence of our own AN loss");
    fake.st.borrow_mut().phy.an_down_reads = 4;
    complete_fallback(&mut g);
    assert_eq!(fake.st.borrow().phy.an_restarts, 2);
    assert_eq!(fake.st.borrow().phy.gbcr, 0);
}

#[test]
fn both_delay_variants_preserve_rgmii_mode_and_mac_speed_at_all_speeds() {
    for delay in [Delay::MacIdMode, Delay::NoIdMode] {
        for (partner, mbps, speed) in [
            (Partner::GIGABIT, 1000, 2),
            (Partner::FAST, 100, 1),
            (Partner { fd1000: false, fd100: false, hd100: false, fd10: true }, 10, 0),
        ] {
            let fake = Fake::new();
            let mut mem = memory();
            let mut g = up(&fake, &mut mem);
            // Leave unrelated firmware bits in both registers.
            let extra = 1 << 28;
            let cmd = fake.reg(reg::UMAC_CMD) | extra;
            fake.st.borrow_mut().regs.insert(reg::UMAC_CMD, cmd);
            let oob = fake.reg(reg::EXT_RGMII_OOB_CTRL) | extra;
            fake.st.borrow_mut().regs.insert(reg::EXT_RGMII_OOB_CTRL, oob);
            g.set_delay(delay);
            fake.plug(partner);
            assert_eq!(g.poll_link(), Ok(Link::Up { mbps, full: true }));
            assert_eq!(fake.reg(reg::UMAC_CMD), extra | bit::CMD_RXEN | bit::CMD_TXEN | speed << bit::CMD_SPEED_SHIFT);
            assert_eq!(fake.reg(reg::EXT_RGMII_OOB_CTRL), extra | bit::OOB_RGMII_LINK | bit::OOB_RGMII_MODE_EN
                | if delay == Delay::NoIdMode { bit::OOB_ID_MODE_DISABLE } else { 0 });
            g.send(&frame([0xff; 6], 60, 0)).unwrap();
            assert_eq!(fake.st.borrow().wire.len(), 1);
            assert_eq!(fake.st.borrow().garbled, 0);
        }
    }
}
