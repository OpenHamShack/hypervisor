use c674x::{
    execute::Bus,
    ic7300::{FpgaStream, RECEIVE_LANES, SampleFrame, StreamError},
    machine::{L1_BYTES, L2_BYTES, Machine},
};

#[test]
fn identity_uses_ascii_nibbles_and_repeats_with_auxiliary_status() {
    let mut stream = FpgaStream::new(*b"13572468").unwrap();
    stream.set_auxiliary([10, 1]).unwrap();
    // Synthetic tag: reply halves F7 31 33 35 and F8 32 34 36.
    let expected = [7, 3, 1, 3, 3, 3, 5, 8, 3, 2, 3, 4, 3, 6, 10, 1];
    for _ in 0..2 {
        for (index, nibble) in expected.into_iter().enumerate() {
            let [left, right] = stream.frame(SampleFrame::default());
            assert_eq!(left.active, RECEIVE_LANES);
            assert_eq!(right.active, RECEIVE_LANES);
            assert_eq!(left.words[3], ((index << 4) | nibble) as u32);
            assert_eq!(right.words, [0; 16]);
        }
    }
    assert_eq!(stream.set_auxiliary([16, 0]), Err(StreamError::Status));
    assert!(matches!(
        FpgaStream::new(*b"135?2468"),
        Err(StreamError::Identity)
    ));
    stream.set_auxiliary([0, 0]).unwrap();
    for index in 0..16 {
        let slots = stream.frame(SampleFrame::default());
        if index >= 14 {
            assert_eq!(slots[0].words[3], index << 4);
        }
    }
}

#[test]
fn samples_stay_on_their_wires_and_control_stays_out_of_sample_bits() {
    let mut stream = FpgaStream::new(*b"13572468").unwrap();
    let samples = SampleFrame {
        fpga: [0x812345ff, 0x7edcbaff],
        cpu_audio: [0x123456ff, 0xfedcbaff],
        cpu_reserved: [0x0a1b2cff, 0x3d4e5fff],
    };
    for index in 0..32 {
        let slots = stream.frame(samples);
        for (side, slot) in slots.iter().enumerate() {
            for lane in 0..16 {
                match lane {
                    3 => assert_eq!(slot.words[lane] & !255, samples.fpga[side] & !255),
                    5 => assert_eq!(slot.words[lane], samples.cpu_audio[side] & !255),
                    7 => assert_eq!(slot.words[lane], samples.cpu_reserved[side] & !255),
                    _ => assert_eq!(slot.words[lane], 0),
                }
            }
        }
        assert_eq!(slots[0].words[3] >> 4 & 15, index & 15);
        assert_eq!(slots[1].words[3] & 255, 0);
    }
}

#[test]
fn sample_frames_drive_linked_dma_and_alternate_buffers_without_host_writes() {
    let mut l2 = vec![0; L2_BYTES];
    let mut p = vec![0; L1_BYTES];
    let mut d = vec![0; L1_BYTES];
    let mut bus = Machine::new(&mut l2, &mut p, &mut d).unwrap();
    for n in [3, 5, 7] {
        bus.store(0x01d00180 + n * 4, 4, 2).unwrap();
    }
    bus.store(0x01d00060, 4, 31).unwrap();
    // Three words per slot, sixteen slots per block. Link templates alternate
    // buffers, matching hardware event geometry without any guest PC hooks.
    for (param, dest, link, tcc) in [
        (0, 0x00810000, 0x4040, 5),
        (2, 0x00811000, 0x4060, 6),
        (3, 0x00810000, 0x4040, 5),
    ] {
        let words = [
            (1 << 20) | tcc << 12,
            0x01d02000,
            12 | 16 << 16,
            dest,
            12 << 16,
            link,
            0,
            1,
        ];
        for (n, word) in words.into_iter().enumerate() {
            bus.store(0x01c04000 + param * 32 + n as u32 * 4, 4, word as u64)
                .unwrap();
        }
    }
    bus.store(0x01c01030, 4, 1).unwrap();
    let mut stream = FpgaStream::new(*b"13572468").unwrap();
    let mut previous = Vec::new();
    for block in 0..3 {
        let dest = if block & 1 == 0 {
            0x00810000
        } else {
            0x00811000
        };
        let other = if block & 1 == 0 {
            0x00811000
        } else {
            0x00810000
        };
        let mut expected = Vec::new();
        for frame in 0..8 {
            let seed = (block * 8 + frame + 1) << 16;
            let slots = stream.frame(SampleFrame {
                fpga: [seed, seed + 256],
                cpu_audio: [seed + 512, seed + 768],
                cpu_reserved: [seed + 1024, seed + 1280],
            });
            for (side, slot) in slots.iter().enumerate() {
                bus.receive_slot(0, side == 0, slot).unwrap();
                expected.extend([slot.words[3], slot.words[5], slot.words[7]]);
                if frame != 7 || side != 1 {
                    assert_eq!(bus.load(0x01c01068, 4).unwrap(), 0);
                }
            }
        }
        assert_eq!(bus.load(0x01c01068, 4).unwrap(), 1 << (5 + (block & 1)));
        for (n, word) in expected.iter().enumerate() {
            assert_eq!(bus.load(dest + n as u32 * 4, 4).unwrap(), *word as u64);
        }
        for (n, word) in previous.iter().enumerate() {
            assert_eq!(bus.load(other + n as u32 * 4, 4).unwrap(), *word as u64);
        }
        previous = expected;
        bus.store(0x01c01070, 4, 0x60).unwrap();
        assert_eq!(bus.load(0x01d00080, 4).unwrap() & 33, 0);
    }
}

#[test]
fn rational_sample_clock_has_no_ten_second_drift() {
    use c674x::ic7300::{FRAME_HZ, SampleClock};
    assert!(SampleClock::new(FRAME_HZ * 2 - 1).is_none());
    // A deliberately nonintegral ratio, using small clocks to keep this
    // architectural clock test cheap. Check every slot's deadline as well.
    let hz = 1_000_003u32;
    let mut clock = SampleClock::new(hz).unwrap();
    let mut slots = 0u64;
    for cycle in 1..=hz as u64 * 10 {
        if clock.tick() {
            slots += 1;
            assert_eq!(cycle, (slots * hz as u64).div_ceil((FRAME_HZ * 2) as u64));
        }
    }
    assert_eq!(slots, FRAME_HZ as u64 * 20);
}
