//! Behaviour against synthetic descriptors and the independent xHCI/USB
//! model, including DMA serviced later than the producer's doorbell.
#![allow(dead_code)] // support/xhci_model.rs has more than any one test uses
extern crate alloc;
include!("support/xhci_model.rs");
use vl805::{
    audio::{self, Pcm, Player, Progress},
    audio_tree::{Discovery, Event as DiscoveryEvent},
    tree,
};

fn start<'a>(fake: &'a Fake, mem: &'a mut Memory) -> Xhci<'a, Fake, NoCache, Fake> {
    let mut x = Xhci::new(fake, &NoCache, fake, BASE, mem).unwrap();
    x.start().unwrap();
    x
}
fn device<D: xhci::Dma>(fake: &Fake, x: &mut Xhci<Fake, D, Fake>) -> tree::Addressed {
    let w = tree::walk(x, &mut String::new(), &|d| d.vendor == 0x0d8c).unwrap();
    let d = w.first().unwrap();
    assert!(fake.st.borrow().audio.is_some());
    d
}
fn ready<D: xhci::Dma>(fake: &Fake, x: &mut Xhci<Fake, D, Fake>, p: &mut Player) {
    for _ in 0..100 {
        match p.step(x, &mut || Some(4000)) {
            Progress::Selected(_) => p.start(),
            Progress::Ready(_) => return,
            Progress::Pending => {}
            other => panic!("setup: {other:?}"),
        }
        fake.audio_tick(1);
    }
    panic!("setup did not finish");
}
fn fix_length(d: &mut [u8]) {
    let len = d.len() as u16;
    d[2..4].copy_from_slice(&len.to_le_bytes());
}
fn offset(d: &[u8], ty: u8, sub: u8) -> usize {
    let mut i = 0;
    while i < d.len() {
        if d[i + 1] == ty && d[i + 2] == sub && !(ty == 0x24 && sub == 2 && d[i] == 12) {
            return i;
        }
        i += d[i] as usize;
    }
    panic!("descriptor missing");
}

#[test]
fn cm108_style_playback_wins_even_when_microphone_comes_first() {
    let f = audio::parse(&audio_configuration(48_000, 2, true, false), Speed::Full).unwrap();
    assert_eq!(
        (f.interface, f.alternate, f.endpoint, f.channels, f.rate),
        (1, 1, 1, 2, 48_000)
    );
    assert_eq!((f.control, f.terminal, f.interval), (0, 1, 3));
}
#[test]
fn only_44100_or_mono_and_continuous_ranges_are_usable() {
    for (r, ch) in [(44_100, 2), (44_100, 1), (48_000, 1), (32_000, 2)] {
        let f = audio::parse(&audio_configuration(r, ch, false, false), Speed::Full).unwrap();
        assert_eq!((f.rate, f.channels), (r, ch));
    }
    let mut d = audio_configuration(48_000, 2, false, false);
    let i = offset(&d, 0x24, 2);
    d.splice(
        i..i + 11,
        [14, 0x24, 2, 1, 2, 2, 16, 0, 0x00, 0x7d, 0, 0x80, 0xbb, 0],
    );
    fix_length(&mut d);
    assert_eq!(audio::parse(&d, Speed::Full).unwrap().rate, 48_000);
}
#[test]
fn nearest_discrete_rate_and_best_alt_are_selected() {
    let mut d = audio_configuration(44_100, 2, false, false);
    let i = offset(&d, 0x24, 2);
    d[i] = 14;
    d[i + 7] = 2;
    d.splice(i + 11..i + 11, [0x80, 0xbb, 0]);
    let ep = offset(&d, 5, 1);
    d[ep + 4..ep + 6].copy_from_slice(&196u16.to_le_bytes());
    fix_length(&mut d);
    assert_eq!(audio::parse(&d, Speed::Full).unwrap().rate, 48_000);
    // Add an exact 48k mono alt: stereo at 48k remains preferable.
    let mut mono = audio_configuration(48_000, 1, false, false);
    let start = offset(&mono, 4, 1);
    mono[start + 9 + 3] = 2;
    d.extend_from_slice(&mono[start + 9..]);
    fix_length(&mut d);
    assert_eq!(audio::parse(&d, Speed::Full).unwrap().channels, 2);
}
#[test]
fn capture_uac2_bad_sizes_and_truncation_never_open_a_pipe() {
    let good = audio_configuration(48_000, 2, true, false);
    for n in 0..good.len() {
        assert!(
            audio::parse(&good[..n], Speed::Full).is_none(),
            "prefix {n}"
        );
    }
    let playback = offset(&good, 4, 1);
    let mut capture = good[..playback].to_vec();
    fix_length(&mut capture);
    assert!(audio::parse(&capture, Speed::Full).is_none());
    let mut bad = good.clone();
    let i = offset(&bad, 0x24, 1);
    bad[i + 4] = 2;
    assert!(audio::parse(&bad, Speed::Full).is_none(), "UAC2 AC header");
    let mut bad = audio_configuration(48_000, 2, false, false);
    let i = offset(&bad, 0x24, 2);
    bad[i + 5] = 3;
    assert!(audio::parse(&bad, Speed::Full).is_none(), "packed PCM24");
    let mut bad = audio_configuration(48_000, 2, false, false);
    let i = offset(&bad, 5, 1);
    bad[i + 4] = 1;
    bad[i + 5] = 0;
    assert!(audio::parse(&bad, Speed::Full).is_none(), "bandwidth");
    let mut bad = audio_configuration(48_000, 2, false, false);
    bad[9] = 0;
    assert!(audio::parse(&bad, Speed::Full).is_none(), "zero length");
    let mut bad = audio_configuration(48_000, 2, false, false);
    bad.extend([2, 5]);
    fix_length(&mut bad);
    assert!(
        audio::parse(&bad, Speed::Full).is_none(),
        "short extra endpoint"
    );
    let mut bad = audio_configuration(48_000, 2, false, false);
    let i = offset(&bad, 5, 1);
    bad[i + 3] = 5;
    assert!(
        audio::parse(&bad, Speed::Full).is_none(),
        "async sink without feedback"
    );
}
#[test]
fn exact_fractional_packet_cadence_and_linear_resampling() {
    for ch in [1, 2] {
        let f = audio::parse(&audio_configuration(44_100, ch, false, false), Speed::Full).unwrap();
        let mut p = Pcm::new();
        let mut out = [0; 1024];
        let mut samples = 0i32;
        let mut total = 0;
        for _ in 0..1000 {
            let n = p.packet(f, 0, &mut out, &mut || {
                let s = samples;
                samples += 1;
                Some(s as i16)
            });
            assert!(n == 44 * ch as usize * 2 || n == 45 * ch as usize * 2);
            if total == 0 {
                assert_eq!(
                    i16::from_le_bytes([out[2 * ch as usize], out[2 * ch as usize + 1]]),
                    1
                );
            }
            if ch == 2 {
                for frame in out[..n].chunks_exact(4) {
                    assert_eq!(&frame[..2], &frame[2..]);
                }
            }
            total += n / (ch as usize * 2);
        }
        assert_eq!(total, 44_100);
        assert!((48_000..=48_002).contains(&samples));
        assert_eq!(p.missing, 0);
    }
    let f = audio::parse(&audio_configuration(48_000, 2, false, false), Speed::Full).unwrap();
    let mut p = Pcm::new();
    let mut out = [0xff; 1024];
    let n = p.packet(f, 0, &mut out, &mut || None);
    assert_eq!(n, 192);
    assert!(out[..n].iter().all(|b| *b == 0));
    assert!(p.missing >= 48);
}
#[test]
fn queued_setup_waits_without_blocking_and_never_touches_capture_features() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    fake.st.borrow_mut().hold_controls = true;
    let before = fake.now.get();
    assert_eq!(p.step(&mut x, &mut || Some(1)), Progress::Pending);
    assert_eq!(p.step(&mut x, &mut || Some(1)), Progress::Pending);
    assert!(fake.now.get() - before < 1000, "no synchronous timeout");
    x.noop().unwrap(); // another client progresses while EP0 is pending
    fake.st.borrow_mut().hold_controls = false;
    fake.run_transfers(d.slot as usize, 1);
    ready(&fake, &mut x, &mut p);
    let st = fake.st.borrow();
    let a = st.audio.as_ref().unwrap();
    assert_eq!(
        a.requests
            .iter()
            .filter(|(s, _)| s.request_type == 1 && s.request == 11)
            .count(),
        1
    );
    assert_eq!(
        a.requests
            .iter()
            .filter(|(s, _)| s.request_type == 0x21)
            .count(),
        6
    );
    assert_eq!(
        a.requests
            .iter()
            .filter(|(s, _)| s.request_type == 0x22)
            .count(),
        1
    );
}
#[test]
fn isoch_dma_wrap_and_underrun_resume_with_future_frames() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    fake.now
        .set((fake.now.get() / 2_048_000 + 1) * 2_048_000 - 8_000);
    for _ in 0..120 {
        assert_eq!(p.step(&mut x, &mut || Some(12345)), Progress::Pending);
        fake.audio_tick(1);
    }
    fake.audio_tick(80); // starve the polled consumer, then replenish
    assert_eq!(p.step(&mut x, &mut || None), Progress::Pending);
    assert!(p.underruns > 0);
    assert!(p.pcm.missing > 0);
    for _ in 0..40 {
        fake.audio_tick(1);
        assert_eq!(p.step(&mut x, &mut || Some(-12345)), Progress::Pending);
    }
    let st = fake.st.borrow();
    let a = st.audio.as_ref().unwrap();
    assert!(
        a.frames.iter().any(|f| *f > 2040) && a.frames.iter().any(|f| *f < 8),
        "11-bit frame wrap"
    );
    assert!(a.packets.len() > 100);
    assert!(
        a.packets.iter().take(50).all(|(_, b)| b.len() == 192
            && b.chunks_exact(2)
                .all(|s| i16::from_le_bytes([s[0], s[1]]) == 12345)),
        "DMA bytes survive until service"
    );
    assert_eq!(x.dropped_events(), 0);
}
#[test]
fn configure_command_is_polled_and_missed_service_retires_only_its_td() {
    let fake = Fake::audio(48_000, 1, false, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let f = audio::parse(&audio_configuration(48_000, 1, false, false), Speed::Full).unwrap();
    x.control(d.slot, usb::set_configuration(1), &mut [])
        .unwrap();
    x.control(d.slot, Setup::new(1, 11, 1, 1, 0), &mut [])
        .unwrap();
    fake.st.borrow_mut().hold_commands = true;
    let c = x
        .isoch_configure_start(0, d.slot, f.endpoint_setup())
        .unwrap();
    assert!(x.command_poll(c).is_none());
    fake.st.borrow_mut().hold_commands = false;
    fake.run_commands();
    x.command_poll(c).unwrap().unwrap();
    x.isoch_start(0, &[42; 96], 0).unwrap();
    x.isoch_start(0, &[43; 96], 0).unwrap();
    let td = fake
        .st
        .borrow_mut()
        .audio
        .as_mut()
        .unwrap()
        .pending
        .remove(0);
    fake.post_transfer_event(td.slot, td.dci, td.trb, td.len as u32, 23);
    assert_eq!(x.isoch_poll(0, &mut []), Some(Err(xhci::Error::Code(23))));
    assert_eq!(x.isoch_pending(0), 1);
    fake.audio_tick(10);
    assert_eq!(x.isoch_poll(0, &mut []), Some(Ok(96)));
}
#[test]
fn feedback_is_a_clock_pipe_and_cannot_become_microphone_capture() {
    let fake = Fake::audio(44_100, 2, true, true);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    for _ in 0..150 {
        assert_eq!(p.step(&mut x, &mut || Some(777)), Progress::Pending);
        fake.audio_tick(1);
    }
    let st = fake.st.borrow();
    let a = st.audio.as_ref().unwrap();
    assert!(a.packets.iter().any(|(_, b)| b.len() == 176));
    assert!(a.packets.iter().any(|(_, b)| b.len() == 180));
    assert_eq!(
        st.slots[d.slot as usize].eps[7].dequeue, 0,
        "microphone EP3 IN never configured"
    );
}
#[test]
fn cooperative_hotplug_fences_dma_and_reuses_the_slot() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let mut tree = Discovery::new();
    let mut player: Option<Player> = None;
    let mut slots = Vec::new();
    let mut gone = Vec::new();
    for turn in 0..2400 {
        if turn == 700 {
            fake.unplug();
        }
        if turn == 1100 {
            fake.plug();
        }
        if let Some(event) = tree.step(&mut x) {
            match event {
                DiscoveryEvent::Device(d) => {
                    assert_eq!(d.descriptor.vendor, 0x0d8c);
                    assert_eq!(tree.port_path(d), Some((d.root_port, KEYBOARD_PORT as u32)));
                    slots.push(d.slot);
                    player = Some(Player::new(d.slot, d.speed, 1));
                }
                DiscoveryEvent::Gone(slot) => {
                    gone.push(slot);
                    player = None;
                }
                DiscoveryEvent::Failed(e) => panic!("discovery {e:?}"),
            }
        }
        if let Some(p) = player.as_mut() {
            match p.step(&mut x, &mut || Some(99)) {
                Progress::Selected(_) => p.start(),
                Progress::Pending | Progress::Ready(_) => {}
                other => panic!("{other:?}"),
            }
        }
        fake.audio_tick(1);
    }
    assert_eq!(slots.len(), 2);
    assert_eq!(gone, vec![slots[0]]);
    assert_eq!(slots[0], slots[1]);
    assert!(player.unwrap().packets > 100);
    assert_eq!(x.dropped_events(), 0);
}
#[test]
fn discovery_returns_to_caller_while_a_hub_control_is_delayed() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let mut tree = Discovery::new();
    fake.st.borrow_mut().hold_controls = true;
    for _ in 0..30 {
        assert!(tree.step(&mut x).is_none());
        fake.now.set(fake.now.get() + 10_000);
    }
    // Root reset and Address Device succeeded; the descriptor is queued.
    let before = fake.now.get();
    for _ in 0..30 {
        assert!(tree.step(&mut x).is_none());
    }
    assert!(fake.now.get() - before < 20_000);
    x.noop().unwrap();
}

#[test]
fn capture_only_device_is_released_before_configuration_or_streaming() {
    let fake = Fake::audio(48_000, 2, true, false);
    {
        let mut st = fake.st.borrow_mut();
        let a = st.audio.as_mut().unwrap();
        let end = offset(&a.configuration, 4, 1);
        a.configuration.truncate(end);
        fix_length(&mut a.configuration);
    }
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    let mut unsupported = false;
    for _ in 0..30 {
        match p.step(&mut x, &mut || panic!("capture must not consume PCM")) {
            Progress::Unsupported => {
                unsupported = true;
                break;
            }
            Progress::Pending => {}
            other => panic!("capture-only probe: {other:?}"),
        }
    }
    assert!(unsupported);
    let st = fake.st.borrow();
    let a = st.audio.as_ref().unwrap();
    assert!(!a.configured);
    assert!(a.requests.iter().all(|(s, _)| s.request == 6));
    assert!(a.pending.is_empty());
}

#[test]
fn full_iso_ring_keeps_every_dma_buffer_until_completion() {
    let fake = Fake::audio(48_000, 1, false, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let f = audio::parse(&audio_configuration(48_000, 1, false, false), Speed::Full).unwrap();
    x.control(d.slot, usb::set_configuration(1), &mut [])
        .unwrap();
    x.control(d.slot, Setup::new(1, 11, 1, 1, 0), &mut [])
        .unwrap();
    let c = x
        .isoch_configure_start(0, d.slot, f.endpoint_setup())
        .unwrap();
    x.command_poll(c).unwrap().unwrap();
    for i in 0..xhci::isoch::ISO_DEPTH {
        x.isoch_start(0, &[i as u8; 96], 0).unwrap();
    }
    assert!(!x.isoch_has_room(0));
    assert!(x.isoch_start(0, &[255; 96], 0).is_err());
    fake.audio_tick(50);
    x.noop().unwrap(); // stash every TD while another client runs
    for _ in 0..xhci::isoch::ISO_DEPTH {
        assert_eq!(x.isoch_poll(0, &mut []), Some(Ok(96)));
    }
    assert_eq!(x.isoch_poll(0, &mut []), Some(Err(xhci::Error::Code(14))));
    assert!(x.isoch_has_room(0));
    let st = fake.st.borrow();
    for (i, (_, b)) in st.audio.as_ref().unwrap().packets.iter().enumerate() {
        assert_eq!(b, &vec![i as u8; 96]);
    }
    assert_eq!(x.dropped_events(), 0);
}

#[cfg(feature = "usb-audio-diag")]
#[test]
fn completion_histogram_is_signed_and_wraps_at_2048_frames() {
    let mut d = xhci::isoch::Diagnostics::default();
    for (now, frame) in [
        (2045, 1),
        (2047, 0),
        (0, 0),
        (0, 2047),
        (6, 2047),
        (30, 2047),
        (31, 2047),
    ] {
        d.record(now, frame);
    }
    assert_eq!(d.frames, [1; 7]);
    assert_eq!(d.completions, 7);
}

#[cfg(feature = "usb-audio-diag")]
#[test]
fn diagnostics_read_output_context_and_probe_playback_mute_without_blocking_pcm() {
    for outcome in [0, 1, 2] {
        // success, no completion, STALL
        let fake = Fake::audio(48_000, 2, true, false);
        let mut mem = memory();
        let mut x = start(&fake, &mut mem);
        let d = device(&fake, &mut x);
        let mut p = Player::new(d.slot, d.speed, 1);
        ready(&fake, &mut x, &mut p);
        assert_eq!(p.diagnostics.ep_configured, 1);
        if outcome == 1 {
            fake.st.borrow_mut().hold_controls = true;
        }
        if outcome == 2 {
            fake.st.borrow_mut().audio.as_mut().unwrap().mute_stall = true;
        }
        // Hardware changes the output context independently of its input.
        let output = fake.st.borrow().slots[d.slot as usize].output;
        wr32(output + (2 * CTX * 4) as u64, 4); // Error (diagnostic only)
        for _ in 0..3400 {
            assert_eq!(p.step(&mut x, &mut || Some(234)), Progress::Pending);
            fake.audio_tick(1);
        }
        assert_eq!(p.diagnostics.ep_state, 4);
        assert!((990..=1010).contains(&p.diagnostics.completions_per_second));
        assert!(p.packets > 3300, "control failure must not stop PCM");
        assert_eq!(
            x.isoch_diagnostics(0).frames.iter().sum::<u32>(),
            p.packets as u32
        );
        match outcome {
            0 => {
                assert!(p.diagnostics.mute_ok >= 2);
                assert_eq!(p.diagnostics.mute, 0);
            }
            1 => {
                assert!(p.diagnostics.mute_timeout >= 1);
                assert_eq!(p.diagnostics.mute, 258);
            }
            _ => {
                assert!(
                    p.diagnostics.mute_error >= 2,
                    "retry after fenced EP0 recovery"
                );
                assert_eq!(p.diagnostics.mute, 259);
            }
        }
    }
}

#[cfg(feature = "usb-audio-diag")]
#[test]
fn hub_observations_report_status_and_change_words_once_per_change() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let mut tree = Discovery::new();
    let mut observations = Vec::new();
    for turn in 0..2300 {
        if let Some(DiscoveryEvent::Device(d)) = tree.step(&mut x) {
            tree.watch_audio(d);
        }
        if let Some(v) = tree.take_port_change() {
            observations.push(v);
        }
        assert!(tree.take_port_change().is_none());
        if turn == 1200 {
            fake.st.borrow_mut().hub.change[KEYBOARD_PORT as usize] |= 2;
        }
        fake.audio_tick(1);
    }
    assert_eq!(observations.len(), 2);
    assert_eq!(observations[0].status, 0x103);
    assert_eq!(observations[0].change, 0);
    assert_eq!(observations[1].change, 2);
    assert_eq!(observations[1].port, KEYBOARD_PORT);
}

#[test]
fn runtime_setup_order_changes_both_data_and_feedback_configuration() {
    for feedback in [false, true] {
        for before in [false, true] {
            let fake = Fake::audio(48_000, 2, true, feedback);
            let mut mem = memory();
            let mut x = start(&fake, &mut mem);
            let d = device(&fake, &mut x);
            let mut p = Player::new(d.slot, d.speed, 1);
            p.options.configure_first = before;
            ready(&fake, &mut x, &mut p);
            let order = fake.st.borrow().audio.as_ref().unwrap().order.clone();
            let configs = if feedback { 2 } else { 1 };
            assert_eq!(order.iter().filter(|s| **s == "configure").count(), configs);
            if before {
                assert_eq!(order.last(), Some(&"set-interface"));
            } else {
                assert_eq!(order.first(), Some(&"set-interface"));
            }
            for _ in 0..40 {
                p.step(&mut x, &mut || Some(44));
                fake.audio_tick(1);
            }
            assert!(p.packets > 20);
        }
    }
}

#[test]
fn prewritten_link_survives_speculative_cache_across_many_laps() {
    for guard in [false, true] {
        for prewrite in [false, true] {
            let fake = Fake::audio(48_000, 1, false, false);
            let mut mem = memory();
            let mut x = start(&fake, &mut mem);
            let d = device(&fake, &mut x);
            let mut p = Player::new(d.slot, d.speed, 1);
            p.options.depth = 8;
            p.options.link_prewrite = prewrite;
            p.options.cache_guard = guard;
            ready(&fake, &mut x, &mut p);
            {
                let mut st = fake.st.borrow_mut();
                let a = st.audio.as_mut().unwrap();
                a.prefetch_link = true;
                a.segment_trbs = if guard { 28 } else { 32 };
            }
            for _ in 0..400 {
                assert_eq!(p.step(&mut x, &mut || Some(4567)), Progress::Pending);
                assert!(x.isoch_pending(0) <= 8);
                fake.audio_tick(1);
            }
            if prewrite {
                assert!(p.packets > 380, "cache guard={guard}");
            } else {
                assert!(p.packets < 40, "fault must catch the late link");
            }
        }
    }
}

#[test]
fn ten_seconds_have_exactly_10000_consecutive_packets_at_either_rate_and_channel_count() {
    for hz in [48_000, 44_100] {
        for channels in [1, 2] {
            let fake = Fake::audio(hz, channels, true, false);
            let mut mem = memory();
            let mut x = start(&fake, &mut mem);
            let d = device(&fake, &mut x);
            let mut p = Player::new(d.slot, d.speed, 1);
            ready(&fake, &mut x, &mut p);
            // Clock reads cost no simulated time: exactly 10,000 USB
            // frames, across five 11-bit wraps, with bursty software polls.
            fake.clock_step.set(0);
            fake.now.set(2040 * 1000);
            assert_eq!(p.step(&mut x, &mut || Some(1234)), Progress::Pending);
            assert_eq!(x.isoch_queued_frames(0), 24);
            let first = fake.st.borrow().audio.as_ref().unwrap().pending[0].due;
            fake.now.set((first - 1) * 1000);
            for frame in 0..10_000 {
                fake.audio_tick(1);
                if frame % 4 == 0 || frame == 9999 {
                    assert_eq!(p.step(&mut x, &mut || Some(1234)), Progress::Pending);
                }
            }
            assert_eq!((p.packets, p.underruns, p.missed), (10_000, 0, 0));
            assert_eq!(p.pcm.missing, 0);
            let st = fake.st.borrow();
            let a = st.audio.as_ref().unwrap();
            assert_eq!(a.asap_seen, 0);
            assert_eq!(a.packets.len(), 10_000);
            let mut total = 0;
            for (i, (frame, bytes)) in a.packets.iter().enumerate() {
                assert_eq!(*frame, ((first + i as u64) & 2047) as u16, "no gaps or duplicate frames");
                let samples = if hz == 48_000 { 48 } else if i % 10 == 9 { 45 } else { 44 };
                assert_eq!(bytes.len(), samples * channels as usize * 2);
                assert!(bytes.chunks_exact(2).all(|s| i16::from_le_bytes([s[0], s[1]]) == 1234));
                total += samples;
            }
            assert_eq!(total, hz as usize * 10);
            assert_eq!(x.dropped_events(), 0);
            #[cfg(feature = "usb-audio-diag")]
            assert_eq!(p.diagnostics.completions_per_second, 1000);
        }
    }
}

#[test]
fn early_completion_bursts_cannot_advance_pcm_without_usb_frames() {
    let fake = Fake::audio(48_000, 2, false, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    fake.clock_step.set(0);
    fake.now.set(2040 * 1000);
    let mut consumed = 0;
    let mut source = || { consumed += 1; Some(23) };
    assert_eq!(p.step(&mut x, &mut source), Progress::Pending);
    let early = core::mem::take(&mut fake.st.borrow_mut().audio.as_mut().unwrap().pending);
    assert_eq!(early.len(), 24);
    for td in early {
        fake.post_transfer_event(td.slot, td.dci, td.trb, 0, code::SUCCESS);
    }
    for _ in 0..100 {
        assert_eq!(p.step(&mut x, &mut source), Progress::Pending);
        assert_eq!(x.isoch_pending(0), 0);
    }
    assert_eq!(fake.st.borrow().audio.as_ref().unwrap().frames.len(), 24);
    // Advance three USB frames, even with every previous TD retired:
    // precisely three new frames may now consume PCM.
    fake.audio_tick(3);
    assert_eq!(p.step(&mut x, &mut source), Progress::Pending);
    let st = fake.st.borrow();
    let frames = &st.audio.as_ref().unwrap().frames;
    assert_eq!(frames.len(), 27);
    for pair in frames.windows(2) {
        assert_eq!(pair[1], (pair[0] + 1) & 2047);
    }
    assert_eq!(consumed, 27 * 48 + 2);
}

#[test]
fn asap_options_are_rejected_before_streaming() {
    let fake = Fake::audio(48_000, 2, false, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    p.options.asap = true;
    assert!(matches!(p.step(&mut x, &mut || panic!("no PCM")), Progress::Failed(_)));
    assert!(fake.st.borrow().audio.as_ref().unwrap().pending.is_empty());
}

#[test]
fn cache_guard_keeps_ep0_and_isoch_prefetch_inside_their_own_storage() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    p.options.cache_guard = true;
    p.options.depth = 20;
    p.options.link_prewrite = true;
    ready(&fake, &mut x, &mut p);
    let ring = fake.st.borrow().slots[d.slot as usize].eps[2].dequeue & !511;
    let ep0 = fake.st.borrow().slots[d.slot as usize].eps[1].dequeue & !511;
    for _ in 0..2500 {
        assert_eq!(p.step(&mut x, &mut || Some(1234)), Progress::Pending);
        fake.audio_tick(1);
    }
    assert!(p.packets > 2400);
    assert_eq!(trb::ty(read_trb(ring + 27 * 16)[3]), trb::LINK);
    assert_eq!(trb::ty(read_trb(ep0 + 27 * 16)[3]), trb::LINK);
    for base in [ring, ep0] {
        for i in 28..32 {
            assert_eq!(read_trb(base + i * 16), [0; 4]);
        }
    }
}

#[test]
fn tt_guard_defers_a_vulnerable_control_doorbell_without_waiting() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    x.audio_tt_guard(true);
    fake.now.set(10_000_875); // uFrame 7
    let before = fake.now.get();
    x.control_start(d.slot, usb::get_descriptor(1, 0, 18), &[0; 18])
        .unwrap();
    assert!(fake.now.get() - before <= 125, "one clock read, no wait");
    let requests = fake.st.borrow().audio.as_ref().unwrap().requests.len();
    assert!(x.control_poll(d.slot, &mut [0; 18]).is_none());
    assert_eq!(
        fake.st.borrow().audio.as_ref().unwrap().requests.len(),
        requests
    );
    fake.now.set(10_001_000); // next frame, no blocking sleep
    assert_eq!(x.control_poll(d.slot, &mut [0; 18]), Some(Ok(18)));
    assert_eq!(
        fake.st.borrow().audio.as_ref().unwrap().requests.len(),
        requests + 1
    );
}

#[test]
fn recovery_reenumerates_port_faults_and_keeps_dma_until_disable_completes() {
    // Connection stays present in every case. Include loss of enable
    // without a change bit and every non-connection USB2 change bit.
    for fault in [0, 2, 4, 8, 16] {
        for recover in [false, true] {
            let fake = Fake::audio(48_000, 2, true, false);
            let mut mem = memory();
            let mut x = start(&fake, &mut mem);
            let mut tree = Discovery::new();
            tree.recover_audio_port(recover);
            let mut devices = Vec::new();
            let mut gone = Vec::new();
            let mut hold_slot = 0;
            for turn in 0..2600 {
                if turn == 1000 {
                    let mut st = fake.st.borrow_mut();
                    st.hub.enabled[KEYBOARD_PORT as usize] = false;
                    st.hub.change[KEYBOARD_PORT as usize] |= fault;
                    if fault == 4 || fault == 8 {
                        st.hub.status_extra[KEYBOARD_PORT as usize] |= fault;
                    }
                    st.hold_commands = true;
                }
                if turn == 1400 {
                    let mut st = fake.st.borrow_mut();
                    if recover {
                        assert_ne!(hold_slot, 0);
                        assert!(st.slots[hold_slot].enabled, "Disable Slot still pending");
                    }
                    st.hold_commands = false;
                    st.hub.status_extra[KEYBOARD_PORT as usize] &= !8; // over-current clears
                    drop(st);
                    fake.run_commands();
                }
                match tree.step(&mut x) {
                    Some(DiscoveryEvent::Device(d)) => {
                        tree.watch_audio(d);
                        devices.push(d.slot);
                    }
                    Some(DiscoveryEvent::Gone(slot)) => {
                        hold_slot = slot as usize;
                        gone.push(slot);
                    }
                    Some(DiscoveryEvent::Failed(e)) => panic!("recovery {fault}: {e:?}"),
                    None => {}
                }
                fake.audio_tick(1);
            }
            assert_eq!(
                devices.len(),
                if recover { 2 } else { 1 },
                "fault={fault} recover={recover}"
            );
            assert_eq!(gone.len(), if recover { 1 } else { 0 });
            if recover {
                assert_eq!(devices[0], devices[1]);
            }
        }
    }
}

#[test]
fn explicit_audio_retry_does_not_require_a_connection_change() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let mut tree = Discovery::new();
    let mut devices = Vec::new();
    for turn in 0..2300 {
        if turn == 1000 {
            tree.retry(devices[0]);
        }
        match tree.step(&mut x) {
            Some(DiscoveryEvent::Device(d)) => devices.push(d.slot),
            Some(DiscoveryEvent::Failed(e)) => panic!("{e:?}"),
            _ => {}
        }
        fake.audio_tick(1);
    }
    assert_eq!(devices.len(), 2);
    assert_eq!(devices[0], devices[1]);
}

#[cfg(feature = "usb-audio-diag")]
#[test]
fn mute_probe_respects_absent_master_and_channel_only_controls() {
    for channel in [None, Some(0), Some(1)] {
        let fake = Fake::audio(48_000, 2, true, false);
        {
            let mut st = fake.st.borrow_mut();
            let config = &mut st.audio.as_mut().unwrap().configuration;
            let fu = offset(config, 0x24, 6);
            config[fu + 6..fu + 9].fill(2); // Volume only, no mute.
            if let Some(ch) = channel {
                config[fu + 6 + ch] |= 1;
            }
        }
        let mut mem = memory();
        let mut x = start(&fake, &mut mem);
        let d = device(&fake, &mut x);
        let mut p = Player::new(d.slot, d.speed, 1);
        ready(&fake, &mut x, &mut p);
        for _ in 0..160 {
            p.step(&mut x, &mut || Some(34));
            fake.audio_tick(10);
        }
        let st = fake.st.borrow();
        let probes: Vec<_> = st
            .audio
            .as_ref()
            .unwrap()
            .requests
            .iter()
            .filter(|(s, _)| s.request_type == 0xa1 && s.value >> 8 == 1)
            .map(|(s, _)| *s)
            .collect();
        if let Some(ch) = channel {
            assert!(p.diagnostics.mute_ok > 0);
            assert!(probes.iter().all(|s| s.value == 0x100 + ch as u16));
        } else {
            assert!(probes.is_empty());
            assert_eq!(p.diagnostics.mute, 257);
        }
    }
}

#[cfg(feature = "usb-audio-diag")]
#[test]
fn failed_mute_probe_waits_for_queued_recovery_before_using_ep0_again() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    let initial_reads = fake.st.borrow().audio.as_ref().unwrap().requests.iter()
        .filter(|(s, _)| s.request_type == 0xa1 && s.value >> 8 == 1).count();
    fake.st.borrow_mut().audio.as_mut().unwrap().mute_stall = true;
    fake.st.borrow_mut().hold_commands = true;
    for _ in 0..1000 {
        assert_eq!(p.step(&mut x, &mut || Some(45)), Progress::Pending);
        fake.audio_tick(1);
        if p.diagnostics.mute_error > 0 {
            break;
        }
    }
    assert_eq!(p.diagnostics.mute_error, 1);
    for _ in 0..100 {
        assert_eq!(p.step(&mut x, &mut || Some(45)), Progress::Pending);
        fake.audio_tick(1);
    }
    assert_eq!(
        fake.st
            .borrow()
            .audio
            .as_ref()
            .unwrap()
            .requests
            .iter()
            .filter(|(s, _)| s.request_type == 0xa1 && s.value >> 8 == 1)
            .count(),
        initial_reads + 1
    );
    fake.st.borrow_mut().hold_commands = false;
    fake.st.borrow_mut().audio.as_mut().unwrap().mute_stall = false;
    fake.run_commands();
    for _ in 0..1200 {
        assert_eq!(p.step(&mut x, &mut || Some(45)), Progress::Pending);
        fake.audio_tick(1);
    }
    assert!(p.diagnostics.mute_ok > 0);
    assert_eq!(p.diagnostics.mute_error, 1);
    assert_eq!(p.diagnostics.mute, 0);
    assert!(p.packets > 1200);
}

#[test]
fn synchronization_modes_and_uac1_feedback_descriptor_forms_are_respected() {
    for (attributes, expected) in [(9, audio::Synchronization::Adaptive), (13, audio::Synchronization::Synchronous)] {
        let mut config = audio_configuration(48_000, 2, false, false);
        let ep = offset(&config, 5, 1);
        config[ep + 3] = attributes;
        let f = audio::parse(&config, Speed::Full).unwrap();
        assert_eq!(f.synchronization, expected);
        assert!(f.feedback.is_none());
        // A multi-ms data endpoint cannot meet this player's 1 ms cadence.
        config[ep + 6] = 2;
        assert!(audio::parse(&config, Speed::Full).is_none());
    }
    for attributes in [0x01, 0x11] {
        let mut config = audio_configuration(48_000, 2, false, true);
        let feedback = offset(&config, 5, 0x82);
        config[feedback + 3] = attributes;
        let f = audio::parse(&config, Speed::Full).unwrap();
        assert_eq!(f.synchronization, audio::Synchronization::Asynchronous);
        assert_eq!(f.feedback.unwrap().endpoint, 0x82);
    }
}

#[test]
fn a_fixed_rate_endpoint_without_frequency_control_needs_only_the_correct_alt() {
    let fake = Fake::audio(44_100, 1, false, false);
    {
        let mut st = fake.st.borrow_mut();
        let config = &mut st.audio.as_mut().unwrap().configuration;
        let ep = offset(config, 0x25, 1);
        config[ep + 3] = 0; // one advertised rate, no SET_CUR frequency control
    }
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    let st = fake.st.borrow();
    let a = st.audio.as_ref().unwrap();
    assert_eq!(a.alternate, 1);
    assert!(a.requests.iter().all(|(r, _)| r.request_type != 0x22));
    assert_eq!(p.format.unwrap().rate, 44_100);
}

#[test]
fn feedback_paces_10000_packets_and_resamples_drift_at_full_and_high_speed() {
    for high in [false, true] {
        let fake = Fake::audio(48_000, 2, true, true);
        {
            let mut st = fake.st.borrow_mut();
            if high { st.keyboard_speed = Speed::High; }
            let a = st.audio.as_mut().unwrap();
            a.high_speed = high;
            a.feedback_q16 = Some(48 * 65536 + 16384); // 48.25 samples/ms
            if high {
                let ep = offset(&a.configuration, 5, 1);
                a.configuration[ep + 6] = 4; // HS: 8 microframes
                let fe = offset(&a.configuration, 5, 0x82);
                a.configuration[fe + 4] = 4;
                a.configuration[fe + 6] = 4;
            }
        }
        let mut mem = memory();
        let mut x = start(&fake, &mut mem);
        let d = device(&fake, &mut x);
        assert_eq!(d.speed, if high { Speed::High } else { Speed::Full });
        let mut p = Player::new(d.slot, d.speed, 1);
        ready(&fake, &mut x, &mut p);
        fake.clock_step.set(0);
        fake.now.set(fake.now.get().div_ceil(1000) * 1000);
        let mut consumed = 0u64;
        let mut source = || { consumed += 1; Some(777) };
        assert_eq!(p.step(&mut x, &mut source), Progress::Pending);
        let first = fake.st.borrow().audio.as_ref().unwrap().pending[0].due;
        fake.now.set((first - 1) * 1000);
        for frame in 0..10_000 {
            if frame == 3000 {
                fake.st.borrow_mut().audio.as_mut().unwrap().feedback_q16 = Some(47 * 65536 + 49152);
            }
            if frame == 6000 {
                fake.st.borrow_mut().audio.as_mut().unwrap().feedback_q16 = Some(48 * 65536 + 16384);
            }
            fake.audio_tick(1);
            assert_eq!(p.step(&mut x, &mut source), Progress::Pending);
        }
        assert_eq!((p.packets, p.underruns, p.missed), (10_000, 0, 0));
        assert_eq!(p.feedback_q16(), 48 * 65536 + 16384);
        // About 24 ms remains queued. The source clock stays 48 kHz
        // through both directions of oscillator drift, within two samples.
        assert!(consumed.abs_diff((10_000 + x.isoch_pending(0) as u64) * 48) <= 2, "consumed={consumed}");
        let st = fake.st.borrow();
        let a = st.audio.as_ref().unwrap();
        assert_eq!(a.packets.len(), 10_000);
        for (i, (frame, bytes)) in a.packets.iter().enumerate() {
            assert_eq!(*frame, ((first + i as u64) & 2047) as u16);
            assert!([188, 192, 196].contains(&bytes.len()));
        }
        for (range, expected) in [(100..1100, 48_250), (3200..4200, 47_750), (6200..7200, 48_250)] {
            assert_eq!(a.packets[range].iter().map(|(_, b)| b.len() / 4).sum::<usize>(), expected);
        }
        assert_eq!(a.asap_seen, 0);
        assert_eq!(x.dropped_events(), 0);
    }
}

#[test]
fn corrupt_or_oversize_feedback_cannot_change_the_accepted_clock() {
    let fake = Fake::audio(48_000, 2, false, true);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    fake.clock_step.set(0);
    for q in [0, 96 * 65536, 50 * 65536] { // invalid, >5%, beyond wMaxPacketSize
        fake.st.borrow_mut().audio.as_mut().unwrap().feedback_q16 = Some(q);
        for _ in 0..80 {
            assert_eq!(p.step(&mut x, &mut || Some(3)), Progress::Pending);
            fake.audio_tick(1);
        }
        assert_eq!(p.feedback_q16(), 48 * 65536);
    }
}

#[test]
fn an_empty_pcm_ring_sends_silence_for_every_frame_then_recovers() {
    let fake = Fake::audio(48_000, 2, false, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    fake.clock_step.set(0);
    fake.now.set(2040 * 1000);
    assert_eq!(p.step(&mut x, &mut || None), Progress::Pending);
    let first = fake.st.borrow().audio.as_ref().unwrap().pending[0].due;
    fake.now.set((first - 1) * 1000);
    for frame in 0..120 {
        fake.audio_tick(1);
        assert_eq!(p.step(&mut x, &mut || if frame < 60 { None } else { Some(4321) }), Progress::Pending);
    }
    assert_eq!((p.packets, p.underruns, p.missed), (120, 0, 0));
    assert!(p.pcm.underruns >= 60);
    assert!(p.pcm.missing >= 60 * 48);
    let st = fake.st.borrow();
    let packets = &st.audio.as_ref().unwrap().packets;
    assert_eq!(packets.len(), 120);
    for (i, (frame, bytes)) in packets.iter().enumerate() {
        assert_eq!(*frame, ((first + i as u64) & 2047) as u16);
        assert_eq!(bytes.len(), 192);
    }
    assert!(packets[..60].iter().all(|(_, b)| b.iter().all(|&v| v == 0)));
    assert!(packets[100..].iter().all(|(_, b)| b.chunks_exact(2).all(|v| i16::from_le_bytes([v[0], v[1]]) == 4321)));
}

#[test]
fn packet_tap_reads_the_submitted_dma_allocation_and_stops_at_n() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    // Capture well after startup and after many buffer/ring laps.
    for _ in 0..700 {
        p.step(&mut x, &mut || Some(77));
        fake.audio_tick(1);
    }
    let tap = vl805::audio_tap::PacketTap::new();
    assert!(tap.arm(0).is_err());
    assert!(tap.arm(9).is_err());
    tap.arm(8).unwrap();
    let before = fake.st.borrow().audio.as_ref().unwrap().packets.len();
    for _ in 0..45 {
        assert_eq!(p.step_observed(&mut x, &mut || Some(-12345), Some(&tap)), Progress::Pending);
        fake.audio_tick(1);
    }
    assert_eq!(tap.status(), (8, 8));
    let st = fake.st.borrow();
    let a = st.audio.as_ref().unwrap();
    for i in 0..8 {
        let capture = tap.packet(i).unwrap();
        assert_eq!(capture.endpoint, (d.slot as u32) << 8 | 2);
        assert_eq!(capture.len, 192);
        assert_eq!(capture.address % 1024, 0);
        let bus = a.packets[before..].iter().find(|(f, _)| *f == capture.frame).unwrap();
        assert_eq!(&capture.bytes[..capture.len], bus.1);
        assert!(capture.bytes[..capture.len].iter().any(|b| *b != 0));
    }
    assert!(tap.packet(8).is_none());
    tap.arm(1).unwrap();
    assert!(tap.packet(0).is_none(), "rearm hides old packets");
}

#[test]
fn safe_sine_bypasses_the_radio_and_is_in_the_dma_packets_until_switched_off() {
    for (rate, channels) in [(48_000, 2), (44_100, 1)] {
        let fake = Fake::audio(rate, channels, true, false);
        let mut mem = memory();
        let mut x = start(&fake, &mut mem);
        let d = device(&fake, &mut x);
        let mut p = Player::new(d.slot, d.speed, 1);
        ready(&fake, &mut x, &mut p);
        assert!(p.set_tone(1).is_err());
        p.set_tone(1000).unwrap();
        for _ in 0..1040 {
            assert_eq!(p.step(&mut x, &mut || panic!("tone must bypass radio")), Progress::Pending);
            fake.audio_tick(1);
        }
        let samples: Vec<i16> = fake.st.borrow().audio.as_ref().unwrap().packets.iter()
            .flat_map(|(_, bytes)| bytes.chunks_exact(channels as usize * 2).map(|frame| {
                if channels == 2 { assert_eq!(&frame[..2], &frame[2..]); }
                i16::from_le_bytes([frame[0], frame[1]])
            })).take(rate as usize).collect();
        assert_eq!(samples.len(), rate as usize);
        let crossings = samples.windows(2).filter(|s| s[0] <= 0 && s[1] > 0).count();
        assert!((999..=1001).contains(&crossings), "{crossings} Hz at {rate}");
        let rms = (samples.iter().map(|s| (*s as f64).powi(2)).sum::<f64>() / samples.len() as f64).sqrt();
        assert!((5700.0..5900.0).contains(&rms));
        assert!(samples.iter().all(|s| s.abs() <= 8191));
        assert_eq!(p.pcm.missing, 0);
        p.set_tone(0).unwrap();
        for _ in 0..60 { p.step(&mut x, &mut || Some(1234)); fake.audio_tick(1); }
        assert!(fake.st.borrow().audio.as_ref().unwrap().packets.last().unwrap().1
            .chunks_exact(2).all(|s| i16::from_le_bytes([s[0], s[1]]) == 1234));
    }
}

#[test]
fn feature_controls_query_ranges_unmute_clamp_zero_db_and_read_back() {
    for (min, max, step, expected) in [(-48*256, 0, 256, 0), (-24*256, -3*256, 256, -3*256),
        (-10*256, 4*256, 3*256, -256)] {
        let fake = Fake::audio(48_000, 2, true, false);
        {
            let mut st = fake.st.borrow_mut();
            let a = st.audio.as_mut().unwrap();
            a.volume_min = min; a.volume_max = max; a.volume_res = step;
        }
        let mut mem = memory();
        let mut x = start(&fake, &mut mem);
        let d = device(&fake, &mut x);
        let mut p = Player::new(d.slot, d.speed, 1);
        ready(&fake, &mut x, &mut p);
        assert!(p.controls.ready);
        assert_eq!(p.controls.len, 6);
        for c in &p.controls.controls[..6] {
            assert_eq!(c.initial, Some(if c.volume() { -24*256 } else { 1 }));
            assert_eq!(c.current, Some(if c.volume() { expected } else { 0 }));
            if c.volume() { assert_eq!((c.min, c.max, c.resolution), (Some(min), Some(max), Some(step))); }
            else { assert_eq!((c.min, c.max), (None, None)); }
            assert_eq!(c.errors, 0);
        }
        let st = fake.st.borrow();
        let a = st.audio.as_ref().unwrap();
        assert!(a.requests.iter().filter(|(r, _)| r.request_type & 0x60 == 0x20 && r.index >> 8 != 0)
            .all(|(r, _)| r.index == 0x200), "no capture unit requests");
        for ch in 0..3 {
            for request in 0x81..=0x84 {
                assert!(a.requests.iter().any(|(r, _)| r.request_type == 0xa1 && r.value == 0x200+ch && r.request == request));
            }
        }
    }
}

#[test]
fn runtime_volume_and_mute_apply_to_advertised_channels_without_restarting_audio() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    assert!(p.controls.request_volume(101).is_err());
    for (percent, mute) in [(75, true), (0, false), (100, true), (75, false)] {
        p.controls.request_volume(percent).unwrap();
        p.controls.request_mute(mute);
        for _ in 0..50 { assert_eq!(p.step(&mut x, &mut || Some(2345)), Progress::Pending); fake.audio_tick(1); }
        let st = fake.st.borrow();
        let a = st.audio.as_ref().unwrap();
        assert_eq!(a.mute, [mute as u8; 3]);
        assert_eq!(a.volume, [(-48 + 48 * percent as i16 / 100) * 256; 3]);
        assert!(a.packets.last().unwrap().1.chunks_exact(2).all(|s| i16::from_le_bytes([s[0],s[1]]) == 2345));
    }
    assert!(p.packets > 150);
}

#[test]
fn unsupported_volume_ranges_fence_ep0_then_continue_with_zero_db() {
    let fake = Fake::audio(48_000, 2, false, false);
    fake.st.borrow_mut().audio.as_mut().unwrap().unsupported_range = true;
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    // Recovery adds bounded cooperative command polls to startup.
    for _ in 0..200 {
        match p.step(&mut x, &mut || Some(42)) {
            Progress::Selected(_) => p.start(), Progress::Ready(_) => break,
            Progress::Pending => {}, other => panic!("{other:?}"),
        }
        fake.audio_tick(1);
    }
    assert!(p.controls.ready && !p.controls.failed);
    for c in p.controls.controls[..p.controls.len].iter().filter(|c| c.volume()) {
        assert_eq!((c.min,c.max,c.resolution,c.errors,c.current), (None,None,None,3,Some(0)));
    }
    for _ in 0..50 { p.step(&mut x, &mut || Some(42)); fake.audio_tick(1); }
    assert!(p.packets > 20);
}

#[test]
fn noncoherent_dma_sees_every_later_buffer_and_tap_matches_the_device_image() {
    let fake = Fake::audio(48_000, 2, true, false);
    let image = std::rc::Rc::new(RefCell::new(AudioDmaImage::default()));
    fake.st.borrow_mut().audio.as_mut().unwrap().dma_image = Some(image.clone());
    let dma = AudioDma(image);
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &dma, &fake, BASE, &mut mem).unwrap();
    x.start().unwrap();
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    let tap = vl805::audio_tap::PacketTap::new();
    let mut next = 0i16;
    for ms in 0..1250 {
        if ms == 700 { tap.arm(8).unwrap(); }
        p.step_observed(&mut x, &mut || { let v = next; next = next.wrapping_add(37); Some(v) }, Some(&tap));
        fake.audio_tick(1);
    }
    let st = fake.st.borrow();
    let a = st.audio.as_ref().unwrap();
    let mut expected = 0i16;
    for (_, bytes) in &a.packets {
        for frame in bytes.chunks_exact(4) {
            assert_eq!(&frame[..2], &frame[2..]);
            assert_eq!(i16::from_le_bytes([frame[0], frame[1]]), expected);
            expected = expected.wrapping_add(37);
        }
    }
    assert!(a.packets.len() > 1200, "covers startup, half-second and many ring laps");
    assert_eq!(tap.status(), (8, 8));
    for i in 0..8 {
        let s = tap.packet(i).unwrap();
        let on_bus = a.packets.iter().find(|(f, _)| *f == s.frame).unwrap();
        assert_eq!(&s.bytes[..s.len], on_bus.1);
    }
}

#[test]
fn runtime_feature_failure_waits_for_the_ep0_fence_while_pcm_continues() {
    for delay in [400, 1200] {
        let fake = Fake::audio(48_000, 2, true, false);
        let mut mem = memory();
        let mut x = start(&fake, &mut mem);
        let d = device(&fake, &mut x);
        let mut p = Player::new(d.slot, d.speed, 1);
        ready(&fake, &mut x, &mut p);
        fake.st.borrow_mut().audio.as_mut().unwrap().mute_stall = true;
        fake.st.borrow_mut().hold_commands = true;
        p.controls.request_mute(false);
        for _ in 0..30 { p.step(&mut x, &mut || Some(67)); fake.audio_tick(1); }
        let count = fake.st.borrow().audio.as_ref().unwrap().requests.len();
        for _ in 0..delay { assert_eq!(p.step(&mut x, &mut || Some(67)), Progress::Pending); fake.audio_tick(1); }
        assert!(p.packets > delay - 25);
        assert!(p.controls.busy());
        assert_eq!(p.controls.controls[0].errors, 1);
        assert_eq!(fake.st.borrow().audio.as_ref().unwrap().requests.len(), count,
            "no unfenced EP0 reuse or diagnostic probe");
        fake.st.borrow_mut().hold_commands = false;
        fake.st.borrow_mut().audio.as_mut().unwrap().mute_stall = false;
        fake.run_commands();
        for _ in 0..80 { p.step(&mut x, &mut || Some(67)); fake.audio_tick(1); }
        p.controls.request_mute(false); // Explicitly repeat the same setting.
        for _ in 0..80 { p.step(&mut x, &mut || Some(67)); fake.audio_tick(1); }
        assert_eq!(p.controls.controls[0].errors, 1);
        if delay > 1000 {
            assert!(p.controls.failed, "command timeout latches until restart");
            assert_eq!(p.controls.controls[0].current, None);
            assert_eq!(fake.st.borrow().audio.as_ref().unwrap().requests.len(), count);
        } else {
            assert_eq!(p.controls.controls[0].current, Some(0));
            assert!(!p.controls.failed);
        }
    }
}

#[test]
fn stereo_frames_keep_channels_level_and_clock_through_packet_conversion() {
    for rate in [48_000, 44_100] {
        for channels in [1, 2] {
            let f = audio::parse(&audio_configuration(rate, channels, false, false), Speed::Full).unwrap();
            let mut p = Pcm::new();
            let mut out = [0; 1024];
            let mut consumed = 0;
            let mut frames = 0;
            for _ in 0..1000 {
                let n = p.packet_stereo(f, 0, &mut out, &mut || {
                    consumed += 1;
                    Some([1234, -5678])
                });
                for frame in out[..n].chunks_exact(2 * channels as usize) {
                    assert_eq!(i16::from_le_bytes(frame[..2].try_into().unwrap()), 1234);
                    if channels == 2 {
                        assert_eq!(i16::from_le_bytes(frame[2..].try_into().unwrap()), -5678);
                    }
                }
                frames += n / (2 * channels as usize);
            }
            assert_eq!(frames, rate as usize);
            assert!((48_000..=48_002).contains(&consumed));
            assert_eq!(p.missing, 0);
        }
    }
}

#[test]
fn stereo_packet_underflow_is_a_complete_silent_frame() {
    let f = audio::parse(&audio_configuration(48_000, 2, false, false), Speed::Full).unwrap();
    let mut p = Pcm::new();
    let mut out = [0xff; 1024];
    let mut n = 0;
    let size = p.packet_stereo(f, 0, &mut out, &mut || {
        n += 1;
        (n <= 24).then_some([1234, -5678])
    });
    assert_eq!(size, 192);
    for frame in out[..size].chunks_exact(4) {
        let left = i16::from_le_bytes(frame[..2].try_into().unwrap());
        let right = i16::from_le_bytes(frame[2..].try_into().unwrap());
        assert!(matches!((left, right), (1234, -5678) | (0, 0)));
    }
    assert_eq!(p.underruns, 1);
}

#[test]
fn stereo_player_delivers_distinct_channels_to_device_dma_across_ring_laps() {
    let fake = Fake::audio(48_000, 2, true, false);
    let mut mem = memory();
    let mut x = start(&fake, &mut mem);
    let d = device(&fake, &mut x);
    let mut p = Player::new(d.slot, d.speed, 1);
    ready(&fake, &mut x, &mut p);
    for _ in 0..1200 {
        assert_eq!(p.step_stereo_observed(&mut x, &mut || Some([1234, -5678]), None), Progress::Pending);
        fake.audio_tick(1);
    }
    let st = fake.st.borrow();
    let packets = &st.audio.as_ref().unwrap().packets;
    assert!(packets.len() >= 1100);
    for (_, bytes) in packets {
        assert_eq!(bytes.len(), 192);
        for pair in bytes.chunks_exact(4) {
            assert_eq!(i16::from_le_bytes(pair[..2].try_into().unwrap()), 1234);
            assert_eq!(i16::from_le_bytes(pair[2..].try_into().unwrap()), -5678);
        }
    }
}
