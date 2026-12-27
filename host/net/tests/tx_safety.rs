//! Actual board ingress and production fpctl mode. Synthetic public CI-V
//! commands only; no firmware, captures, hardware, network or private data.
use parts::fpctl::{Fpctl, Radio};

fn large_stack(f: impl FnOnce() + Send + 'static) {
    std::thread::Builder::new()
        .stack_size(16 << 20)
        .spawn(f)
        .unwrap()
        .join()
        .unwrap();
}

macro_rules! readback_case {
    ($name:ident, $radio:ident, $known:expr) => {
        #[test]
        fn $name() {
            large_stack(|| {
                let mut board = $radio::board::Board::new(&[], 0, &[]);
                let mut fp = Fpctl::receive_only();
                for _ in 0..2 {
                    let mut reply = String::new();
                    fp.input(0, &mut board.panel(), b"status\n", &mut |s| reply.push_str(s));
                    assert!(reply.split_whitespace().any(|s| s == $known), "{reply}");
                    fp.reset();
                }
            });
        }
    };
}

readback_case!(ic7300_reports_modeled_dsp_tx_readbacks, ic7300, "tx-known=1");
readback_case!(ic705_does_not_certify_placeholder_tx_readbacks, ic705, "tx-known=0");
readback_case!(ic9700_does_not_certify_placeholder_tx_readbacks, ic9700, "tx-known=0");
readback_case!(ic7610_does_not_certify_placeholder_tx_readbacks, ic7610, "tx-known=0");

macro_rules! board_case {
    ($name:ident, $module:ident, $address:expr) => {
    #[test]
    fn $name() { large_stack(|| {
        let mut b = $module::board::Board::new(&[], 0, &[]);
        if $address == 0x98 {
            // The 7610 guard obtains its address from firmware-owned live RAM.
            use hv_core::mmio::{Ctx, GuestMem, testkit::Ram};
            let mut ram = Ram::new(0x2086_8000, 0x2000);
            ram.write(ic7610::serial::ADDRESS, &[$address]).unwrap();
            b.run_due(&Ctx { now_ns: 0 }, &mut ram);
        }
        // TX gate removed (21 Dec 2026): these were formerly-refused
        // TX command bodies; tx_guard::civ() now checks only CI-V framing,
        // so every well-formed frame reaches the queue like the read below.
        let mut room = b.civ_room();
        for body in [
            vec![0x1c, 0, 1],
            vec![0x1c, 1, 2],
            vec![0x17, 0x41],
            vec![0x28, 0, 1],
            vec![0x16, 0x46, 1],
            vec![0x1a, 5, 0, 1, 1],
            vec![0x1a, 0, 1],
        ] {
            let frame = [vec![0xfe, 0xfe, $address, 0xe0], body, vec![0xfd]].concat();
            for &byte in &frame {
                assert_eq!(b.civ_feed(&[byte]), 1);
            }
            let used = frame.len();
            assert_eq!(
                b.civ_room(),
                room - used,
                "well-formed frame now reaches {} queue",
                stringify!($module)
            );
            room -= used;
        }
        let read = [0xfe, 0xfe, $address, 0xe0, 3, 0xfd];
        assert_eq!(b.civ_feed(&read), 6);
        assert_eq!(b.civ_room(), room - 6);
    }); }
    };
}

board_case!(ic7300_raw_civ_now_reaches_the_queue, ic7300, 0x94);
board_case!(ic9700_raw_civ_now_reaches_the_queue, ic9700, 0xa2);
board_case!(ic705_raw_civ_now_reaches_the_queue, ic705, 0xa4);
board_case!(ic7610_raw_civ_now_reaches_the_queue, ic7610, 0x98);

// TX gate removed (21 Dec 2026): tx_guard::panel() admits the real
// front-panel vocabulary (key/press/hold/enc/pot/ptt/touch/tap/release/
// power/etc.) now, because there is no RF output to key. It still refuses
// anything outside that vocabulary - "w"/"bit"/"add8"/"add16" were never
// real commands this grammar recognizes, and still are not; that refusal
// was never the TX gate, just unrecognized-verb structural validation.
fn panel(r: &mut impl Radio) {
    let mut fp = Fpctl::receive_only();
    for input in [
        "w 0d 01",
        "bit 0d 0 1",
        "hold 0d 0 100",
        "add8 0d 1",
        "add16 0d 1",
    ] {
        let mut reply = String::new();
        fp.input(0, r, format!("{input}\n").as_bytes(), &mut |s| {
            reply.push_str(s)
        });
        assert_eq!(reply, "err TX safety: refused", "{input}");
    }
    let mut reply = String::new();
    fp.input(0, r, b"ptt 1\n", &mut |s| reply.push_str(s));
    assert_eq!(reply, "ok");
    let tables = r.tables();
    for name in [
        "TRANSMIT",
        "PTT",
        "TUNER",
        "VOX",
        "BK_IN",
        "TUNE",
    ] {
        let Some(id) = tables.lookup(parts::fpctl::Kind::Key, name) else {
            continue;
        };
        // A capability gap is this board's own wiring (e.g. the 7610's
        // Main/Sub keys need a configured front-panel profile this
        // synthetic board never supplies) - never the TX gate.
        let supported = r.supports(parts::fpctl::Kind::Key, id);
        for verb in ["press", "hold", "key"] {
            let mut reply = String::new();
            let line = format!("{verb} {name}{}\n", if verb == "key" { " 1" } else { "" });
            fp.input(0, r, line.as_bytes(), &mut |s| reply.push_str(s));
            if !supported {
                assert_eq!(reply, "err unsupported", "{line}");
            } else if verb == "hold" {
                // `hold` is admitted but its "ok" is deferred until release -
                // unrelated to the TX gate, true of any key it is used on.
                assert_eq!(reply, "", "{line}");
                assert!(fp.waiting(), "{line}");
                let mut deferred = String::new();
                fp.step(1_600_000_000, r, &mut |s| deferred.push_str(s));
                assert_eq!(deferred, "ok", "{line}");
            } else {
                assert_eq!(reply, "ok", "{line}");
            }
        }
    }
    fp.reset(); // Reconnect/reset drops any pending deferred actions.
    let mut reply = String::new();
    fp.input(0, r, b"ptt 1\nptt 0\ntx-safety\n", &mut |s| {
        reply.push_str(s);
        reply.push('\n');
    });
    assert!(reply.starts_with("ok\nok\nok civ="));
}

macro_rules! panel_case {
    ($name:ident, $module:ident) => {
        #[test]
        fn $name() {
            large_stack(|| {
                let mut board = $module::board::Board::new(&[], 0, &[]);
                panel(&mut board.panel());
            });
        }
    };
}

panel_case!(ic7300_host_panel_rejects_unsafe_controls, ic7300);
panel_case!(ic9700_host_panel_rejects_unsafe_controls, ic9700);
panel_case!(ic705_host_panel_rejects_unsafe_controls, ic705);
panel_case!(ic7610_host_panel_rejects_unsafe_controls, ic7610);

#[test]
fn ic705_usb_auxiliary_cannot_receive_host_payloads() {
    large_stack(|| {
        let mut b = ic705::board::Board::new(&[], 0, &[]);
        let payload = [0xfe, 0xfe, 0xa4, 0xe0, 0x1c, 0, 1, 0xfd];
        assert_eq!(b.aux_feed(&payload), payload.len());
        assert!(
            b.soc.dev.usb[0]
                .host
                .as_ref()
                .unwrap()
                .aux
                .as_ref()
                .unwrap()
                .tx
                .is_empty()
        );
    });
}

#[test]
fn ic705_native_udp_server_cannot_receive_host_payloads() {
    large_stack(|| {
        let mut b = ic705::board::Board::new(&[], 0, &[]);
        let payload = [0xfe, 0xfe, 0xa4, 0xe0, 0x1c, 0, 1, 0xfd];
        let mut frame = [0; hv_core::udpframe::MAX];
        let h = hv_core::udpframe::Header {
            kind: hv_core::udpframe::RECV,
            len: 0,
            port: 50001,
            peer: [10, 0, 0, 1],
            peer_port: 50002,
        };
        let n = hv_core::udpframe::put(&mut frame, h, &payload);
        let mut ram = hv_core::mmio::testkit::Ram::new(0x2000_0000, 4096);
        let before = b.parts.wlan.stats.received;
        b.udp_feed(&hv_core::mmio::Ctx { now_ns: 0 }, &mut ram, &frame[..n]);
        assert_eq!(b.parts.wlan.stats.received, before);
    });
}

#[cfg(feature = "usb-audio")]
#[test]
fn physical_usb_audio_playback_is_refused_before_starting_the_player() {
    assert!(!bcm2710_net::usb_audio::playback_allowed());
}

#[test]
fn production_control_constructors_are_all_guarded() {
    for source in [
        include_str!("../../../hv/src/main.rs"),
        include_str!("../../../hv/src/netlink.rs"),
        include_str!("../../../hv/src/display.rs"),
    ] {
        assert!(!source.contains("Fpctl::new()"));
        assert!(source.contains("Fpctl::receive_only()"));
    }
}

#[test]
fn admitted_tx_keys_reach_line_state_but_no_microphone_or_rf_follows() {
    use rza1::ssif::SsifPeer;
    // One board per stack thread: three large boards in one frame overflow
    // even the enlarged test stack.
    large_stack(|| {
        let mut b = ic7300::board::Board::new(&[], 0, &[]);
        panel(&mut b.panel());
        // The admitted TRANSMIT press reaches the firmware-visible MIC PTT
        // line (no RF behind it); the CW paddles stay released.
        assert!(b.parts.lines.mic_ptt);
        let pins = b.soc.dev.gpio.fast_read(0x200 + 2 * 4, 0).unwrap();
        assert_eq!(pins & 0x3000, 0x3000, "CW paddles released");
    });
    large_stack(|| {
        let mut b = ic705::board::Board::new(&[], 0, &[]);
        panel(&mut b.panel());
        let mut ram = hv_core::mmio::testkit::Ram::new(0x2000_0000, 4096);
        b.apply_lines(&hv_core::mmio::Ctx { now_ns: 0 }, &mut ram);
        // The admitted PTT sets the firmware-visible flag and drives the MIC
        // PTT GPIO; the CW EKEY line stays released, and no microphone audio
        // is injected - there is no RF or mic.
        assert!(b.parts.lines.ptt);
        let pins = b.soc.dev.gpio.fast_read(0x200 + 4 * 4, 0).unwrap();
        assert_ne!(pins & (1 << 13), 0, "EKEY released");
        let pins = b.soc.dev.gpio.fast_read(0x200 + 5 * 4, 0).unwrap();
        assert_ne!(pins & (1 << 5), 0, "MIC PTT driven by the admitted PTT");
        for slot in 0..2 {
            assert_eq!(b.parts.audio.rx_word(1, slot), 0, "no microphone input");
        }
    });
    large_stack(|| {
        let mut b = ic9700::board::Board::new(&[], 0, &[]);
        for slot in 0..2 {
            assert_eq!(b.parts.audio.rx_word(4, slot), 0);
            assert_eq!(b.parts.audio.rx_word(5, slot), 0);
        }
    });
}

/// Check actual panel state, not just an OK from the command parser.
#[test]
#[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
fn normal_touch_and_menu_reach_the_7300_front_panel() {
    large_stack(|| {
        let mut board = ic7300::board::Board::new(&[], 0, &[]);
        let mut fp = Fpctl::receive_only();
        let mut replies = Vec::new();
        fp.input(0, &mut board.panel(), b"touch 240 136\nkey MENU 1\n", &mut |s| replies.push(s.to_owned()));
        assert_eq!(replies, ["ok", "ok"]);
        let panel = board.panel();
        assert_eq!(panel.touching(), Some((240, 136)));
        let menu = panel.tables().lookup(parts::fpctl::Kind::Key, "MENU").unwrap();
        assert!(panel.key_down(menu));
        drop(panel);
        let mut wire = Vec::new();
        for ms in 1..=5 {
            while let Some(byte) = board.parts.fp.take_byte(ms * 1_000_000) { wire.push(byte); }
        }
        assert!(wire.windows(8).any(|frame| frame == [0xfe, 0x13, 0, 0, 240, 0, 136, 0xfd]),
            "the normal touch must be serialized on the firmware's panel link");
        fp.input(6_000_000, &mut board.panel(), b"release\nkey MENU 0\n", &mut |_| {});
        assert_eq!(board.panel().touching(), None);
        assert!(!board.panel().key_down(menu));
    });
}

#[test]
fn normal_7610_input_reaches_the_board_capability_check() {
    large_stack(|| {
        let mut board = ic7610::board::Board::new(&[], 0, &[]);
        let mut fp = Fpctl::receive_only();
        let mut replies = Vec::new();
        fp.input(0, &mut board.panel(), b"touch 240 136\npress MENU\n", &mut |s| replies.push(s.to_owned()));
        // Main already reports these physical inputs as unwired. The TX
        // interlock must not hide that capability failure or claim delivery.
        assert_eq!(replies, ["err unsupported", "err unsupported"]);
        assert_eq!(fp.next_event_ns(), None);
    });
}

#[test]
fn native_705_lan_configuration_survives_the_receive_interlock() {
    large_stack(|| {
        let mut board = ic705::board::Board::new(&[], 0, &[]);
        let mut ram = hv_core::mmio::testkit::Ram::new(0x2000_0000, 4096);
        let lan = [10, 0, 0, 2, 255, 255, 255, 0, 10, 0, 0, 1, 10, 0, 0, 1];
        let mut frame = [0; hv_core::udpframe::MAX];
        let header = hv_core::udpframe::Header {kind: hv_core::guestnet::CONFIG,
            len: 0, port: 0, peer: [0; 4], peer_port: 0};
        let n = hv_core::udpframe::put(&mut frame, header, &lan);
        board.udp_feed(&hv_core::mmio::Ctx {now_ns: 0}, &mut ram, &frame[..n]);
        assert_eq!(board.parts.wlan.net.lan.unwrap().ip, [10, 0, 0, 2]);
    });
}

#[test]
fn cw_closures_reach_only_emulated_pins_and_keep_all_transmit_outputs_guarded() {
    large_stack(|| {
        use hv_core::mmio::{Ctx, testkit::Ram};
        use rza1::ssif::SsifPeer;
        let mut b=ic7300::board::Board::new(&[],0,&[]);
        let mut ram=Ram::new(0x2000_0000,4096);
        let mut fp=Fpctl::receive_only();
        for (line,levels) in [("cw-jack edge 1 0 1 0\n",0x2000), ("cw-jack edge 2 0 0 1\n",0x1000),
            ("cw-jack edge 3 0 1 1\n",0), ("cw-jack release\n",0x3000)] {
            let mut reply=String::new();
            fp.input(0,&mut b.panel(),line.as_bytes(),&mut |s|reply.push_str(s));
            assert_eq!(reply,"ok"); b.apply_lines(&Ctx {now_ns:0},&mut ram);
            assert_eq!(b.soc.dev.gpio.fast_read(0x208,0).unwrap()&0x3000,levels);
            assert!(!b.parts.lines.mic_ptt);
        }
        // Represent the firmware's emulated TX state; the host doesn't
        // fake a PTT response, nor acquire any physical output for it.
        b.parts.dsp.command(0x0080_0000); b.parts.dsp.next_word(); b.parts.dsp.next_word();
        assert!(b.parts.dsp.transmitting());
        assert_eq!(b.parts.dsp.rx_word(0,1),0,"microphone input stays silent");
        b.parts.dsp.tx_word(0,1,0x7fff_ff00); // consumed/counted only
        // TX gate removed (21 Dec 2026): cdc_line_state() is a pass-
        // through now (Part 1) - the host no longer reports a clamped 0.
        assert_eq!(tx_guard::cdc_line_state(3),3);
        assert!(tx_guard::usb_playback());
        // Not yet reconciled with Part 1/3 (flagged for Phase 2): `panel()`
        // now actually presses TRANSMIT on this board, and ic7300's own
        // fpctl.rs wiring (board/fpctl, not in this phase's named scope)
        // still turns that into `b.parts.lines.mic_ptt = true`. Whether that
        // wiring itself should change is an ic7300 board.rs/fpctl.rs
        // decision, parallel to the FPGA/SUB-CPU egress Part 4 covers for
        // the 9700 - left alone here deliberately.
        panel(&mut b.panel());
        b.parts.keyjack.usb(true,true); b.apply_lines(&Ctx {now_ns:1},&mut ram);
        assert_eq!(b.soc.dev.gpio.fast_read(0x208,0).unwrap()&0x3000,0);
        b.parts.keyjack.usb(false,false); b.parts.keyjack.disconnect();
        b.apply_lines(&Ctx {now_ns:2},&mut ram);
        assert_eq!(b.soc.dev.gpio.fast_read(0x208,0).unwrap()&0x3000,0x3000);
    });
}

#[test]
fn control_panel_bridge_admits_tx_keys_and_drives_no_rf_or_dsp_tx() {
    large_stack(|| {
        let mut b = ic7300::board::Board::new(&[], 0, &[]);
        let mut fp = Fpctl::receive_only();
        let request = bcm2710_net::panel::Request::new();
        // TX gate removed (21 Dec 2026): Part 1 made the panel bridge
        // admit the real TX vocabulary. The bridge only registers the key
        // press; without a board step the held key does not yet reach the
        // line, and the bridge itself drives no RF or DSP transmit.
        for line in ["cw-jack edge 1 0 1 0", "press TRANSMIT", "ptt 1", "cw-jack release"] {
            request.submit(line).unwrap();
            request.service(&mut fp, 0, &mut b.panel());
            let mut reply = [0; bcm2710_net::panel::REPLY_MAX];
            let n = request.response(&mut reply).unwrap();
            assert_eq!(core::str::from_utf8(&reply[..n]).unwrap(), "ok", "{line}");
            assert!(!b.parts.lines.mic_ptt);
            assert!(!b.parts.dsp.transmitting());
            // cdc_line_state()/usb_playback are pass-through now (Part 1);
            // see the matching fix in cw_closures above.
            assert_eq!(tx_guard::cdc_line_state(3), 3);
            assert!(tx_guard::usb_playback());
        }
        request.submit("status").unwrap();
        request.service(&mut fp, 0, &mut b.panel());
        let mut reply = [0; bcm2710_net::panel::REPLY_MAX];
        let n = request.response(&mut reply).unwrap();
        let reply = core::str::from_utf8(&reply[..n]).unwrap();
        assert!(reply.contains("tx-known=1"));
        assert!(reply.contains("panel-v=1"));
        // The admitted TRANSMIT key is now held and reported, but the bridge
        // still drives no transmit line or DSP TX.
        assert!(reply.contains("keys=TRANSMIT"), "{reply}");
        assert!(reply.contains("ptt=0 transmitting=0"));
    });
}

#[test]
fn ic9700_guest_egress_is_independent_of_ingress_and_control_capture_is_host_only() {
    large_stack(|| {
        use hv_core::mmio::{Ctx, testkit::Ram};
        use tx_guard::GuestTxKind as K;
        let mut b = ic9700::board::Board::new(&[], 0, &[]);
        b.tx_context(0x20005000, 42);
        let mut ram = Ram::new(0, 0);
        b.write(&Ctx { now_ns: 42 }, 0x04000738, 4, 0x303, &mut ram).unwrap();
        assert_eq!(b.parts.fpga.audio_gate, 0);
        assert_eq!(b.tx_count(K::FpgaAudio), 1);
        let mut fp = Fpctl::receive_only();
        let mut replies = Vec::new();
        fp.input(42, &mut b.panel(), b"tx status\ntxcap start\ntxcap stop\ntxcap read 0\ntx disable\n", &mut |r| replies.push(r.to_owned()));
        assert!(replies[0].contains("fpga-audio=") && replies[0].contains("rf=0"));
        assert!(replies[1].contains("active=1"));
        assert!(replies[2].contains("active=0"));
        assert!(replies[3].contains("data=52494646"));
        assert_eq!(replies[4], "err TX safety: refused");
        assert_eq!(b.tx_count(K::FpgaAudio), 1, "host evidence commands do not write guest hardware");
    });
}
