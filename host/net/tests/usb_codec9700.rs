#![cfg(feature = "usb-gadget-9700")]
//! Production FPGA tap -> gadget ring -> UAC1 packets, without SSIF reads.
use hv_core::mmio::{Ctx, GuestMem, testkit::Ram};
use ic9700::{audio::Config, board::Board, usb_codec::OUTPUT};
use std::collections::VecDeque;
use usbgadget::{
    Bridge, Controller, Device, Event, Setup,
    descriptors::{Identity, Profile},
};

#[derive(Default)]
struct Host {
    events: VecDeque<Event>,
    audio: Vec<u8>,
}
impl Controller for Host {
    fn profile(&self) -> Profile {
        Profile::Ic9700
    }
    fn event(&mut self, _: &mut [u8; 128]) -> Event {
        self.events.pop_front().unwrap_or(Event::Idle)
    }
    fn reset(&mut self) {}
    fn address(&mut self, _: u8) {}
    fn configure(&mut self, _: bool) {}
    fn audio_alt(&mut self, _: bool, _: bool) {}
    fn ready(&self, _: u8) -> bool {
        true
    }
    fn write_in(&mut self, ep: u8, bytes: &[u8]) -> bool {
        if ep == 3 {
            assert!(matches!(bytes.len(), 188 | 192 | 196));
            self.audio.extend_from_slice(bytes);
        }
        true
    }
    fn arm_out(&mut self, _: u8) {}
    fn halt(&mut self, _: u8, _: bool) {}
    fn setup(&mut self) {}
}
fn set(d: &mut Device<'_, Host>, kind: u8, request: u8, value: u16, index: u16) {
    d.controller.events.extend([
        Event::Setup(Setup {
            kind,
            request,
            value,
            index,
            length: 0,
        }),
        Event::InComplete(0),
    ]);
    d.poll();
}

#[test]
fn synthetic_rx_reaches_host_at_usb_level_with_ssif_stopped_and_sql_per_channel() {
    let bridge = Box::leak(Box::new(Bridge::new()));
    let id = Identity {
        vid: 0xffff,
        pid: 1,
        manufacturer: "fixture",
        product: "fixture",
        serial: "fixture",
    };
    let mut d = Device::new(Host::default(), bridge, id, 0xa2).unwrap();
    set(&mut d, 0, 9, 1, 0);
    set(&mut d, 1, 11, 1, 3);
    let mut b = Box::new(Board::new(&[], 0, &[]));
    b.parts.audio.set_config(Config {
        noise: 0,
        ..Config::default()
    });
    b.parts.audio.usb.set_sink(bridge);
    let mut mem = Ram::new(0x20000000, 10 << 20);
    mem.write(OUTPUT, &[0, 8, 0]).unwrap();
    for ms in 1..=200 {
        b.run_due(
            &Ctx {
                now_ns: ms * 1_000_000,
            },
            &mut mem,
        );
        d.controller.events.push_back(Event::Sof(ms as u16));
        d.poll();
    }
    // Initial short packets retain the scheduling reserve; every produced
    // frame is either delivered or still queued, with no padded samples.
    assert_eq!(d.controller.audio.len() + bridge.audio.len() * 2, 38400);
    for (rx, want) in [(0, 1000.), (1, 1500.)] {
        let pcm: Vec<_> = d
            .controller
            .audio
            .chunks_exact(4)
            .map(|p| i16::from_le_bytes([p[rx * 2], p[rx * 2 + 1]]))
            .collect();
        let hz = pcm.windows(2).filter(|w| w[0] <= 0 && w[1] > 0).count() as f64 * 48000.
            / pcm.len() as f64;
        assert!((hz - want).abs() < 10.);
        assert!((4700..5100).contains(&pcm.iter().map(|&s| i32::from(s).abs()).max().unwrap()));
    }
    assert_eq!(b.parts.audio.rx_words, [0; 6]);
    assert_eq!(b.parts.audio.tx_words, [0; 6]);
    assert_eq!((b.parts.audio.usb.dropped, d.missed_audio_frames), (0, 0));
}
