use super::*;
use crate::board::Board;
use hv_core::{
    mmio::{Ctx, testkit::Ram},
    pcm::Ring,
};
use parts::{
    iq::{Chain, Mode, ScopeConfig, Tuning},
    rflink::RfLink,
};
use rza1::{spi::SpiTarget, ssif::SsifPeer};
use std::f64::consts::TAU;

pub(super) fn command(d: &mut IfDsp, w: u32) {
    d.enable(0, true);
    for b in w.to_be_bytes() {
        d.transfer(0, b);
    }
    d.enable(0, false);
}
pub(super) fn setup(hz: u32) -> (IfDsp, Audio, &'static Ring<131072>, &'static Ring<131072>) {
    let mut d = IfDsp::new();
    for w in [
        0x1300_0000 | (hz / 100),
        0x0184_5e50,
        0x5028_28ff,
        0x3010_3206,
    ] {
        command(&mut d, w);
    }
    let mut a = Audio::new();
    a.controls(&d);
    let spk = Box::leak(Box::new(Ring::new()));
    let stream = Box::leak(Box::new(Ring::new()));
    a.set_speaker(spk);
    a.set_stream(stream);
    (d, a, spk, stream)
}
pub(super) fn amplitude(pcm: &[i16], hz: f64) -> f64 {
    let (mut re, mut im) = (0.0, 0.0);
    for (n, &v) in pcm.iter().enumerate() {
        let a = TAU * hz * n as f64 / 48000.0;
        re += v as f64 * a.cos();
        im += v as f64 * a.sin();
    }
    2.0 * re.hypot(im) / pcm.len() as f64
}
fn fixture(n: usize, amp: f64) -> [i32; 2] {
    let phase = TAU * n as f64 / 48000.0;
    [
        (amp * ((phase * 750.0).cos() + 0.6 * (phase * 2250.0).cos())) as i32,
        (amp * ((phase * 750.0).sin() + 0.6 * (phase * 2250.0).sin())) as i32,
    ]
}
fn run(amp: f64, hz: u32) -> (Vec<i16>, u16, Vec<u32>) {
    let (mut d, mut a, spk, stream) = setup(hz);
    let mut c = Chain::<2048, POINTS>::new(48000, hz as i64);
    c.configure(Tuning {
        hz: hz as i64,
        mode: Mode::Usb,
        scope: ScopeConfig::new(hz as i64, 48000),
    });
    let mut dv = crate::dvdsp::DvDsp::new();
    let mut sink = Receive {
        dv: &mut dv,
        dsp: &mut d,
        audio: &mut a,
    };
    for n in 0..12000 {
        c.receive(fixture(n, amp), &mut sink);
    }
    c.finish(&mut sink);
    sink.audio.step(250_000_000, true);
    // Feed just ahead of each DMA block; the real file player is clocked
    // by the guest and uses the same 250 ms elastic resampler buffer.
    for start in (12000..36000).step_by(36) {
        for n in start..start + 36 {
            c.receive(fixture(n, amp), &mut sink);
        }
        c.finish(&mut sink);
        let mut words = [0; 72];
        sink.audio.rx_block(0, 0, 2, &mut words);
        assert!(words.iter().skip(1).step_by(2).all(|&v| v == 0));
        sink.audio
            .step((start + 36) as u64 * 1_000_000_000 / 48000, true);
    }
    let mut scope = [0; 504];
    sink.audio.rx_block(3, 0, 2, &mut scope);
    let level = sink.dsp.level;
    let mut pcm = vec![0; 32768];
    let n = spk.pop(&mut pcm);
    pcm.truncate(n);
    let mut network = vec![0; 32768];
    let n = stream.pop(&mut network);
    network.truncate(n);
    assert_eq!(
        pcm, network,
        "HDMI and independent tcp stream hear identical mono PCM"
    );
    (pcm, level, scope.to_vec())
}
#[test]
fn iq_fixture_reaches_speaker_and_network_with_two_tones_and_a_level_meter() {
    for hz in [14_100_000, 50_100_000, 145_500_000, 433_500_000] {
        let (pcm, high, scope) = run(4000.0, hz);
        let tail = &pcm[pcm.len() / 2..];
        assert!(amplitude(tail, 750.0) > 6500.0);
        assert!(amplitude(tail, 2250.0) > 3800.0);
        assert!(amplitude(tail, 1500.0) < 200.0);
        assert_eq!(scope[1], 0x4001_0100);
        let points: Vec<_> = scope
            .iter()
            .skip(3)
            .step_by(2)
            .take(238)
            .map(|w| (w >> 8) & 511)
            .collect();
        assert!(points.iter().max().unwrap() - points.iter().min().unwrap() > 50);
        let (_, low, _) = run(400.0, hz);
        assert!(high > low + 75, "meter must track RF level in each band");
    }
}
fn frame(typ: u8, payload: &[u8]) -> Vec<u8> {
    let mut out = vec![b'R', b'F', typ, 0];
    out.extend((payload.len() as u32).to_le_bytes());
    out.extend(payload);
    out
}
#[test]
fn fragmented_kiwi_frames_use_the_adapter_and_stale_or_disconnect_mutes_it() {
    let (mut d, mut a, _, _) = setup(14_100_000);
    let mut link = RfLink::<4096>::new();
    link.connect();
    let mut dv = crate::dvdsp::DvDsp::new();
    let mut sink = Receive {
        dv: &mut dv,
        dsp: &mut d,
        audio: &mut a,
    };
    let mut data = 12000u32.to_le_bytes().to_vec();
    for _ in 0..4000 {
        data.extend(1000i16.to_le_bytes());
    }
    for f in [frame(b'A', &data), frame(b'L', &(-730i32).to_le_bytes())] {
        for chunk in f.chunks(7) {
            link.feed(0, chunk, &mut sink);
        }
    }
    assert!(sink.audio.live());
    assert_eq!(sink.dsp.level, 252);
    link.tick(parts::rflink::STALE_NS + 1, &mut sink, true, 0);
    assert!(!sink.audio.live());
    assert_eq!(sink.dsp.level, 0);
    link.feed(2_000_000_000, &frame(b'A', &data), &mut sink);
    assert!(sink.audio.live());
    link.disconnect(&mut sink);
    assert!(!sink.audio.live());
}
#[test]
fn meter_uses_real_calibration_without_writing_guest_memory() {
    let mut b = Board::new(&[], 0, &[]);
    let mut mem = Ram::new(0x2000_0000, 10 << 20);
    let off = (METER_CAL - 0x2000_0000) as usize;
    for (p, x) in mem.bytes[off..off + 6]
        .chunks_exact_mut(2)
        .zip([100u16, 300, 600])
    {
        p.copy_from_slice(&x.to_le_bytes());
    }
    let before = mem.bytes[off..off + 24].to_vec();
    b.rf_feed(
        &Ctx { now_ns: 0 },
        &frame(b'L', &(-730i32).to_le_bytes()),
        &mut mem,
    );
    assert_eq!(b.parts.ifdsp.level, 300);
    assert_eq!(mem.bytes[off..off + 24], before);
    assert_eq!(meter_raw(-1270, [61, 252, 558]), 61);
    assert_eq!(meter_raw(-1030, [61, 252, 558]), 61 + (252 - 61) * 4 / 9, "S4");
    assert_eq!(meter_raw(-130, [61, 252, 558]), 558);
}
#[test]
fn speaker_controls_leave_recorder_before_gain_and_mute_tx() {
    let (mut d, mut a, spk, _) = setup(14_100_000);
    a.feed(12000, &vec![8000; 4000]);
    let mut words = [0; 960];
    a.step(0, true);
    a.step(7_500_000, true);
    a.rx_block(0, 0, 2, &mut words);
    let mut buf = [0; 1024];
    spk.pop(&mut buf);
    command(&mut d, 0x0080_0000);
    a.controls(&d);
    a.step(15_000_000, true);
    a.rx_block(0, 0, 2, &mut words);
    spk.pop(&mut buf);
    a.step(22_500_000, true);
    a.rx_block(0, 0, 2, &mut words);
    let n = spk.pop(&mut buf);
    assert!(buf[..n].iter().all(|&v| v == 0));
    assert!(
        words.iter().step_by(2).any(|&v| v != 0),
        "recorder stays before speaker mute"
    );
}

#[test]
fn codec_clock_is_independent_of_cpu_reads_and_keeps_48khz_carrier_pitch() {
    fn render(cpu_reads: bool) -> Vec<i16> {
        let (_, mut a, spk, stream) = setup(14_100_000);
        let tone = |n: usize| (8000.0 * (TAU * 1000.0 * n as f64 / 12000.0).sin()) as i16;
        a.feed(12000, &(0..4000).map(tone).collect::<Vec<_>>());
        a.step(0, true);
        for block in 0..360 {
            let n = 4000 + block * 9;
            a.feed(12000, &(n..n + 9).map(tone).collect::<Vec<_>>());
            if cpu_reads {
                // Recorder, decoder and LAN may be drained independently,
                // even in bursts; none is the codec's sample clock.
                for ch in [0, 3, 5] {
                    let mut words = [0; 720];
                    a.rx_block(ch, 0, 2, &mut words);
                }
            }
            a.step((block + 1) as u64 * 750_000, true);
        }
        assert_eq!(a.speaker().0, 12_960, "270 ms at 48 kHz");
        assert_eq!(a.rx_words[0] > 0, cpu_reads);
        let mut pcm = vec![0; 16_384];
        let n = spk.pop(&mut pcm);
        assert_eq!(n, 12_960);
        pcm.truncate(n);
        let mut network = vec![0; n];
        assert_eq!(stream.pop(&mut network), n);
        assert_eq!(pcm, network);
        pcm
    }
    let idle = render(false);
    assert_eq!(
        idle,
        render(true),
        "CPU DMA must not advance or starve codec audio"
    );
    let tail = &idle[idle.len() - 4800..];
    assert!(amplitude(tail, 1000.0) > 7800.0);
    assert!(amplitude(tail, 2000.0) < 100.0);
}

#[test]
fn af_and_squelch_change_only_the_codec_receive_output() {
    let (mut d, mut a, spk, _) = setup(14_100_000);
    a.feed(12000, &vec![8000; 4000]);
    a.step(0, true);
    a.step(7_500_000, true);
    let mut buf = [0; 512];
    let n = spk.pop(&mut buf);
    assert!(buf[n - 36..n].iter().all(|&v| v > 7900));
    for w in [0x5000_0000, 0x5000_00ff, 0x0100_0000] {
        command(&mut d, w);
        a.controls(&d);
        let now = a.next_event_ns().unwrap() + 7_500_000;
        a.step(now, true);
        let n = spk.pop(&mut buf);
        let tail = &buf[n - 36..n];
        if w == 0x5000_00ff {
            assert!(tail.iter().all(|&v| v > 7900));
        } else {
            assert!(tail.iter().all(|&v| v == 0));
        }
        for ch in [0, 3, 5] {
            let mut words = [0; 72];
            a.rx_block(ch, 0, 2, &mut words);
            assert!(words.iter().step_by(2).all(|&v| (v as i32 >> 8) > 0));
        }
    }
}

#[test]
fn board_schedules_codec_without_ssif_dma_only_while_dsp_runs() {
    use crate::ifdsp::{DSP_BYTES, DSP_START_NS};
    let mut b = Board::new(&[], 0, &[]);
    let mut mem = Ram::new(0x2000_0000, 0x1000);
    let spk = Box::leak(Box::new(Ring::<1024>::new()));
    b.set_speaker(spk);
    command(&mut b.parts.ifdsp, 0x0100_0800);
    command(&mut b.parts.ifdsp, 0x5000_00ff);
    b.parts.audio.feed(12000, &vec![8000; 4000]);
    b.run_due(&Ctx { now_ns: 0 }, &mut mem);
    assert_eq!(b.parts.audio.next_event_ns(), None);
    b.parts.flash.set_dsp_release(true);
    b.parts.flash.clocked += DSP_BYTES;
    b.parts.flash.step(0);
    b.run_due(
        &Ctx {
            now_ns: DSP_START_NS - 1,
        },
        &mut mem,
    );
    assert!(spk.is_empty());
    b.run_due(
        &Ctx {
            now_ns: DSP_START_NS,
        },
        &mut mem,
    );
    assert_eq!(b.parts.audio.next_event_ns(), Some(DSP_START_NS + 750_000));
    let end = DSP_START_NS + 7_500_000;
    let mut events = 0;
    while let Some(next) = b.next_event_ns().filter(|&t| t <= end) {
        b.run_due(&Ctx { now_ns: next }, &mut mem);
        events += 1;
        assert!(events < 1000, "board deadlines must advance");
    }
    assert_eq!(spk.len(), 360);
    assert_eq!(b.parts.audio.rx_words, [0; 6]);
    let mut pcm = [0; 360];
    assert_eq!(spk.pop(&mut pcm), 360);
    assert!(pcm[324..].iter().all(|&v| v > 7900));
    b.parts.flash.set_dsp_release(false);
    b.run_due(
        &Ctx {
            now_ns: DSP_START_NS + 8_000_000,
        },
        &mut mem,
    );
    assert_eq!(b.parts.audio.next_event_ns(), None);
    b.run_due(
        &Ctx {
            now_ns: DSP_START_NS + 20_000_000,
        },
        &mut mem,
    );
    assert!(spk.is_empty());
}
#[test]
fn scope_latches_tag_offset_and_all_ten_span_bits() {
    let (mut d, mut a, _, _) = setup(14_100_000);
    command(&mut d, 0x12ff_d8f0); // -10 kHz FIX offset
    command(&mut d, 0x30a3_e806); // 1000 kHz, tag A
    a.controls(&d);
    assert_eq!(a.scope.centre_hz, 14_090_000);
    assert_eq!(a.scope.span_hz, 1_000_000);
    a.scope.spectrum(13_590_000_000, 1_000_000, &[-600; 1000]);
    assert_eq!(a.scope.word(), 0x400a_0100);
    assert_eq!(a.scope.word() >> 30, 2);
}
