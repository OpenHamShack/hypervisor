//! Deterministic two-thread virtual time uses the production Ring, Source,
//! and UAC packetiser. The rendezvous schedules producer bursts; it is not
//! a weak-memory proof. pcm::tests::two_threads_move_every_sample_once
//! separately stresses the real ring without a payload-publishing barrier.
use super::*;
use std::{sync::Barrier, thread};
use vl805::audio::{Format, Pcm, Synchronization};

const WARMUP_MS: usize = 200;
const STEADY_MS: usize = 60_000;

fn format(rate: u32, channels: u8) -> Format {
    Format {
        configuration: 1,
        control: 0,
        interface: 1,
        alternate: 1,
        terminal: 1,
        endpoint: 1,
        mps: 196,
        interval: 3,
        channels,
        rate,
        frequency_control: false,
        synchronization: Synchronization::Adaptive,
        feedback: None,
    }
}

#[derive(Debug)]
struct Steady {
    missing: u64,
    underruns: u64,
    rejected: u32,
    discarded: usize,
    corrupt: usize,
    fill_min: usize,
    fill_max: usize,
}

fn run(burst_ms: usize, rate: u32, channels: u8, depth: usize, old_trim: bool) -> Steady {
    let ring = Ring::<4096>::new();
    let clock = Barrier::new(2);
    let f = format(rate, channels);
    let mut pcm = Pcm::new();
    let mut source = Source::new();
    let mut packet = [0; 196];
    // Connection starts with no PCM. Fill the real packetiser's 8/24 ms
    // USB queue, then refill at one packet per ms while production starts.
    for _ in 0..depth {
        pcm.packet(f, 0, &mut packet, &mut || source.sample(&ring));
    }
    let mut result = Steady {
        missing: 0,
        underruns: 0,
        rejected: 0,
        discarded: 0,
        corrupt: 0,
        fill_min: ring.capacity(),
        fill_max: 0,
    };
    let mut before = (0, 0, 0, 0);
    let mut discarded = 0;
    let mut previous = None;
    thread::scope(|scope| {
        let producer = scope.spawn(|| {
            let mut sequence = 0;
            let mut block = [0; 40 * 48];
            for ms in 0..WARMUP_MS + STEADY_MS {
                if ms % burst_ms == 0 {
                    for value in &mut block[..burst_ms * 48] {
                        *value = (sequence % 30_000 + 1) as i16;
                        sequence += 1;
                    }
                    // Never retry a rejected sample: match PcmSink exactly.
                    ring.push(&block[..burst_ms * 48]);
                }
                clock.wait();
                clock.wait();
            }
            sequence
        });
        for ms in 0..WARMUP_MS + STEADY_MS {
            clock.wait();
            if ms == WARMUP_MS {
                before = (pcm.missing, pcm.underruns, ring.dropped(), discarded);
            }
            if old_trim && ring.len() > 1440 {
                // The previous live policy, including its exact thresholds.
                discarded += ring.skip(ring.len() - 960);
            }
            let n = pcm.packet(f, 0, &mut packet, &mut || {
                if old_trim {
                    let mut sample = [0];
                    (ring.pop(&mut sample) == 1).then_some(sample[0])
                } else {
                    source.sample(&ring)
                }
            });
            if ms >= WARMUP_MS {
                for frame in packet[..n].chunks_exact(channels as usize * 2) {
                    let value = i16::from_le_bytes([frame[0], frame[1]]);
                    result.corrupt += usize::from(!(1..=30_000).contains(&value));
                    if channels == 2 {
                        result.corrupt += usize::from(frame[..2] != frame[2..]);
                    }
                    if rate == 48_000 {
                        if let Some(last) = previous {
                            result.corrupt += usize::from(value as i32 != last % 30_000 + 1);
                        }
                        previous = Some(value as i32);
                    }
                }
                let fill = ring.snapshot().len;
                result.fill_min = result.fill_min.min(fill);
                result.fill_max = result.fill_max.max(fill);
            }
            clock.wait();
        }
        assert_eq!(producer.join().unwrap(), (WARMUP_MS + STEADY_MS) * 48);
    });
    result.missing = pcm.missing - before.0;
    result.underruns = pcm.underruns - before.1;
    result.rejected = ring.dropped().wrapping_sub(before.2);
    result.discarded = discarded - before.3;
    result
}

#[test]
fn previous_live_trim_reproduces_silence_and_drops_without_a_full_ring() {
    let old = run(40, 48_000, 2, 24, true);
    std::eprintln!("previous trim, 60 s: {old:?}");
    assert_eq!(old.rejected, 0, "{old:?}");
    assert!(
        old.discarded > 0 && old.missing > 0 && old.underruns > 0,
        "{old:?}"
    );
    assert_eq!(old.missing, old.discarded as u64, "{old:?}");
}

#[test]
fn sixty_seconds_at_48khz_and_1000_packets_per_second_has_no_steady_loss() {
    // Mono/stereo, rational rate conversion, both diagnostic queue depths,
    // and 1/20/40 ms DSP delivery bursts, all with a 48 kHz mono producer.
    for (burst, rate, channels, depth) in [
        (1, 48_000, 2, 24),
        (20, 48_000, 2, 24),
        (40, 48_000, 2, 24),
        (40, 48_000, 1, 8),
        (1, 44_100, 2, 24),
        (40, 44_100, 2, 8),
    ] {
        let fixed = run(burst, rate, channels, depth, false);
        std::eprintln!("fixed {burst} ms/{rate} Hz/{channels} ch/depth {depth}, 60 s: {fixed:?}");
        assert_eq!(
            (
                fixed.missing,
                fixed.underruns,
                fixed.rejected,
                fixed.discarded,
                fixed.corrupt
            ),
            (0, 0, 0, 0, 0),
            "{fixed:?}"
        );
        assert!(fixed.fill_min >= 1024 && fixed.fill_max < 4096, "{fixed:?}");
    }
}

#[test]
fn replug_discards_old_audio_and_primes_again_without_resetting_shared_cursors() {
    let ring = Ring::<4096>::new();
    let mut source = Source::new();
    ring.push(&[1; 2048]);
    assert_eq!(source.sample(&ring), Some(1));
    assert_eq!(source.discard(&ring), 2047);
    assert_eq!(ring.snapshot().head, 2048);
    assert_eq!(ring.snapshot().tail, 2048);
    ring.push(&[2; 2047]);
    assert_eq!(source.sample(&ring), None);
    assert_eq!(ring.len(), 2047);
    ring.push(&[2]);
    assert_eq!(source.sample(&ring), Some(2));
    assert_eq!(ring.dropped(), 0);
}
