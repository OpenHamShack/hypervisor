mod support;
use icom_hv_desktop::{
    audio_capture::Wav,
    ft8::{self, Decoder, Event, Job, Model, Slotter},
    python::Python,
};
use speaker_wire::Frame;
use std::time::{Duration, UNIX_EPOCH};
#[test]
fn live_model_uses_the_running_radio_and_emits_only_complete_utc_slots() {
    let (client, server) = support::control(vec![(
        "info".into(),
        "ok tag=test radio=ic7300 lcd=1,1,3 audio_channels=1\n".into(),
    )]);
    let mut model = Model::refresh(&client).unwrap();
    assert!(model.live_available);
    server.join().unwrap();
    let mut slots = Slotter::default();
    let mut frame = Frame::EMPTY;
    let mut complete = None;
    for sequence in 0..750 {
        frame.header.sequence = sequence;
        complete = slots.push(
            &frame,
            UNIX_EPOCH + Duration::from_millis(30_020 + sequence as u64 * 20),
        );
        if sequence < 749 {
            assert!(complete.is_none());
        }
    }
    let complete = complete.unwrap();
    assert_eq!(complete.unix, 30);
    assert_eq!(complete.pcm.len(), ft8::SLOT);
    slots.reset();
    for sequence in 0..400 {
        frame.header.sequence = sequence;
        assert!(
            slots
                .push(
                    &frame,
                    UNIX_EPOCH + Duration::from_millis(30_020 + sequence as u64 * 20)
                )
                .is_none()
        );
    }
    frame.header.sequence = 500;
    assert!(
        slots
            .push(&frame, UNIX_EPOCH + Duration::from_millis(40_020))
            .is_none()
    );
    model.accept(ft8::parse(br#"[{"time":"2026-11-25T00:00:00Z","snr":-9,"dt":0.1,"freq":1500,"message":"CQ K1ABC FN42"}]"#,0.0).unwrap());
    assert_eq!(model.rows[0].message, "CQ K1ABC FN42");
    assert!(ft8::parse(br#"[{"message":"missing fields"}]"#, 0.0).is_err());
}
#[test]
fn recorded_stereo_speaker_audio_decodes_with_the_real_python_ft8_tool() {
    let python = Python::default();
    let dir =
        std::env::temp_dir().join(format!("ihv-deskpanels-ft8-fixture-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mono = dir.join("mono.wav");
    let stereo = dir.join("speaker.wav");
    let generated = python
        .command()
        .args([
            "-m",
            "tools.ft8",
            "encode",
            "CQ K1ABC FN42",
            "--noise",
            "0",
            "-o",
        ])
        .arg(&mono)
        .output()
        .expect("Python is required for the FT8 subprocess integration test");
    assert!(
        generated.status.success(),
        "{}",
        String::from_utf8_lossy(&generated.stderr)
    );
    let raw = std::fs::read(&mono).unwrap();
    let mut wav = Wav::create(&stereo, 2, 48000).unwrap();
    let pcm: Vec<i16> = raw[44..]
        .chunks_exact(2)
        .flat_map(|b| [i16::from_le_bytes([b[0], b[1]]); 8])
        .collect();
    wav.write(&pcm).unwrap();
    wav.finish().unwrap();
    let decoder = Decoder::new(python);
    decoder.jobs.send(Job::File(stereo)).unwrap();
    let mut found = false;
    loop {
        match decoder
            .events
            .recv_timeout(Duration::from_secs(120))
            .unwrap()
        {
            Event::Rows(rows) => found |= rows.iter().any(|r| r.message == "CQ K1ABC FN42"),
            Event::Done(result) => {
                result.unwrap();
                break;
            }
            Event::Busy => {}
        }
    }
    assert!(
        found,
        "the recorded-audio resampler must preserve the FT8 packet"
    );
    drop(decoder);
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn decimation_rejects_aliases_and_subprocess_errors_are_reported() {
    let sine = |hz: f64| {
        (0..4800)
            .map(|n| {
                (12000.0 * (2.0 * std::f64::consts::PI * hz * n as f64 / 48000.0).sin()) as i16
            })
            .collect::<Vec<_>>()
    };
    let energy = |v: Vec<i16>| v[100..].iter().map(|s| (*s as f64).powi(2)).sum::<f64>();
    let pass = energy(ft8::Downsample::default().convert(&sine(1500.0), 1));
    let stop = energy(ft8::Downsample::default().convert(&sine(10000.0), 1));
    assert!(stop < pass / 1000.0);
    let decoder = Decoder::new(Python {
        executable: "missing-ihv-python-executable".into(),
        ..Python::default()
    });
    decoder
        .jobs
        .send(Job::Live(ft8::Slot {
            pcm: vec![0; ft8::SLOT],
            unix: 30,
        }))
        .unwrap();
    loop {
        if let Event::Done(result) = decoder.events.recv_timeout(Duration::from_secs(5)).unwrap() {
            assert!(result.unwrap_err().contains("Cannot run Python"));
            break;
        }
    }
}
