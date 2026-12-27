//! Host file sink using the production FPGA tap and synthetic RX sources.
//! Output is raw 48 kHz stereo s16le, MAIN left, SUB right.
use hv_core::pcm::PcmSink;
use ic9700::{
    audio::{Config, FpgaAudio},
    usb_codec::Controls,
};
use std::{fs::OpenOptions, io::Write, sync::Mutex};

struct FileSink(Mutex<std::fs::File>);
impl PcmSink for FileSink {
    fn push(&self, pcm: &[i16]) -> usize {
        let bytes: Vec<_> = pcm.iter().flat_map(|v| v.to_le_bytes()).collect();
        self.0
            .lock()
            .unwrap()
            .write_all(&bytes)
            .expect("PCM file write");
        pcm.len()
    }
}
fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: usb_codec_host OUTPUT.s16le");
    let file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .expect("new output file");
    let sink = Box::leak(Box::new(FileSink(Mutex::new(file))));
    let mut audio = FpgaAudio::new(Config {
        noise: 0,
        ..Config::default()
    });
    audio.usb.set_sink(sink);
    audio.usb.controls(Controls {
        level: 8,
        open: [true; 2],
    });
    for ms in 1..=1000 {
        audio.usb_tick(ms * 1_000_000);
    }
    assert_eq!(audio.rx_words, [0; 6]);
    assert_eq!((audio.usb.samples, audio.usb.dropped), (96000, 0));
    assert_eq!(audio.tx_words, [0; 6]);
    eprintln!("48000 stereo frames written; synthetic MAIN 1 kHz / SUB 1.5 kHz; USB level 8/255 (analogue headroom)");
}
