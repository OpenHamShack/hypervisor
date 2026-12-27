use super::*;
use alloc::vec;
use parts::rflink::{RfLink, RfSink};
use std::{format, vec::Vec};
struct Bytes(Vec<u8>);
impl ReadAt for Bytes {
    fn len(&self) -> u64 {
        self.0.len() as u64
    }
    fn read(&mut self, at: u64, out: &mut [u8]) -> meta::Result<()> {
        out.copy_from_slice(
            self.0
                .get(at as usize..at as usize + out.len())
                .ok_or("short read")?,
        );
        Ok(())
    }
}
fn chunk(out: &mut Vec<u8>, tag: &[u8; 4], data: &[u8]) {
    out.extend(tag);
    out.extend((data.len() as u32).to_le_bytes());
    out.extend(data);
    if !data.len().is_multiple_of(2) {
        out.push(0);
    }
}
fn wav(rate: u32, encoding: Encoding, data: &[u8], auxi: Option<u32>) -> Vec<u8> {
    let (tag, bits) = match encoding {
        Encoding::U8 => (1u16, 8u16),
        Encoding::I16 => (1, 16),
        Encoding::F32 => (3, 32),
    };
    let mut fmt = Vec::new();
    fmt.extend(tag.to_le_bytes());
    fmt.extend(2u16.to_le_bytes());
    fmt.extend(rate.to_le_bytes());
    fmt.extend((rate * encoding.bytes() as u32).to_le_bytes());
    fmt.extend((encoding.bytes() as u16).to_le_bytes());
    fmt.extend(bits.to_le_bytes());
    let mut out = b"RIFF\0\0\0\0WAVE".to_vec();
    chunk(&mut out, b"fmt ", &fmt);
    if let Some(f) = auxi {
        let mut b = [0; 164];
        b[32..36].copy_from_slice(&f.to_le_bytes());
        chunk(&mut out, b"auxi", &b);
    }
    chunk(&mut out, b"data", data);
    let n = out.len() as u32 - 8;
    out[4..8].copy_from_slice(&n.to_le_bytes());
    out
}
fn kiwi_meta(name: &str, rate: u32) -> Vec<u8> {
    format!(r#"{{"schema":1,"files":[{{"name":"{name}"}}],"format":"wav IQ","sample_rate":{rate}.0,"centre_hz":14045000.0,"utc_start":"2026-11-24T12:00:00Z","seconds":1.0,"source":"synthetic KiwiSDR","modes":["cw"],"band":"20m"}}"#).into_bytes()
}
fn sigmf_meta(datatype: &str, rate: u32) -> Vec<u8> {
    format!(r#"{{"global":{{"core:datatype":"{datatype}","core:sample_rate":{rate},"core:version":"1.2.0"}},"captures":[{{"core:sample_start":0,"core:frequency":14045000.0}}],"annotations":[]}}"#).into_bytes()
}
#[test]
fn brian_kiwi_plain_riff_and_sidecar_match_by_name() {
    for rate in [11999, 12000] {
        let b = wav(rate, Encoding::I16, &[0; 48], None);
        assert_eq!(&b[12..16], b"fmt ");
        assert_eq!(&b[36..40], b"data");
        let side = meta::sidecar(&kiwi_meta("kiwi IQ.wav", rate), "kiwi IQ.wav").unwrap();
        let m = meta::wav(&mut Bytes(b.clone()), "kiwi IQ.wav", side).unwrap();
        assert_eq!(
            (m.centre, m.rate, m.offset, m.samples()),
            (14045000, rate, 44, 12)
        );
        assert!(
            meta::sidecar(&kiwi_meta("other.wav", rate), "kiwi IQ.wav")
                .unwrap()
                .is_none()
        );
        assert!(
            meta::wav(&mut Bytes(b.clone()), "kiwi IQ.wav", None)
                .unwrap_err()
                .contains("centre frequency missing")
        );
        assert!(meta::wav(&mut Bytes(b), "kiwi IQ.wav", Some((14045000, rate + 1))).is_err());
    }
}
#[test]
fn auxi_sdrconnect_sdrsharp_hdsdr_and_sample_encodings() {
    for encoding in [Encoding::U8, Encoding::I16, Encoding::F32] {
        let b = wav(
            96000,
            encoding,
            &vec![0; encoding.bytes() * 16],
            Some(145500000),
        );
        let m = meta::wav(&mut Bytes(b), "SDRuno.wav", None).unwrap();
        assert_eq!(m.centre, 145500000);
        assert_eq!(m.encoding, encoding);
    }
    for (name, hz) in [
        ("SDRconnect_IQ_20261124_120000_14074000HZ.wav", 14074000),
        ("HDSDR_20261124_14074kHz_RF.wav", 14074000),
        ("SDRSharp_20261124_14074000Hz_IQ.wav", 14074000),
        ("test_14.074kHz.wav", 14074),
    ] {
        let m = meta::wav(
            &mut Bytes(wav(12000, Encoding::I16, &[0; 32], None)),
            name,
            None,
        )
        .unwrap();
        assert_eq!(m.centre, hz);
    }
    assert!(meta::filename_frequency("not14074kHz.wav").is_none());
    assert_eq!(Encoding::U8.decode(&[0, 255]), [-32768, 32512]);
    assert_eq!(Encoding::I16.decode(&[0, 128, 255, 127]), [-32768, 32767]);
    let mut b = f32::NAN.to_le_bytes().to_vec();
    b.extend(0.5f32.to_le_bytes());
    assert_eq!(Encoding::F32.decode(&b), [0, 16383]);
}
#[test]
fn brian_sigmf_pairs_all_rates_and_explicit_fast_limit() {
    for datatype in ["ci16_le", "cf32_le"] {
        for rate in [96000, 200000, 1200000, 2400000] {
            let bytes = if datatype == "ci16_le" { 4 } else { 8 } * rate as u64;
            let m = meta::sigmf(&sigmf_meta(datatype, rate), bytes).unwrap();
            assert_eq!(m.samples(), rate as u64);
            assert_eq!(m.rate, rate);
            assert_eq!(m.playable().is_ok(), rate <= meta::MAX_RATE);
        }
    }
    assert!(meta::sigmf(&sigmf_meta("ci16_be", 96000), 400).is_err());
    assert!(meta::sigmf(&sigmf_meta("cf32_le", 96000), 401).is_err());
    let changed = String::from_utf8(sigmf_meta("ci16_le", 96000))
        .unwrap()
        .replace("\"annotations\":[]", "\"annotations\":[]")
        .replace("\"core:sample_start\":0", "\"core:sample_start\":10");
    assert!(meta::sigmf(changed.as_bytes(), 400).is_err());
}
#[test]
fn malformed_chunks_json_and_unknown_metadata_have_reasons() {
    let mut b = wav(12000, Encoding::I16, &[0; 32], Some(14074000));
    b.truncate(b.len() - 1);
    assert!(meta::wav(&mut Bytes(b), "a.wav", None).is_err());
    assert!(meta::sidecar(b"{broken}", "a.wav").is_err());
    assert!(meta::sidecar(br#"{"schema":1,"schema":1}"#, "a.wav").is_err());
    let b=br#"{"schema":1,"files":[{"name":"a\u0020b.wav"}],"format":"wav IQ","centre_hz":14074000,"sample_rate":12000}"#;
    assert_eq!(
        meta::sidecar(b, "a b.wav").unwrap(),
        Some((14074000, 12000))
    );
    let mut b = wav(12000, Encoding::I16, &[0; 32], Some(14074000));
    b[22..24].copy_from_slice(&1u16.to_le_bytes());
    assert!(meta::wav(&mut Bytes(b), "a.wav", None).is_err());
}
struct Disk {
    b: Vec<u8>,
    read_only: bool,
}
impl BlockDevice for Disk {
    fn sectors(&self) -> u64 {
        self.b.len() as u64 / 512
    }
    fn read(&mut self, lba: u64, b: &mut [u8]) -> fatfs::Result<()> {
        b.copy_from_slice(
            self.b
                .get(lba as usize * 512..lba as usize * 512 + b.len())
                .ok_or(fatfs::Error::Io)?,
        );
        Ok(())
    }
    fn write(&mut self, lba: u64, b: &[u8]) -> fatfs::Result<()> {
        assert!(!self.read_only, "player wrote the stick");
        self.b[lba as usize * 512..lba as usize * 512 + b.len()].copy_from_slice(b);
        Ok(())
    }
}
fn disk(files: &[(&str, Vec<u8>)]) -> Disk {
    let mut d = Disk {
        b: vec![0; 36 << 20],
        read_only: false,
    };
    fatfs::format::format(
        &mut d,
        &fatfs::format::Options {
            spc: 1,
            fat16: false,
            label: *b"SYNTHETIC  ",
            serial: 42,
            hidden: 0,
        },
    )
    .unwrap();
    let mut f = fatfs::fat::Fat::mount(&mut d).unwrap();
    f.mkdir("Kiwi").unwrap();
    for (p, b) in files {
        f.write(p, b).unwrap();
    }
    f.flush().unwrap();
    drop(f);
    d.read_only = true;
    d
}
#[derive(Default)]
struct Sink {
    pcm: Vec<i16>,
    digital: Vec<i16>,
    rate: u32,
    level: i32,
    bin: Option<usize>,
    offs: usize,
}
impl RfSink for Sink {
    fn discriminator(&mut self,rate:u32,p:&[i16]) { self.rate=rate; self.digital.extend(p); }
    fn audio(&mut self, rate: u32, p: &[i16]) {
        self.rate = rate;
        self.pcm.extend(p);
    }
    fn level(&mut self, l: i32) {
        self.level = l;
    }
    fn spectrum(&mut self, _: u64, _: i64, _: i64, p: &[i16]) {
        self.bin = p.iter().enumerate().max_by_key(|(_, v)| *v).map(|(i, _)| i);
    }
    fn off(&mut self) {
        self.offs += 1;
    }
}
// The global RF ring is exercised only here, all other player tests avoid
// shared globals so parallel host tests cannot race a producer/consumer.
#[test]
fn usb_catalogue_player_frames_loop_and_out_of_band_use_the_real_rflink() {
    let mut samples = Vec::new();
    for n in 0..12000 {
        let a = 2.0 * std::f64::consts::PI * 1500.0 * n as f64 / 12000.0;
        for v in [(a.cos() * 8000.0) as i16, (a.sin() * 8000.0) as i16] {
            samples.extend(v.to_le_bytes());
        }
    }
    let mut d = disk(&[
        ("Kiwi/tones.wav", wav(12000, Encoding::I16, &samples, None)),
        ("Kiwi/meta.json", kiwi_meta("tones.wav", 12000)),
        ("unknown.wav", wav(12000, Encoding::I16, &[0; 32], None)),
        ("fast.sigmf-meta", sigmf_meta("cf32_le", 2400000)),
        ("fast.sigmf-data", vec![0; 800]),
        ("orphan.sigmf-data", vec![0; 8]),
    ]);
    let mut v = Volume::open(&mut d).unwrap();
    let (cat, dropped) = scan(&mut v).unwrap();
    assert_eq!((cat.len(), dropped), (4, 0));
    assert!(
        cat.iter()
            .find(|i| i.path() == "unknown.wav")
            .unwrap()
            .reason()
            .contains("centre frequency missing")
    );
    assert!(
        cat.iter()
            .find(|i| i.path() == "fast.sigmf-meta")
            .unwrap()
            .reason()
            .contains("too fast")
    );
    let it = *cat.iter().find(|i| i.path() == "Kiwi/tones.wav").unwrap();
    let mut p = Player::open(&mut v, it, 0).unwrap();
    let mut buf = vec![0; BLOCK];
    let mut sink = Sink::default();
    let mut link = RfLink::<512>::new();
    let mut bytes = [0u8; 8192];
    let mut now = 0;
    for _ in 0..50 {
        p.block(&mut v, &mut buf, now, (14046000, Mode::Usb), true)
            .unwrap();
        let n = RF.to_radio.pop(&mut bytes);
        link.feed(now * 1000, &bytes[..n], &mut sink);
        now += 40000;
    }
    assert_eq!((p.position, p.loops, sink.rate), (0, 2, 12000));
    assert_eq!(sink.pcm.len(), 24000);
    assert!(sink.level > -600);
    assert_eq!(sink.bin, Some(320));
    assert_eq!(link.bad, 0);
    let pcm = &sink.pcm[6000..12000];
    let mut re = 0.0;
    let mut im = 0.0;
    for (n, &x) in pcm.iter().enumerate() {
        let a = 2.0 * std::f64::consts::PI * 500.0 * n as f64 / 12000.0;
        re += x as f64 * a.cos();
        im += x as f64 * a.sin();
    }
    assert!((re * re + im * im).sqrt() / pcm.len() as f64 > 3000.0);
    assert_eq!(
        &sink.pcm[..12000],
        &sink.pcm[12000..],
        "loop restarts DSP deterministically"
    );
    sink.pcm.clear();
    p.block(&mut v, &mut buf, now, (14060000, Mode::Usb), true)
        .unwrap();
    let n = RF.to_radio.pop(&mut bytes);
    link.feed(now * 1000, &bytes[..n], &mut sink);
    assert!(sink.pcm.iter().all(|&x| x == 0));
    assert_eq!(sink.level, FLOOR);
    sink.pcm.clear();
    p.block(&mut v,&mut buf,now+40000,(14045000,Mode::Dv),true).unwrap();
    let n=RF.to_radio.pop(&mut bytes);
    for chunk in bytes[..n].chunks(11) {link.feed(now*1000,chunk,&mut sink);}
    assert!(sink.pcm.is_empty());
    assert!(!sink.digital.is_empty());
    assert_eq!(link.bad,0);
    assert!(!p.due(0));
    assert!(p.late(5_000_000));
}
#[test]
fn coverage_is_per_radio_and_unknown_metadata_stays_visible() {
    assert!(coverage("ic7300", 14000000, 14100000));
    assert!(!coverage("ic9700", 14000000, 14100000));
    assert!(coverage("ic9700", 145000000, 146000000));
    assert!(coverage("ic705", 430000000, 431000000));
    let i = Item::new("unknown.wav", Err("centre missing"));
    assert!(i.covers("ic7300"));
    assert!(!i.playable());
    assert_eq!(Item::decode(i.encode()).unwrap().reason(), "centre missing");
}

#[test]
fn rf64_ds64_and_extensible_float_wav_are_read_by_chunks() {
    let mut b=b"RF64\xff\xff\xff\xffWAVE".to_vec();
    let mut ds=[0u8;28];ds[8..16].copy_from_slice(&16u64.to_le_bytes());ds[16..24].copy_from_slice(&2u64.to_le_bytes());chunk(&mut b,b"ds64",&ds);
    let mut fmt=[0u8;40];fmt[..2].copy_from_slice(&0xfffeu16.to_le_bytes());fmt[2..4].copy_from_slice(&2u16.to_le_bytes());fmt[4..8].copy_from_slice(&96000u32.to_le_bytes());fmt[8..12].copy_from_slice(&(96000u32*8).to_le_bytes());fmt[12..14].copy_from_slice(&8u16.to_le_bytes());fmt[14..16].copy_from_slice(&32u16.to_le_bytes());fmt[16..18].copy_from_slice(&22u16.to_le_bytes());fmt[18..20].copy_from_slice(&32u16.to_le_bytes());fmt[24..28].copy_from_slice(&3u32.to_le_bytes());fmt[28..40].copy_from_slice(&[0,0,0x10,0,0x80,0,0,0xaa,0,0x38,0x9b,0x71]);chunk(&mut b,b"fmt ",&fmt);chunk(&mut b,b"JUNK",&[42]);
    b.extend(b"data\xff\xff\xff\xff");b.extend([0;16]);let len=b.len() as u64-8;b[20..28].copy_from_slice(&len.to_le_bytes());
    let m=meta::wav(&mut Bytes(b.clone()),"SDRconnect_IQ_14074000HZ.wav",None).unwrap();assert_eq!((m.centre,m.rate,m.encoding,m.bytes),(14074000,96000,Encoding::F32,16));
    b[28..36].copy_from_slice(&17u64.to_le_bytes());assert!(meta::wav(&mut Bytes(b),"x_14074kHz.wav",None).is_err());
}

#[test]
fn dd_wideband_metadata_is_limited_to_23cm() {
    let mut m = Metadata { centre: 1_260_000_000, rate: 600_000,
        encoding: Encoding::I16, offset: 0, bytes: 4 };
    assert!(m.playable().is_ok());
    m.centre = 145_000_000;
    assert!(m.playable().is_err());
    m.centre = 1_260_000_000;
    m.rate = 2_048_001;
    assert!(m.playable().is_err());
}

#[test]
fn published_frontend_controls_reach_the_usb_iq_chain_and_clear_for_other_radios() {
    fn audio(control: u32, ic9700: bool) -> Vec<i16> {
        let mut dsp = Receiver::new(48_000, 145_000_000);
        dsp.tune(145_000_000, Mode::Usb);
        configure_frontend(&mut dsp, ic9700, 145_000_000, control);
        (0..6000).filter_map(|n| {
            let p = std::f64::consts::TAU * n as f64 / 48.;
            dsp.push([(400. * p.cos()) as i32, (400. * p.sin()) as i32])
        }).skip(500).collect()
    }
    let bypass = audio(0, true);
    assert_eq!(bypass, audio(1 << 31, true));
    assert_eq!(bypass, audio((1 << 31) | 4, false));
    let energy = |v: Vec<i16>| v.into_iter().map(|v| i64::from(v).pow(2)).sum::<i64>();
    let reference = energy(bypass);
    assert!(energy(audio((1 << 31) | 4, true)) > reference * 70);
    assert!(energy(audio((1 << 31) | 16, true)) < reference / 8);
}
