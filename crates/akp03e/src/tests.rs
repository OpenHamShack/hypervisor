//! Behaviour, against bytes: the commands and picture sequences as the
//! device takes them, the report descriptor's output length, the output
//! state machine's order and retries, and the JPEG through an independent
//! decoder (the sibling kernel's libs/gfx/tests/jpeg.rs, ported with the encoder:
//! floating-point inverse DCT and its own Huffman walk, so a table or
//! transform mistake in the encoder cannot cancel out).

use super::*;
use super::jpeg::ZIG;

#[derive(Default)]
struct Table {
    entries: Vec<(u32, usize, u8)>,
}
struct Bits {
    bytes: Vec<u8>,
    pos: usize,
}
impl Bits {
    fn read(&mut self, n: usize) -> i32 {
        let mut v = 0;
        for _ in 0..n {
            v = v * 2 + ((self.bytes[self.pos / 8] >> (7 - self.pos % 8)) & 1) as i32;
            self.pos += 1;
        }
        v
    }
    fn symbol(&mut self, t: &Table) -> u8 {
        let mut code = 0;
        for len in 1..=16 {
            code = code * 2 + self.read(1) as u32;
            if let Some(&(_, _, v)) = t.entries.iter().find(|&&(c, n, _)| c == code && n == len) {
                return v;
            }
        }
        panic!("invalid Huffman code")
    }
    fn signed(&mut self, n: usize) -> i32 {
        if n == 0 {
            return 0;
        }
        let x = self.read(n);
        if x < (1 << (n - 1)) {
            x + 1 - (1 << n)
        } else {
            x
        }
    }
}
fn decode(jpeg: &[u8]) -> Vec<u32> {
    assert_eq!(&jpeg[..2], &[255, 216]);
    assert_eq!(&jpeg[jpeg.len() - 2..], &[255, 217]);
    let mut quant = [0f64; 64];
    let mut dc = Table::default();
    let mut ac = Table::default();
    let mut p = 2;
    loop {
        assert_eq!(jpeg[p], 255);
        let marker = jpeg[p + 1];
        let len = u16::from_be_bytes([jpeg[p + 2], jpeg[p + 3]]) as usize;
        let data = &jpeg[p + 4..p + 2 + len];
        p += 2 + len;
        match marker {
            0xe0 => assert_eq!(&data[..5], b"JFIF\0"),
            0xdb => {
                assert_eq!(data[0], 0);
                for i in 0..64 {
                    quant[ZIG[i]] = data[i + 1] as f64;
                }
            }
            0xc0 => assert_eq!(
                data,
                &[8, 0, 64, 0, 64, 3, 1, 0x11, 0, 2, 0x11, 0, 3, 0x11, 0]
            ),
            0xc4 => {
                let table = if data[0] == 0 {
                    &mut dc
                } else {
                    assert_eq!(data[0], 16);
                    &mut ac
                };
                let (mut code, mut at) = (0, 17);
                for n in 1..=16 {
                    for _ in 0..data[n] {
                        table.entries.push((code, n, data[at]));
                        code += 1;
                        at += 1;
                    }
                    code *= 2;
                }
                assert_eq!(at, data.len());
            }
            0xda => {
                assert_eq!(data, &[3, 1, 0, 2, 0, 3, 0, 0, 63, 0]);
                break;
            }
            _ => panic!("unexpected marker {marker:x}"),
        }
    }
    let mut bytes = Vec::new();
    while p < jpeg.len() - 2 {
        let b = jpeg[p];
        p += 1;
        bytes.push(b);
        if b == 255 {
            assert_eq!(jpeg[p], 0);
            p += 1;
        }
    }
    let mut bits = Bits { bytes, pos: 0 };
    let mut last = [0; 3];
    let mut rgb = vec![0; 4096];
    let basis: Vec<Vec<f64>> = (0..8)
        .map(|u| {
            (0..8)
                .map(|x| {
                    let scale = if u == 0 { 1.0 / 2f64.sqrt() } else { 1.0 };
                    scale * (((2 * x + 1) * u) as f64 * std::f64::consts::PI / 16.0).cos()
                })
                .collect()
        })
        .collect();
    for by in (0..64).step_by(8) {
        for bx in (0..64).step_by(8) {
            let mut planes = [[0f64; 64]; 3];
            for c in 0..3 {
                let mut coeff = [0f64; 64];
                let n = bits.symbol(&dc) as usize;
                last[c] += bits.signed(n);
                coeff[0] = last[c] as f64 * quant[0];
                let mut k = 1;
                while k < 64 {
                    let sym = bits.symbol(&ac);
                    if sym == 0 {
                        break;
                    }
                    if sym == 0xf0 {
                        k += 16;
                        assert!(k <= 64);
                        continue;
                    }
                    k += (sym >> 4) as usize;
                    assert!(k < 64);
                    let n = (sym & 15) as usize;
                    assert!(n > 0);
                    coeff[ZIG[k]] = bits.signed(n) as f64 * quant[ZIG[k]];
                    k += 1;
                }
                for y in 0..8 {
                    for x in 0..8 {
                        let mut sum = 0.0;
                        for v in 0..8 {
                            for u in 0..8 {
                                sum += coeff[v * 8 + u] * basis[u][x] * basis[v][y];
                            }
                        }
                        planes[c][y * 8 + x] = sum / 4.0;
                    }
                }
            }
            for y in 0..8 {
                for x in 0..8 {
                    let k = y * 8 + x;
                    let l = planes[0][k] + 128.0;
                    let cb = planes[1][k];
                    let cr = planes[2][k];
                    let conv = |v: f64| v.round().clamp(0.0, 255.0) as u32;
                    rgb[(by + y) * 64 + bx + x] = 0xff000000
                        | conv(l + 1.402 * cr) << 16
                        | conv(l - 0.344136 * cb - 0.714136 * cr) << 8
                        | conv(l + 1.772 * cb);
                }
            }
        }
    }
    assert!(bits.bytes.len() * 8 - bits.pos < 8);
    rgb
}

fn psnr(a: &[u32], b: &[u32]) -> f64 {
    let mse: f64 = a
        .iter()
        .zip(b)
        .flat_map(|(&a, &b)| {
            [0, 8, 16].map(|s| {
                let d = ((a >> s) & 255) as f64 - ((b >> s) & 255) as f64;
                d * d
            })
        })
        .sum::<f64>()
        / (a.len() * 3) as f64;
    10.0 * (255.0 * 255.0 / mse).log10()
}

fn encode(p: &[u32; 4096], turn: Turn) -> Vec<u8> {
    let mut out = vec![0; MAX_JPEG];
    let n = jpeg::encode64(p, turn, &mut out).expect("fits");
    out.truncate(n);
    out
}

fn quadrants() -> Box<[u32; 4096]> {
    let mut p = Box::new([0u32; 4096]);
    for i in 0..4096 {
        let (x, y) = (i % 64, i / 64);
        p[i] = match (x < 32, y < 32) {
            (true, true) => 0xff0000,
            (false, true) => 0x00ff00,
            (true, false) => 0x0000ff,
            (false, false) => 0xffff00,
        };
    }
    p
}

#[test]
fn jpeg_round_trips_flat_colours_and_noise() {
    for color in [0x000000, 0xffffff, 0xff0000, 0x00ff00, 0x0000ff] {
        let p = Box::new([color; 4096]);
        assert!(psnr(&p[..], &decode(&encode(&p, Turn::None))) > 40.0);
    }
    let mut seed = 7u32;
    let mut p = Box::new([0u32; 4096]);
    for v in p.iter_mut() {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        *v = seed & 0xffffff;
    }
    let mut out = vec![0; 32768];
    let n = jpeg::encode64(&p, Turn::None, &mut out).unwrap();
    assert!(psnr(&p[..], &decode(&out[..n])) > 27.0);
    assert!(jpeg::encode64(&p, Turn::None, &mut [0; 64]).is_none(), "too small an output is refused");
}

#[test]
fn each_turn_moves_the_quadrants_where_it_says() {
    let p = quadrants();
    // Where the top-left (red) quadrant ends up.
    for (turn, at) in [(Turn::None, (10, 10)), (Turn::Clockwise, (50, 10)), (Turn::Half, (50, 50)), (Turn::Anticlockwise, (10, 50))] {
        let g = decode(&encode(&p, turn));
        let (x, y) = at;
        assert!(psnr(&[0xff0000], &[g[y * 64 + x]]) > 30.0, "{turn:?}");
        // And every output pixel is the source pixel the turn names.
        for (x, y) in [(5, 7), (40, 12), (20, 60), (60, 33)] {
            let (sx, sy) = turn.source(x, y);
            assert!(psnr(&[p[sy * 64 + sx]], &[g[y * 64 + x]]) > 30.0, "{turn:?} {x},{y}");
        }
    }
}

fn glyph_block(c: u8, row: usize) -> u16 {
    // A stand-in font: a solid 16x32 block for every letter but space.
    if c == b' ' || !(4..28).contains(&row) { 0 } else { 0x7ffe }
}

#[test]
fn a_face_is_framed_and_its_lines_fit_the_key() {
    let style = Style { paper: 0x303438, edge: 0x606870, ink: 0xf0f0f0, tag: 0xe0a040 };
    let mut px = [0u32; 4096];
    let inked = |px: &[u32; 4096]| (0..4096).filter(|&i| px[i] == 0xf0f0f0).map(|i| (i % 64, i / 64)).collect::<Vec<_>>();
    // Four letters fit at full width: 4 x 16 = 64 is more than the
    // margins allow, so even they are squeezed a little.
    draw_face("EXIT", None, &style, 16, 32, &glyph_block, &mut px);
    assert_eq!((px[0], px[63], px[64 * 63], px[64 * 32 + 1]), (0x606870, 0x606870, 0x606870, 0x303438));
    let ink = inked(&px);
    assert!(!ink.is_empty());
    assert!(ink.iter().all(|&(x, y)| (4..60).contains(&x) && (4..60).contains(&y)), "inside the margins");
    // Two lines: one above the middle, one below.
    draw_face("P.AMP\nATT", None, &style, 16, 32, &glyph_block, &mut px);
    let ink = inked(&px);
    assert!(ink.iter().any(|&(_, y)| y < 32) && ink.iter().any(|&(_, y)| y >= 32));
    assert!(ink.iter().all(|&(x, y)| (4..60).contains(&x) && (4..60).contains(&y)));
    // With a page number: the number in the top left corner, the label
    // below it and still inside the margins.
    draw_face("P.AMP\nATT", Some(2), &style, 16, 32, &glyph_block, &mut px);
    let tag: Vec<_> = (0..4096).filter(|&i| px[i] == 0xe0a040).map(|i| (i % 64, i / 64)).collect();
    assert!(!tag.is_empty() && tag.iter().all(|&(x, y)| x < 12 && y < 17), "{tag:?}");
    let ink = inked(&px);
    assert!(ink.iter().all(|&(x, y)| (4..60).contains(&x) && (16..60).contains(&y)), "below the number");
    assert!(ink.iter().any(|&(_, y)| y < 38) && ink.iter().any(|&(_, y)| y >= 38), "two lines");
    // And it encodes well inside a face's buffer.
    let j = encode(&px, Turn::Anticlockwise);
    assert!(j.len() < MAX_JPEG / 2, "{} bytes", j.len());
}

#[test]
fn commands_are_framed_as_the_device_takes_them() {
    let mut r = [0xaau8; 512];
    wake(0, 70, &mut r);
    assert_eq!(&r[..8], b"CRT\0\0DIS");
    assert!(r[8..].iter().all(|&b| b == 0), "zero padded");
    wake(2, 70, &mut r);
    assert_eq!(&r[..12], b"CRT\0\0CLE\0\0\0\xff");
    wake(3, 150, &mut r);
    assert_eq!(&r[..11], b"CRT\0\0LIG\0\0\x64", "brightness at most 100");
    assert!(!wake(5, 70, &mut r));
}

#[test]
fn a_picture_is_bat_pieces_stp() {
    let jpeg: Vec<u8> = (0..1500u32).map(|i| i as u8).collect();
    for report in [512, 1024] {
        let n = image_reports(jpeg.len(), report);
        assert_eq!(n, 2 + 1500usize.div_ceil(report));
        let mut r = vec![0u8; report];
        assert!(image_report(3, &jpeg, 0, &mut r));
        // The length big-endian, then the key (Flex's note: get this wrong
        // and the device waits for data that never comes).
        assert_eq!(&r[..13], b"CRT\0\0BAT\0\0\x05\xdc\x03");
        let mut back = Vec::new();
        for at in 1..n - 1 {
            assert!(image_report(3, &jpeg, at, &mut r));
            back.extend_from_slice(&r);
        }
        assert_eq!(&back[..1500], &jpeg[..]);
        assert!(back[1500..].iter().all(|&b| b == 0));
        assert!(image_report(3, &jpeg, n - 1, &mut r));
        assert_eq!(&r[..8], b"CRT\0\0STP");
        assert!(!image_report(3, &jpeg, n, &mut r));
        assert!(!image_report(7, &jpeg, 0, &mut r), "keys are 1-6");
    }
}

#[test]
fn the_output_length_comes_from_the_report_descriptor() {
    // A vendor-page descriptor of the shape this family uses: a 512-byte
    // input report and a 1024-byte output report, 8-bit fields.
    let d = [
        0x06, 0x00, 0xff, // usage page (vendor)
        0x09, 0x01, // usage
        0xa1, 0x01, // collection (application)
        0x09, 0x02, 0x15, 0x00, 0x26, 0xff, 0x00, // logical 0..255
        0x75, 0x08, // report size 8
        0x96, 0x00, 0x02, // report count 512
        0x81, 0x02, // input
        0x09, 0x03,
        0xa4, // push
        0x75, 0x01, 0x95, 0x01, 0xb4, // a pushed change, popped
        0x96, 0x00, 0x04, // report count 1024
        0x91, 0x02, // output
        0xc0,
    ];
    assert_eq!(output_report_bytes(&d), Some(1024));
    assert_eq!(output_report_bytes(&d[..19]), None, "no output item");
    assert_eq!(output_report_bytes(&[0x75, 0x08, 0x96, 0x00]), None, "truncated");
}

#[test]
fn out_wakes_then_lights_then_sends_each_face_once() {
    let mut o = Box::new(Out::new());
    let mut r = vec![0u8; MAX_REPORT];
    let face: Vec<u8> = vec![0x55; 700];
    assert!(o.set_face(2, &face));
    o.attach(512);
    let mut verbs = Vec::new();
    while let Some(n) = o.next(&mut r) {
        assert_eq!(n, 512);
        verbs.push(if &r[..3] == b"CRT" { String::from_utf8(r[5..8].to_vec()).unwrap() } else { "data".into() });
        o.sent();
    }
    assert_eq!(verbs, ["DIS", "LIG", "CLE", "LIG", "STP", "BAT", "data", "data", "STP"]);
    assert!(o.idle());
    // The same face again sends nothing; a new one, or a brightness, does.
    assert!(o.set_face(2, &face));
    assert!(o.next(&mut r).is_none());
    o.brightness(30);
    assert!(o.next(&mut r).is_some());
    assert_eq!(&r[5..11], b"LIG\0\0\x1e");
}

#[test]
fn a_report_not_taken_is_sent_again_and_a_sequence_is_never_split() {
    let mut o = Box::new(Out::new());
    let mut r = vec![0u8; MAX_REPORT];
    o.attach(1024);
    for _ in 0..5 {
        o.next(&mut r).unwrap();
        o.sent();
    }
    assert!(o.set_face(1, &[1; 1500]));
    o.next(&mut r).unwrap();
    assert_eq!(&r[5..8], b"BAT");
    // Not taken: the same report again.
    o.next(&mut r).unwrap();
    assert_eq!(&r[5..8], b"BAT");
    o.sent();
    // A brightness change mid-picture waits for the picture's STP.
    o.brightness(10);
    let mut seen = Vec::new();
    while o.next(&mut r).is_some() {
        seen.push(if &r[..3] == b"CRT" { String::from_utf8(r[5..8].to_vec()).unwrap() } else { "data".into() });
        o.sent();
    }
    assert_eq!(seen, ["data", "data", "STP", "LIG", "STP"]);
    // A new device is woken and shown everything again.
    o.attach(1024);
    let mut n = 0;
    while o.next(&mut r).is_some() {
        o.sent();
        n += 1;
    }
    assert_eq!(n, 5 + 4);
}

#[test]
fn a_face_takes_its_background_and_keeps_its_frame() {
    let mut px = [0u32; 4096];
    let glyph = |_: u8, _: usize| 0u16;
    // input::deck's colours: plain, on, P.AMP 1, P.AMP 2, ATT.
    for paper in [0x30_3438, 0x1e_7a34, 0x1f_5fc8, 0x8a_2fb0, 0xc8_6414] {
        draw_face("NB", None, &Style::on(paper), 16, 32, &glyph, &mut px);
        assert_eq!(px[32 * 64 + 32], paper);
        assert_eq!(px[0], 0x606870, "the frame is the same either way");
        // And it survives the JPEG: each channel within a few steps.
        let back = decode(&encode(&px, Turn::None));
        for s in [0, 8, 16] {
            let d = ((back[2080] >> s) & 255) as i32 - ((paper >> s) & 255) as i32;
            assert!(d.abs() < 12, "{paper:#x} came back {:#x}", back[2080]);
        }
    }
}
