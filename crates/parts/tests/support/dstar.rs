// Synthetic receive fixture only. No RF output or vocoder implementation.
#![allow(dead_code)] // Each test/example uses a different part of the fixture.
pub const RATE: u32 = 48_000;
pub const CENTRE: i64 = 145_500_000;
pub const FRAMES: usize = 126;
pub const MESSAGE: &[u8; 20] = b"IC705 RX ONLY TEST  ";
pub const LOSS_MESSAGE: &[u8; 20] = b"IC705 ABRUPT LOSS   ";

/// Distinct identities prevent a stale first reception from proving recovery.
pub fn acceptance_header(loss: bool) -> [u8; 41] {
    let mut h = header();
    if loss {
        h[27..35].copy_from_slice(b"N0LOSS  ");
        let crc = parts_crc(&h[..39]);
        h[39..].copy_from_slice(&crc.to_le_bytes());
    }
    h
}

/// Clean public-spec end pattern, or carrier cut 37 bits into the next frame.
/// No end pattern or artificial silence is appended to the loss waveform.
pub fn acceptance_iq(loss: bool) -> Vec<[i32; 2]> {
    let h = acceptance_header(loss);
    let mut bits = burst_message(
        h,
        FRAMES + usize::from(loss),
        if loss { LOSS_MESSAGE } else { MESSAGE },
    );
    if loss {
        bits.truncate(160 + 15 + 660 + FRAMES * 96 + 37);
    }
    let mut iq = gmsk(&bits, RATE, 0., false);
    if loss {
        iq.truncate(bits.len() * (RATE / 4800) as usize);
    }
    iq
}

pub fn header() -> [u8; 41] {
    let mut h = [0; 41];
    h[3..11].copy_from_slice(b"DIRECT  ");
    h[11..19].copy_from_slice(b"DIRECT  ");
    h[19..27].copy_from_slice(b"CQCQCQ  ");
    h[27..35].copy_from_slice(b"N0CALL  ");
    h[35..39].copy_from_slice(b"TEST");
    let crc = parts_crc(&h[..39]);
    h[39..].copy_from_slice(&crc.to_le_bytes());
    h
}
fn parts_crc(data: &[u8]) -> u16 {
    // Polynomial division, independent of the receiver's reflected recurrence.
    let mut c = 0xffffu16;
    for &v in data {
        c ^= (v.reverse_bits() as u16) << 8;
        for _ in 0..8 {
            c = (c << 1) ^ if c & 0x8000 != 0 { 0x1021 } else { 0 };
        }
    }
    (!c).reverse_bits()
}
pub fn bytes(bits: &mut Vec<u8>, data: &[u8]) {
    for &b in data {
        for n in 0..8 {
            bits.push((b >> n) & 1);
        }
    }
}
pub fn burst(h: [u8; 41], frames: usize) -> Vec<u8> {
    burst_message(h, frames, MESSAGE)
}
pub fn burst_message(h: [u8; 41], frames: usize, message: &[u8; 20]) -> Vec<u8> {
    let mut bits: Vec<u8> = (0..160).map(|i| (i % 2) as u8).collect();
    bits.extend([1, 1, 1, 0, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0]);
    let mut coded = Vec::new();
    let mut x1 = 0;
    let mut x2 = 0;
    let mut plain = Vec::new();
    bytes(&mut plain, &h);
    plain.extend([0, 0]);
    for b in plain {
        coded.push(b ^ x2);
        coded.push(b ^ x1 ^ x2);
        x2 = x1;
        x1 = b;
    }
    let mut pn = [1u8; 7];
    for row in 0..24 {
        for col in 0..28 {
            let k = row + col * 24;
            if k < 660 {
                let p = pn[0] ^ pn[3];
                pn.rotate_left(1);
                pn[6] = p;
                bits.push(coded[k] ^ p);
            }
        }
    }
    let mut slow = Vec::new();
    for n in 0..4 {
        slow.push(0x40 + n as u8);
        slow.extend(&message[n * 5..n * 5 + 5]);
    }
    for n in 0..frames {
        // Includes FF inside the opaque AMBE bytes; must survive length framing.
        let ambe = if n % 2 == 0 {
            [0; 9]
        } else {
            [0xff, 0x12, 0xff, 0x34, 0, 0xff, 0x56, 0, 0xff]
        };
        bytes(&mut bits, &ambe);
        let seq = n % 21;
        if seq == 0 {
            bytes(&mut bits, &[0x55, 0x2d, 0x16]);
        } else {
            let p = (seq - 1) * 3;
            let data = core::array::from_fn::<_, 3, _>(|i| {
                slow.get(p + i).copied().unwrap_or(0x66) ^ [0x70, 0x4f, 0x93][i]
            });
            bytes(&mut bits, &data);
        }
    }
    for n in (0..48).rev() {
        bits.push(((0xaaaa_aaaa_135eu64 >> n) & 1) as u8);
    }
    bits
}
/// Gaussian frequency pulse, BT=0.5; numerical convolution and phase
/// integration, deliberately independent of the integer receive DSP.
pub fn gmsk(bits: &[u8], rate: u32, offset: f64, invert: bool) -> Vec<[i32; 2]> {
    let sps = rate as f64 / 4800.0;
    let radius = (2.0 * sps).ceil() as isize;
    let a = 2.0 * std::f64::consts::PI.powi(2) * 0.5f64.powi(2) / 2.0f64.ln();
    let kernel: Vec<_> = (-radius..=radius)
        .map(|i| (-a * (i as f64 / sps).powi(2)).exp())
        .collect();
    let sum: f64 = kernel.iter().sum();
    let mut phase = 0.0;
    let n = ((bits.len() + 32) as f64 * sps) as usize;
    (0..n)
        .map(|i| {
            let mut value = 0.0;
            for (k, &v) in kernel.iter().enumerate() {
                let j = i as isize + k as isize - radius;
                let b = if j < 0 {
                    0
                } else {
                    bits.get((j as f64 / sps) as usize).copied().unwrap_or(0)
                };
                value += v * if (b != 0) ^ invert { 1.0 } else { -1.0 };
            }
            phase += std::f64::consts::TAU * (offset + 1200.0 * value / sum) / rate as f64;
            [
                (12000.0 * phase.cos()) as i32,
                (12000.0 * phase.sin()) as i32,
            ]
        })
        .collect()
}
