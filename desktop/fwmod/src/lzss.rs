//! FWMOD §7: bounded newest-first chains, strict longest match, overlapping copies.
use crate::{Code, Result, err};
use std::collections::{HashMap, VecDeque};
pub fn decompress(data: &[u8], out_len: usize) -> Result<(Vec<u8>, usize)> {
    let mut ring = [0u8; 4096];
    let (mut r, mut i, mut flags) = (0xfee, 0, 0u16);
    let mut out = Vec::with_capacity(out_len);
    fn next(data: &[u8], i: &mut usize) -> Result<u8> {
        let b = *data
            .get(*i)
            .ok_or_else(|| err(Code::E_CODEC, "truncated LZSS token"))?;
        *i += 1;
        Ok(b)
    }
    while out.len() < out_len {
        flags >>= 1;
        if flags & 0x100 == 0 {
            flags = next(data, &mut i)? as u16 | 0xff00
        }
        let (off, n, literal) = if flags & 1 != 0 {
            (0, 1, Some(next(data, &mut i)?))
        } else {
            let a = next(data, &mut i)? as usize;
            let b = next(data, &mut i)? as usize;
            (a | ((b & 0xf0) << 4), (b & 15) + 3, None)
        };
        for k in 0..n {
            if out.len() == out_len {
                break;
            }
            let c = literal.unwrap_or_else(|| ring[(off + k) & 4095]);
            out.push(c);
            ring[r] = c;
            r = (r + 1) & 4095
        }
    }
    Ok((out, i))
}
pub fn compress(data: &[u8]) -> Vec<u8> {
    let mut chains: HashMap<[u8; 3], VecDeque<usize>> = HashMap::new();
    let mut out = Vec::new();
    let mut i = 0;
    while i < data.len() {
        let flag_pos = out.len();
        out.push(0);
        let mut flags = 0;
        for bit in 0..8 {
            if i == data.len() {
                break;
            }
            let (mut best_len, mut best) = (0, 0);
            if i + 3 <= data.len() {
                let key: [u8; 3] = data[i..i + 3].try_into().unwrap();
                if let Some(chain) = chains.get(&key) {
                    for &p in chain.iter().rev() {
                        if i - p > 4095 {
                            continue;
                        }
                        let mut n = 3;
                        while n < 18.min(data.len() - i) && data[p + n] == data[i + n] {
                            n += 1
                        }
                        if n > best_len {
                            best_len = n;
                            best = p;
                            if n == 18 {
                                break;
                            }
                        }
                    }
                }
            }
            let count = if best_len >= 3 {
                let off = (0xfee + best) & 4095;
                out.push(off as u8);
                out.push(((off >> 4) & 0xf0) as u8 | (best_len - 3) as u8);
                best_len
            } else {
                flags |= 1 << bit;
                out.push(data[i]);
                1
            };
            for j in i..i + count {
                if j + 3 > data.len() {
                    break;
                }
                let key = data[j..j + 3].try_into().unwrap();
                let chain = chains.entry(key).or_default();
                chain.push_back(j);
                if chain.len() > 128 {
                    chain.pop_front();
                }
            }
            i += count;
        }
        out[flag_pos] = flags;
    }
    out
}
