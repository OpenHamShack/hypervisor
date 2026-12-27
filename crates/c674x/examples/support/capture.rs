//! Private ARM SCIF5 capture: bytes produced by the real ARM RBIT/SCFTDR path.
//! No operational command words are fixtures. Receive-only, source-bound replay.
use std::{fs, path::Path, process::Command};

pub fn read(path: &Path, release: &Path) -> Result<Vec<u32>, String> {
    // Host example only. Use the OS SHA-256 utility, without a shell or network.
    let hash = Command::new("sha256sum")
        .arg("--")
        .arg(release)
        .output()
        .map_err(|_| "sha256sum is required to bind the private capture")?;
    if !hash.status.success() {
        return Err("cannot hash source release".into());
    }
    let hex = std::str::from_utf8(hash.stdout.get(..64).ok_or("short SHA-256 result")?)
        .map_err(|_| "invalid SHA-256 result")?;
    let mut expected = [0; 32];
    for (n, byte) in expected.iter_mut().enumerate() {
        *byte =
            u8::from_str_radix(&hex[n * 2..n * 2 + 2], 16).map_err(|_| "invalid SHA-256 result")?;
    }
    let bytes = fs::read(path).map_err(|_| "cannot read private ARM capture")?;
    decode(&bytes, &expected)
}

pub fn decode(bytes: &[u8], source: &[u8; 32]) -> Result<Vec<u32>, String> {
    if bytes.len() <= 40 || bytes.len() > 40 + 4096 * 4 || !(bytes.len() - 40).is_multiple_of(4) {
        return Err("invalid private capture extent".into());
    }
    if &bytes[..8] != b"IHVRX001" || &bytes[8..40] != source {
        return Err("capture format/source mismatch".into());
    }
    bytes[40..]
        .chunks_exact(4)
        .map(|wire| {
            let word = u32::from_le_bytes(wire.try_into().unwrap()).reverse_bits();
            let op = word >> 24;
            if !matches!(op, 0 | 1 | 0x20..=0x25 | 0x27 | 0x40..=0x44 | 0x49..=0x4f | 0x61 | 0x62)
                || (op == 0 && word & ((1 << 23) | (1 << 21) | (1 << 16) | (1 << 15)) != 0)
            {
                return Err("capture includes a command outside the RX boundary".into());
            }
            Ok(word)
        })
        .collect()
}
