//! Just enough of the zip format to take the `.dat` out of Icom's download.
//!
//! Icom's updates are a zip with one member, deflated, written with the
//! "sizes follow the data" flag set, so the local header's sizes are zero
//! and only the central directory at the end says how long the member is.
//! That is what this reads: the end-of-central-directory record, then each
//! central entry, and the one whose name ends `.dat` (case aside) is
//! inflated from its local header. Stored and deflated members are both
//! accepted; anything else (zip64, encryption, a multi-part archive) is
//! refused with a reason rather than guessed at. A whole zip library would
//! be one more dependency for one file per download.
use miniz_oxide::inflate::decompress_to_vec_with_limit;

fn u16_at(b: &[u8], at: usize) -> Option<usize> {
    b.get(at..at + 2).map(|w| u16::from_le_bytes([w[0], w[1]]) as usize)
}

fn u32_at(b: &[u8], at: usize) -> Option<usize> {
    b.get(at..at + 4).map(|w| u32::from_le_bytes(w.try_into().unwrap()) as usize)
}

/// The one `.dat` member's bytes. A zip with none is "not an Icom
/// update"; one with several (never seen from Icom) is refused too, since
/// picking one would be a guess.
pub fn only_dat(zip: &[u8]) -> Result<Vec<u8>, String> {
    // The end record is 22 bytes plus a comment of up to 64 KiB.
    let floor = zip.len().saturating_sub(22 + 0xFFFF);
    let end = (floor..zip.len().saturating_sub(21))
        .rev()
        .find(|&i| zip[i..].starts_with(b"PK\x05\x06"))
        .ok_or("not a zip file, or a damaged one")?;
    let bad = || "a damaged zip file".to_string();
    let count = u16_at(zip, end + 10).ok_or_else(bad)?;
    let mut at = u32_at(zip, end + 16).ok_or_else(bad)?;
    let mut found = Vec::new();
    for _ in 0..count {
        if !zip.get(at..).is_some_and(|r| r.starts_with(b"PK\x01\x02")) {
            return Err(bad());
        }
        let flags = u16_at(zip, at + 8).ok_or_else(bad)?;
        let method = u16_at(zip, at + 10).ok_or_else(bad)?;
        let packed = u32_at(zip, at + 20).ok_or_else(bad)?;
        let size = u32_at(zip, at + 24).ok_or_else(bad)?;
        let name_len = u16_at(zip, at + 28).ok_or_else(bad)?;
        let extra = u16_at(zip, at + 30).ok_or_else(bad)?;
        let comment = u16_at(zip, at + 32).ok_or_else(bad)?;
        let local = u32_at(zip, at + 42).ok_or_else(bad)?;
        let name = zip.get(at + 46..at + 46 + name_len).ok_or_else(bad)?;
        if name.to_ascii_lowercase().ends_with(b".dat") {
            found.push((flags, method, packed, size, local));
        }
        at += 46 + name_len + extra + comment;
    }
    let (flags, method, packed, size, local) = match found[..] {
        [one] => one,
        [] => return Err("this zip holds no .dat file, so it is not an Icom firmware update".into()),
        _ => return Err("this zip holds more than one .dat file; pick the .dat itself".into()),
    };
    if flags & 1 != 0 {
        return Err("the .dat in this zip is encrypted".into());
    }
    if size > icomfw::container::MAX_BYTES || packed == 0xFFFF_FFFF {
        return Err("the .dat in this zip is too large to be an Icom update".into());
    }
    if !zip.get(local..).is_some_and(|r| r.starts_with(b"PK\x03\x04")) {
        return Err(bad());
    }
    let start = local + 30 + u16_at(zip, local + 26).ok_or_else(bad)? + u16_at(zip, local + 28).ok_or_else(bad)?;
    let data = zip.get(start..start + packed).ok_or_else(bad)?;
    let out = match method {
        0 => data.to_vec(),
        8 => decompress_to_vec_with_limit(data, size).map_err(|_| bad())?,
        m => return Err(format!("the .dat in this zip uses compression method {m}, which this app does not read")),
    };
    if out.len() != size {
        return Err(bad());
    }
    Ok(out)
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// A one-or-more-member zip the way Icom's tools write it: local
    /// headers with zero sizes and the data-descriptor flag, the sizes only
    /// in the central directory. `deflate` picks method 8 or 0.
    pub fn zip_of(members: &[(&str, &[u8])], deflate: bool) -> Vec<u8> {
        let mut out = Vec::new();
        let mut central = Vec::new();
        for (name, data) in members {
            let packed = if deflate { miniz_oxide::deflate::compress_to_vec(data, 6) } else { data.to_vec() };
            let method: u16 = if deflate { 8 } else { 0 };
            let local = out.len() as u32;
            out.extend(b"PK\x03\x04");
            out.extend(20u16.to_le_bytes());
            out.extend(8u16.to_le_bytes()); // sizes follow the data
            out.extend(method.to_le_bytes());
            out.extend([0; 16]); // time, date, crc, sizes: all deferred
            out.extend((name.len() as u16).to_le_bytes());
            out.extend(0u16.to_le_bytes());
            out.extend(name.as_bytes());
            out.extend(&packed);
            out.extend(b"PK\x07\x08");
            out.extend([0; 4]);
            out.extend((packed.len() as u32).to_le_bytes());
            out.extend((data.len() as u32).to_le_bytes());
            central.extend(b"PK\x01\x02");
            central.extend([20, 0, 20, 0]);
            central.extend(8u16.to_le_bytes());
            central.extend(method.to_le_bytes());
            central.extend([0; 8]);
            central.extend((packed.len() as u32).to_le_bytes());
            central.extend((data.len() as u32).to_le_bytes());
            central.extend((name.len() as u16).to_le_bytes());
            central.extend([0; 12]);
            central.extend(local.to_le_bytes());
            central.extend(name.as_bytes());
        }
        let dir = out.len() as u32;
        out.extend(&central);
        out.extend(b"PK\x05\x06");
        out.extend([0; 4]);
        out.extend((members.len() as u16).to_le_bytes());
        out.extend((members.len() as u16).to_le_bytes());
        out.extend((central.len() as u32).to_le_bytes());
        out.extend(dir.to_le_bytes());
        out.extend(0u16.to_le_bytes());
        out
    }

    #[test]
    fn the_dat_comes_out_of_a_deflated_or_stored_zip() {
        let dat: Vec<u8> = (0..70_000u32).map(|i| (i * 7 % 13) as u8).collect();
        for deflate in [true, false] {
            let zip = zip_of(&[("readme.txt", b"hello"), ("RADIO_150.DAT", &dat)], deflate);
            assert_eq!(only_dat(&zip).unwrap(), dat);
        }
    }

    #[test]
    fn zips_that_are_not_one_update_are_refused_with_a_reason() {
        assert!(only_dat(&zip_of(&[("a.txt", b"x")], true)).unwrap_err().contains("no .dat"));
        assert!(only_dat(&zip_of(&[("a.dat", b"x"), ("b.dat", b"y")], true)).unwrap_err().contains("more than one"));
        assert!(only_dat(b"PK\x03\x04 cut short").unwrap_err().contains("zip"));
        let mut cut = zip_of(&[("a.dat", &[9; 5000])], true);
        cut.drain(40..60);
        assert!(only_dat(&cut).is_err());
    }
}
