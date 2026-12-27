//! IC-705 strategy, ported from icom-emu d25ee7a (MIT).
//! Only the main CPU space is writable; graphics and every tail domain are protected.
pub mod transform;
mod validation;
use crate::{
    Code, Profile, Result,
    codec::{BuildMode, ByteOrder, ContainerCodec, Image, SealDomain, Space, word},
    digest, err, hex,
    json::Value,
    lzss, md5, obj, require,
};
use std::collections::BTreeMap;
use transform::{feedback_decode, feedback_encode, feedback_reverse, lzss_decode};
pub const HEADER: usize = 0x64;
pub const MAIN_SIZE: usize = 0x9c0000;
pub const STREAM_HEADER: usize = 0x10000;
pub const STREAM: usize = 0x10008;
pub const AUX: usize = 0x262000;
pub const BODY_BASE: usize = 0x20005000;
pub const RAM_START: usize = 0x2036a000;
pub const RAM_END: usize = 0x2037f000;
pub const SLOT: usize = AUX - STREAM;
const MAX_BODY: usize = 0x800000 - 0x5000;
pub struct IC705;
pub struct Unpacked {
    pub clear: Vec<u8>,
    pub body: Vec<u8>,
    pub iv: u8,
    pub domains: Vec<SealDomain>,
    pub csize: usize,
    pub consumed: usize,
}
pub fn layout(raw: &[u8]) -> Result<([usize; 11], Vec<SealDomain>)> {
    require(
        raw.len() >= HEADER && raw.starts_with(b"D\0wU"),
        Code::E_CODEC,
        "not an IC-705 container",
    )?;
    let mut sizes = [0; 11];
    for (i, n) in sizes.iter_mut().enumerate() {
        *n = word(raw, 0x38 + 4 * i)?;
    }
    let [main, constant, constant_size, a, an, b, bn, d, dn, w, wn] = sizes;
    require(
        (main, constant, constant_size) == (MAIN_SIZE, 0xc00000, 0x3c0000),
        Code::E_CODEC,
        "unexpected IC-705 main/constant layout",
    )?;
    require(
        (a == 0 && b == 0 && an == 0 && bn == 0)
            || (a > 0 && a <= 0x10000 && an == 0x380 && b > 0 && b <= 0x20000 && bn == 0x10000),
        Code::E_CODEC,
        "invalid sub-CPU lengths",
    )?;
    require(
        d > 0
            && d <= 0x400000
            && dn == 0x200000
            && w > 0
            && w <= 0x800000
            && wn > 0
            && wn <= 0x800000,
        Code::E_CODEC,
        "invalid FPGA/WLAN lengths",
    )?;
    require(
        raw.len() == HEADER + main + a + b + d + w + 66 && raw.ends_with(b"@u"),
        Code::E_CODEC,
        "truncated container or invalid footer",
    )?;
    let mut pos = HEADER;
    let domains = [("main", main), ("subcpu", a + b), ("dsp", d), ("wlan", w)]
        .into_iter()
        .map(|(name, n)| {
            let domain = SealDomain {
                name: name.into(),
                start: pos,
                end: pos + n,
                digest_offset: pos + n,
                algorithm: "md5".into(),
                editable: name == "main",
            };
            pos += n + 16;
            domain
        })
        .collect();
    Ok((sizes, domains))
}
pub fn checked_lzss(stream: &[u8], length: usize, tail: bool) -> Result<(Vec<u8>, usize)> {
    require(
        length > 0 && length <= 0x800000,
        Code::E_CODEC,
        "unreasonable decompressed length",
    )?;
    let result = lzss::decompress(stream, length)?;
    let unused = &stream[result.1..];
    require(
        unused.is_empty() || (tail && unused.len() <= 3 && unused.iter().all(|b| *b == 255)),
        Code::E_CODEC,
        "unconsumed LZSS bytes",
    )?;
    Ok(result)
}
pub fn unpack(raw: &[u8]) -> Result<Unpacked> {
    let (sizes, domains) = layout(raw)?;
    for d in &domains {
        let seal = if d.start == d.end {
            [0; 16]
        } else {
            digest(&raw[d.start..d.end])
        };
        require(
            raw[d.digest_offset..d.digest_offset + 16] == seal,
            Code::E_MD5_MISMATCH,
            format!("{}: stock seal differs", d.name),
        )?;
    }
    let (bootstrap, iv) = feedback_reverse(&raw[HEADER..HEADER + 0x10000], HEADER, 255);
    let (clear, _) = feedback_decode(&raw[HEADER..HEADER + MAIN_SIZE], HEADER, iv);
    require(
        clear[..0x10000] == bootstrap
            && clear.starts_with(&[0x18, 0xf0, 0x9f, 0xe5, 0x18, 0xf0, 0x9f, 0xe5]),
        Code::E_CODEC,
        "bootstrap vectors/feedback mismatch",
    )?;
    let csize = word(&clear, STREAM_HEADER)?;
    let length = word(&clear, STREAM_HEADER + 4)?;
    require(
        csize > 0 && csize <= SLOT && length > 0 && length <= MAX_BODY,
        Code::E_CODEC,
        "main stream exceeds slot or allocation bound",
    )?;
    let (body, consumed) = checked_lzss(&clear[STREAM..STREAM + csize], length, true)?;
    let [_, _, _, a, an, b, bn, d, dn, w, wn] = sizes;
    if a > 0 {
        for (i, n) in [a, an, b, bn].into_iter().enumerate() {
            require(
                word(&clear, AUX + 4 * i)? == n,
                Code::E_CODEC,
                "embedded sub-CPU lengths differ",
            )?;
        }
    }
    for (domain, targets) in
        domains[1..]
            .iter()
            .zip([vec![(a, an), (b, bn)], vec![(d, dn)], vec![(w, wn)]])
    {
        if domain.start == domain.end {
            continue;
        }
        let cipher = &raw[domain.start..domain.end];
        let previous = (cipher[0] ^ 255).wrapping_sub(0x4b);
        let (decoded, _) = feedback_decode(cipher, HEADER, previous);
        let mut pos = 0;
        for (i, (stored, target)) in targets.into_iter().enumerate() {
            let stream = &decoded[pos..pos + stored];
            checked_lzss(stream, target, false)?;
            if domain.name == "subcpu" {
                let at = [0x262010, 0x263000][i];
                require(
                    clear[at..at + stored] == *stream,
                    Code::E_CODEC,
                    "embedded sub-CPU differs from sealed tail",
                )?;
            }
            pos += stored;
        }
    }
    Ok(Unpacked {
        clear,
        body,
        iv,
        domains,
        csize,
        consumed,
    })
}
impl ContainerCodec for IC705 {
    fn name(&self) -> &str {
        "ic705-feedback-lzss-v1"
    }
    fn model(&self) -> &str {
        "IC-705"
    }
    fn build_mode(&self) -> BuildMode {
        BuildMode::StockRepack
    }
    fn probe(&self, stock: &[u8]) -> bool {
        layout(stock).is_ok()
    }
    fn decode(&self, stock: &[u8]) -> Result<Image> {
        let u = unpack(stock)?;
        let length = u.body.len();
        Ok(Image {
            spaces: BTreeMap::from([(
                "body".into(),
                Space {
                    data: u.body,
                    base: BODY_BASE,
                    write_start: BODY_BASE,
                    limit: RAM_END.max(BODY_BASE + length),
                    domain: "main".into(),
                    grow: BODY_BASE + length <= RAM_START,
                    byteorder: ByteOrder::Little,
                },
            )]),
            domains: u.domains,
            metadata: obj! {"stock_body_len":length,"compressed_length":u.csize,"consumed":u.consumed,"header_md5":md5(&stock[..HEADER])},
        })
    }
    fn release(&self, stock: &[u8], image: &Image) -> Result<String> {
        let body = &image.space("body")?.data;
        let header = stock
            .get(4..12)
            .ok_or_else(|| err(Code::E_CODEC, "missing build tag"))?;
        // Generic build-tag FORMAT check only: the header carries a "D.DD-{E|J}00"
        // region code. No firmware fingerprint, lock digest or build-tag literal is
        // pinned here; the version itself is read from the file's own release literals.
        require(
            header[0].is_ascii_digit()
                && header[1] == b'.'
                && header[2..4].iter().all(u8::is_ascii_digit)
                && header[4] == b'-'
                && matches!(header[5], b'E' | b'J')
                && &header[6..] == b"00",
            Code::E_CODEC,
            "IC-705 header build tag is not D.DD-{E|J}00",
        )?;
        let mut counts = BTreeMap::<&[u8], usize>::new();
        // Match the reference's non-overlapping NUL-delimited release literals.
        let mut i = 0;
        while i + 6 <= body.len() {
            let s = &body[i..i + 6];
            if s[0] == 0
                && s[1].is_ascii_digit()
                && s[2] == b'.'
                && s[3..5].iter().all(u8::is_ascii_digit)
                && s[5] == 0
            {
                *counts.entry(&s[1..5]).or_default() += 1;
                i += 6;
            } else {
                i += 1;
            }
        }
        let mut ranked: Vec<_> = counts.into_iter().collect();
        ranked.sort_by_key(|(_, n)| std::cmp::Reverse(*n));
        require(
            ranked.first().is_some_and(|(_, n)| *n >= 2)
                && (ranked.len() < 2 || ranked[0].1 != ranked[1].1),
            Code::E_CODEC,
            "no unique IC-705 release literal",
        )?;
        Ok(format!(
            "{}-{}",
            std::str::from_utf8(ranked[0].0).unwrap(),
            header[5] as char
        ))
    }
    fn validate_table(&self, p: &Profile, image: Option<&Image>) -> Result<()> {
        validation::validate(p, image)
    }
    fn encode(&self, stock: &[u8], image: &Image) -> Result<Vec<u8>> {
        let mut u = unpack(stock)?;
        require(
            image.spaces.len() == 1 && image.spaces.contains_key("body"),
            Code::E_BOUNDS,
            "unexpected IC-705 writable space",
        )?;
        let body = &image["body"].data;
        require(
            !body.is_empty() && body.len() <= RAM_END - BODY_BASE,
            Code::E_BUDGET,
            "main image exceeds proved RAM extent",
        )?;
        let mut stream = lzss::compress(body);
        stream.resize(stream.len().next_multiple_of(4), 255);
        require(
            stream.len() <= SLOT,
            Code::E_BUDGET,
            "main LZSS exceeds slot before embedded sub CPU",
        )?;
        u.clear[STREAM_HEADER..STREAM_HEADER + 4]
            .copy_from_slice(&(stream.len() as u32).to_le_bytes());
        u.clear[STREAM_HEADER + 4..STREAM_HEADER + 8]
            .copy_from_slice(&(body.len() as u32).to_le_bytes());
        u.clear[STREAM..STREAM + stream.len()].copy_from_slice(&stream);
        let (encoded, _) = feedback_encode(&u.clear, HEADER, u.iv);
        let mut out = stock.to_vec();
        let main = &u.domains[0];
        out[main.start..main.end].copy_from_slice(&encoded);
        out[main.digest_offset..main.digest_offset + 16].copy_from_slice(&digest(&encoded));
        Ok(out)
    }
    fn verify(&self, stock: &[u8], output: &[u8], image: &Image) -> Result<()> {
        let got = unpack(output)?;
        let old = unpack(stock)?;
        let end = STREAM + got.csize;
        require(
            got.body == image.space("body")?.data
                && output.len() == stock.len()
                && output[..HEADER] == stock[..HEADER]
                && output[HEADER..HEADER + 0x10000] == stock[HEADER..HEADER + 0x10000]
                && output[old.domains[0].end + 16..] == stock[old.domains[0].end + 16..]
                && got.clear[..STREAM_HEADER] == old.clear[..STREAM_HEADER]
                && got.clear[end..] == old.clear[end..],
            Code::E_INTERNAL,
            "IC-705 output differs from plan/protected stock",
        )?;
        let (independent, _) = lzss_decode(&got.clear[STREAM..end], image["body"].data.len())?;
        require(
            independent == image["body"].data,
            Code::E_INTERNAL,
            "independent main decoder differs",
        )
    }
    fn budget(&self, _: &[u8], out: &[u8], _: &Image) -> Result<Value> {
        let u = unpack(out)?;
        let cap = RAM_END - BODY_BASE;
        require(
            u.csize <= SLOT && u.body.len() <= cap,
            Code::E_BUDGET,
            "IC-705 budget exceeded",
        )?;
        Ok(
            obj! {"body_slot":obj!{"used":u.csize,"capacity":SLOT,"free":SLOT-u.csize},"body_ram":obj!{"used":u.body.len(),"capacity":cap,"free":cap-u.body.len()}},
        )
    }
    fn summary(&self, out: &[u8], _: &Image) -> Result<Value> {
        let u = unpack(out)?;
        let seals = Value::Object(u.domains.iter().map(|d| (d.name.clone(),obj!{"offset":d.digest_offset,"md5":hex(&out[d.digest_offset..d.digest_offset+16])})).collect());
        Ok(obj! {"body_md5":md5(&u.body),"body_length":u.body.len(),"seals":seals})
    }
}
