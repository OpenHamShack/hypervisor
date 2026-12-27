//! Host source adapter: bounded PCM16 IQ requests on stdin, RF frames on stdout.
//! Original Chain performs both AF and IF; no external DSP engine is used.
#[path = "support/rf_frames.rs"]
mod rf_frames;
use parts::iq::{Chain, IfFilter, Mode};
use std::io::{self, Read, Write};
fn main() -> io::Result<()> {
    let (mut input, mut output) = (io::stdin().lock(), io::stdout().lock());
    let mut chains: [Option<(u32, i64, Box<Chain<2048, 1024>>)>; 2] = [None, None];
    loop {
        // rate:u32 centre:i64 dial:i64 mode:u8 rx:u8 fil:u16 width:u32 count:u32
        let mut header = [0; 32];
        if input.read(&mut header[..1])? == 0 { return Ok(()); }
        input.read_exact(&mut header[1..])?;
        let rate = u32::from_le_bytes(header[..4].try_into().unwrap());
        let centre = i64::from_le_bytes(header[4..12].try_into().unwrap());
        let dial = i64::from_le_bytes(header[12..20].try_into().unwrap());
        let mode = Mode::civ(header[20]);
        let rx = header[21] as usize;
        let fil = u16::from_le_bytes(header[22..24].try_into().unwrap());
        let width = u32::from_le_bytes(header[24..28].try_into().unwrap());
        let count = u32::from_le_bytes(header[28..32].try_into().unwrap()) as usize;
        if !(8000..=200_000).contains(&rate) || !(0..=100_000_000_000).contains(&centre)
            || !(0..=100_000_000_000).contains(&dial) || rx > 1 || fil > 3 || width > 21_000 || count > 2048 {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "invalid IF chain request"));
        }
        if chains[rx].as_ref().is_none_or(|(r, c, _)| *r != rate || *c != centre) {
            chains[rx] = Some((rate, centre, Box::new(Chain::new(rate, centre))));
        }
        let chain = &mut chains[rx].as_mut().unwrap().2;
        // Only the IC-9700 bridge runs this adapter. Use the same
        // rate-invariant demodulator units as the 9700's on-Pi feeder
        // (host/net iq), so DX_FMT's Hz-per-LSB law holds at every source
        // rate, and the DC-coupled FM discriminator.
        chain.set_ic9700_demodulation(true);
        chain.tune(dial, mode);
        let filter = if mode == Mode::Fm && width == 0 { IfFilter::fm(fil as u8) }
            else { IfFilter::modelled(mode, width) };
        chain.set_if_filter(Some(filter));
        let mut frames = rf_frames::Frames { rx: rx as u8, rows: true, bytes: Vec::new() };
        let mut bytes = vec![0; count * 4];
        input.read_exact(&mut bytes)?;
        for pair in bytes.chunks_exact(4) {
            chain.receive([i16::from_le_bytes(pair[..2].try_into().unwrap()) as i32,
                i16::from_le_bytes(pair[2..].try_into().unwrap()) as i32], &mut frames);
        }
        chain.finish(&mut frames);
        output.write_all(&(frames.bytes.len() as u32).to_le_bytes())?;
        output.write_all(&frames.bytes)?;
        output.flush()?;
    }
}
