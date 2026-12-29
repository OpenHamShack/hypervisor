//! Decode the VDC5 scanout's LCD planes into the screen the firmware
//! drives, from the same registers and the same conditions as
//! `radios/ic705/tests/firmware_lcd.py` (ported to Rust so the app can
//! draw every frame without shelling out to Python). Read-only: nothing
//! here is Icom's, only our own reading of the scanout layout.
//!
//! All three radios are RZ/A1 boards scanning out through the same VDC5
//! channel, so the registers are the SoC's and shared; what differs is the
//! panel size and where a plane may live. ic7300/ic9700's own pc_run
//! examples dump exactly these registers for tools/ic{7300,9700}_pc_rtf.sh
//! to render with firmware_lcd.py, which is why one decoder serves all
//! three. The IC-9700's composited planes come out of its OpenVG GPU into
//! ordinary guest RAM (pc_run's runs show GR2 in on-chip RAM), so nothing
//! of the GPU is decoded here; its SDRAM is offered as a region too, so a
//! plane placed there would decode rather than be refused.

const PLANES: [u32; 4] = [0x200, 0x900, 0x300, 0x380];
const REGS: [u32; 8] = [4, 12, 16, 24, 28, 32, 36, 40];
/// `register_addresses` lists every address `capture` needs; the caller
/// reads each with the board (each radio's `pchost::lcd_register`) and
/// passes the values back in the same order.
pub const BASE: u32 = 0xfcff_7400;

pub fn register_addresses() -> impl Iterator<Item = u32> {
    PLANES.iter().flat_map(|&plane| REGS.iter().map(move |&r| BASE + plane + r))
}

struct Layer {
    address: u32,
    stride: usize,
    width: usize,
    height: usize,
    format: u32,
    swap: u32,
    blend: bool,
    x: i32,
    y: i32,
}

fn active_layers(values: &[u32]) -> Vec<Layer> {
    let mut out = Vec::new();
    for (i, _) in PLANES.iter().enumerate() {
        let r = &values[i * REGS.len()..(i + 1) * REGS.len()];
        if r[0] & 1 == 0 || !matches!(r[5] & 3, 2 | 3) {
            continue;
        }
        out.push(Layer {
            address: r[1],
            stride: ((r[2] >> 16) & 0x7fff) as usize,
            width: (((r[4] >> 16) & 0x7ff) + 1) as usize,
            height: (((r[3] >> 16) & 0x7ff) + 1) as usize,
            format: r[4] >> 28,
            swap: (r[4] >> 10) & 7,
            blend: r[5] & 3 == 3,
            x: ((r[7] >> 16) & 0x7ff) as i32,
            y: ((r[6] >> 16) & 0x7ff) as i32,
        });
    }
    out
}

/// Decode to an RGBA `width * height * 4` byte buffer (always fully
/// opaque, matching the Python harness's final `.convert('RGB')`), or
/// `None` when no plane is enabled yet (nothing to draw: keep the last
/// frame rather than show a wrong one). `regions` are the guest's RAM
/// spans as (base address, contents); a plane must lie wholly inside one.
pub fn capture(
    values: &[u32],
    regions: &[(u32, &[u8])],
    (width, height): (usize, usize),
) -> Result<Option<Vec<u8>>, String> {
    assert_eq!(values.len(), PLANES.len() * REGS.len(), "one value per register_addresses() entry");
    let layers = active_layers(values);
    let Some(first) = layers.first() else { return Ok(None) };
    let (ox, oy) = (first.x, first.y);
    let mut screen = vec![0u8; width * height * 4];
    for px in screen.chunks_exact_mut(4) {
        px[3] = 255;
    }
    for layer in &layers {
        if !matches!(layer.format, 0 | 1 | 4) {
            return Err(format!("unsupported visible LCD format {}", layer.format));
        }
        if layer.swap != 6 {
            return Err(format!("unsupported visible LCD byte order {}", layer.swap));
        }
        let bpp = if layer.format == 0 { 2 } else { 4 };
        if layer.stride < layer.width * bpp {
            return Err("LCD plane outside guest RAM".into());
        }
        let span = layer.height.saturating_sub(1) * layer.stride + layer.width * bpp;
        let (ram, base) = regions
            .iter()
            .find_map(|&(start, ram)| {
                let base = layer.address.checked_sub(start)? as usize;
                (base + span <= ram.len()).then_some((ram, base))
            })
            .ok_or_else(|| "LCD plane outside guest RAM".to_string())?;
        let (dx, dy) = (layer.x - ox, layer.y - oy);
        for row in 0..layer.height {
            let line = &ram[base + row * layer.stride..base + row * layer.stride + layer.width * bpp];
            for col in 0..layer.width {
                let (r, g, b, a) = decode_pixel(layer, &line[col * bpp..col * bpp + bpp]);
                let (sx, sy) = (dx + col as i32, dy + row as i32);
                if sx < 0 || sy < 0 || sx as usize >= width || sy as usize >= height {
                    continue;
                }
                blend_over(&mut screen[(sy as usize * width + sx as usize) * 4..][..4], r, g, b, a);
            }
        }
    }
    Ok(Some(screen))
}

/// The IC-7610's path to the screen is different from the other three:
/// its Board composites the whole picture itself (`ic7610::pchost::
/// composite`, since it has two VDC5-driven CPUs sharing one CS2 window
/// rather than one set of scanout registers this app can read directly),
/// and hands back linear RGB565 already composited. This just widens it
/// to the same opaque `width * height * 4` RGBA shape `capture` returns,
/// so `apps/emulator`'s painter does not need to know which radio it is.
pub fn rgb565_opaque_to_rgba(pixels: &[u16], (width, height): (usize, usize)) -> Vec<u8> {
    assert_eq!(pixels.len(), width * height);
    let mut out = vec![0u8; width * height * 4];
    for (&px, dst) in pixels.iter().zip(out.chunks_exact_mut(4)) {
        let r5 = (px >> 11) & 0x1f;
        let g6 = (px >> 5) & 0x3f;
        let b5 = px & 0x1f;
        dst[0] = scale5(r5);
        dst[1] = scale6(g6);
        dst[2] = scale5(b5);
        dst[3] = 255;
    }
    out
}

/// `fmt 0` is RGB565 (R high, matching a standard little-endian 16bpp
/// framebuffer); `fmt 1`/`4` are 32bpp stored BGRA, `fmt 1` always
/// opaque and `fmt 4`'s alpha used only when the layer blends.
fn decode_pixel(layer: &Layer, px: &[u8]) -> (u8, u8, u8, u8) {
    if layer.format == 0 {
        let v = u16::from_le_bytes([px[0], px[1]]);
        let r5 = (v >> 11) & 0x1f;
        let g6 = (v >> 5) & 0x3f;
        let b5 = v & 0x1f;
        (scale5(r5), scale6(g6), scale5(b5), 255)
    } else {
        let (b, g, r, a) = (px[0], px[1], px[2], px[3]);
        (r, g, b, if layer.format == 1 || !layer.blend { 255 } else { a })
    }
}
fn scale5(v: u16) -> u8 {
    ((v * 255 + 15) / 31) as u8
}
fn scale6(v: u16) -> u8 {
    ((v * 255 + 31) / 63) as u8
}

/// Source-over onto an opaque destination; the destination's own alpha
/// byte stays 255 (the composited screen is always fully opaque).
fn blend_over(dst: &mut [u8], r: u8, g: u8, b: u8, a: u8) {
    if a == 255 {
        dst[0] = r;
        dst[1] = g;
        dst[2] = b;
    } else {
        let af = f32::from(a) / 255.0;
        for (ch, src) in [r, g, b].into_iter().enumerate() {
            dst[ch] = (f32::from(src) * af + f32::from(dst[ch]) * (1.0 - af)).round() as u8;
        }
    }
    dst[3] = 255;
}

#[cfg(test)]
mod tests {
    use super::*;
    /// The IC-705's panel, which these first tests were written against.
    const SIZE: (usize, usize) = (480, 272);
    const WIDTH: usize = SIZE.0;
    fn at_ram(ram: &[u8]) -> [(u32, &[u8]); 1] {
        [(0x2000_0000, ram)]
    }

    fn regs_for(enabled: bool, address: u32, stride: usize, width: usize, height: usize, format: u32, swap: u32, blend: bool, x: i32, y: i32) -> [u32; 8] {
        [
            u32::from(enabled),
            address,
            (stride as u32) << 16,
            ((height as u32 - 1) << 16),
            ((format << 28) | (swap << 10) | ((width as u32 - 1) << 16)),
            if blend { 3 } else { 2 },
            (y as u32) << 16,
            (x as u32) << 16,
        ]
    }

    /// One RGB565 plane, two pixels: pure red then pure blue, at the
    /// screen's origin. Everything else stays the opaque black
    /// background `capture` starts from.
    #[test]
    fn decodes_an_rgb565_plane_at_the_origin() {
        let mut values = [0u32; 32];
        values[..8].copy_from_slice(&regs_for(true, 0x2000_0000, 4, 2, 1, 0, 6, false, 0, 0));
        let ram: Vec<u8> = vec![0x00, 0xf8, 0x1f, 0x00]; // LE565: 0xf800 (red), 0x001f (blue)
        let screen = capture(&values, &at_ram(&ram), SIZE).unwrap().expect("one plane is enabled");
        assert_eq!(&screen[0..4], &[255, 0, 0, 255], "pixel (0,0) is pure red");
        assert_eq!(&screen[4..8], &[0, 0, 255, 255], "pixel (1,0) is pure blue");
        let background = (10 * WIDTH + 10) * 4;
        assert_eq!(&screen[background..background + 4], &[0, 0, 0, 255], "unwritten area is opaque black");
    }

    /// A green 32bpp base layer (fmt 1, always opaque) with a half-alpha
    /// white fmt-4 layer blended over its single pixel: the result is
    /// the midpoint of green and white, never raw white.
    #[test]
    fn blends_a_translucent_plane_over_an_opaque_one() {
        let mut values = [0u32; 32];
        values[..8].copy_from_slice(&regs_for(true, 0x2000_0000, 4, 1, 1, 1, 6, false, 0, 0));
        values[8..16].copy_from_slice(&regs_for(true, 0x2000_1000, 4, 1, 1, 4, 6, true, 0, 0));
        let mut ram = vec![0u8; 0x1004];
        ram[0..4].copy_from_slice(&[0, 255, 0, 0xaa]); // BGRA green; alpha ignored (fmt 1)
        ram[0x1000..0x1004].copy_from_slice(&[255, 255, 255, 128]); // BGRA white, half alpha
        let screen = capture(&values, &at_ram(&ram), SIZE).unwrap().expect("two planes are enabled");
        // af = 128/255 = 0.50196; green(0,255,0) under white(255,255,255) at that alpha.
        assert_eq!(&screen[0..4], &[128, 255, 128, 255]);
    }

    #[test]
    fn no_enabled_plane_draws_nothing() {
        assert!(capture(&[0u32; 32], &[], SIZE).unwrap().is_none());
    }

    #[test]
    fn an_unsupported_byte_order_is_an_error_not_a_garbled_picture() {
        let mut values = [0u32; 32];
        values[..8].copy_from_slice(&regs_for(true, 0x2000_0000, 4, 2, 1, 0, 0, false, 0, 0));
        assert!(capture(&values, &at_ram(&[0u8; 4]), SIZE).is_err());
    }
}
