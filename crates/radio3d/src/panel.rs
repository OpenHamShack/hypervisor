//! The shape of a radio's control table: what each front-panel control is to fpctl, which
//! asset node moves for it, and where to pick it. Each radio's generated `model.rs`
//! (tools/asset/pack_radio.py) fills these in; they live here, beside the asset they describe,
//! so that the renderer and the pointer code take any radio's table without naming the radio.
//! The conventions (frames, signs, pick shapes) are in that generated file's header and in
//! notes/radio-asset.md.

/// What a control is, as fpctl names it; `Touch` is the LCD (fpctl's `touch` verb), which
/// has no id.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Key,
    Encoder,
    Pot,
    Touch,
}

/// An existing unlit asset surface driven by firmware output channels.
#[derive(Clone, Copy, Debug)]
pub struct LedSurface {
    pub batch: u16,
    pub channels: u8,
}

#[derive(Clone, Copy, Debug)]
pub struct Control {
    /// The fpctl name.
    pub name: &'static str,
    pub kind: Kind,
    /// Its id in fpctl's list for `kind` (fpctl::TABLES.keys, .encoders, .pots).
    pub id: u8,
    /// The asset node whose geometry moves.
    pub node: u16,
    pub pivot: [f32; 3],
    /// Unit, out of the panel.
    pub axis: [f32; 3],
    /// Bounds of every part of the control, at rest.
    pub min: [f32; 3],
    pub max: [f32; 3],
    /// Knobs: the pick annulus about the axis, metres. Keys: 0.
    pub r_in: f32,
    pub r_out: f32,
    /// Encoders: counts per turn. Otherwise 0.
    pub detents_per_rev: u16,
    /// Pots: total travel in degrees, centred on the rest pose. Otherwise 0.
    pub range_deg: f32,
}

/// The LCD: a touch surface, and the material the renderer feeds the live framebuffer.
#[derive(Clone, Copy, Debug)]
pub struct Screen {
    /// Top-left, top-right, bottom-right, bottom-left: the outer corners of pixel (0, 0),
    /// (w-1, 0), (w-1, h-1) and (0, h-1), in model space.
    pub corners: [[f32; 3]; 4],
    /// The texture's size; the screen's UVs run 0..1 across it, v = 0 at the top row, so
    /// texel (x, y) is at ((x + 0.5) / w, (y + 0.5) / h).
    pub pixels: (u16, u16),
    pub node: u16,
    pub material: u16,
}

