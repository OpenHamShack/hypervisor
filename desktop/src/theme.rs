//! Bold modern (look D). All fonts and paint data are local; no runtime downloads.
use eframe::egui::{self, Color32, FontFamily, FontId, RichText, Stroke, TextStyle};
use std::{collections::HashMap, sync::Arc};

pub const SPACE: f32 = 8.0;
pub const PAGE: i8 = 24;
pub const CARD: i8 = 16;
pub const MINT: Color32 = Color32::from_rgb(59, 240, 200);
pub const MAGENTA: Color32 = Color32::from_rgb(255, 61, 139);
pub const VIOLET: Color32 = Color32::from_rgb(123, 77, 255);
const PRIMARY_INK: Color32 = Color32::from_rgb(6, 18, 26);

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum Appearance {
    #[default]
    System,
    Light,
    Dark,
}
impl Appearance {
    pub fn key(self) -> &'static str {
        match self {
            Self::System => "system",
            Self::Light => "light",
            Self::Dark => "dark",
        }
    }
    pub fn parse(s: &str) -> Self {
        match s {
            "light" => Self::Light,
            "dark" => Self::Dark,
            _ => Self::System,
        }
    }
    pub fn apply(self, ctx: &egui::Context) {
        ctx.set_theme(match self {
            Self::System => egui::ThemePreference::System,
            Self::Light => egui::ThemePreference::Light,
            Self::Dark => egui::ThemePreference::Dark,
        });
    }
}
#[derive(Clone, Copy)]
pub enum Status {
    Ok,
    Warn,
    Error,
}
pub fn color(dark: bool, status: Status) -> Color32 {
    match (dark, status) {
        (true, Status::Ok) => MINT,
        (false, Status::Ok) => Color32::from_rgb(0, 108, 86),
        (true, Status::Warn) => Color32::from_rgb(255, 208, 133),
        (false, Status::Warn) => Color32::from_rgb(136, 76, 8),
        (true, Status::Error) => Color32::from_rgb(255, 147, 180),
        (false, Status::Error) => Color32::from_rgb(172, 26, 78),
    }
}
pub fn display(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name("display".into()))
}
pub fn strong(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name("heavy".into()))
}
pub fn muted(dark: bool) -> Color32 {
    if dark {
        Color32::from_rgb(183, 188, 225)
    } else {
        Color32::from_rgb(86, 79, 117)
    }
}
pub fn border(dark: bool) -> Stroke {
    Stroke::new(
        1.0_f32,
        if dark {
            Color32::from_white_alpha(34)
        } else {
            Color32::from_black_alpha(28)
        },
    )
}
pub fn status(ui: &mut egui::Ui, state: Status, text: impl Into<String>) {
    let word = match state {
        Status::Ok => "OK",
        Status::Warn => "Check",
        Status::Error => "Error",
    };
    let ink = color(ui.visuals().dark_mode, state);
    ui.horizontal_top(|ui| {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(12.0, 20.0), egui::Sense::hover());
        ui.painter().circle_filled(rect.center(), 3.5, ink);
        ui.add(
            egui::Label::new(RichText::new(format!("{word} · {}", text.into())).color(ink)).wrap(),
        );
    });
}
pub fn pill(ui: &mut egui::Ui, state: Status, text: impl Into<String>) -> egui::Response {
    let ink = color(ui.visuals().dark_mode, state);
    egui::Frame::new()
        .fill(ink.gamma_multiply(0.10))
        .stroke(Stroke::new(1.0_f32, ink.gamma_multiply(0.30)))
        .corner_radius(255)
        .inner_margin(egui::Margin::symmetric(12, 5))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                let (rect, _) = ui.allocate_exact_size(egui::vec2(8.0, 16.0), egui::Sense::hover());
                ui.painter().circle_filled(rect.center(), 3.0, ink);
                ui.label(RichText::new(text.into()).size(13.0).color(ink));
            })
        })
        .response
}
pub fn primary(ui: &mut egui::Ui, enabled: bool, text: &str) -> egui::Response {
    ui.add_enabled(
        enabled,
        egui::Button::new(RichText::new(text).font(strong(15.0)).color(PRIMARY_INK))
            .fill(MINT)
            .stroke(Stroke::NONE)
            .corner_radius(14)
            .min_size(egui::vec2(0.0, 44.0)),
    )
}
pub fn card(ui: &egui::Ui) -> egui::Frame {
    egui::Frame::new()
        .fill(if ui.visuals().dark_mode {
            Color32::from_white_alpha(18)
        } else {
            Color32::from_white_alpha(180)
        })
        .stroke(border(ui.visuals().dark_mode))
        .corner_radius(18)
        .inner_margin(CARD)
}

// One entry per visible rect/appearance/kind, shared through Arc< Mesh > in egui's
// paint list. Resizes are bounded; stable frames neither build nor clone large meshes.
#[derive(Clone, Copy, Hash, PartialEq, Eq)]
struct PaintKey {
    rect: [u32; 4],
    dark: bool,
    kind: u8,
}
#[derive(Clone, Default)]
struct PaintCache {
    meshes: HashMap<PaintKey, Arc<egui::Mesh>>,
}
fn mix(a: Color32, b: Color32, t: f32) -> Color32 {
    let a = egui::Rgba::from(a);
    let b = egui::Rgba::from(b);
    Color32::from(egui::lerp(a..=b, t.clamp(0.0, 1.0)))
}
fn mesh(ctx: &egui::Context, rect: egui::Rect, dark: bool, kind: u8) -> Arc<egui::Mesh> {
    let key = PaintKey {
        rect: [
            rect.min.x.to_bits(),
            rect.min.y.to_bits(),
            rect.width().to_bits(),
            rect.height().to_bits(),
        ],
        dark,
        kind,
    };
    ctx.data_mut(|data| {
        let cache = data.get_temp_mut_or_default::<PaintCache>(egui::Id::new("bold-modern-paint"));
        if let Some(mesh) = cache.meshes.get(&key) {
            return mesh.clone();
        }
        if cache.meshes.len() >= 64 {
            cache.meshes.clear();
        }
        let mut mesh = egui::Mesh::default();
        let ink = |p: egui::Pos2| {
            let uv = (p - rect.min) / rect.size();
            if kind == 0 {
                let radius = ((uv.x / 0.9).powi(2) + (uv.y / 1.2).powi(2)).sqrt();
                let (a, b, c) = if dark {
                    (
                        Color32::from_rgb(29, 21, 80),
                        Color32::from_rgb(11, 16, 48),
                        Color32::from_rgb(7, 10, 28),
                    )
                } else {
                    (
                        Color32::from_rgb(228, 216, 255),
                        Color32::from_rgb(242, 239, 255),
                        Color32::from_rgb(250, 250, 255),
                    )
                };
                if radius < 0.45 {
                    mix(a, b, radius / 0.45)
                } else {
                    mix(b, c, (radius - 0.45) / 0.55)
                }
            } else {
                let (a, b) = if kind == 1 {
                    (MAGENTA, VIOLET)
                } else if dark {
                    (Color32::from_rgb(75, 31, 82), Color32::from_rgb(31, 39, 84))
                } else {
                    (
                        Color32::from_rgb(255, 222, 239),
                        Color32::from_rgb(225, 223, 255),
                    )
                };
                mix(a, b, (uv.x + uv.y) * 0.5)
            }
        };
        let mut vertex = |p: egui::Pos2| {
            mesh.vertices.push(egui::epaint::Vertex {
                pos: p,
                uv: egui::epaint::WHITE_UV,
                color: ink(p),
            });
        };
        if kind == 0 {
            const NX: u32 = 40;
            const NY: u32 = 32;
            for y in 0..=NY {
                for x in 0..=NX {
                    vertex(
                        rect.min
                            + rect.size() * egui::vec2(x as f32 / NX as f32, y as f32 / NY as f32),
                    );
                }
            }
            for y in 0..NY {
                for x in 0..NX {
                    let a = y * (NX + 1) + x;
                    mesh.indices.extend_from_slice(&[
                        a,
                        a + 1,
                        a + NX + 1,
                        a + 1,
                        a + NX + 2,
                        a + NX + 1,
                    ]);
                }
            }
        } else {
            vertex(rect.center());
            let r = 18.0_f32.min(rect.width() * 0.5).min(rect.height() * 0.5);
            for (center, start) in [
                (rect.left_top() + egui::vec2(r, r), std::f32::consts::PI),
                (
                    rect.right_top() + egui::vec2(-r, r),
                    std::f32::consts::PI * 1.5,
                ),
                (rect.right_bottom() + egui::vec2(-r, -r), 0.0),
                (
                    rect.left_bottom() + egui::vec2(r, -r),
                    std::f32::consts::FRAC_PI_2,
                ),
            ] {
                for i in 0..=8 {
                    let a = start + i as f32 / 8.0 * std::f32::consts::FRAC_PI_2;
                    vertex(center + egui::vec2(a.cos(), a.sin()) * r);
                }
            }
            let n = mesh.vertices.len() as u32 - 1;
            for i in 1..=n {
                mesh.indices.extend_from_slice(&[0, i, i % n + 1]);
            }
        }
        let mesh = Arc::new(mesh);
        cache.meshes.insert(key, mesh.clone());
        mesh
    })
}
pub fn background(ctx: &egui::Context) {
    let painter = ctx.layer_painter(egui::LayerId::background());
    painter.add(egui::Shape::Mesh(mesh(
        ctx,
        ctx.content_rect(),
        ctx.style().visuals.dark_mode,
        0,
    )));
}
/// Reserve before content, then replace once the frame's final rect is known.
pub fn gradient_card<R>(
    ui: &mut egui::Ui,
    live: bool,
    content: impl FnOnce(&mut egui::Ui) -> R,
) -> egui::InnerResponse<R> {
    let slot = ui.painter().add(egui::Shape::Noop);
    let result = card(ui).fill(Color32::TRANSPARENT).show(ui, content);
    let rect = result.response.rect;
    let dark = ui.visuals().dark_mode;
    let mut shapes = Vec::with_capacity(4);
    for (blur, spread, alpha) in [(48, 3, 14), (24, 1, 20), (10, 0, 24)] {
        shapes.push(
            egui::epaint::Shadow {
                offset: [0, 0],
                blur,
                spread,
                color: VIOLET.gamma_multiply(alpha as f32 / 255.0),
            }
            .as_shape(rect, 18)
            .into(),
        );
    }
    shapes.push(egui::Shape::Mesh(mesh(
        ui.ctx(),
        rect,
        dark,
        if live { 1 } else { 2 },
    )));
    ui.painter().set(slot, egui::Shape::Vec(shapes));
    result
}
pub fn install(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    let fallback = fonts.families[&FontFamily::Proportional].clone();
    for (name, bytes) in [
        (
            "Manrope",
            include_bytes!("../assets/fonts/Manrope-400.ttf").as_slice(),
        ),
        (
            "semibold",
            include_bytes!("../assets/fonts/Manrope-600.ttf").as_slice(),
        ),
        (
            "heavy",
            include_bytes!("../assets/fonts/Manrope-800.ttf").as_slice(),
        ),
        (
            "display",
            include_bytes!("../assets/fonts/Unbounded-700.ttf").as_slice(),
        ),
    ] {
        fonts
            .font_data
            .insert(name.into(), Arc::new(egui::FontData::from_static(bytes)));
        let mut family = vec![name.to_owned()];
        family.extend(fallback.clone());
        fonts.families.insert(FontFamily::Name(name.into()), family);
    }
    fonts
        .families
        .get_mut(&FontFamily::Proportional)
        .unwrap()
        .insert(0, "Manrope".into());
    ctx.set_fonts(fonts);
    for dark in [false, true] {
        let mut style = egui::Style::default();
        style.visuals = if dark {
            egui::Visuals::dark()
        } else {
            egui::Visuals::light()
        };
        let v = &mut style.visuals;
        v.panel_fill = if dark {
            Color32::from_rgb(17, 19, 47)
        } else {
            Color32::from_rgb(246, 243, 255)
        };
        v.window_fill = if dark {
            Color32::from_rgb(27, 27, 59)
        } else {
            Color32::from_rgb(250, 248, 255)
        };
        v.extreme_bg_color = if dark {
            Color32::from_rgb(7, 10, 28)
        } else {
            Color32::from_rgb(242, 239, 255)
        };
        v.faint_bg_color = if dark {
            Color32::from_white_alpha(16)
        } else {
            Color32::from_black_alpha(8)
        };
        let text = if dark {
            Color32::from_rgb(238, 240, 255)
        } else {
            Color32::from_rgb(29, 22, 58)
        };
        v.override_text_color = None;
        v.selection.bg_fill = VIOLET;
        v.selection.stroke = Stroke::new(1.0_f32, Color32::WHITE);
        v.warn_fg_color = color(dark, Status::Warn);
        v.error_fg_color = color(dark, Status::Error);
        v.hyperlink_color = if dark {
            Color32::from_rgb(184, 158, 255)
        } else {
            Color32::from_rgb(94, 45, 194)
        };
        v.window_corner_radius = 18.into();
        for (w, alpha) in [
            (&mut v.widgets.noninteractive, 0),
            (&mut v.widgets.inactive, 18),
            (&mut v.widgets.hovered, 35),
            (&mut v.widgets.active, 52),
            (&mut v.widgets.open, 38),
        ] {
            w.corner_radius = 14.into();
            w.bg_fill = if dark {
                Color32::from_white_alpha(alpha)
            } else {
                Color32::from_black_alpha(alpha / 2)
            };
            w.weak_bg_fill = w.bg_fill;
            w.bg_stroke = border(dark);
            w.fg_stroke = Stroke::new(1.0_f32, text);
        }
        style.spacing.item_spacing = egui::vec2(SPACE, SPACE);
        style.spacing.button_padding = egui::vec2(14.0, SPACE);
        style.spacing.interact_size.y = 34.0;
        style.spacing.window_margin = egui::Margin::same(CARD);
        style.text_styles = [
            (TextStyle::Heading, display(24.0)),
            (TextStyle::Body, FontId::new(16.0, FontFamily::Proportional)),
            (
                TextStyle::Button,
                FontId::new(15.0, FontFamily::Name("semibold".into())),
            ),
            (
                TextStyle::Small,
                FontId::new(13.0, FontFamily::Name("semibold".into())),
            ),
            (
                TextStyle::Monospace,
                FontId::new(14.0, FontFamily::Monospace),
            ),
        ]
        .into();
        ctx.set_style_of(
            if dark {
                egui::Theme::Dark
            } else {
                egui::Theme::Light
            },
            style,
        );
    }
}
