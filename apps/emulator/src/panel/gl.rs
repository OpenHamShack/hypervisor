//! The radio drawn with OpenGL: the scene (scene.rs) into a texture of
//! the window's own, which egui then shows like any image.
//!
//! Into a texture, not straight into egui's frame through a paint
//! callback, for three reasons that each bit in a first try elsewhere:
//! the window's frame buffer has no depth buffer unless asked for at
//! start-up, and asking can fail on exactly the machines that are hardest
//! to support (Wine's, a VM's); egui's own state would need saving and
//! restoring round every draw; and a texture can be drawn bigger than the
//! view and filtered down, which is the antialiasing (`SUPERSAMPLE`)
//! without relying on the platform's multisampling. The pass runs in the
//! app's update, before egui paints, on the context egui paints with.
//!
//! GLSL is written for both shader interfaces egui itself supports (GL 2
//! and ES 2's attribute/varying, and GL 3.2 core's in/out on a Mac), with
//! egui_glow's own version line, so it compiles wherever egui does.
use super::scene::{Scene, Tex};
use super::{CLEAR, Pose};
use eframe::egui_glow::ShaderVersion;
use eframe::glow::{self, HasContext};
use gfx3d::math::Mat4;
use std::ops::Range;

/// The view is drawn at this many times its size each way and filtered
/// down: legends and edges come out smooth without MSAA.
pub const SUPERSAMPLE: i32 = 2;

pub struct Gl {
    program: glow::Program,
    vao: Option<glow::VertexArray>,
    buffers: [glow::Buffer; 4],
    textures: Vec<glow::Texture>,
    lcd: glow::Texture,
    lcd_size: (u32, u32),
    /// A plain grey to sample for LED lenses, whose colour is a uniform.
    white: glow::Texture,
    fbo: glow::Framebuffer,
    colour: glow::Texture,
    depth: glow::Renderbuffer,
    size: (i32, i32),
    u_m: glow::UniformLocation,
    u_colour: glow::UniformLocation,
    u_solid: glow::UniformLocation,
    attribs: [u32; 3],
}

const VERTEX: &str = r#"
#if NEW_SHADER_INTERFACE
    #define I in
    #define O out
#else
    #define I attribute
    #define O varying
#endif
#ifdef GL_ES
    precision highp float;
#endif
uniform mat4 u_m;
I vec3 a_pos;
I vec2 a_uv;
I float a_light;
O vec2 v_uv;
O float v_light;
void main() {
    gl_Position = u_m * vec4(a_pos, 1.0);
    v_uv = a_uv;
    v_light = a_light;
}
"#;

const FRAGMENT: &str = r#"
#ifdef GL_ES
    precision mediump float;
#endif
uniform sampler2D u_tex;
uniform vec4 u_colour;
uniform float u_solid;
#if NEW_SHADER_INTERFACE
    in vec2 v_uv;
    in float v_light;
    out vec4 f_color;
    #define gl_FragColor f_color
    #define texture2D texture
#else
    varying vec2 v_uv;
    varying float v_light;
#endif
void main() {
    vec4 c = mix(texture2D(u_tex, v_uv), u_colour, u_solid);
    gl_FragColor = vec4(c.rgb * v_light, 1.0);
}
"#;

fn rgba(texels: &[u32]) -> Vec<u8> {
    texels.iter().flat_map(|&t| [(t >> 16) as u8, (t >> 8) as u8, t as u8, 255]).collect()
}

/// Row-major (gfx3d's) to the column-major floats GL takes.
fn columns(m: &Mat4) -> [f32; 16] {
    let mut c = [0.0; 16];
    for r in 0..4 {
        for k in 0..4 {
            c[k * 4 + r] = m[r][k];
        }
    }
    c
}

unsafe fn compile(gl: &glow::Context, kind: u32, src: &str) -> Result<glow::Shader, String> {
    unsafe {
        let v = ShaderVersion::get(gl);
        let full = format!("{}\n#define NEW_SHADER_INTERFACE {}\n{src}", v.version_declaration(), v.is_new_shader_interface() as i32);
        let s = gl.create_shader(kind)?;
        gl.shader_source(s, &full);
        gl.compile_shader(s);
        if !gl.get_shader_compile_status(s) {
            return Err(format!("panel shader: {}", gl.get_shader_info_log(s)));
        }
        Ok(s)
    }
}

unsafe fn texture(gl: &glow::Context, levels: &[(u32, u32, Vec<u8>)], clamp: bool) -> Result<glow::Texture, String> {
    unsafe {
        let t = gl.create_texture()?;
        gl.bind_texture(glow::TEXTURE_2D, Some(t));
        for (l, (w, h, px)) in levels.iter().enumerate() {
            gl.tex_image_2d(glow::TEXTURE_2D, l as i32, glow::RGBA as i32, *w as i32, *h as i32, 0, glow::RGBA,
                            glow::UNSIGNED_BYTE, glow::PixelUnpackData::Slice(Some(px)));
        }
        let min = if levels.len() > 1 { glow::LINEAR_MIPMAP_LINEAR } else { glow::LINEAR };
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MIN_FILTER, min as i32);
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MAG_FILTER, glow::LINEAR as i32);
        let wrap = if clamp { glow::CLAMP_TO_EDGE } else { glow::REPEAT } as i32;
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_S, wrap);
        gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_T, wrap);
        Ok(t)
    }
}

impl Gl {
    /// Everything `scene` needs on the GPU. The LCD starts black.
    pub fn new(gl: &glow::Context, scene: &Scene, lcd: (u32, u32)) -> Result<Gl, String> {
        unsafe {
            gl.pixel_store_i32(glow::UNPACK_ALIGNMENT, 1);
            let program = gl.create_program()?;
            let vs = compile(gl, glow::VERTEX_SHADER, VERTEX)?;
            let fs = compile(gl, glow::FRAGMENT_SHADER, FRAGMENT)?;
            gl.attach_shader(program, vs);
            gl.attach_shader(program, fs);
            gl.link_program(program);
            gl.detach_shader(program, vs);
            gl.detach_shader(program, fs);
            gl.delete_shader(vs);
            gl.delete_shader(fs);
            if !gl.get_program_link_status(program) {
                return Err(format!("panel shader: {}", gl.get_program_info_log(program)));
            }
            let attrib = |n: &str| gl.get_attrib_location(program, n).ok_or(format!("panel shader: no {n}"));
            let attribs = [attrib("a_pos")?, attrib("a_uv")?, attrib("a_light")?];
            let uniform = |n: &str| gl.get_uniform_location(program, n).ok_or(format!("panel shader: no {n}"));
            let (u_m, u_colour, u_solid) = (uniform("u_m")?, uniform("u_colour")?, uniform("u_solid")?);
            gl.use_program(Some(program));
            gl.uniform_1_i32(uniform("u_tex").ok().as_ref(), 0);
            gl.use_program(None);

            let bytes = |f: &[f32]| f.iter().flat_map(|x| x.to_le_bytes()).collect::<Vec<u8>>();
            let flat3: Vec<f32> = scene.positions.iter().flatten().copied().collect();
            let flat2: Vec<f32> = scene.uvs.iter().flatten().copied().collect();
            let mut buffers = [gl.create_buffer()?, gl.create_buffer()?, gl.create_buffer()?, gl.create_buffer()?];
            for (b, data, usage) in [
                (buffers[0], bytes(&flat3), glow::STATIC_DRAW),
                (buffers[1], bytes(&flat2), glow::STATIC_DRAW),
                (buffers[2], bytes(&scene.light), glow::DYNAMIC_DRAW),
            ] {
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(b));
                gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &data, usage);
            }
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            let idx: Vec<u8> = scene.indices.iter().flat_map(|i| i.to_le_bytes()).collect();
            buffers[3] = {
                let b = buffers[3];
                gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(b));
                gl.buffer_data_u8_slice(glow::ELEMENT_ARRAY_BUFFER, &idx, glow::STATIC_DRAW);
                gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
                b
            };
            // A vertex array where the context has them (GL 3, and always on
            // a Mac's core profile, which draws nothing without one).
            let vao = gl.create_vertex_array().ok();

            let mut textures = Vec::with_capacity(scene.chains.len());
            for c in &scene.chains {
                let levels: Vec<_> = (0..c.levels.len()).map(|l| {
                    let (w, h, t) = c.level(l);
                    (w, h, rgba(t))
                }).collect();
                textures.push(texture(gl, &levels, true)?);
            }
            let lcd_tex = texture(gl, &[(lcd.0, lcd.1, vec![0; (lcd.0 * lcd.1 * 4) as usize])], true)?;
            let white = texture(gl, &[(1, 1, vec![255; 4])], true)?;

            let fbo = gl.create_framebuffer()?;
            let colour = gl.create_texture()?;
            let depth = gl.create_renderbuffer()?;
            gl.bind_texture(glow::TEXTURE_2D, None);
            let me = Gl {
                program, vao, buffers, textures, lcd: lcd_tex, lcd_size: lcd, white, fbo, colour, depth,
                size: (0, 0), u_m, u_colour, u_solid, attribs,
            };
            match gl.get_error() {
                glow::NO_ERROR => Ok(me),
                e => {
                    me.destroy(gl);
                    Err(format!("panel: OpenGL error {e:#x} setting up"))
                }
            }
        }
    }

    /// The texture the view is drawn into, for egui to show
    /// (eframe::Frame::register_native_glow_texture). Its name never
    /// changes; a resize reallocates its storage.
    pub fn target(&self) -> glow::Texture {
        self.colour
    }

    /// A new LCD frame, RGBA, `lcd_size` as made.
    pub fn set_lcd(&mut self, gl: &glow::Context, rgba: &[u8]) {
        let (w, h) = self.lcd_size;
        if rgba.len() != (w * h * 4) as usize {
            return;
        }
        unsafe {
            gl.bind_texture(glow::TEXTURE_2D, Some(self.lcd));
            gl.tex_sub_image_2d(glow::TEXTURE_2D, 0, 0, 0, w as i32, h as i32, glow::RGBA, glow::UNSIGNED_BYTE,
                                glow::PixelUnpackData::Slice(Some(rgba)));
            gl.bind_texture(glow::TEXTURE_2D, None);
        }
    }

    /// Light rewritten by a knob's turn (Panel::take_relit).
    pub fn relit(&mut self, gl: &glow::Context, scene: &Scene, ranges: &[Range<usize>]) {
        unsafe {
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.buffers[2]));
            for r in ranges {
                let data: Vec<u8> = scene.light[r.clone()].iter().flat_map(|x| x.to_le_bytes()).collect();
                gl.buffer_sub_data_u8_slice(glow::ARRAY_BUFFER, (r.start * 4) as i32, &data);
            }
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
        }
    }

    fn resize(&mut self, gl: &glow::Context, size: (i32, i32)) {
        if size == self.size {
            return;
        }
        self.size = size;
        unsafe {
            gl.bind_texture(glow::TEXTURE_2D, Some(self.colour));
            gl.tex_image_2d(glow::TEXTURE_2D, 0, glow::RGBA as i32, size.0, size.1, 0, glow::RGBA, glow::UNSIGNED_BYTE,
                            glow::PixelUnpackData::Slice(None));
            gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MIN_FILTER, glow::LINEAR_MIPMAP_LINEAR as i32);
            gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MAG_FILTER, glow::LINEAR as i32);
            gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE as i32);
            gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE as i32);
            gl.bind_texture(glow::TEXTURE_2D, None);
            gl.bind_renderbuffer(glow::RENDERBUFFER, Some(self.depth));
            gl.renderbuffer_storage(glow::RENDERBUFFER, glow::DEPTH_COMPONENT24, size.0, size.1);
            gl.bind_renderbuffer(glow::RENDERBUFFER, None);
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.fbo));
            gl.framebuffer_texture_2d(glow::FRAMEBUFFER, glow::COLOR_ATTACHMENT0, glow::TEXTURE_2D, Some(self.colour), 0);
            gl.framebuffer_renderbuffer(glow::FRAMEBUFFER, glow::DEPTH_ATTACHMENT, glow::RENDERBUFFER, Some(self.depth));
            gl.bind_framebuffer(glow::FRAMEBUFFER, None);
        }
    }

    /// Draw the radio through `clip` into the target, `size` the view's
    /// pixels (it is drawn `SUPERSAMPLE` times that). Every binding it
    /// makes is undone; egui sets the rest of its own state when it paints.
    pub fn render(&mut self, gl: &glow::Context, scene: &Scene, clip: &Mat4, poses: &[Pose], leds: radio3d::leds::Leds, size: (u32, u32)) -> Result<(), String> {
        let max = unsafe { gl.get_parameter_i32(glow::MAX_TEXTURE_SIZE) }.clamp(1024, 8192);
        let size = ((size.0.max(1) as i32 * SUPERSAMPLE).min(max), (size.1.max(1) as i32 * SUPERSAMPLE).min(max));
        self.resize(gl, size);
        let mut node_m = vec![*clip; scene.nodes.len()];
        for p in poses {
            node_m[p.node] = gfx3d::math::mul(clip, &p.matrix(scene));
        }
        unsafe {
            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.fbo));
            if gl.check_framebuffer_status(glow::FRAMEBUFFER) != glow::FRAMEBUFFER_COMPLETE {
                gl.bind_framebuffer(glow::FRAMEBUFFER, None);
                return Err("panel: the OpenGL frame buffer is incomplete".into());
            }
            gl.viewport(0, 0, size.0, size.1);
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::BLEND);
            gl.disable(glow::CULL_FACE);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LESS);
            gl.depth_mask(true);
            gl.color_mask(true, true, true, true);
            gl.clear_color(CLEAR[0] as f32 / 255.0, CLEAR[1] as f32 / 255.0, CLEAR[2] as f32 / 255.0, 1.0);
            gl.clear_depth_f32(1.0);
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            gl.use_program(Some(self.program));
            if let Some(vao) = self.vao {
                gl.bind_vertex_array(Some(vao));
            }
            for (k, (b, n)) in [(self.buffers[0], 3), (self.buffers[1], 2), (self.buffers[2], 1)].into_iter().enumerate() {
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(b));
                gl.enable_vertex_attrib_array(self.attribs[k]);
                gl.vertex_attrib_pointer_f32(self.attribs[k], n, glow::FLOAT, false, 0, 0);
            }
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(self.buffers[3]));
            gl.active_texture(glow::TEXTURE0);
            // The body, then the screen over it with the depth test off.
            // Face on, nothing on a radio is in front of its screen, but a
            // model can say otherwise: the IC-7610's has a 40 um gloss slab
            // over the whole front at z = 0, the LCD 0.9 mm behind it, and
            // the depth test hid the radio's live screen behind a grey
            // panel. tools/asset/export_radio.py now cuts the screen's
            // window out of such a slab, but models built before that are
            // users' own files and load at run time, so this stays. The
            // CPU path draws the LCD last for the same reason (egui puts
            // it over the picture).
            let (body, lcd): (Vec<_>, Vec<_>) = scene.draws.iter().partition(|d| d.tex != Tex::Lcd || d.led.is_some());
            let mut last_node = usize::MAX;
            for (k, d) in body.iter().chain(lcd.iter()).enumerate() {
                if k == body.len() {
                    gl.disable(glow::DEPTH_TEST);
                }
                if d.node != last_node {
                    gl.uniform_matrix_4_f32_slice(Some(&self.u_m), false, &columns(&node_m[d.node]));
                    last_node = d.node;
                }
                match (d.led, d.tex) {
                    (Some(ch), _) => {
                        let c = leds.colour(ch);
                        gl.bind_texture(glow::TEXTURE_2D, Some(self.white));
                        gl.uniform_4_f32(Some(&self.u_colour), ((c >> 16) & 255) as f32 / 255.0,
                                         ((c >> 8) & 255) as f32 / 255.0, (c & 255) as f32 / 255.0, 1.0);
                        gl.uniform_1_f32(Some(&self.u_solid), 1.0);
                    }
                    (None, t) => {
                        let tex = match t { Tex::Lcd => self.lcd, Tex::Chain(c) => self.textures[c] };
                        gl.bind_texture(glow::TEXTURE_2D, Some(tex));
                        gl.uniform_1_f32(Some(&self.u_solid), 0.0);
                    }
                }
                gl.draw_elements(glow::TRIANGLES, d.indices.len() as i32, glow::UNSIGNED_INT, (d.indices.start * 4) as i32);
            }
            for &a in &self.attribs {
                gl.disable_vertex_attrib_array(a);
            }
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
            if self.vao.is_some() {
                gl.bind_vertex_array(None);
            }
            gl.use_program(None);
            gl.disable(glow::DEPTH_TEST);
            gl.bind_framebuffer(glow::FRAMEBUFFER, None);
            // The filtering down to the view's size.
            gl.bind_texture(glow::TEXTURE_2D, Some(self.colour));
            gl.generate_mipmap(glow::TEXTURE_2D);
            gl.bind_texture(glow::TEXTURE_2D, None);
            match gl.get_error() {
                glow::NO_ERROR => Ok(()),
                e => Err(format!("panel: OpenGL error {e:#x} drawing")),
            }
        }
    }

    pub fn destroy(&self, gl: &glow::Context) {
        unsafe {
            gl.delete_program(self.program);
            if let Some(v) = self.vao {
                gl.delete_vertex_array(v);
            }
            for b in self.buffers {
                gl.delete_buffer(b);
            }
            for &t in self.textures.iter().chain([&self.lcd, &self.white, &self.colour]) {
                gl.delete_texture(t);
            }
            gl.delete_framebuffer(self.fbo);
            gl.delete_renderbuffer(self.depth);
        }
    }
}
