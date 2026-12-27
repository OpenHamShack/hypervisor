//! Named review scenes. The Linux renderer uses Mesa's surfaceless EGL and
//! eframe's cached Glow painter. No window, device connection, or external assets.
use super::*;
use icom_hv_desktop::{
    first_mod::Evidence,
    onboarding::{self, SetupProbe},
    theme::Appearance,
};
#[cfg(target_os = "linux")]
use std::sync::Arc;
use std::{io, path::Path};

pub fn requested() -> bool {
    std::env::args().nth(1).as_deref() == Some("--screenshot")
}
const NAMES: [&str; 8] = [
    "welcome",
    "setup",
    "console",
    "console-simple",
    "console-expert",
    "welcome-pick",
    "welcome-try",
    "welcome-result",
];
pub fn run() -> io::Result<()> {
    let args: Vec<_> = std::env::args().skip(2).collect();
    if args.len() != 2 {
        return Err(io::Error::other(
            "usage: icom-hv-desktop --screenshot welcome,setup,console OUTPUT_DIRECTORY",
        ));
    }
    let names: Vec<_> = args[0].split(',').collect();
    if names.iter().any(|n| !NAMES.contains(n)) {
        return Err(io::Error::other(format!(
            "Unknown scene. Choose from {}",
            NAMES.join(", ")
        )));
    }
    std::fs::create_dir_all(&args[1])?;
    #[cfg(target_os = "linux")]
    {
        linux::render(&names, Path::new(&args[1]))
    }
    #[cfg(not(target_os = "linux"))]
    {
        Err(io::Error::other(
            "Offscreen EGL capture is available on Linux. Run this command on Linux with Mesa/EGL.",
        ))
    }
}
pub fn scene(name: &str, appearance: Appearance, ctx: &egui::Context) -> App {
    let mut app = App::with_preferences(Preferences {
        appearance,
        show_welcome: true,
        expert: name == "console-expert",
        setup_seen: true,
        last_pi: String::new(),
        private_dir: "/your/private/firmware".into(),
    });
    app.preview = true;
    app.address = "192.0.2.10".into();
    app.guided.python.executable = "/your/checkout/.venv/bin/python3".into();
    app.guided.python.root = "/your/checkout".into();
    app.guided.inputs = [
        "/your/private/7300_142.dat",
        "/your/private/FLASH.bin",
        "/your/private/eeprom.img",
    ]
    .map(str::to_owned);
    if name == "setup" {
        struct Preview;
        impl SetupProbe for Preview {
            fn python(&self) -> bool {
                true
            }
            fn firmware(&self, _: &Path) -> bool {
                false
            }
            fn audio(&self) -> bool {
                true
            }
        }
        app.view = welcome_ui::View::Setup;
        app.guided.checks =
            onboarding::setup_checks(&Preview, Path::new("/your/private/firmware"), false, None);
    } else {
        let info = Info::parse("ok tag=review-preview radio=ic7300 lcd=480,272,960 build=review-preview audio_channels=0".into()).unwrap();
        app.guided.state.connected(&info);
        app.info = Some(info);
        app.radios
            .accept(Ok(vec!["ic7300".into(), "ic705".into(), "ic9700".into()]));
        app.status = "Connected · synthetic review data".into();
        app.civ.readout.receive(
            &[
                0xfe, 0xfe, 0xe0, 0x94, 0x03, 0x00, 0x40, 0x07, 0x14, 0x00, 0xfd,
            ],
            0x94,
        );
        app.civ
            .readout
            .receive(&[0xfe, 0xfe, 0xe0, 0x94, 0x04, 0x01, 0x01, 0xfd], 0x94);
        app.rf.accept(
            icom_hv_desktop::rf::Model::parse(
                "ok rf0=0: rf1=0: rf2=0: rf3=0: live_radio=ic7300 state=stopped",
            )
            .unwrap(),
        );
        match name {
            "console" | "console-simple" => app.view = welcome_ui::View::Console,
            "console-expert" => {
                app.view = welcome_ui::View::Console;
                app.area = console_ui::Area::Debug;
                app.show_log = true;
                app.log.text = "[preview] Synthetic review session; no Pi connected.\n[preview] No firmware loaded. No commands sent.\n[preview] Capture and all diagnostic tools are available on demand.\n".into();
            }
            "welcome" => app.guided.state.step = Step::Pick,
            "welcome-pick" => app.guided.state.step = Step::Pick,
            "welcome-try" => app.guided.state.step = Step::Try,
            "welcome-result" => {
                app.guided.state.step = Step::Result;
                app.guided.state.has_result = true;
                app.guided.evidence = Some(Evidence { folder: "/your/private/example-result".into(), status: "preview · no bench was run".into(),
                    report: "Synthetic review preview\n\nThe live view shows the existing mod report here, with its actual pass, fail, incomplete or error status.\n\nNo firmware was used to make this screenshot. Pi and radio execution: unrun.".into(), before: None, after: None });
                // Deliberately abstract placeholders, no simulated Icom display.
                for i in 0..2 {
                    app.guided.pictures[i] = Some(ctx.load_texture(
                        format!("preview-{i}"),
                        ColorImage::filled(
                            [480, 272],
                            if i == 0 {
                                egui::Color32::from_rgb(43, 65, 89)
                            } else {
                                egui::Color32::from_rgb(40, 82, 83)
                            },
                        ),
                        TextureOptions::NEAREST,
                    ));
                }
            }
            _ => {}
        }
    }
    app
}

#[cfg(target_os = "linux")]
mod linux {
    use super::*;
    use std::{
        ffi::{c_char, c_void},
        ptr,
    };
    type Handle = *mut c_void;
    #[link(name = "libEGL.so.1", kind = "dylib", modifiers = "+verbatim")]
    unsafe extern "C" {
        fn eglGetPlatformDisplay(platform: u32, display: Handle, attrs: *const isize) -> Handle;
        fn eglInitialize(display: Handle, major: *mut i32, minor: *mut i32) -> u32;
        fn eglBindAPI(api: u32) -> u32;
        fn eglChooseConfig(
            display: Handle,
            attrs: *const i32,
            config: *mut Handle,
            capacity: i32,
            count: *mut i32,
        ) -> u32;
        fn eglCreatePbufferSurface(display: Handle, config: Handle, attrs: *const i32) -> Handle;
        fn eglCreateContext(
            display: Handle,
            config: Handle,
            share: Handle,
            attrs: *const i32,
        ) -> Handle;
        fn eglMakeCurrent(display: Handle, draw: Handle, read: Handle, context: Handle) -> u32;
        fn eglGetProcAddress(name: *const c_char) -> *const c_void;
        fn eglDestroyContext(display: Handle, context: Handle) -> u32;
        fn eglDestroySurface(display: Handle, surface: Handle) -> u32;
        fn eglTerminate(display: Handle) -> u32;
    }
    struct Egl {
        display: Handle,
        surface: Handle,
        context: Handle,
    }
    impl Drop for Egl {
        fn drop(&mut self) {
            unsafe {
                eglMakeCurrent(
                    self.display,
                    ptr::null_mut(),
                    ptr::null_mut(),
                    ptr::null_mut(),
                );
                if !self.context.is_null() {
                    eglDestroyContext(self.display, self.context);
                }
                if !self.surface.is_null() {
                    eglDestroySurface(self.display, self.surface);
                }
                eglTerminate(self.display);
            }
        }
    }
    fn checked(ok: bool) -> io::Result<()> {
        if ok {
            Ok(())
        } else {
            Err(io::Error::other(
                "Surfaceless EGL context unavailable. Run on Linux with Mesa/EGL installed.",
            ))
        }
    }
    fn context(width: i32, height: i32) -> io::Result<Egl> {
        // EGL objects are confined to this thread. Every partially constructed
        // object is released by Egl's Drop, including error exits.
        unsafe {
            let display = eglGetPlatformDisplay(0x31DD, ptr::null_mut(), ptr::null()); // MESA surfaceless
            checked(!display.is_null())?;
            let mut egl = Egl {
                display,
                surface: ptr::null_mut(),
                context: ptr::null_mut(),
            };
            checked(eglInitialize(display, ptr::null_mut(), ptr::null_mut()) != 0)?;
            checked(eglBindAPI(0x30A0) != 0)?; // OpenGL ES
            let attrs = [
                0x3033, 1, 0x3040, 4, 0x3024, 8, 0x3023, 8, 0x3022, 8, 0x3021, 8, 0x3038,
            ];
            let mut config = ptr::null_mut();
            let mut count = 0;
            checked(
                eglChooseConfig(display, attrs.as_ptr(), &mut config, 1, &mut count) != 0
                    && count > 0,
            )?;
            egl.surface = eglCreatePbufferSurface(
                display,
                config,
                [0x3057, width, 0x3056, height, 0x3038].as_ptr(),
            );
            checked(!egl.surface.is_null())?;
            egl.context = eglCreateContext(
                display,
                config,
                ptr::null_mut(),
                [0x3098, 3, 0x3038].as_ptr(),
            );
            checked(!egl.context.is_null())?;
            checked(eglMakeCurrent(display, egl.surface, egl.surface, egl.context) != 0)?;
            Ok(egl)
        }
    }
    pub fn render(names: &[&str], dir: &Path) -> io::Result<()> {
        let size = [1280, 1000];
        let _egl = context(size[0], size[1])?;
        let gl = Arc::new(unsafe {
            eframe::glow::Context::from_loader_function(|s| {
                let name = std::ffi::CString::new(s).unwrap();
                eglGetProcAddress(name.as_ptr())
            })
        });
        let mut painter =
            eframe::egui_glow::Painter::new(gl, "", None, false).map_err(io::Error::other)?;
        let result = (|| {
            for appearance in [Appearance::Light, Appearance::Dark] {
                for &name in names {
                    let ctx = egui::Context::default();
                    theme::install(&ctx);
                    appearance.apply(&ctx);
                    let mut app = scene(name, appearance, &ctx);
                    for frame in 0..4 {
                        let input = egui::RawInput {
                            screen_rect: Some(egui::Rect::from_min_size(
                                egui::Pos2::ZERO,
                                egui::vec2(size[0] as f32, size[1] as f32),
                            )),
                            time: Some(frame as f64 / 60.0),
                            ..Default::default()
                        };
                        let output = ctx.run(input, |ctx| app.ui(ctx));
                        let shapes = ctx.tessellate(output.shapes, output.pixels_per_point);
                        painter.clear([size[0] as u32, size[1] as u32], [0.0, 0.0, 0.0, 1.0]);
                        painter.paint_and_update_textures(
                            [size[0] as u32, size[1] as u32],
                            output.pixels_per_point,
                            &shapes,
                            &output.textures_delta,
                        );
                    }
                    let image = painter.read_screen_rgba([size[0] as u32, size[1] as u32]);
                    let path = dir.join(format!("{name}-{}.png", appearance.key()));
                    // Refuse overwrites just as the app's LCD capture does.
                    let frame = icom_hv_desktop::capture::Frame::new(
                        Geometry {
                            width: image.width(),
                            height: image.height(),
                            stride: image.width() * 2,
                        },
                        image
                            .pixels
                            .iter()
                            .flat_map(|p| [p.r(), p.g(), p.b()])
                            .collect(),
                    )?;
                    icom_hv_desktop::capture::save_png(&path, &frame)?;
                    println!("{}", path.display());
                }
            }
            Ok(())
        })();
        painter.destroy();
        result
    }
}
