use super::*;
use crate::{
    host::fb::Frame,
    settings_canvas::{Surface, assert_text_fits},
};
use input::settings::TextFit;

#[test]
fn every_production_row_and_page_fits_both_touchscreen_layouts() {
    let mut cfg = Settings::default();
    cfg.hostname = Text::new(&"h".repeat(63)).unwrap();
    cfg.zone = Text::new(&"Z".repeat(32)).unwrap();
    cfg.utc_offset = 840;
    for r in &mut cfg.rf {
        r.kind = 2;
        r.source = Text::new(&"r".repeat(192)).unwrap();
    }
    let pointer = PointerWord::default();
    let mut rows_checked = 0;
    for display in [(800, 480), (480, 272)] {
        let mut p = Page::new(display, &pointer);
        // Maximum-length SSID, including an unbroken token and spaces.
        let hex = "41".repeat(32);
        p.saved = Text::new(&format!("ok {hex} {hex} {hex} {hex} {hex} {hex}")).unwrap();
        p.scan = Text::new(&format!(
            "ok scan {hex},-127 {hex},-12 {hex},-3 {hex},-1 {hex},0 {hex},-44"
        ))
        .unwrap();
        for section in 0..settings::SECTIONS.len() {
            p.section = Some(section);
            for sub in 0..=if section == 0 { 4 } else { 0 } {
                p.sub = sub;
                for first in (0..p.count()).step_by(settings::ROWS) {
                    p.first = first;
                    for i in first..(first + settings::ROWS).min(p.count()) {
                        let row = p.row(i, &cfg);
                        assert_text_fits(display, p.l.rows[i - first], row.bytes());
                        rows_checked += 1;
                        if section == 10 {
                            assert_eq!(row.str(), "Transmit: off (this build)");
                            assert_eq!(TextFit::new(display, p.l.rows[0], row.bytes()).dots, 0);
                        }
                    }
                    let mut scene = Scene::new();
                    p.draw(&mut scene);
                    scene.assert_fits(display);
                }
            }
        }
        p.section = None;
        p.sub = 0;
        let mut scene = Scene::new();
        p.draw(&mut scene);
        scene.assert_fits(display);
        for kind in [
            Edit::LoginUser,
            Edit::LoginPassword,
            Edit::WifiSsid,
            Edit::WifiCountry,
            Edit::WifiPassword,
            Edit::Command(Text::new("rf ic7300 ").unwrap()),
        ] {
            p.form(kind, 192, false);
            let mut scene = Scene::new();
            p.draw(&mut scene);
            scene.assert_fits(display);
        }
        p.keyboard = None;
        p.section = Some(9);
        p.sub = 5;
        p.message = Text::new(&"L".repeat(2048)).unwrap();
        let mut scene = Scene::new();
        p.draw(&mut scene);
        scene.assert_fits(display);
    }
    assert!(rows_checked >= 120, "checked {rows_checked} rows");
}

#[test]
fn idle_polling_and_touch_redraw_counter() {
    host::initialize(Ok(None)).unwrap();
    let mut pixels = vec![0u32; 800 * 480 * 3];
    let f = Frame {
        base: pixels.as_mut_ptr() as usize,
        size: pixels.len() * 4,
        width: 800,
        height: 480,
        stride: 800,
        red_low: false,
    };
    let mut surface = Surface::new(f, 3);
    let mut pointer = PointerWord::default();
    let mut p = Page::new((800, 480), &pointer);
    let mut old_last = 0u64;
    let mut baseline = 0;
    for now in (0..10000u64).step_by(20) {
        // Replay the integration-10 scheduler at the picker's actual 50 Hz.
        if now.saturating_sub(old_last) >= 250 || old_last == 0 {
            baseline += 1;
            old_last = now.max(1);
        }
        p.step(&mut surface, &pointer, now, true, |_| true);
    }
    assert_eq!(baseline, 39);
    assert_eq!(p.redraws, 1);
    let before = p.redraws;
    for now in (10000..20000).step_by(20) {
        p.step(&mut surface, &pointer, now, true, |_| panic!("idle flip"));
    }
    assert_eq!(p.redraws, before);
    println!(
        "settings redraw counter (50 Hz host loop, 10 s): before={:.1}/s, after=0.1/s including first paint; settled idle=0/s",
        baseline as f64 / 10.0
    );
    // Hold and release must repaint promptly, with no periodic timer delay.
    let r = p.l.sections[10];
    pointer.present = true;
    pointer.down = true;
    pointer.presses += 1;
    pointer.x = (r.x + 5) as u16;
    pointer.y = (r.y + 5) as u16;
    p.step(&mut surface, &pointer, 20001, true, |_| true);
    assert_eq!(p.redraws, before + 1);
    pointer.down = false;
    p.step(&mut surface, &pointer, 20002, true, |_| true);
    assert_eq!(p.section, Some(10));
    assert_eq!(p.redraws, before + 2);
    p.section = Some(9);
    p.sub = 0;
    p.step(&mut surface, &pointer, 20003, true, |_| true);
    let before = p.redraws;
    host::TEMPERATURE.fetch_add(1, Ordering::Relaxed);
    p.step(&mut surface, &pointer, 20004, true, |_| true);
    assert_eq!(p.redraws, before + 1);
    // A publication unrelated to the visible rows does not repaint.
    host::update("audio volume 42", |_| Ok(())).unwrap();
    p.step(&mut surface, &pointer, 20005, true, |_| {
        panic!("unrelated update")
    });
    // Repeated scan replies and polling busy/idle transitions leave identical
    // content alone. A different SSID still appears on the very next step.
    p.section = Some(0);
    p.sub = 3;
    p.poll_at = 0;
    p.step(&mut surface, &pointer, 21000, true, |_| true);
    assert!(host::take().is_some());
    host::complete("ok scan 41,-40");
    p.step(&mut surface, &pointer, 21020, true, |_| true);
    let before = p.redraws;
    p.step(&mut surface, &pointer, 22000, true, |_| {
        panic!("unchanged poll start")
    });
    host::complete("ok scan 41,-40");
    p.step(&mut surface, &pointer, 22020, true, |_| {
        panic!("unchanged poll result")
    });
    assert_eq!(p.redraws, before);
    p.step(&mut surface, &pointer, 23000, true, |_| {
        panic!("unchanged poll start")
    });
    host::complete("ok scan 42,-40");
    p.step(&mut surface, &pointer, 23020, true, |_| true);
    assert_eq!(p.redraws, before + 1);
    // Editing must repaint content and the shift/symbol labels immediately.
    p.edit("net hostname ", "", false);
    p.step(&mut surface, &pointer, 24000, true, |_| true);
    let before = p.redraws;
    p.keyboard.as_mut().unwrap().0.press(Key::Byte(b'a'));
    p.step(&mut surface, &pointer, 24001, true, |_| true);
    assert_eq!(p.redraws, before + 1);
    p.keyboard.as_mut().unwrap().0.press(Key::Shift);
    p.step(&mut surface, &pointer, 24002, true, |_| true);
    assert_eq!(p.redraws, before + 2);
}
