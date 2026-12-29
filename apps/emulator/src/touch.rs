//! Map a click inside the displayed LCD image back to the panel's own
//! 480x272 touch coordinates, independent of how large the window has
//! scaled the picture (kept pure/UI-framework-free so it is easy to test).

/// `click`: the pointer position relative to the image widget's top-left
/// corner. `displayed`: the image widget's own size in screen pixels.
/// `logical`: the LCD's native resolution (480, 272). `None` outside the
/// image - egui can report drag positions a frame past the edge.
pub fn map(click: (f32, f32), displayed: (f32, f32), logical: (u32, u32)) -> Option<(i32, i32)> {
    let (cx, cy) = click;
    let (dw, dh) = displayed;
    if cx < 0.0 || cy < 0.0 || cx >= dw || cy >= dh || dw <= 0.0 || dh <= 0.0 {
        return None;
    }
    let x = (cx / dw * logical.0 as f32) as i32;
    let y = (cy / dh * logical.1 as f32) as i32;
    Some((x.clamp(0, logical.0 as i32 - 1), y.clamp(0, logical.1 as i32 - 1)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_top_left_corner_is_touch_zero_whatever_the_scale() {
        assert_eq!(map((0.0, 0.0), (480.0, 272.0), (480, 272)), Some((0, 0)));
        assert_eq!(map((0.0, 0.0), (960.0, 544.0), (480, 272)), Some((0, 0)), "2x scale, same logical point");
    }

    #[test]
    fn the_far_corner_clamps_inside_the_panel_rather_than_overflowing() {
        assert_eq!(map((959.9, 543.9), (960.0, 544.0), (480, 272)), Some((479, 271)));
    }

    #[test]
    fn a_click_outside_the_image_is_not_a_touch() {
        assert_eq!(map((-1.0, 10.0), (480.0, 272.0), (480, 272)), None);
        assert_eq!(map((480.0, 10.0), (480.0, 272.0), (480, 272)), None, "at the edge, not past it, is still out");
    }

    #[test]
    fn a_mid_screen_click_scales_with_the_window() {
        assert_eq!(map((240.0, 136.0), (480.0, 272.0), (480, 272)), Some((240, 136)));
        assert_eq!(map((480.0, 272.0) /* at 2x widget size */, (960.0, 544.0), (480, 272)), Some((240, 136)));
    }
}
