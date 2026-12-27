//! Where the little robot's eyes (the easter egg; hud-core's `robot`) may peek over the
//! bottom of the 3D view: the strip the key legend leaves free. `hud_app::robot` draws them.

use hud_core::robot;
use raylib::prelude::*;

/// The eyes at most this tall, and at least.
const PEEK_H: f32 = 130.0;
const PEEK_MIN_H: f32 = 48.0;
/// Space kept round them.
const GAP: f32 = 16.0;

/// Where the eyes may peek: on the window's bottom edge between `left` (the key legend's
/// right side) and `right` (the 3D view's). `None` when there's no room.
pub fn corner(left: f32, right: f32, h: f32) -> Option<Rectangle> {
    let (x, width) = (left + GAP, right - left - 2.0 * GAP);
    let fits = |height: f32| robot::peek_width(f64::from(height)) <= f64::from(width);
    let mut height = PEEK_H;
    while height >= PEEK_MIN_H {
        if fits(height) {
            return Some(Rectangle::new(x, h - height, width, height));
        }
        height -= 8.0;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_corner_sits_between_the_legend_and_the_panel() {
        let r = corner(510.0, 1140.0, 900.0).expect("room");
        assert!(r.x >= 510.0 + GAP && r.x + r.width <= 1140.0 - GAP);
        assert!((r.y + r.height - 900.0).abs() < 1e-3);
        assert!(corner(510.0, 600.0, 900.0).is_none(), "too narrow");
    }
}
