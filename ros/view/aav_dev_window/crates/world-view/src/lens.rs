//! What the car's camera sees, over THE SCENE: the detector's picture and a name on each of
//! its boxes (Ben, 28 Dec: "we need some way to see what the camera sees"). No Bevy, no
//! egui, no ROS.
//!
//! | Key E, or a click on it | Shows |
//! |---|---|
//! | [`LensView::Corner`] (the default) | the camera small, in THE SCENE's corner |
//! | [`LensView::Big`] | the camera over the whole of THE SCENE |
//! | [`LensView::Off`] (key E only) | THE SCENE alone |

use std::time::{Duration, Instant};

use crate::scene::{Freshness, SceneWatch};

/// The boxes are this old at most: older ones belong to a picture long gone.
pub const BOXES_FRESH: Duration = Duration::from_millis(1000);
/// The score the car's own rules start from (the stop signs, the things' names): under it
/// a box is a guess.
pub const SURE: f64 = 0.5;
/// The corner picture's share of THE SCENE's width.
pub const CORNER_SHARE: f32 = 0.42;

/// One thing the detector named, in the picture's pixels.
#[derive(Clone, Debug, PartialEq)]
pub struct SeenBox {
    /// Its name ("person", "stop sign").
    pub label: String,
    /// How sure the detector is, 0 to 1.
    pub score: f64,
    /// Its middle, pixels from the picture's top left.
    pub centre: [f64; 2],
    /// Its width and height, pixels.
    pub size: [f64; 2],
}

impl SeenBox {
    /// Whether the detector is sure enough to count it ([`SURE`]).
    #[must_use]
    pub fn sure(&self) -> bool {
        self.score >= SURE
    }

    /// Its name and how sure the detector is: "person 96 %"; a guess, "person? 42 %".
    #[must_use]
    pub fn words(&self) -> String {
        let doubt = if self.sure() { "" } else { "?" };
        format!("{}{doubt} {:.0} %", self.label, self.score * 100.0)
    }

    /// Its corners (left, top, right, bottom) as shares of a `width` x `height` picture,
    /// kept inside it.
    #[must_use]
    pub fn shares(&self, [width, height]: [u32; 2]) -> [f32; 4] {
        let share = |at: f64, of: u32| (at / f64::from(of.max(1))).clamp(0.0, 1.0) as f32;
        let ([x, y], [w, h]) = (self.centre, self.size);
        [
            share(x - w / 2.0, width),
            share(y - h / 2.0, height),
            share(x + w / 2.0, width),
            share(y + h / 2.0, height),
        ]
    }
}

/// How the camera's picture is shown.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LensView {
    /// Small, in THE SCENE's corner.
    #[default]
    Corner,
    /// Over the whole of THE SCENE.
    Big,
    /// Not at all.
    Off,
}

impl LensView {
    /// Key E's next one: corner, big, off.
    #[must_use]
    pub fn next(self) -> Self {
        match self {
            Self::Corner => Self::Big,
            Self::Big => Self::Off,
            Self::Off => Self::Corner,
        }
    }

    /// A click on the picture: small to big and back.
    #[must_use]
    pub fn clicked(self) -> Self {
        match self {
            Self::Corner => Self::Big,
            Self::Big | Self::Off => Self::Corner,
        }
    }

    /// Its word for the KEYS tab.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Corner => "corner",
            Self::Big => "big",
            Self::Off => "off",
        }
    }
}

/// The camera's newest picture's size, its rate, and the newest boxes.
#[derive(Debug, Default)]
pub struct Lens {
    /// The picture's width and height; `None` until one comes.
    pub picture_size: Option<[u32; 2]>,
    watch: SceneWatch,
    boxes: Vec<SeenBox>,
    boxes_heard: Option<Instant>,
}

impl Lens {
    /// A picture of `size` came at `now`.
    pub fn picture(&mut self, size: [u32; 2], now: Instant) {
        self.picture_size = Some(size);
        self.watch.picture(now);
    }

    /// The detector's boxes for one picture came at `now` (none: it saw nothing it knows).
    pub fn boxes(&mut self, boxes: Vec<SeenBox>, now: Instant) {
        self.boxes = boxes;
        self.boxes_heard = Some(now);
    }

    /// The boxes while they are fresh.
    #[must_use]
    pub fn boxes_now(&self, now: Instant) -> &[SeenBox] {
        match self.boxes_heard {
            Some(at) if now.saturating_duration_since(at) <= BOXES_FRESH => &self.boxes,
            _ => &[],
        }
    }

    /// The title's words at `now`, and whether the picture is live.
    #[must_use]
    pub fn words(&self, now: Instant) -> (String, Freshness) {
        self.watch.words(now)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn person() -> SeenBox {
        SeenBox {
            label: "person".to_owned(),
            score: 0.957,
            centre: [320.0, 180.0],
            size: [160.0, 360.0],
        }
    }

    #[test]
    fn a_box_says_its_name_and_how_sure() {
        assert_eq!(person().words(), "person 96 %");
        let mut guess = person();
        guess.score = 0.42;
        assert_eq!(guess.words(), "person? 42 %");
    }

    #[test]
    fn a_box_is_placed_by_shares_and_stays_in_the_picture() {
        assert_eq!(person().shares([640, 360]), [0.375, 0.0, 0.625, 1.0]);
        let mut over = person();
        over.centre = [630.0, 350.0];
        let [_, _, right, bottom] = over.shares([640, 360]);
        assert_eq!([right, bottom], [1.0, 1.0]);
        // A picture with no size never divides by zero.
        assert!(person().shares([0, 0]).iter().all(|s| s.is_finite()));
    }

    #[test]
    fn e_goes_round_and_a_click_swaps_small_and_big() {
        let start = LensView::default();
        assert_eq!(start, LensView::Corner);
        assert_eq!(start.next().next().next(), start);
        assert_eq!(start.clicked(), LensView::Big);
        assert_eq!(start.clicked().clicked(), LensView::Corner);
    }

    #[test]
    fn old_boxes_go_and_a_stopped_camera_is_said() {
        let t0 = Instant::now();
        let mut lens = Lens::default();
        assert_eq!(lens.words(t0).1, Freshness::Never);
        lens.picture([640, 360], t0);
        lens.boxes(vec![person()], t0);
        assert_eq!(lens.boxes_now(t0).len(), 1);
        assert_eq!(lens.words(t0).1, Freshness::Live);
        let later = t0 + Duration::from_secs(3);
        assert!(lens.boxes_now(later).is_empty());
        assert_eq!(lens.words(later).1, Freshness::Stale);
    }
}
