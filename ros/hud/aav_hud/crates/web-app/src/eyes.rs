//! The Eyes tab (the Garage, step 3; Ben, 28 Dec: "we need some way to see what the camera
//! sees"): the front camera with the detector's boxes and a wireframe round everything the
//! car has picked up, the same from above with the lidar and the radar, and what each part
//! says. The developer window's own logic (`world_view`: `spot`, `lens`, `hear`), so both
//! screens say the same. No ROS here: `eyes_ros` hands each message in.
//!
//! | Route | Gives |
//! |---|---|
//! | `GET /api/eyes?since=N` | the boxes, the wireframes, the points, the console's lines after line N |
//! | `GET /api/eyes/picture` | the front camera's newest picture, 320 px wide, a JPEG |
//!
//! Lightness: it runs only while a browser asks ([`KEEP`] after the last ask its
//! subscriptions go); at most a picture and a cloud each [`PICTURE_EVERY`]; at most
//! [`POINTS`] lidar points, the ground and the far ones left out.
//!
//! Read only: nothing here can send anything to the car.

use std::{
    collections::VecDeque,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use axum::{
    http::{header, StatusCode, Uri},
    response::{IntoResponse, Response},
    routing::get,
    Router,
};
use hud_core::things::Thing;
use map_core::geom::Pose;
use nav_core::marker::Outline;
use serde::Serialize;
use world_view::{
    feed::{self, CarShape, Level, Update},
    hear::{is_routine, Sightings, Talker},
    lens::{SeenBox, BOXES_FRESH},
    spot::{self, Eye, Spot},
};

/// How long it runs after the last browser asked.
pub const KEEP: Duration = Duration::from_secs(5);
/// A picture, and a cloud, at most this often.
pub const PICTURE_EVERY: Duration = Duration::from_millis(200);
/// News older than this isn't drawn.
const FRESH: Duration = Duration::from_secs(2);
/// Lidar points in one answer, at most.
const POINTS: usize = 2500;
/// m: how far the picture from above reaches.
const REACH: f32 = 25.0;
/// m above the road: lower is the ground, higher is trees and ceilings.
const TALL: std::ops::Range<f32> = 0.25..2.5;
/// Console lines kept, and sent at once.
const LINES: usize = 300;

/// What `eyes_ros` hands in.
#[derive(Debug)]
pub enum News {
    /// One of the shared feed's.
    Feed(Update),
    /// The camera as it says itself: its picture's size and focal length, px.
    Camera { size: [f64; 2], focal: f64 },
    /// Its newest picture, a JPEG.
    Picture(Vec<u8>),
    /// A lidar cloud in `base_link`.
    Lidar(Vec<[f32; 3]>),
}

/// The newest of something, and when it came.
type Newest<T> = Option<(T, Instant)>;

fn fresh<T>(newest: Option<&(T, Instant)>, within: Duration, now: Instant) -> Option<&T> {
    newest
        .filter(|(_, at)| now.saturating_duration_since(*at) <= within)
        .map(|(t, _)| t)
}

/// One console line.
#[derive(Debug, Clone, Serialize, PartialEq)]
struct Line {
    id: u64,
    level: Level,
    /// Who said it ([`Talker::title`]).
    who: &'static str,
    /// Only "still working" ([`is_routine`]).
    routine: bool,
    text: String,
}

/// The front camera, the things round the car, the console: the newest of each.
#[derive(Debug)]
pub struct Eyes {
    asked: Option<Instant>,
    /// The front camera on the car, and the car's body; `None`: the files don't read.
    car: Option<(Eye, CarShape)>,
    odom: Pose,
    map: Pose,
    seen: Newest<Vec<SeenBox>>,
    things: Newest<Vec<Thing>>,
    virtual_things: Newest<Vec<Thing>>,
    ghost: Option<Outline>,
    radar: Newest<Vec<(f64, f64)>>,
    lidar: Newest<Vec<[f32; 2]>>,
    picture: Newest<Arc<Vec<u8>>>,
    /// Counts the pictures: the page fetches one only when this moved.
    pictures: u64,
    lines: VecDeque<Line>,
    next_line: u64,
    sightings: Sightings,
}

/// Shared by the server and `eyes_ros`.
pub type Shared = Arc<Mutex<Eyes>>;

/// A wireframe as the page draws it.
#[derive(Debug, Serialize, PartialEq)]
struct Drawn {
    /// Whose switch hides it: `things`, `virtual`, `ghost` or `camera`.
    from: &'static str,
    colour: [u8; 3],
    words: String,
    /// On the camera's picture, shares of its width and height: x, y, x, y.
    lines: Vec<[f32; 4]>,
    /// The words' place there; `None` behind the camera.
    top: Option<[f32; 2]>,
    /// Its foot from above, `base_link` m: x, y, x, y.
    foot: Vec<[f32; 4]>,
}

/// One of the detector's boxes.
#[derive(Debug, Serialize, PartialEq)]
struct Named {
    words: String,
    sure: bool,
    /// Left, top, right, bottom, shares of the picture.
    at: [f32; 4],
}

/// What `GET /api/eyes` says.
#[derive(Debug, Serialize)]
struct View {
    /// The newest picture's number; `None`: no fresh one.
    picture: Option<u64>,
    /// The detector is talking (an empty list is then "sees nothing").
    detector: bool,
    boxes: Vec<Named>,
    spots: Vec<Drawn>,
    /// From above, `base_link`, decimetres: x, y, x, y, ...
    lidar: Option<Vec<i16>>,
    radar: Option<Vec<i16>>,
    /// The car: how far its front and rear bumpers are from `base_link`, and its width, m.
    body: Option<[f32; 3]>,
    lines: Vec<Line>,
    /// Every name a SEE or HEAR switch may have.
    who: Vec<&'static str>,
}

fn cm(v: f64) -> f32 {
    ((v * 1000.0).round() / 1000.0) as f32
}

/// Its lines flat on the road (or its lowest ring): the shape from above.
fn foot(spot: &Spot) -> Vec<[f32; 4]> {
    let flat = |l: &&spot::Line| (l[0][2] - l[1][2]).abs() < 1e-9;
    let low = spot
        .lines
        .iter()
        .filter(flat)
        .map(|l| l[0][2])
        .fold(f64::INFINITY, f64::min);
    spot.lines
        .iter()
        .filter(flat)
        .filter(|l| (l[0][2] - low).abs() < 1e-9)
        .map(|[a, b]| [a[0], a[1], b[0], b[1]].map(cm))
        .collect()
}

fn drawn(from: &'static str, spot: Spot, eye: &Eye) -> Drawn {
    let lines = spot
        .lines
        .iter()
        .filter_map(|&[a, b]| {
            let ([ax, ay], [bx, by]) = (eye.place(a)?, eye.place(b)?);
            Some([ax, ay, bx, by])
        })
        // Wholly off one side of the picture: not worth sending.
        .filter(|l| {
            !(l[0] < 0.0 && l[2] < 0.0
                || l[0] > 1.0 && l[2] > 1.0
                || l[1] < 0.0 && l[3] < 0.0
                || l[1] > 1.0 && l[3] > 1.0)
        })
        .map(|l| l.map(|v| cm(f64::from(v))))
        .collect();
    Drawn {
        from,
        colour: [spot.colour.r, spot.colour.g, spot.colour.b],
        foot: foot(&spot),
        top: eye.place(spot.top),
        words: spot.words,
        lines,
    }
}

/// Points from above as decimetres, x then y.
fn flat(points: impl Iterator<Item = [f32; 2]>) -> Vec<i16> {
    points
        .flatten()
        .map(|v| (v * 10.0).round() as i16)
        .collect()
}

/// A cloud from above: what stands on the road near the car, thinned evenly.
fn from_above(cloud: &[[f32; 3]]) -> Vec<[f32; 2]> {
    let near: Vec<[f32; 2]> = cloud
        .iter()
        .filter(|p| TALL.contains(&p[2]) && p[0].hypot(p[1]) <= REACH)
        .map(|p| [p[0], p[1]])
        .collect();
    let every = near.len().div_ceil(POINTS).max(1);
    near.into_iter().step_by(every).collect()
}

impl Eyes {
    /// With this repository's camera and car.
    #[must_use]
    pub fn shared() -> Shared {
        let car = spot::eyes()
            .and_then(|(_, front)| Ok((front, feed::car_shape()?)))
            .map_err(|e| eprintln!("aav_web: the Eyes tab draws no wireframes: {e}"))
            .ok();
        Arc::new(Mutex::new(Self::new(car)))
    }

    fn new(car: Option<(Eye, CarShape)>) -> Self {
        Self {
            asked: None,
            car,
            odom: Pose::default(),
            map: Pose::default(),
            seen: None,
            things: None,
            virtual_things: None,
            ghost: None,
            radar: None,
            lidar: None,
            picture: None,
            pictures: 0,
            lines: VecDeque::new(),
            next_line: 1,
            sightings: Sightings::default(),
        }
    }

    /// Whether a browser asked in the last [`KEEP`].
    #[must_use]
    pub fn wanted(&self, now: Instant) -> bool {
        self.asked
            .is_some_and(|at| now.saturating_duration_since(at) <= KEEP)
    }

    /// Nobody looks any more: what was drawn is forgotten. The lines stay.
    pub fn reset(&mut self) {
        self.seen = None;
        self.things = None;
        self.virtual_things = None;
        self.ghost = None;
        self.radar = None;
        self.lidar = None;
        self.picture = None;
    }

    /// Whether the next picture is worth making.
    #[must_use]
    pub fn picture_due(&self, now: Instant) -> bool {
        fresh(self.picture.as_ref(), PICTURE_EVERY, now).is_none()
    }

    /// Whether the next cloud is worth reading.
    #[must_use]
    pub fn lidar_due(&self, now: Instant) -> bool {
        fresh(self.lidar.as_ref(), PICTURE_EVERY, now).is_none()
    }

    fn say(&mut self, level: Level, text: String) {
        self.lines.push_back(Line {
            id: self.next_line,
            level,
            who: Talker::of_line(&text).title(),
            routine: is_routine(&text),
            text,
        });
        self.next_line += 1;
        if self.lines.len() > LINES {
            self.lines.pop_front();
        }
    }

    /// One message.
    pub fn hear(&mut self, news: News, now: Instant) {
        match news {
            News::Feed(update) => self.update(update, now),
            News::Camera { size, focal } => {
                if let (Some((eye, _)), true) = (&mut self.car, focal > 1.0 && size[0] > 1.0) {
                    (eye.size, eye.focal) = (size, focal);
                }
            }
            News::Picture(jpeg) => {
                self.picture = Some((Arc::new(jpeg), now));
                self.pictures += 1;
            }
            News::Lidar(cloud) => self.lidar = Some((from_above(&cloud), now)),
        }
    }

    fn update(&mut self, update: Update, now: Instant) {
        match update {
            Update::CarInOdom(p) => self.odom = p,
            Update::CarInMap(p) => self.map = p,
            Update::Seen(boxes) => {
                for words in self.sightings.picture(&boxes, now) {
                    self.say(Level::Info, words);
                }
                self.seen = Some((boxes, now));
            }
            Update::Things(t) => self.things = Some((t, now)),
            Update::VirtualThings(t) => self.virtual_things = Some((t, now)),
            Update::Ghost(g) => self.ghost = g,
            Update::RadarPoints(p) => self.radar = Some((p, now)),
            Update::Log(level, text) => self.say(level, text),
            _ => {}
        }
    }

    /// Everything picked up or injected now, as the developer window's scene.
    fn spots(&self, now: Instant) -> Vec<Drawn> {
        let Some((eye, body)) = &self.car else {
            return Vec::new();
        };
        let odom = (self.odom.position.x, self.odom.position.y, self.odom.yaw);
        let none = Vec::new();
        let things = fresh(self.things.as_ref(), FRESH, now).unwrap_or(&none);
        let unreal = fresh(self.virtual_things.as_ref(), FRESH, now).unwrap_or(&none);
        let boxes = fresh(self.seen.as_ref(), BOXES_FRESH, now).map_or(&[][..], Vec::as_slice);
        let ghost = self.ghost.as_ref().map(|g| {
            let at = g.frame.place(g.centre, self.odom, self.map);
            let on_map = Thing {
                x: at.x,
                y: at.y,
                ..Thing::default()
            };
            let car = (self.map.position.x, self.map.position.y, self.map.yaw);
            spot::of_ghost(on_map.in_base(car), g.radius())
        });
        let from = |who, spots: Vec<Spot>| spots.into_iter().map(move |s| drawn(who, s, eye));
        from("things", spot::of_things(things, odom, body))
            .chain(from("virtual", spot::of_things(unreal, odom, body)))
            .chain(from("ghost", ghost.into_iter().collect()))
            .chain(from(
                "camera",
                spot::of_camera(boxes, eye, things, odom, body),
            ))
            .collect()
    }

    /// The page's answer, with the lines after `since`; asking keeps it running.
    fn view(&mut self, since: u64, now: Instant) -> View {
        self.asked = Some(now);
        let seen = fresh(self.seen.as_ref(), BOXES_FRESH, now);
        let size = self.car.as_ref().map(|(eye, _)| eye.size.map(|v| v as u32));
        View {
            picture: fresh(self.picture.as_ref(), FRESH, now).map(|_| self.pictures),
            detector: seen.is_some(),
            boxes: seen
                .zip(size)
                .map(|(boxes, size)| {
                    boxes
                        .iter()
                        .map(|b| Named {
                            words: b.words(),
                            sure: b.sure(),
                            at: b.shares(size),
                        })
                        .collect()
                })
                .unwrap_or_default(),
            spots: self.spots(now),
            lidar: fresh(self.lidar.as_ref(), FRESH, now).map(|p| flat(p.iter().copied())),
            radar: fresh(self.radar.as_ref(), FRESH, now).map(|p| {
                flat(
                    p.iter()
                        .map(|&(x, y)| [x as f32, y as f32])
                        .filter(|p| p[0].hypot(p[1]) <= 2.0 * REACH),
                )
            }),
            body: self
                .car
                .as_ref()
                .map(|(_, b)| [b.length - b.rear_overhang, -b.rear_overhang, b.width]),
            lines: self
                .lines
                .iter()
                .filter(|l| l.id > since)
                .cloned()
                .collect(),
            who: Talker::ALL.map(Talker::title).to_vec(),
        }
    }
}

fn since(uri: &Uri) -> u64 {
    uri.query()
        .into_iter()
        .flat_map(|q| q.split('&'))
        .find_map(|pair| pair.strip_prefix("since=")?.parse().ok())
        .unwrap_or(0)
}

/// The two routes.
pub fn routes(eyes: Shared) -> Router {
    let pictures = Arc::clone(&eyes);
    Router::new()
        .route(
            "/api/eyes",
            get(move |uri: Uri| {
                let view = eyes
                    .lock()
                    .unwrap_or_else(|p| p.into_inner())
                    .view(since(&uri), Instant::now());
                async move { ([(header::CACHE_CONTROL, "no-store")], axum::Json(view)) }
            }),
        )
        .route(
            "/api/eyes/picture",
            get(move || {
                let now = Instant::now();
                let jpeg = {
                    let eyes = pictures.lock().unwrap_or_else(|p| p.into_inner());
                    fresh(eyes.picture.as_ref(), FRESH, now).cloned()
                };
                async move { picture(jpeg) }
            }),
        )
}

fn picture(jpeg: Option<Arc<Vec<u8>>>) -> Response {
    let no_store = (header::CACHE_CONTROL, "no-store");
    match jpeg {
        Some(jpeg) => (
            [(header::CONTENT_TYPE, "image/jpeg"), no_store],
            jpeg.as_ref().clone(),
        )
            .into_response(),
        None => (StatusCode::NOT_FOUND, [no_store], "no picture").into_response(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use world_view::hear::Hearing;

    /// The repository's own car and camera, and the clock.
    fn eyes() -> (Eyes, Instant) {
        let (_, front) = spot::eyes().expect("the cameras");
        let body = feed::car_shape().expect("the car");
        (Eyes::new(Some((front, body))), Instant::now())
    }

    fn person_ahead(x: f64) -> Thing {
        Thing {
            name: "person".into(),
            x,
            length: 0.6,
            width: 0.6,
            height: 1.75,
            ..Thing::default()
        }
    }

    #[test]
    fn a_person_ahead_stands_in_the_picture_and_from_above() {
        let (mut eyes, now) = eyes();
        eyes.hear(News::Feed(Update::Things(vec![person_ahead(8.0)])), now);
        let view = eyes.view(0, now);
        let [spot] = &view.spots[..] else {
            panic!("one wireframe: {:?}", view.spots)
        };
        assert_eq!(spot.from, "things");
        assert!(spot.words.starts_with("person, "), "{}", spot.words);
        assert!(!spot.lines.is_empty());
        let [x, y] = spot.top.expect("in front of the camera");
        assert!(
            (0.2..0.8).contains(&x) && (0.0..0.8).contains(&y),
            "{x} {y}"
        );
        assert_eq!(spot.foot.len(), 16, "the capsule's lowest ring only");
        assert!(spot.foot.iter().all(|l| (l[0] - 8.0).abs() < 0.7));
        // Quiet for longer than it is fresh: gone, not left standing.
        assert!(eyes.view(0, now + FRESH * 2).spots.is_empty());
    }

    #[test]
    fn a_thing_behind_the_car_is_only_seen_from_above() {
        let (mut eyes, now) = eyes();
        eyes.hear(News::Feed(Update::Things(vec![person_ahead(-6.0)])), now);
        let view = eyes.view(0, now);
        assert!(view.spots[0].lines.is_empty() && view.spots[0].top.is_none());
        assert!(!view.spots[0].foot.is_empty());
    }

    #[test]
    fn the_boxes_are_shares_of_the_cameras_own_picture() {
        let (mut eyes, now) = eyes();
        eyes.hear(
            News::Camera {
                size: [1280.0, 720.0],
                focal: 900.0,
            },
            now,
        );
        let boxed = |score| SeenBox {
            label: "person".into(),
            score,
            centre: [640.0, 360.0],
            size: [128.0, 360.0],
        };
        eyes.hear(News::Feed(Update::Seen(vec![boxed(0.9), boxed(0.3)])), now);
        let view = eyes.view(0, now);
        assert!(view.detector);
        assert_eq!(view.boxes[0].at, [0.45, 0.25, 0.55, 0.75]);
        assert_eq!(view.boxes[0].words, "person 90 %");
        assert!(!view.boxes[1].sure);
        // The camera alone knows of the sure one: a guess at its place, marked as one.
        assert_eq!(view.spots.len(), 1);
        assert_eq!(view.spots[0].from, "camera");
        assert!(view.spots[0].words.contains("camera only"));
    }

    #[test]
    fn a_cloud_is_thinned_without_the_ground() {
        let wall = (0..9000).map(|i| [5.0, (i % 100) as f32 * 0.1, 1.0]);
        let ground = (0..500).map(|i| [i as f32 * 0.01, 0.0, 0.0]);
        let far = [[60.0, 0.0, 1.0]];
        let cloud: Vec<[f32; 3]> = wall.chain(ground).chain(far).collect();
        let kept = from_above(&cloud);
        assert!(kept.len() <= POINTS && kept.len() > POINTS / 2);
        assert!(kept.iter().all(|p| p[0] == 5.0));
    }

    #[test]
    fn each_line_comes_once_with_who_said_it() {
        let (mut eyes, now) = eyes();
        let log = |text: &str| News::Feed(Update::Log(Level::Info, text.into()));
        eyes.hear(log("[lane_finder] lines seen: left"), now);
        eyes.hear(log("[object_detector] 100 frames in 10 s"), now);
        let first = eyes.view(0, now).lines;
        assert_eq!(first[0].who, "Lanes");
        assert!(first[1].routine && !first[0].routine);
        eyes.hear(log("[navigator] goal"), now);
        let next = eyes.view(first[1].id, now).lines;
        assert_eq!(next.len(), 1);
        assert_eq!(next[0].who, "Driving");
        for i in 0..LINES * 2 {
            eyes.hear(log(&format!("[ego] {i}")), now);
        }
        assert_eq!(eyes.view(0, now).lines.len(), LINES);
        // The page starts as the developer window does: everyone but the lanes.
        let page = include_str!("../web/index.html");
        assert!(page.contains("hear: {\"Lanes\": false}"));
        assert!(!Hearing::default().shows(Level::Info, "[lane_finder] x"));
    }

    #[test]
    fn it_runs_only_while_somebody_looks() {
        let (mut eyes, now) = eyes();
        assert!(!eyes.wanted(now));
        eyes.view(0, now);
        assert!(eyes.wanted(now + KEEP));
        assert!(!eyes.wanted(now + KEEP * 2));
        assert!(eyes.picture_due(now));
        eyes.hear(News::Picture(vec![1]), now);
        assert!(!eyes.picture_due(now + PICTURE_EVERY / 2));
        assert!(eyes.picture_due(now + PICTURE_EVERY * 2));
    }
}
