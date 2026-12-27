//! The campus face (Ben, 10 Dec; TODO 329): the campus round the car, close up, its nose
//! up the screen, and cards that say what it does and why.
//!
//! ```text
//! +------------------------------------------------------------+
//! | AAV                [SIMULATED] [who drives] [GPS] [battery]| Carleton red
//! +-----------+----------------------------------+-------------+
//! |   3.2     |                                  |   E-STOP    |
//! |   km/h    |       the line: blue, or orange  |   (button)  |
//! +-----------+       to a red bar               +-------------+
//! | DRIVING   |             ||                   | NEXT        |
//! | why       |             ||                   +-------------+
//! +-----------+             /\  the car          | GOING TO    |
//! | the bars  |                                  |             |
//! +-----------+----------------------------------+-------------+
//! ```
//!
//! What each part says is `map_core::face`'s, with its tests; the ground is the map
//! window's own (`hud_app::ground`). Only drawing here. Colours: the theme's
//! (`Illustrated::face`), so `campus_dark` is data, not code.

use std::{sync::Arc, time::Instant};

use hud_app::{
    ground::{
        car_arrow,
        card::{Card, Frame},
        data_file, fill_triangle, grass, path_line, screen,
        streets::{self, Files, Status, StreetMap, Tile as MapTile},
        STREET_CREDIT,
    },
    paint::{self, ToColor},
    robot::{self, Free},
};
use hud_core::{
    robot::{peek_width, Show},
    state::{Alarm, HudState},
    theme::{FaceColours, Illustrated, Pill, Rgba, StreetColours, Theme},
    things::Kind,
};
use map_core::{
    car::CarShape,
    config::{MapConfig, Topic},
    earth::{Datum, BUILT_IN_NAVSAT_YAML},
    face::{self, Line, LineLook, Look, Seen, Tile},
    geom::Point,
    mesh::Detail,
    state::MapState,
    view::{View, Viewport},
};
use raylib::prelude::*;

use crate::ui::{load_font, HudFont, FONT_FILES};

/// The window every size below is for; the cards grow with the real one.
const DESIGN: (f32, f32) = (1800.0, 1150.0);
/// Where the car is, down the window.
const CAR_DOWN: f32 = 0.7;
/// A column's margin, and the gap between its cards.
const MARGIN: f32 = 30.0;
/// The map's credit and the gap round it, along the bottom: the robot stays above it.
const CREDIT_ROOM: f32 = 45.0;
/// The little robot's height driving across, and its peeking eyes'.
const ROBOT_LANE: f32 = 100.0;
const ROBOT_EYES: f32 = 110.0;
/// The letters loaded from the font: ASCII, and the street map's credit.
const GLYPHS: &str = concat!(
    " !\"#$%&'()*+,-./0123456789:;<=>?@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\]^_`",
    "abcdefghijklmnopqrstuvwxyz{|}~©·éèêçôÉÈ"
);

/// Where everything is in the window this frame, in its own pixels.
struct Layout {
    /// The window's width and height, px.
    window: (f32, f32),
    /// Pixels per design unit.
    u: f32,
    bar: Rectangle,
    ground: Rectangle,
    speed: Rectangle,
    state: Rectangle,
    gauges: Rectangle,
    estop: Rectangle,
    next: Rectangle,
    going: Rectangle,
}

impl Layout {
    fn new(window_w: i32, window_h: i32) -> Self {
        let (w, h) = (window_w as f32, window_h as f32);
        let u = (w / DESIGN.0).min(h / DESIGN.1).max(0.1);
        let left = |y, height| Rectangle::new(MARGIN * u, y * u, 400.0 * u, height * u);
        let right = |y, height| {
            let wide = 370.0 * u;
            Rectangle::new(w - MARGIN * u - wide, y * u, wide, height * u)
        };
        let bar = Rectangle::new(0.0, 0.0, w, 74.0 * u);
        Self {
            window: (w, h),
            u,
            bar,
            ground: Rectangle::new(0.0, bar.height, w, (h - bar.height).max(1.0)),
            speed: left(104.0, 366.0),
            state: left(496.0, 304.0),
            gauges: left(826.0, 290.0),
            estop: right(104.0, 456.0),
            next: right(590.0, 210.0),
            going: right(826.0, 290.0),
        }
    }

    /// The little robot's room: along the bottom between the two columns, above the map's
    /// credit, which stays readable.
    fn robot_room(&self) -> Free {
        let u = self.u;
        let left = self.gauges.x + self.gauges.width + MARGIN * u;
        let right = self.going.x - MARGIN * u;
        let bottom = self.ground.y + self.ground.height - CREDIT_ROOM * u;
        let strip = |high: f32| {
            let need = peek_width(f64::from(high)) as f32;
            (right - left > need).then(|| Rectangle::new(left, bottom - high, right - left, high))
        };
        Free {
            lane: strip(ROBOT_LANE * u),
            corner: strip(ROBOT_EYES * u),
        }
    }

    /// The view's own box: its middle is the car, so it goes on under the window's edge.
    fn viewport(&self) -> Viewport {
        let g = self.ground;
        let car = self.bar.height + g.height * CAR_DOWN;
        Viewport {
            x: 0.0,
            y: f64::from(g.y),
            width: f64::from(g.width),
            height: f64::from(2.0 * (car - g.y)).max(1.0),
        }
    }
}

/// The face: its fonts and colours, the campus on the graphics card.
pub struct CampusFace {
    font: HudFont,
    /// The colours, and the same ground flat for a card that can't draw the solids.
    look: Illustrated,
    flat: &'static StreetColours,
    streets: StreetMap,
    card: Option<Card>,
    shape: CarShape,
    /// The last goal, and what it is called.
    place: Option<(Point, Option<String>)>,
    /// It was looked up with the whole campus loaded.
    place_settled: bool,
    /// This frame's view and tiles, from `prepare`: None until the car's place is known.
    scene: Option<(View, Vec<Arc<MapTile>>)>,
}

impl CampusFace {
    /// Opens the same street map files as the map window (`config/map.yaml`), and loads
    /// the font and the shader. Needs the window open. A theme with no illustrated map
    /// gets the daylight one.
    pub fn new(
        rl: &mut RaylibHandle,
        thread: &RaylibThread,
        theme: &'static Theme,
        files: &MapConfig,
    ) -> anyhow::Result<Self> {
        let look = theme.illustrated.unwrap_or(Illustrated::FRESH);
        let datum = Datum::from_navsat_yaml(BUILT_IN_NAVSAT_YAML)?;
        let files = Files {
            streets: data_file(None, &files.street_map),
            lanes: data_file(None, &files.campus_lanes),
            osm: data_file(None, &files.campus_osm),
        };
        let card = Card::new(rl, thread)
            .inspect_err(|e| eprintln!("hud: the flat street map: {e}"))
            .ok();
        Ok(Self {
            font: load_font(rl, thread, &FONT_FILES, Some(GLYPHS)),
            look,
            flat: &theme.streets,
            streets: StreetMap::open(files, datum, Some((look, Detail::CloseUp))),
            card,
            shape: CarShape::default(),
            place: None,
            place_settled: false,
            scene: None,
        })
    }

    /// The e-stop button's place in the window, in window pixels.
    pub fn estop_button(window_w: i32, window_h: i32) -> Rectangle {
        Layout::new(window_w, window_h).estop
    }

    /// Before each frame: the view, the tiles it needs, new ones to the card.
    pub fn prepare(&mut self, rl: &RaylibHandle, thread: &RaylibThread, map: &MapState) {
        let layout = Layout::new(rl.get_screen_width(), rl.get_screen_height());
        let vp = layout.viewport();
        self.scene = map.car.as_ref().map(|car| {
            let view = face::view(car.pose, &self.shape, &vp);
            (view, self.streets.frame(&view, &vp))
        });
        if let (Some(card), Some((_, tiles))) = (self.card.as_mut(), &self.scene) {
            if let Some(mesh) = self.streets.take_campus_mesh() {
                card.set_campus(thread, &mesh);
            }
            card.prepare(thread, tiles);
        }
        // Looked up again when the goal moves, and until the whole campus was there to ask.
        let goal = map.goal();
        let known = self.place.as_ref().map(|(at, _)| *at);
        if goal != known || !self.place_settled {
            self.place_settled = !self.streets.is_loading();
            let campus = self.streets.campus();
            self.place = goal.map(|at| (at, face::place_name(campus, at)));
        }
    }

    /// Draws one frame. `hover`: the pointer is over the e-stop button.
    pub fn draw(
        &mut self,
        d: &mut RaylibDrawHandle,
        hud: &HudState,
        map: &MapState,
        now: Instant,
        hover: bool,
    ) {
        let window = (d.get_screen_width(), d.get_screen_height());
        let layout = Layout::new(window.0, window.1);
        let panel = face::panel(hud, map, now);
        // The depth buffer too: the last frame's buildings aren't in front of these.
        d.clear_background(self.look.grass_far.rl());
        {
            let g = layout.ground;
            let mut s = d.begin_scissor_mode(
                g.x as i32,
                g.y as i32,
                g.width.ceil() as i32,
                g.height.ceil() as i32,
            );
            self.ground(&mut s, &layout, hud, map, panel.look, now);
        }
        let mut p = Painter {
            d,
            font: &self.font,
            u: layout.u,
            c: &self.look.face,
        };
        notes(&mut p, &layout, &self.streets, hud, now);
        bar(&mut p, &layout, &face::chips(hud, map, now));
        let gauges = face::gauges(hud, now);
        speed(&mut p, layout.speed, gauges.as_ref());
        let pill = pill(&self.look.face, panel.look);
        p.solid(layout.state, pill.fill);
        p.headline(layout.state, &panel.headline, (&panel.why, 38.0), pill.ink);
        bars(&mut p, layout.gauges, gauges.as_ref());
        estop(
            &mut p,
            layout.estop,
            face::estop_words(hud, map, now),
            hover,
        );
        tile(&mut p, layout.next, "NEXT", &face::next(hud, now));
        let place = self.place.as_ref().and_then(|(_, name)| name.as_deref());
        let going = face::going_to(map, place, now);
        tile(&mut p, layout.going, "GOING TO", &going);
    }

    /// The little robot (the easter egg), on a calm face: over the ground, beside nothing.
    pub fn robot(d: &mut RaylibDrawHandle, theme: &Theme, show: Show) {
        let layout = Layout::new(d.get_screen_width(), d.get_screen_height());
        robot::draw(d, theme, show, layout.robot_room());
    }

    /// The campus, the line on the road, what is near, the car.
    fn ground(
        &mut self,
        d: &mut impl RaylibDraw,
        layout: &Layout,
        hud: &HudState,
        map: &MapState,
        look: Look,
        now: Instant,
    ) {
        let (u, vp, window) = (layout.u, &layout.viewport(), layout.window);
        grass(d, &self.look, vp);
        let (Some((view, tiles)), Some(car)) = (&self.scene, &map.car) else {
            return;
        };
        match self.card.as_mut() {
            _ if !self.streets.visible() => {}
            Some(card) => {
                let frame = Frame {
                    look: &self.look,
                    view,
                    vp,
                    u,
                    window,
                };
                card.ground(d, frame, tiles);
                card.solids(d, frame, tiles);
            }
            None => streets::draw(d, self.flat, tiles, view, vp, u),
        }
        let mut p = Painter {
            d,
            font: &self.font,
            u,
            c: &self.look.face,
        };
        if let Some(line) = face::line(hud, map, &self.shape, look, now) {
            trajectory(&mut p, &line, view, vp);
        }
        for thing in face::things(hud, map, look, now) {
            seen(&mut p, &thing, view, vp);
        }
        let fresh = map.health(Topic::Odom, now).is_ok();
        let d = &mut *p.d;
        car_arrow(
            d,
            &self.look,
            (view, vp),
            &self.shape,
            car.pose,
            fresh,
            u * 1.3,
        );
    }
}

/// The state panel's colours.
fn pill(c: &FaceColours, look: Look) -> Pill {
    match look {
        Look::Clear => c.clear,
        Look::Reacting => c.reacting,
        Look::Held => c.held,
        Look::Plain => Pill {
            fill: c.card,
            ink: c.ink,
        },
        Look::Quiet => c.quiet,
    }
}

/// The trajectory line on the road: faint, the car model's next 2 s; bold over it, where
/// the car will drive, narrower ahead as a road looks; the red bar at its end.
fn trajectory(p: &mut Painter<impl RaylibDraw>, line: &Line, view: &View, vp: &Viewport) {
    let c = p.c;
    let colour = match line.look {
        LineLook::Driving => c.line,
        LineLook::Reacting => c.reacting.fill,
        LineLook::Quiet => c.quiet.fill,
    };
    let at = |q: &Point| screen(view, *q, vp);
    let faint: Vec<Vector2> = line.faint.iter().map(at).collect();
    ribbon(p.d, &faint, 44.0 * p.u, colour.alpha(70));
    let points: Vec<Vector2> = line.points.iter().map(at).collect();
    ribbon(p.d, &points, 34.0 * p.u, c.halo);
    ribbon(p.d, &points, 27.0 * p.u, colour);
    if let Some(bar) = line.bar {
        let end = |side: f64| at(&bar.transform(Point::new(0.0, side)));
        let ends = [end(BAR_HALF_M), end(-BAR_HALF_M)];
        path_line(p.d, &ends, 24.0 * p.u, c.halo);
        path_line(p.d, &ends, 14.0 * p.u, c.held.fill);
    }
}

/// Half the red bar's length, metres: past both sides of the car.
const BAR_HALF_M: f64 = 2.2;

/// A path drawn `half` pixels each side at its start, two thirds of it at its end.
fn ribbon(d: &mut impl RaylibDraw, points: &[Vector2], half: f32, colour: Rgba) {
    let mut path: Vec<Vector2> = Vec::with_capacity(points.len());
    for &p in points {
        // Points closer than this have no direction worth drawing.
        if path.last().is_none_or(|q| q.distance(p) >= 4.0) {
            path.push(p);
        }
    }
    let total: f32 = path.windows(2).map(|w| w[0].distance(w[1])).sum();
    let mut gone = 0.0;
    let mut last: Option<[Vector2; 2]> = None;
    for (i, &p) in path.iter().enumerate() {
        let before = path[i.saturating_sub(1)];
        let after = path[(i + 1).min(path.len() - 1)];
        if i > 0 {
            gone += before.distance(p);
        }
        let way = (after - before).normalize();
        let side = Vector2::new(-way.y, way.x) * (half * (1.0 - 0.33 * gone / total.max(1.0)));
        let edge = [p + side, p - side];
        if let Some([a, b]) = last {
            fill_triangle(d, [a, b, edge[0]], colour);
            fill_triangle(d, [b, edge[1], edge[0]], colour);
        }
        last = Some(edge);
    }
}

/// A thing near the car, its name and distance over it. The one the car controls for: its
/// orange capsule on the ground (the MPC's keep-out pill). The rest: a person standing on
/// the ground, anything else its box, grey.
fn seen(p: &mut Painter<impl RaylibDraw>, thing: &Seen, view: &View, vp: &Viewport) {
    let (c, u) = (p.c, p.u);
    let colour = if thing.capsule.is_some() {
        c.reacting.fill
    } else {
        c.quiet.fill
    };
    let foot = screen(view, thing.at, vp);
    let top = if let Some(pill) = thing.capsule {
        let ends = [screen(view, pill.a, vp), screen(view, pill.b, vp)];
        // Pixels a metre here: the ground's scale at the thing.
        let side = screen(view, pill.a + Point::new(pill.radius, 0.0), vp);
        let radius = ends[0].distance(side).max(10.0 * u);
        for (grow, ink) in [(4.0 * u, c.halo), (0.0, colour)] {
            let r = radius + grow;
            p.d.draw_circle_v(ends[0], r, ink.rl());
            p.d.draw_circle_v(ends[1], r, ink.rl());
            if ends[0].distance(ends[1]) > 0.5 {
                path_line(p.d, &ends, 2.0 * r, ink);
            }
        }
        ends[0].y.min(ends[1].y) - radius
    } else if thing.kind == Kind::Person {
        let (wide, tall) = (34.0 * u, 78.0 * u);
        for (grow, ring) in [(3.0 * u, c.halo), (0.0, colour)] {
            let (rx, ry) = (36.0 * u + grow, 14.0 * u + grow);
            for inset in 0..5 {
                let i = inset as f32 * u;
                let (cx, cy) = (foot.x as i32, foot.y as i32);
                p.d.draw_ellipse_lines(cx, cy, rx - i, ry - i, ring.rl());
            }
        }
        let body = Rectangle::new(foot.x - wide / 2.0, foot.y - tall, wide, tall);
        paint::rounded(p.d, grown(body, 3.0 * u), wide, c.halo);
        paint::rounded(p.d, body, wide, colour);
        foot.y - tall
    } else {
        let corners = thing.corners.map(|q| screen(view, q, vp));
        let around = [corners[0], corners[1], corners[2], corners[3], corners[0]];
        path_line(p.d, &around, 11.0 * u, c.halo);
        path_line(p.d, &around, 6.0 * u, colour);
        corners.iter().map(|q| q.y).fold(f32::INFINITY, f32::min)
    };
    let size = 26.0;
    let w = p.width(&thing.words, size) + 24.0 * u;
    let h = 42.0 * u;
    let label = Rectangle::new(foot.x - w / 2.0, top - h - 12.0 * u, w, h);
    p.outlined(label, 9.0, c.card, colour, 3.0);
    p.middle(label, size, &thing.words, c.ink);
}

fn grown(r: Rectangle, by: f32) -> Rectangle {
    Rectangle::new(r.x - by, r.y - by, r.width + 2.0 * by, r.height + 2.0 * by)
}

/// On the ground between the cards: the watchdog's warning, the map's credit or why it
/// isn't there.
fn notes(
    p: &mut Painter<impl RaylibDraw>,
    layout: &Layout,
    streets: &StreetMap,
    hud: &HudState,
    now: Instant,
) {
    let (c, u) = (p.c, p.u);
    let left = layout.speed.x + layout.speed.width + MARGIN * u;
    let right = layout.estop.x - MARGIN * u;
    let bottom = layout.ground.y + layout.ground.height;
    let mut line = |y: f32, h: f32, size: f32, text: &str, colours: Pill| {
        let wide = (p.width(text, size) + 32.0 * u).min(right - left);
        let r = Rectangle::new((left + right - wide) / 2.0, y, wide, h * u);
        p.solid(r, colours.fill);
        p.middle(r, size, text, colours.ink);
    };
    // A STOP is the state panel's; a warning holds nothing, so it is only said here.
    let mut y = layout.speed.y;
    if let Some(Alarm::Warn(why)) = hud.sensor_alarm(now) {
        line(y, 60.0, 30.0, &why, c.reacting);
        y += 68.0 * u;
    }
    // No camera (its model, PyTorch or decoder missing): red, so nobody thinks stop
    // signs are seen. The car still drives: the camera is optional.
    if let Some(why) = hud.no_camera() {
        line(y, 60.0, 30.0, &why, c.held);
    }
    let quiet = Pill {
        fill: c.card,
        ink: c.caption,
    };
    let (size, words) = match &streets.status {
        Status::Missing(_) => (24.0, "No street map: pixi run get street-map".to_owned()),
        Status::Failed(why) => (24.0, format!("No street map: {why}")),
        Status::Loading | Status::Ready => (17.0, STREET_CREDIT.to_owned()),
    };
    let h = size + 12.0;
    line(bottom - (h + 8.0) * u, h, size, &words, quiet);
}

/// The bar along the top: AAV, and the chips from the right.
fn bar(p: &mut Painter<impl RaylibDraw>, layout: &Layout, chips: &[face::Chip]) {
    let (c, u, r) = (p.c, p.u, layout.bar);
    p.d.draw_rectangle_rec(r, c.bar.rl());
    let word = Rectangle::new(MARGIN * u, r.y, 100.0 * u, r.height);
    p.middle(word, 40.0, "AAV", c.bar_ink);
    let mut right = r.width - MARGIN * u;
    for chip in chips.iter().rev() {
        let wide = p.width(&chip.text, 26.0) + 32.0 * u;
        let r = Rectangle::new(right - wide, 14.0 * u, wide, 46.0 * u);
        let colours = if chip.warns {
            c.reacting
        } else {
            Pill {
                fill: c.card,
                ink: c.ink,
            }
        };
        paint::rounded(p.d, r, 9.0 * u, colours.fill);
        p.middle(r, 26.0, &chip.text, colours.ink);
        right -= wide + 14.0 * u;
    }
}

fn speed(p: &mut Painter<impl RaylibDraw>, r: Rectangle, gauges: Option<&face::Gauges>) {
    let (c, u) = (p.c, p.u);
    p.card(r);
    let number = gauges.map_or("--".to_owned(), |g| {
        format!("{:.1}", g.speed.to_km_per_hour().abs())
    });
    let ink = if gauges.is_some() { c.ink } else { c.caption };
    let big = Rectangle::new(r.x, r.y + 30.0 * u, r.width, 230.0 * u);
    p.middle(big, 190.0, &number, ink);
    let small = Rectangle::new(r.x, r.y + 262.0 * u, r.width, 70.0 * u);
    let unit = match gauges {
        Some(g) if g.speed.0 < -0.05 => "km/h, backwards",
        Some(_) => "km/h",
        None => "km/h: no data",
    };
    p.middle(small, 40.0, unit, c.caption);
}

/// STEER from the middle, THROTTLE and BRAKE from the left; "--" with no data.
fn bars(p: &mut Painter<impl RaylibDraw>, r: Rectangle, gauges: Option<&face::Gauges>) {
    let (c, u) = (p.c, p.u);
    p.card(r);
    let x = r.x + 26.0 * u;
    let wide = r.width - 52.0 * u;
    let middle = x + wide / 2.0;
    // (from, to), each -1 to 1 across the track.
    let full = |share: f32| (-1.0_f32, 2.0 * share - 1.0);
    let rows = [
        ("STEER", c.steer, gauges.map(|g| (0.0, -g.steering))),
        ("THROTTLE", c.throttle, gauges.map(|g| full(g.throttle))),
        ("BRAKE", c.held.fill, gauges.map(|g| full(g.brake))),
    ];
    for (i, (name, colour, share)) in rows.into_iter().enumerate() {
        let y = r.y + (22.0 + 86.0 * i as f32) * u;
        p.text(x, y, 24.0, name, c.caption);
        if share.is_none() {
            let w = p.width("--", 24.0);
            p.text(x + wide - w, y, 24.0, "--", c.caption);
        }
        let track = Rectangle::new(x, y + 34.0 * u, wide, 24.0 * u);
        paint::rounded(p.d, track, 12.0 * u, c.track);
        if let Some((a, b)) = share {
            let (a, b) = (a.min(b), a.max(b));
            let w = (b - a) * wide / 2.0;
            if w > u {
                let fill = Rectangle::new(middle + a * wide / 2.0, track.y, w, track.height);
                paint::rounded(p.d, fill, 10.0 * u, colour);
            }
        }
        if name == "STEER" {
            let top = Vector2::new(middle, track.y - 3.0 * u);
            let foot = Vector2::new(middle, track.y + track.height + 3.0 * u);
            p.d.draw_line_ex(top, foot, 3.0 * u, c.caption.rl());
        }
    }
}

/// The e-stop button: what it is, and what a press does or did.
fn estop(p: &mut Painter<impl RaylibDraw>, r: Rectangle, words: &str, hover: bool) {
    let c = p.c;
    let fill = if hover {
        c.held.fill.mix(Rgba::BLACK, 15)
    } else {
        c.held.fill
    };
    p.outlined(r, 26.0, fill, c.held.ink, 10.0);
    p.headline(r, "E-STOP", (words, 30.0), c.held.ink);
}

fn tile(p: &mut Painter<impl RaylibDraw>, r: Rectangle, caption: &str, t: &Tile) {
    let (c, u) = (p.c, p.u);
    p.card(r);
    let (x, wide) = (r.x + 28.0 * u, r.width - 48.0 * u);
    p.text(x, r.y + 24.0 * u, 24.0, caption, c.caption);
    let bottom = r.y + r.height - 22.0 * u;
    let small = p.fits(&t.small, 34.0, wide);
    let small_h = small * 1.3 * u;
    p.text(x, bottom - small_h, small, &t.small, c.caption);
    let top = r.y + 62.0 * u;
    let room = bottom - small_h - top;
    let lines = p.wrapped(&t.big, 44.0, wide, room);
    for (i, line) in lines.1.iter().enumerate() {
        p.text(x, top + i as f32 * lines.0 * 1.2 * u, lines.0, line, c.ink);
    }
}

/// Drawing with the font; sizes in design units.
struct Painter<'a, D: RaylibDraw> {
    d: &'a mut D,
    font: &'a HudFont,
    u: f32,
    c: &'a FaceColours,
}

impl<D: RaylibDraw> Painter<'_, D> {
    fn width(&self, text: &str, size: f32) -> f32 {
        self.font.measure(text, size * self.u)
    }

    fn text(&mut self, x: f32, y: f32, size: f32, text: &str, ink: Rgba) {
        let px = size * self.u;
        let at = Vector2::new(x, y);
        self.d
            .draw_text_ex(self.font, text, at, px, px / 20.0, ink.rl());
    }

    /// The biggest size up to `size` that fits in `wide` pixels.
    fn fits(&self, text: &str, size: f32, wide: f32) -> f32 {
        let w = self.width(text, size);
        if w > wide {
            (size * wide / w).max(10.0)
        } else {
            size
        }
    }

    /// Centred in `r`, shrunk to fit its width.
    fn middle(&mut self, r: Rectangle, size: f32, text: &str, ink: Rgba) {
        let size = self.fits(text, size, r.width - 20.0 * self.u);
        let x = r.x + (r.width - self.width(text, size)) / 2.0;
        self.text(x, r.y + (r.height - size * self.u) / 2.0, size, text, ink);
    }

    /// The words in lines of at most `wide` pixels, as big as fits in `room` pixels down,
    /// up to `size`.
    fn wrapped(&self, text: &str, size: f32, wide: f32, room: f32) -> (f32, Vec<String>) {
        let mut size = size;
        loop {
            let mut lines: Vec<String> = Vec::new();
            for word in text.split_whitespace() {
                match lines.last_mut() {
                    // A unit stays with its number: "4.1 s".
                    Some(l) if matches!(word, "s" | "m" | "min" | "h") => {
                        l.push(' ');
                        l.push_str(word);
                    }
                    Some(l) if self.width(&format!("{l} {word}"), size) <= wide => {
                        l.push(' ');
                        l.push_str(word);
                    }
                    _ => lines.push(word.to_owned()),
                }
            }
            let tall = lines.len() as f32 * size * 1.2 * self.u;
            let widest = lines
                .iter()
                .map(|l| self.width(l, size))
                .fold(0.0, f32::max);
            if size <= 14.0 || (tall <= room && widest <= wide) {
                return (size, lines);
            }
            size -= 1.0;
        }
    }

    /// A big word over small ones, centred: the state panel, the e-stop button.
    fn headline(&mut self, r: Rectangle, big: &str, (small, size): (&str, f32), ink: Rgba) {
        let u = self.u;
        let middle = r.y + r.height * 0.36;
        let top = Rectangle::new(r.x, middle - 50.0 * u, r.width, 100.0 * u);
        self.middle(top, 78.0, big, ink);
        let from = r.y + r.height * 0.56;
        let room = r.y + r.height - 16.0 * u - from;
        let (size, lines) = self.wrapped(small, size, r.width - 40.0 * u, room);
        let step = size * 1.2 * u;
        let start = from + (room - step * lines.len() as f32) / 2.0;
        for (i, line) in lines.iter().enumerate() {
            let row = Rectangle::new(r.x, start + step * i as f32, r.width, step);
            self.middle(row, size, line, ink);
        }
    }

    /// A card: the theme's, with its thin edge.
    fn card(&mut self, r: Rectangle) {
        self.outlined(r, 26.0, self.c.card, self.c.edge, 2.0);
    }

    fn solid(&mut self, r: Rectangle, fill: Rgba) {
        paint::rounded(self.d, r, (26.0 * self.u).min(r.height / 2.0), fill);
    }

    /// Rounded, with an edge of its own colour inside its box.
    fn outlined(&mut self, r: Rectangle, radius: f32, fill: Rgba, edge: Rgba, thick: f32) {
        let t = (thick * self.u).max(1.0);
        paint::rounded(self.d, r, radius * self.u, edge);
        paint::rounded(self.d, grown(r, -t), radius * self.u - t, fill);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_robot_has_room_that_covers_nothing() {
        for (w, h) in [(1280, 720), (1920, 1080), (1800, 1150)] {
            let layout = Layout::new(w, h);
            let free = layout.robot_room();
            let cards = [
                layout.speed,
                layout.state,
                layout.gauges,
                layout.estop,
                layout.next,
                layout.going,
            ];
            let vp = layout.viewport();
            let car = (vp.y + vp.height / 2.0) as f32;
            let credit = h as f32 - 37.0 * layout.u;
            for r in [free.lane.expect("a lane"), free.corner.expect("a corner")] {
                assert!(
                    cards.iter().all(|c| !c.check_collision_recs(r)),
                    "{w} x {h}"
                );
                assert!(r.y > car + 40.0 * layout.u, "below the car");
                assert!(r.y + r.height <= credit, "above the map's credit");
            }
        }
    }
}
