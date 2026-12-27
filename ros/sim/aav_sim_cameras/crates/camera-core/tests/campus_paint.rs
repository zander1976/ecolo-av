//! The lane layer's paint against `lanes.yaml`'s on the campus (the lane layer plan,
//! step 11): for each road `lanes.yaml` paints, every line of it (centre, lane lines, edge
//! lines) sampled every 0.5 m, and the nearest line of the same colour in the layer's paint.
//! Skipped without the campus (`pixi run campus`, not in git: CI has none).
//!
//! `cargo test -p camera-core --test campus_paint -- --nocapture` prints the table.

use std::collections::{BTreeMap, HashMap};
use std::path::PathBuf;

use camera_core::paint::{offset_line, Centre, PaintColour, Road, EDGE_INSET};
use lanelet_map::{LaneLayer, LineColour, PaintedLine};
use serde::Deserialize;

/// m: a lanes.yaml line's point this near a layer line of its colour is painted there.
const TOLERANCE: f64 = 0.3;
/// m: a point this near a road's end (OpenStreetMap's junctions and joins) is at a
/// junction, where the layer's lanes stop short by design.
const JUNCTION: f64 = 12.0;
/// m between samples.
const STEP: f64 = 0.5;
/// m: the index's cell.
const CELL: f64 = 4.0;
/// The kinds of the streets round the campus (Bronson Avenue, Riverside Drive, Prince of
/// Wales Drive, their ramps), which the campus's Lanelet2 map leaves out.
const PUBLIC: [&str; 2] = ["primary", "trunk"];

#[derive(Deserialize)]
struct LanesYaml {
    roads: Vec<Road>,
}

#[derive(Deserialize)]
struct Named {
    #[serde(default)]
    name: String,
    #[serde(default)]
    kind: String,
}

#[derive(Deserialize)]
struct Names {
    roads: Vec<Named>,
}

fn campus() -> Option<PathBuf> {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../../../maps/campus");
    (dir.join("lanes.yaml").is_file() && dir.join("chunks/lanemap").is_dir()).then_some(dir)
}

fn densify(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let n = ((dist(a, b) / STEP).ceil() as usize).max(1);
        out.extend((0..n).map(|k| {
            let t = k as f64 / n as f64;
            [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
        }));
    }
    out.extend(points.last());
    out
}

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (b[0] - a[0]).hypot(b[1] - a[1])
}

/// A road's painted lines as `camera_core::paint` places them: (points, colour, dashed).
fn road_lines(road: &Road) -> Vec<(Vec<[f64; 2]>, PaintColour, bool)> {
    let half = road.width / 2.0;
    let mut out = Vec::new();
    match road.centre_line() {
        Centre::Dashed => out.push((road.points.clone(), PaintColour::Yellow, true)),
        Centre::Solid => out.push((road.points.clone(), PaintColour::Yellow, false)),
        Centre::Double => {
            for d in [0.135, -0.135] {
                out.push((offset_line(&road.points, d), PaintColour::Yellow, false));
            }
        }
        Centre::None => {}
    }
    let lanes = road.lane_count();
    let lane = road.width / f64::from(lanes);
    let offsets: Vec<f64> = if road.oneway {
        (1..lanes).map(|k| -half + f64::from(k) * lane).collect()
    } else {
        (1..lanes / 2)
            .flat_map(|k| [f64::from(k) * lane, -f64::from(k) * lane])
            .collect()
    };
    for d in offsets {
        out.push((offset_line(&road.points, d), PaintColour::White, true));
    }
    for side in [1.0, -1.0] {
        out.push((
            offset_line(&road.points, side * (half - EDGE_INSET)),
            PaintColour::White,
            false,
        ));
    }
    out
}

/// One segment of a line: the line, its two ends.
type Piece<'a> = (&'a PaintedLine, [f64; 2], [f64; 2]);

/// The layer's lines' segments by cell.
struct Index<'a> {
    cells: HashMap<(i32, i32), Vec<Piece<'a>>>,
}

impl<'a> Index<'a> {
    fn new(lines: &'a [PaintedLine]) -> Self {
        let mut cells: HashMap<_, Vec<_>> = HashMap::new();
        for line in lines {
            for w in line.points.windows(2) {
                let lo = cell([w[0][0].min(w[1][0]) - 1.0, w[0][1].min(w[1][1]) - 1.0]);
                let hi = cell([w[0][0].max(w[1][0]) + 1.0, w[0][1].max(w[1][1]) + 1.0]);
                for cx in lo.0..=hi.0 {
                    for cy in lo.1..=hi.1 {
                        cells.entry((cx, cy)).or_default().push((line, w[0], w[1]));
                    }
                }
            }
        }
        Self { cells }
    }

    /// The nearest line of a colour (any, if none) within a cell's reach: (m, its line).
    fn nearest(&self, p: [f64; 2], colour: Option<LineColour>) -> Option<(f64, &'a PaintedLine)> {
        let c = cell(p);
        (c.0 - 1..=c.0 + 1)
            .flat_map(|cx| (c.1 - 1..=c.1 + 1).map(move |cy| (cx, cy)))
            .filter_map(|k| self.cells.get(&k))
            .flatten()
            .filter(|(line, _, _)| colour.is_none_or(|c| line.colour == c))
            .map(|&(line, a, b)| (lanelet_map::paint::to_segment(p, a, b), line))
            .min_by(|a, b| a.0.total_cmp(&b.0))
    }
}

fn cell(p: [f64; 2]) -> (i32, i32) {
    ((p[0] / CELL).floor() as i32, (p[1] / CELL).floor() as i32)
}

#[derive(Default)]
struct Tally {
    samples: usize,
    away: usize,
    covered: usize,
    covered_away: usize,
    other_colour: usize,
    pattern_differs: usize,
    distances: Vec<f64>,
}

impl Tally {
    fn line(&self, name: &str) -> String {
        let mut d = self.distances.clone();
        d.sort_by(f64::total_cmp);
        let q = |f: f64| {
            d.get(((d.len() as f64 - 1.0) * f).round() as usize)
                .copied()
                .unwrap_or(f64::NAN)
        };
        let pct = |a: usize, b: usize| 100.0 * a as f64 / b.max(1) as f64;
        format!(
            "| {name} | {} | {:.0} % | {:.0} % | {:.3} | {:.3} | {:.3} | {:.0} % | {:.0} % |",
            self.samples,
            pct(self.covered, self.samples),
            pct(self.covered_away, self.away),
            q(0.5),
            q(0.95),
            d.last().copied().unwrap_or(f64::NAN),
            pct(self.other_colour, self.samples),
            pct(self.pattern_differs, self.covered),
        )
    }

    fn add(&mut self, o: &Self) {
        self.samples += o.samples;
        self.away += o.away;
        self.covered += o.covered;
        self.covered_away += o.covered_away;
        self.other_colour += o.other_colour;
        self.pattern_differs += o.pattern_differs;
        self.distances.extend(&o.distances);
    }
}

#[test]
fn the_layers_paint_lies_on_lanes_yamls_on_the_campus() {
    let Some(dir) = campus() else {
        eprintln!("campus_paint: no maps/campus (pixi run campus): skipped");
        return;
    };
    let text = std::fs::read_to_string(dir.join("lanes.yaml")).expect("lanes.yaml");
    let yaml: LanesYaml = serde_saphyr::from_str(&text).expect("lanes.yaml reads");
    let names: Names = serde_saphyr::from_str(&text).expect("its names");
    let (layer, _) = LaneLayer::load(&dir.join("chunks")).expect("the lane layer");
    let paint = layer.road_paint();
    let index = Index::new(&paint.lines);
    let ends: Vec<[f64; 2]> = yaml
        .roads
        .iter()
        .flat_map(|r| [r.points[0], r.points[r.points.len() - 1]])
        .collect();
    // By street, and whether it is a public road's (PUBLIC): an unnamed ramp is one.
    let mut by_name: BTreeMap<(bool, String), Tally> = BTreeMap::new();
    for (road, named) in yaml.roads.iter().zip(&names.roads) {
        if !road.markings {
            continue;
        }
        let name = if named.name.is_empty() {
            format!("(no name, {})", named.kind)
        } else {
            named.name.clone()
        };
        let public = PUBLIC.contains(&named.kind.as_str());
        let t = by_name.entry((public, name)).or_default();
        for (points, colour, dashed) in road_lines(road) {
            let want = match colour {
                PaintColour::White => LineColour::White,
                PaintColour::Yellow => LineColour::Yellow,
            };
            for p in densify(&points) {
                t.samples += 1;
                let away = ends.iter().all(|e| dist(*e, p) > JUNCTION);
                t.away += usize::from(away);
                match index.nearest(p, Some(want)) {
                    Some((d, line)) if d <= TOLERANCE => {
                        t.covered += 1;
                        t.covered_away += usize::from(away);
                        t.distances.push(d);
                        t.pattern_differs += usize::from(line.dashed != dashed);
                    }
                    _ => {
                        t.other_colour += usize::from(
                            index.nearest(p, None).is_some_and(|(d, _)| d <= TOLERANCE),
                        );
                    }
                }
            }
        }
    }
    println!("\nThe lane layer's paint against lanes.yaml's, the campus ({TOLERANCE} m; junctions: {JUNCTION} m of a road's end)\n");
    println!("| Road | samples | covered | covered away from junctions | median m | p95 m | max m | other colour there | solid/dashed differs |");
    println!("|---|---|---|---|---|---|---|---|---|");
    let (mut campus, mut public) = (Tally::default(), Tally::default());
    for ((is_public, name), t) in &by_name {
        println!("{}", t.line(name));
        if *is_public {
            public.add(t);
        } else {
            campus.add(t);
        }
    }
    println!("{}", campus.line("**the campus's own roads**"));
    println!("{}", public.line("**the public roads (not in the layer)**"));
    // The other way: the layer's painted lines that no lanes.yaml line lies near (any
    // colour): paint the pictures gain.
    let ours: Vec<PaintedLine> = yaml
        .roads
        .iter()
        .filter(|r| r.markings)
        .flat_map(road_lines)
        .map(|(points, colour, dashed)| PaintedLine {
            points,
            colour: match colour {
                PaintColour::White => LineColour::White,
                PaintColour::Yellow => LineColour::Yellow,
            },
            dashed,
            line: 0,
        })
        .collect();
    let back = Index::new(&ours);
    let (mut all, mut matched) = (0usize, 0usize);
    for line in &paint.lines {
        for p in densify(&line.points) {
            all += 1;
            matched += usize::from(back.nearest(p, None).is_some_and(|(d, _)| d <= TOLERANCE));
        }
    }
    println!(
        "\nThe layer's paint: {} lines, {} stop lines; {all} samples, {:.0} % on a lanes.yaml line\n",
        paint.lines.len(),
        paint.stops.len(),
        100.0 * matched as f64 / all.max(1) as f64
    );
    // Where both paint, they agree: the campus's own roads' lines lie within the
    // tolerance, and most of each away from the junctions is painted.
    let mut d = campus.distances.clone();
    d.sort_by(f64::total_cmp);
    let p95 = d[((d.len() as f64 - 1.0) * 0.95).round() as usize];
    assert!(p95 < 0.1, "the campus's roads: p95 {p95:.3} m");
    let away = campus.covered_away as f64 / campus.away.max(1) as f64;
    assert!(
        away > 0.85,
        "the campus's roads away from junctions: {:.0} % covered",
        100.0 * away
    );
}
