//! A map folder on disk, as map-drive writes it: loaded, edited, saved to a new folder,
//! and the new folder loaded again.

use std::fs;
use std::path::{Path, PathBuf};

use map_edit::{
    check_by, next_free, Align, Cell, CellFill, Edit, EditLog, Editor, HeightBand, LabelClass,
    LabelsFile, MapFolder, Point, Point3, Region, RoadEdit, SaveError, SignKind,
};

/// A fresh folder under the system's temporary folder.
fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("map-edit-test-{}-{name}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a scratch folder");
    dir
}

/// A small map-drive folder: a wall along y = 10 from x = 0 to 40, a "parked car" box at
/// x 20-22, y 2-6, a 2D map of 0.25 m cells over (-4, -4)..(44, 16), and a path.
fn write_source(dir: &Path) {
    let mut points = Vec::new();
    for i in 0..400 {
        let x = f64::from(i) * 0.1;
        for z in [0.5, 1.0, 1.4] {
            points.push(Point3::new(x, 10.0, z));
        }
    }
    for i in 0..20 {
        for j in 0..40 {
            points.push(Point3::new(
                20.0 + f64::from(i) * 0.1,
                2.0 + f64::from(j) * 0.1,
                1.0,
            ));
        }
    }
    let file = fs::File::create(dir.join("ndt.pcd")).expect("pcd");
    ndt_core::pcd::write(std::io::BufWriter::new(file), &points).expect("written");
    fs::write(
        dir.join("ndt.yaml"),
        "frame: map\nplaced:\n  method: gps\n  slam_to_map:\n    x_m: 0.5\n    y_m: 0.0\n    \
         yaw_deg: 0.0\n  datum:\n  - 45.386\n  - -75.696\npoints: 2000\nvoxel_m: 0.1\n",
    )
    .expect("ndt.yaml");
    let (width, height) = (192usize, 80usize);
    let mut pixels = vec![254u8; width * height];
    // Occupied: the wall's row (y = 10 is row 56 from the bottom), and the car's cells.
    let mut set = |col: usize, row: usize| pixels[(height - 1 - row) * width + col] = 0;
    (16..176).for_each(|col| set(col, 56));
    for col in 96..104 {
        for row in 24..40 {
            set(col, row);
        }
    }
    let mut pgm = format!("P5\n{width} {height}\n255\n").into_bytes();
    pgm.extend(pixels);
    fs::write(dir.join("map2d.pgm"), pgm).expect("pgm");
    fs::write(
        dir.join("map2d.yaml"),
        "# a test map\nimage: map2d.pgm\nmode: trinary\nresolution: 0.25\norigin: [-4.0, -4.0, 0.0]\n\
         negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
    )
    .expect("map2d.yaml");
    fs::write(
        dir.join("poses.tum"),
        "0.0 0.0 0.0 0.0 0 0 0 1\n1.0 5.0 0.0 0.0 0 0 0 1\n",
    )
    .expect("poses");
    fs::write(dir.join("closures.yaml"), "closures: []\n").expect("closures");
}

fn the_car() -> Region {
    Region::from_corners(Point::new(19.5, 1.5), Point::new(22.5, 6.5))
}

#[test]
fn delete_a_car_save_and_load_again() {
    let root = scratch("car");
    let source = root.join("map");
    fs::create_dir_all(&source).expect("source");
    write_source(&source);
    let before = fs::read(source.join("ndt.pcd")).expect("read");

    let map = MapFolder::load(&source).expect("loads");
    assert_eq!(map.points.len(), 2000);
    assert_eq!(map.path.len(), 2);
    assert_eq!(map.datum(), Some([45.386, -75.696]));
    assert_eq!(map.placed_by().as_deref(), Some("gps"));
    let mut ed = Editor::new(map);
    let gone = ed
        .apply(Edit::Delete {
            region: the_car(),
            band: Some(HeightBand::new(0.0, 2.0)),
            cells: CellFill::Unknown,
        })
        .expect("deleted");
    assert_eq!(gone.points_removed, 800);
    ed.apply(Edit::Label {
        class: LabelClass::Building,
        region: Region::from_corners(Point::new(0.0, 9.5), Point::new(40.0, 10.5)),
        band: None,
    })
    .expect("labelled");

    let out = next_free(&source);
    assert_eq!(out, root.join("map-edit-1"));
    let saved = ed.save(&out).expect("saved");
    assert_eq!(saved.points, 1200);
    assert_eq!(saved.points_removed, 800);
    assert_eq!(saved.chunks[0], 1, "one fine chunk: the map is 48 m wide");
    assert!(out.join("chunks/chunks.yaml").exists());
    assert!(out.join("chunks/ndt/0_0.pcd").exists());
    assert!(out.join("closures.yaml").exists());
    assert!(!root.join("map-edit-1.partial").exists());
    // The source is untouched.
    assert_eq!(fs::read(source.join("ndt.pcd")).expect("read"), before);
    assert!(!source.join("edits.yaml").exists());

    // The new folder loads, without the car, with its cells unknown and the label.
    let again = MapFolder::load(&out).expect("loads again");
    assert_eq!(again.points.len(), 1200);
    assert!(again
        .points
        .iter()
        .all(|p| !(19.9..22.1).contains(&p.x) || (p.y - 10.0).abs() < 1e-6));
    let car_cell = again
        .grid
        .index_at(Point::new(21.0, 4.0))
        .expect("on the map");
    assert_eq!(again.grid.cells[car_cell], Cell::Unknown);
    let wall_cell = again
        .grid
        .index_at(Point::new(10.0, 10.1))
        .expect("on the map");
    assert_eq!(again.grid.cells[wall_cell], Cell::Occupied);
    assert_eq!(again.labels.len(), 1);
    assert_eq!(again.labels[0].class, LabelClass::Building);
    assert_eq!(again.datum(), Some([45.386, -75.696]));

    // The log lists both edits and what they did.
    let log: EditLog =
        serde_saphyr::from_str(&fs::read_to_string(out.join("edits.yaml")).expect("log"))
            .expect("reads");
    assert_eq!(log.edits.len(), 2);
    assert_eq!(log.edits[0].effect.points_removed, 800);
    assert_eq!((log.points_before, log.points_after), (2000, 1200));
    let ndt_yaml = fs::read_to_string(out.join("ndt.yaml")).expect("ndt.yaml");
    assert!(ndt_yaml.contains("edited:") && ndt_yaml.contains("points: 1200"));

    // Nothing is written over: not the new folder, not the source.
    assert!(matches!(ed.save(&out), Err(SaveError::Exists(_))));
    assert!(matches!(ed.save(&source), Err(SaveError::IsSource(_))));
    assert_eq!(next_free(&source), root.join("map-edit-2"));
    let _ = fs::remove_dir_all(&root);
}

#[test]
fn an_aligned_save_moves_everything_together() {
    let root = scratch("align");
    let source = root.join("map");
    fs::create_dir_all(&source).expect("source");
    write_source(&source);
    let mut ed = Editor::new(MapFolder::load(&source).expect("loads"));
    let align = Align::new(3.3, -1.2, 2f64.to_radians());
    ed.apply(Edit::Align { to: align }).expect("aligned");
    ed.apply(Edit::Label {
        class: LabelClass::ParkedCar,
        region: the_car(),
        band: None,
    })
    .expect("labelled");
    let out = root.join("aligned");
    ed.save(&out).expect("saved");
    let again = MapFolder::load(&out).expect("loads");

    // The 2D map's origin is on whole metres, for NDT's 1 m cubes in the chunks.
    assert_eq!(again.grid.origin.x.fract(), 0.0);
    assert_eq!(again.grid.origin.y.fract(), 0.0);
    // A wall point and its cell moved the same way.
    let wall = align.apply(Point::new(10.0, 10.0));
    assert!(again
        .points
        .iter()
        .any(|p| (p.x - wall.x).abs() < 1e-3 && (p.y - wall.y).abs() < 1e-3));
    // New cells take the old cell under their middle: the wall is within a cell.
    let near_wall = (-1..=1)
        .flat_map(|dx| (-1..=1).map(move |dy| (f64::from(dx) * 0.25, f64::from(dy) * 0.25)))
        .filter_map(|(dx, dy)| again.grid.index_at(Point::new(wall.x + dx, wall.y + dy)))
        .any(|i| again.grid.cells[i] == Cell::Occupied);
    assert!(near_wall);
    // The path and the label too.
    let start = align.apply(Point::new(5.0, 0.0));
    assert!((again.path[1].xyz[0] - start.x).abs() < 1e-3);
    assert!((again.path[1].yaw() - align.yaw_rad).abs() < 1e-6);
    let labels: LabelsFile =
        serde_saphyr::from_str(&fs::read_to_string(out.join("labels.yaml")).expect("labels"))
            .expect("reads");
    let c = align.apply(the_car().centre());
    assert!((labels.labels[0].region.centre_m[0] - c.x).abs() < 1e-9);
    // The YAML says how it moved; slam_to_map follows (0.5 m east, then the move).
    let ndt: serde_json::Value =
        serde_saphyr::from_str(&fs::read_to_string(out.join("ndt.yaml")).expect("yaml"))
            .expect("reads");
    let by_hand = &ndt["placed"]["aligned_by_hand"];
    assert_eq!(by_hand["x_m"].as_f64(), Some(3.3));
    assert_eq!(by_hand["yaw_deg"].as_f64(), Some(2.0));
    let s2m = align.apply(Point::new(0.5, 0.0));
    let got = ndt["placed"]["slam_to_map"]["x_m"].as_f64().expect("x");
    assert!((got - s2m.x).abs() < 1e-3);
    let _ = fs::remove_dir_all(&root);
}

/// One lanelet along y = 0..3.5, x = 0..40, in the map frame.
const LANE_MAP: &str = r#"<osm version="0.6">
  <node id="1" lat="0" lon="0"><tag k="local_x" v="0"/><tag k="local_y" v="0"/></node>
  <node id="2" lat="0" lon="0"><tag k="local_x" v="40"/><tag k="local_y" v="0"/></node>
  <node id="3" lat="0" lon="0"><tag k="local_x" v="0"/><tag k="local_y" v="3.5"/></node>
  <node id="4" lat="0" lon="0"><tag k="local_x" v="40"/><tag k="local_y" v="3.5"/></node>
  <way id="10"><nd ref="3"/><nd ref="4"/><tag k="type" v="line_thin"/><tag k="subtype" v="dashed"/></way>
  <way id="11"><nd ref="1"/><nd ref="2"/><tag k="type" v="line_thin"/><tag k="subtype" v="solid"/></way>
  <relation id="100"><member type="way" role="left" ref="10"/><member type="way" role="right" ref="11"/>
    <tag k="type" v="lanelet"/></relation>
</osm>
"#;

#[test]
fn a_save_writes_the_labels_and_lanes_into_the_tiles() {
    let root = scratch("tiles");
    let source = root.join("map");
    fs::create_dir_all(&source).expect("source");
    write_source(&source);
    fs::write(source.join("lanes.osm"), LANE_MAP).expect("lane map");
    let mut ed = Editor::new(MapFolder::load(&source).expect("loads"));
    ed.apply(Edit::Label {
        class: LabelClass::ParkedCar,
        region: the_car(),
        band: Some(HeightBand::new(0.0, 2.0)),
    })
    .expect("labelled");
    let out = root.join("map-edit-1");
    let saved = ed.save(&out).expect("saved");
    assert_eq!(
        saved.layers,
        [1, 1],
        "one chunk of objects, one of the lane layer"
    );
    assert!(out.join("lanes.osm").exists());

    let tiles = map_tiles::Tiles::open(&out.join("chunks")).expect("opens");
    assert_eq!(tiles.manifest().version, 3);
    assert!(tiles.manifest().has(map_tiles::Layer::Lanemap));
    assert!(
        !out.join("chunks/lanes").exists(),
        "no Lanelet2 layer since 18 Dec"
    );
    assert_eq!(tiles.manifest().datum, Some([45.386, -75.696]));
    let loaded = tiles
        .load(&map_tiles::all_at(
            tiles.all_keys(),
            map_chunks::Detail::Coarse,
        ))
        .expect("loads");
    let objects = loaded.objects.expect("objects");
    assert_eq!(objects.len(), 1);
    assert_eq!(objects[0].class, map_tiles::ObjectClass::ParkedCar);
    assert_eq!(objects[0].band_m, Some([0.0, 2.0]));
    let (layer, _) = lanelet_map::LaneLayer::load(&out.join("chunks")).expect("the lane layer");
    assert_eq!(layer.lanes.len(), 1, "the one lanelet, imported");
    assert!(loaded.costmap.is_some() && loaded.ndt.is_some());

    // The tiles open again as a map: the same points, the wall on the 2D map, the datum.
    let opened = MapFolder::from_tiles(&out.join("chunks"), &tiles.all_keys()).expect("opens");
    assert_eq!(opened.points.len(), 2000);
    assert_eq!(opened.grid.resolution, 0.25);
    let wall = opened
        .grid
        .index_at(Point::new(10.0, 10.1))
        .expect("on the map");
    assert_eq!(opened.grid.cells[wall], Cell::Occupied);
    assert_eq!(opened.datum(), Some([45.386, -75.696]));
    let far = std::collections::BTreeSet::from([map_chunks::ChunkKey::new(9, 9)]);
    assert!(MapFolder::from_tiles(&out.join("chunks"), &far).is_err());

    // Without a lane map: objects only, and no lane layer.
    fs::remove_file(source.join("lanes.osm")).expect("removed");
    let mut ed = Editor::new(MapFolder::load(&source).expect("loads"));
    ed.apply(Edit::Align {
        to: Align::new(0.1, 0.0, 0.0),
    })
    .expect("aligned");
    let out = root.join("map-edit-2");
    assert_eq!(ed.save(&out).expect("saved").layers, [0, 0]);
    let tiles = map_tiles::Tiles::open(&out.join("chunks")).expect("opens");
    assert!(!tiles.manifest().has(map_tiles::Layer::Lanemap));
    let _ = fs::remove_dir_all(&root);
}

#[test]
fn a_missing_map_says_which_file() {
    let root = scratch("missing");
    let err = MapFolder::load(&root).expect_err("no files");
    assert!(err.to_string().contains("ndt.pcd"));
    let _ = fs::remove_dir_all(&root);
}

// ---- The join view and Approve (the map joiner, step 5): a join and a lane save share
// the one Approve, and the one link. Each test makes its own small campus in a temp
// folder, never the real one.

/// A tiles folder: a manifest (with `joined` records as given) and NDT chunk 0_0.
fn tiles_folder(dir: &Path, joined: &str, points: &[Point3]) {
    fs::create_dir_all(dir.join("ndt")).expect("ndt/");
    fs::write(
        dir.join("chunks.yaml"),
        format!("version: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers: {{ndt: 1}}\n{joined}"),
    )
    .expect("manifest");
    let file = fs::File::create(dir.join("ndt/0_0.pcd")).expect("pcd");
    ndt_core::pcd::write(std::io::BufWriter::new(file), points).expect("written");
}

/// A `joined:` record of lot P4 (x 10-20, y 10-20), made from `from`.
fn joined_from(from: &str, lined_up: &str) -> String {
    format!(
        "joined:\n- area: lot:P4\n  drives: [d1, d2]\n  footprint: {{ring: [[10, 10], [20, 10], \
         [20, 20], [10, 20]], widen_m: 2.0}}\n  lined_up: {lined_up}\n  moved: {{x_m: 0.0, \
         y_m: 0.0, yaw_deg: 0.0, about: [15, 15]}}\n  baked: 2026-12-21T15:02Z\n  from: {from}\n"
    )
}

/// The guess: a row of points along y = 15; the join: half of them gone, a wall added.
fn guess_points() -> Vec<Point3> {
    (0..60)
        .map(|i| Point3::new(f64::from(i), 15.0, 1.0))
        .collect()
}

fn joined_points() -> Vec<Point3> {
    let mut points: Vec<Point3> = guess_points()
        .into_iter()
        .filter(|p| !(12.0..18.0).contains(&p.x))
        .collect();
    points.extend((0..20).map(|i| Point3::new(14.0, 10.0 + 0.5 * f64::from(i), 1.5)));
    points
}

#[test]
fn approve_writes_the_approval_and_moves_the_link() {
    let root = scratch("approve");
    tiles_folder(&root.join("chunks"), "", &guess_points());
    // A join baked from the real chunks/ (before the first move).
    tiles_folder(
        &root.join("chunks-1"),
        &joined_from("chunks", "gps"),
        &joined_points(),
    );
    let mut view = map_edit::JoinView::load(&root.join("chunks-1")).expect("the view");
    assert!(matches!(view.made, map_edit::Made::Join(_)));
    assert_eq!(view.from.as_deref(), Some("chunks-0"));
    assert_eq!(view.linked.as_deref(), Some("chunks-0"), "chunks-0 to be");
    assert!(view.current() && view.blocked().is_none());
    // What changed, drawn: 6 guessed points gone (red), the wall's 20 added (blue).
    assert_eq!(view.removed.len(), 6);
    assert_eq!(view.added.len(), 20);
    assert_eq!(view.outline().len(), 4);
    assert!(view.warning().is_some_and(|w| w.contains("GPS alone")));
    assert!(view.approve("  ").is_err(), "a named person (DQ7)");
    view.approve("Ben").expect("approved");
    let text = fs::read_to_string(root.join("chunks-1/approval.yaml")).expect("written");
    assert!(
        text.contains("approved_by: Ben") && text.contains("at: "),
        "{text}"
    );
    assert_eq!(
        fs::read_link(root.join("chunks")).expect("the link"),
        PathBuf::from("chunks-1")
    );
    assert!(
        root.join("chunks-0/ndt/0_0.pcd").is_file(),
        "the first move"
    );
    assert!(view
        .blocked()
        .is_some_and(|b| b.contains("approved by Ben")));
    // Opened again through the link: the same folder, approved.
    let again = map_edit::JoinView::load(&root.join("chunks")).expect("the view");
    assert!(again.folder.ends_with("chunks-1") && again.approval.is_some());
    let _ = fs::remove_dir_all(root);
}

#[test]
fn approve_refuses_a_stale_from() {
    let root = scratch("stale");
    tiles_folder(&root.join("chunks"), "", &guess_points());
    // Two joins from the same folder; the first approved, the second is stale.
    tiles_folder(
        &root.join("chunks-1"),
        &joined_from("chunks", "joined_areas"),
        &joined_points(),
    );
    tiles_folder(
        &root.join("chunks-2"),
        &joined_from("chunks", "joined_areas"),
        &joined_points(),
    );
    map_edit::JoinView::load(&root.join("chunks-1"))
        .expect("the view")
        .approve("Ben")
        .expect("approved");
    let mut second = map_edit::JoinView::load(&root.join("chunks-2")).expect("the view");
    assert!(!second.current());
    assert!(second
        .blocked()
        .is_some_and(|b| b.contains("re-join") && b.contains("chunks-1")));
    let err = second.approve("Ben").expect_err("stale");
    assert!(err.contains("re-join"), "{err}");
    assert!(!root.join("chunks-2/approval.yaml").exists());
    assert_eq!(
        fs::read_link(root.join("chunks")).expect("the link"),
        PathBuf::from("chunks-1"),
        "the link stays"
    );
    let _ = fs::remove_dir_all(root);
}

#[test]
fn a_lane_save_shares_the_approve_and_the_link() {
    let root = scratch("lane-approve");
    tiles_folder(&root.join("chunks"), "", &guess_points());
    tiles_folder(
        &root.join("chunks-1"),
        &joined_from("chunks", "gps"),
        &joined_points(),
    );
    map_edit::JoinView::load(&root.join("chunks-1"))
        .expect("the view")
        .approve("Ben")
        .expect("approved");
    // A lane save made from what the link names (chunks-1): it carries chunks-1's
    // joined: record, but its own edits.yaml says what it was made from; no approval copied.
    tiles_folder(
        &root.join("chunks-2"),
        &joined_from("chunks", "gps"),
        &joined_points(),
    );
    fs::write(
        root.join("chunks-2/edits.yaml"),
        "from: chunks-1\nedits: [moved line 2]\n",
    )
    .expect("w");
    let mut view = map_edit::JoinView::load(&root.join("chunks-2")).expect("the view");
    assert_eq!(view.made, map_edit::Made::LaneSave(1));
    assert!(view.added.is_empty() && view.removed.is_empty() && view.outline().is_empty());
    view.approve("Arsh").expect("approved");
    assert_eq!(
        fs::read_link(root.join("chunks")).expect("the link"),
        PathBuf::from("chunks-2")
    );
    let _ = fs::remove_dir_all(root);
}

/// A road drawn on a map with none: saved, opened again by the editor, by the lane layer's own
/// reader and by the tiles' (what the car reads), and checked by somebody else.
#[test]
fn a_road_drawn_saved_and_read_by_everybody() {
    let root = scratch("road");
    let source = root.join("map");
    fs::create_dir_all(&source).expect("source");
    write_source(&source);
    let mut ed = Editor::new(MapFolder::load(&source).expect("loads"));
    ed.set_edited_by("Ada");
    for change in [
        RoadEdit::AddLane {
            points: vec![[0.0, 0.0], [18.0, 0.0]],
            width_m: 3.0,
            two_way: true,
        },
        RoadEdit::AddStop { at: [17.0, -1.5] },
        RoadEdit::AddSign {
            kind: SignKind::Stop,
            at: [18.0, -4.0],
        },
        RoadEdit::AddCrossing { region: the_car() },
    ] {
        ed.apply(Edit::Road { change }).expect("drawn");
    }
    // Back and forth: the same road.
    let was = ed.roads().clone();
    (0..3).for_each(|_| assert!(ed.undo().is_some()));
    assert!(ed.roads().layer.stops.is_empty() && ed.can_redo());
    (0..3).for_each(|_| assert!(ed.redo().is_some()));
    assert!(!ed.can_redo());
    assert_eq!(ed.roads(), &was);

    let out = next_free(&source);
    let saved = ed.save(&out).expect("saved");
    assert!(saved.layers[1] >= 1);
    assert!(
        !source.join("marks.yaml").exists(),
        "the source is only read"
    );
    let again = MapFolder::load(&out).expect("opens again");
    assert_eq!(again.roads, was);
    let (layer, report) =
        lanelet_map::LaneLayer::load_checked(&out.join("chunks"), &lanelet_map::Checks::default())
            .expect("the planner's reader takes it");
    assert_eq!((layer.lanes.len(), layer.stops.len()), (2, 1));
    assert!(report.ok());
    let tiles = map_tiles::Tiles::open(&out.join("chunks")).expect("tiles");
    assert_eq!(tiles.keys(map_tiles::Layer::Stops).len(), 1);

    // Edited again without touching the road: it stays.
    let mut second = Editor::new(again);
    second
        .apply(Edit::Label {
            class: LabelClass::Tree,
            region: the_car(),
            band: None,
        })
        .expect("labelled");
    let third = next_free(&out);
    second.save(&third).expect("saved");
    assert_eq!(MapFolder::load(&third).expect("opens").roads, was);

    // The second pair of eyes.
    assert!(check_by(&source, "Bo", 0).is_err(), "not a saved edit");
    assert!(
        check_by(&out, " ada ", 0).is_err(),
        "not by the same person"
    );
    assert!(
        check_by(&third, "Bo", 0).is_err(),
        "nobody said who edited it"
    );
    assert_eq!(check_by(&out, "Bo", 0).expect("checked").approved_by, "Bo");
    assert!(check_by(&out, "Cy", 0).is_err(), "once");
    let _ = fs::remove_dir_all(&root);
}
