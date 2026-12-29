//! The maps on this computer, and the ones open: no web here.
//!
//! A browser never sends a path. It sends a map's id out of [`Desk::list`], and that list is
//! made by looking in two places only: `bags/<drive>/<map>` and `maps/<area>`. A save always
//! goes to a **new** folder beside the map ([`map_edit::next_free`]), never one it names.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use map_edit::{
    check_by, edited_by, grid_rgba, map_tiles::link, next_free, Edit, Editor, HeightImage,
    MapFolder,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

/// m: one pixel of the points' picture.
const PIXEL: f64 = 0.1;
/// Maps held open at once: one more, and the one longest untouched and unchanged goes.
const OPEN: usize = 4;
/// The longest name taken.
const NAME: usize = 60;

/// Why a request was refused: the status, and why in words.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Refused {
    /// No such map, or it isn't open.
    NotFound(String),
    /// It makes no sense now.
    Conflict(String),
    /// It couldn't be read or written.
    Failed(String),
}

type Answer<T> = Result<T, Refused>;

/// A map in the list.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Entry {
    /// Its folder under the repository, such as `bags/my-drive/map`.
    pub id: String,
    /// Who edited it, if it is a save that says.
    pub edited_by: Option<String>,
    /// Who checked it.
    pub checked_by: Option<String>,
}

/// What the browser asks of an open map. An edit is the editor's own ([`Edit`]).
#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Ask {
    /// Do this.
    Do(Edit),
    /// Take the last one back.
    Undo,
    /// Do it again.
    Redo,
}

/// Which picture.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Layer {
    /// The lidar's points from above, by height.
    Points,
    /// The 2D map.
    Grid,
}

struct Open {
    editor: Editor,
    /// Grows with every change: an ask made on an older one is refused.
    rev: u64,
    used: Instant,
}

/// Every map here, and the open ones.
pub struct Desk {
    repo: PathBuf,
    open: BTreeMap<String, Open>,
}

fn is_map(dir: &Path) -> bool {
    dir.join("ndt.pcd").is_file() && dir.join("map2d.yaml").is_file()
}

fn folders(dir: &Path) -> Vec<String> {
    let mut names: Vec<String> = fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter(|e| e.path().is_dir())
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|n| !n.starts_with('.') && !n.ends_with(".partial"))
        .collect();
    names.sort();
    names
}

fn now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

fn a_name(name: &str) -> Answer<&str> {
    let name = name.trim();
    if name.is_empty() || name.chars().count() > NAME || name.chars().any(char::is_control) {
        return Err(Refused::Conflict("write your name first".into()));
    }
    Ok(name)
}

impl Desk {
    /// The maps of this repository.
    #[must_use]
    pub fn new(repo: PathBuf) -> Self {
        Self {
            repo,
            open: BTreeMap::new(),
        }
    }

    /// Every map here, areas first, then the drives', the newest name first.
    #[must_use]
    pub fn list(&self) -> Vec<Entry> {
        let mut ids: Vec<String> = folders(&self.repo.join("maps"))
            .into_iter()
            .map(|n| format!("maps/{n}"))
            .collect();
        for drive in folders(&self.repo.join("bags")).into_iter().rev() {
            for map in folders(&self.repo.join("bags").join(&drive)) {
                ids.push(format!("bags/{drive}/{map}"));
            }
        }
        ids.into_iter()
            .filter(|id| is_map(&self.repo.join(id)))
            .map(|id| {
                let dir = self.repo.join(&id);
                Entry {
                    edited_by: edited_by(&dir),
                    checked_by: link::approval(&dir).ok().flatten().map(|a| a.approved_by),
                    id,
                }
            })
            .collect()
    }

    /// Open a map (or go on with it, its edits still there), and say what is on it.
    ///
    /// # Errors
    ///
    /// [`Refused`]: not in the list, or it can't be read.
    pub fn open(&mut self, id: &str) -> Answer<Value> {
        if !self.open.contains_key(id) {
            let dir = self.dir(id)?;
            let map = MapFolder::load(&dir).map_err(|e| Refused::Failed(e.to_string()))?;
            if self.open.len() >= OPEN {
                let oldest = self
                    .open
                    .iter()
                    .filter(|(_, o)| o.editor.is_unchanged())
                    .min_by_key(|(_, o)| o.used)
                    .map(|(id, _)| id.clone())
                    .ok_or_else(|| {
                        Refused::Conflict(format!(
                            "{OPEN} maps are open with edits: save one, or throw its edits away"
                        ))
                    })?;
                self.open.remove(&oldest);
            }
            let open = Open {
                editor: Editor::new(map),
                rev: 0,
                used: Instant::now(),
            };
            self.open.insert(id.to_owned(), open);
        }
        self.state(id)
    }

    /// Throw an open map's edits away.
    pub fn close(&mut self, id: &str) {
        self.open.remove(id);
    }

    /// Any edits nobody saved?
    #[must_use]
    pub fn unsaved(&self) -> bool {
        self.open.values().any(|o| !o.editor.is_unchanged())
    }

    /// Change an open map. `rev`: the one the page had, so two pages can't cross.
    ///
    /// # Errors
    ///
    /// [`Refused`]: not open, changed since, or the editor says no.
    pub fn ask(&mut self, id: &str, rev: u64, ask: Ask) -> Answer<Value> {
        let open = self.opened(id)?;
        if open.rev != rev {
            return Err(Refused::Conflict(
                "it was changed in another window: this one is up to date now, do it again".into(),
            ));
        }
        match ask {
            // Its boxes would be drawn in one place and mean another.
            Ask::Do(Edit::Align { .. }) => {
                return Err(Refused::Conflict(
                    "lining a map up is done in the window: pixi run map-edit".into(),
                ))
            }
            Ask::Do(edit) => {
                open.editor
                    .apply(edit)
                    .map_err(|e| Refused::Conflict(e.to_string()))?;
            }
            Ask::Undo => {
                open.editor
                    .undo()
                    .ok_or_else(|| Refused::Conflict("nothing to undo".into()))?;
            }
            Ask::Redo => {
                open.editor
                    .redo()
                    .ok_or_else(|| Refused::Conflict("nothing to do again".into()))?;
            }
        }
        open.rev += 1;
        self.state(id)
    }

    /// Save an open map as a new one, and give the new one's id. The old one stays as it was.
    ///
    /// # Errors
    ///
    /// [`Refused`]: not open, nothing changed, no name, or it can't be written.
    pub fn save(&mut self, id: &str, rev: u64, by: &str) -> Answer<String> {
        let by = a_name(by)?.to_owned();
        let open = self.opened(id)?;
        if open.rev != rev {
            return Err(Refused::Conflict(
                "it was changed in another window: look at it again, then save".into(),
            ));
        }
        if open.editor.is_unchanged() {
            return Err(Refused::Conflict("nothing changed yet".into()));
        }
        open.editor.set_edited_by(&by);
        let out = next_free(&open.editor.source().dir);
        let saved = open
            .editor
            .save(&out)
            .map_err(|e| Refused::Failed(e.to_string()))?;
        let new = saved
            .dir
            .strip_prefix(&self.repo)
            .map_err(|e| Refused::Failed(e.to_string()))?
            .to_string_lossy()
            .into_owned();
        self.open.remove(id);
        Ok(new)
    }

    /// Somebody else looked at a saved map: their name goes on it.
    ///
    /// # Errors
    ///
    /// [`Refused`]: not in the list, edits waiting, or [`check_by`]'s reasons.
    pub fn check(&mut self, id: &str, by: &str) -> Answer<()> {
        let by = a_name(by)?;
        let dir = self.dir(id)?;
        if self.open.get(id).is_some_and(|o| !o.editor.is_unchanged()) {
            return Err(Refused::Conflict(
                "it has edits nobody saved: save them first, then check that map".into(),
            ));
        }
        check_by(&dir, by, now())
            .map(|_| ())
            .map_err(Refused::Conflict)
    }

    /// One of an open map's pictures, as a PNG, top row first.
    ///
    /// # Errors
    ///
    /// [`Refused`]: not open, or nothing to draw.
    pub fn picture(&mut self, id: &str, layer: Layer) -> Answer<Vec<u8>> {
        let editor = &self.opened(id)?.editor;
        let (width, height, rgba) = match layer {
            Layer::Points => {
                let image = HeightImage::new(editor.kept_points(), PIXEL)
                    .ok_or_else(|| Refused::NotFound("no points".into()))?;
                (image.width, image.height, image.rgba())
            }
            Layer::Grid => {
                let grid = &editor.source().grid;
                (
                    grid.width,
                    grid.height,
                    grid_rgba(editor.cells(), grid.width),
                )
            }
        };
        png_of(width, height, &rgba).map_err(Refused::Failed)
    }

    fn dir(&self, id: &str) -> Answer<PathBuf> {
        self.list()
            .iter()
            .any(|e| e.id == id)
            .then(|| self.repo.join(id))
            .ok_or_else(|| Refused::NotFound("no such map on this computer".into()))
    }

    fn opened(&mut self, id: &str) -> Answer<&mut Open> {
        let open = self
            .open
            .get_mut(id)
            .ok_or_else(|| Refused::NotFound("that map isn't open: open it again".into()))?;
        open.used = Instant::now();
        Ok(open)
    }

    fn state(&mut self, id: &str) -> Answer<Value> {
        let dir = self.repo.join(id);
        let open = self.opened(id)?;
        let editor = &open.editor;
        let source = editor.source();
        let roads = editor.roads();
        let points = HeightImage::new(editor.kept_points(), PIXEL).map(|i| {
            json!({"at": [i.origin.x, i.origin.y], "cell": i.cell,
                   "width": i.width, "height": i.height, "z": [i.z_range.0, i.z_range.1]})
        });
        let grid = &source.grid;
        let centres = roads.layer.map();
        // One point of the path a metre or so is enough to see it.
        let path: Vec<[f64; 2]> = source
            .path
            .iter()
            .step_by((source.path.len() / 2000).max(1))
            .map(|q| [q.xyz[0], q.xyz[1]])
            .collect();
        let warnings: Vec<String> =
            lanelet_map::validate::validate(&roads.layer, &lanelet_map::Checks::default())
                .warnings()
                .filter(|w| w.rule != "way_in")
                .map(|w| w.message.clone())
                .collect();
        Ok(json!({
            "id": id, "rev": open.rev,
            "points": points,
            "grid": {"at": [grid.origin.x, grid.origin.y], "cell": grid.resolution,
                     "width": grid.width, "height": grid.height},
            "path": path,
            "removed": editor.points_removed(),
            "labels": editor.labels(),
            "lines": roads.layer.lines.iter().map(|l| json!({
                "id": l.id, "paint": l.paint.word(), "points": l.points})).collect::<Vec<_>>(),
            "lanes": roads.layer.lanes.iter().map(|l| json!({
                "id": l.id, "left": l.left, "right": l.right, "next": l.next,
                "centre": centres.lanelet(l.id).map(|c| c.centre.iter()
                    .map(|q| [q.x, q.y]).collect::<Vec<_>>()).unwrap_or_default(),
            })).collect::<Vec<_>>(),
            "stops": roads.layer.stops.iter().map(|s| json!({
                "id": s.id, "points": s.points})).collect::<Vec<_>>(),
            "signs": roads.signs, "crossings": roads.crossings,
            "edits": editor.edits().iter().map(describe).collect::<Vec<_>>(),
            "can_redo": editor.can_redo(),
            "warnings": warnings,
            "edited_by": edited_by(&dir),
            "checked_by": link::approval(&dir).ok().flatten().map(|a| a.approved_by),
        }))
    }
}

fn describe(edit: &Edit) -> String {
    match edit {
        Edit::Align { .. } => "lined up".into(),
        Edit::Delete { region, .. } => format!(
            "deleted what was in {:.1} x {:.1} m",
            region.size_m[0], region.size_m[1]
        ),
        Edit::Label { class, .. } => format!("labelled: {}", class.name()),
        Edit::Relabel { id, class } => format!("label {id} is a {}", class.name()),
        Edit::Unlabel { id } => format!("label {id} taken away"),
        Edit::Road { change } => change.describe(),
    }
}

fn png_of(width: usize, height: usize, rgba: &[u8]) -> Result<Vec<u8>, String> {
    let side = |n: usize| u32::try_from(n).map_err(|e| e.to_string());
    let mut out = Vec::new();
    let mut encoder = png::Encoder::new(&mut out, side(width)?, side(height)?);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.set_compression(png::Compression::Fast);
    let mut writer = encoder.write_header().map_err(|e| e.to_string())?;
    writer.write_image_data(rgba).map_err(|e| e.to_string())?;
    writer.finish().map_err(|e| e.to_string())?;
    Ok(out)
}
