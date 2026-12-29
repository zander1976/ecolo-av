//! A recording, copied off the car with the browser (the Garage, step 3;
//! `docs/designs/2026-12-28_the-garage.md`). No ROS; GET only.
//!
//! | Route | Gives |
//! |---|---|
//! | `GET /api/recordings` | every recording in `REPO/bags`, newest first: its size, when it is complete, and may it be copied now |
//! | `GET /api/recordings/<name>.tar` | that folder as one `.tar`, read from the disk as it goes |
//!
//! | Rule | Why |
//! |---|---|
//! | On the real car only while parked ([`crate::process::Parked`]); a copy still going when somebody drives is cut | gigabytes take the WiFi the driver's screens need |
//! | At most [`AT_ONCE`] copies | the same disk writes the recordings |
//! | A plain folder name in `bags/` only; links are never followed | nothing else on the disk can be read |
//!
//! The `.tar`'s length is sent first, so a copy cut short shows as failed in the browser,
//! never as a shorter recording.

use std::{
    fs::File,
    io::{self, Read as _, Write},
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::UNIX_EPOCH,
};

use axum::{
    body::{Body, Bytes},
    http::{header, HeaderValue, StatusCode},
    response::{IntoResponse, Response},
    routing::get,
    Router,
};
use serde::Serialize;
use tokio::sync::{mpsc, Semaphore};
use tokio_stream::wrappers::ReceiverStream;

/// May a recording be copied now (parked), or why not: judged by the feed, read here.
pub type Gate = Arc<Mutex<Result<(), String>>>;

/// Copies at once.
const AT_ONCE: usize = 2;
/// A tar's block: every header is one, every file is filled up to one.
const BLOCK: u64 = 512;
/// What is read from the disk and sent at a time.
const PIECE: usize = 256 * 1024;
/// Pieces waiting for a slow browser: 2 MB, then the disk waits.
const WAITING: usize = 8;
/// Folders in a recording's folder (`fit/allan/`): deeper is not ours.
const DEEPEST: usize = 6;

/// Before the feed has judged: no.
#[must_use]
pub fn gate() -> Gate {
    Arc::new(Mutex::new(Err("not judged yet".into())))
}

fn allowed(gate: &Gate) -> Result<(), String> {
    gate.lock().unwrap_or_else(|p| p.into_inner()).clone()
}

/// A recording's folder name: letters, digits, `-`, `_` and `.`, not starting with a dot.
fn plain(name: &str) -> Option<&str> {
    (!name.is_empty()
        && name.len() <= 96
        && !name.starts_with('.')
        && name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.')))
    .then_some(name)
}

/// One file of a recording: its name inside the `.tar`, and its size when it was listed. A
/// file still growing is sent up to that size.
#[derive(Debug, Clone, PartialEq)]
struct Piece {
    path: PathBuf,
    name: String,
    size: u64,
    modified: u64,
}

/// The files of the recording `name` in `bags`, sorted. A link is left out, not followed.
fn pieces(bags: &Path, name: &str) -> io::Result<Vec<Piece>> {
    let top = bags.join(name);
    if !std::fs::symlink_metadata(&top)?.is_dir() {
        return Err(io::Error::new(io::ErrorKind::NotFound, "not a folder"));
    }
    let mut found = Vec::new();
    let mut folders = vec![(top, name.to_owned(), 0)];
    while let Some((folder, inside, depth)) = folders.pop() {
        for entry in std::fs::read_dir(&folder)? {
            let entry = entry?;
            // `DirEntry::metadata` doesn't follow links.
            let about = entry.metadata()?;
            let Ok(file) = entry.file_name().into_string() else {
                continue;
            };
            let inside = format!("{inside}/{file}");
            if about.is_dir() && depth < DEEPEST {
                folders.push((entry.path(), inside, depth + 1));
            } else if about.is_file() {
                found.push(Piece {
                    path: entry.path(),
                    name: inside,
                    size: about.len(),
                    modified: about
                        .modified()
                        .ok()
                        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
                        .map_or(0, |d| d.as_secs()),
                });
            }
        }
    }
    found.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(found)
}

/// A piece's header. `Err` when its name is too long for one block.
fn header_of(piece: &Piece) -> io::Result<tar::Header> {
    let mut header = tar::Header::new_gnu();
    header.set_path(&piece.name)?;
    header.set_size(piece.size);
    header.set_mode(0o644);
    header.set_mtime(piece.modified);
    header.set_cksum();
    Ok(header)
}

/// The whole `.tar`'s length: a header a file, each filled up to a block, two empty blocks.
fn length(pieces: &[Piece]) -> u64 {
    pieces
        .iter()
        .map(|p| BLOCK + p.size.div_ceil(BLOCK) * BLOCK)
        .sum::<u64>()
        + 2 * BLOCK
}

/// Write the `.tar`.
fn write_tar(pieces: &[Piece], out: impl Write) -> io::Result<()> {
    let mut tar = tar::Builder::new(out);
    for piece in pieces {
        let file = File::open(&piece.path)?.take(piece.size);
        let mut file = Exactly {
            file,
            left: piece.size,
        };
        tar.append(&header_of(piece)?, &mut file)?;
    }
    tar.finish()
}

/// A file read to exactly the size its header says: one cut shorter meanwhile is an error,
/// or everything after it in the `.tar` would be read wrong.
struct Exactly<R> {
    file: R,
    left: u64,
}

impl<R: io::Read> io::Read for Exactly<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let n = self.file.read(buf)?;
        if n == 0 && self.left > 0 && !buf.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "a file got shorter while it was copied",
            ));
        }
        self.left -= n as u64;
        Ok(n)
    }
}

/// Bytes written here go to the browser, a [`PIECE`] at a time; refused once the car
/// drives, or the browser has gone.
struct Outlet {
    to: mpsc::Sender<io::Result<Bytes>>,
    gate: Gate,
    held: Vec<u8>,
}

impl Outlet {
    fn send(&mut self) -> io::Result<()> {
        if self.held.is_empty() {
            return Ok(());
        }
        allowed(&self.gate).map_err(io::Error::other)?;
        let piece = std::mem::replace(&mut self.held, Vec::with_capacity(PIECE));
        self.to
            .blocking_send(Ok(piece.into()))
            .map_err(|_| io::Error::new(io::ErrorKind::BrokenPipe, "the browser has gone"))
    }
}

impl Write for Outlet {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let n = buf.len().min(PIECE - self.held.len());
        self.held.extend_from_slice(&buf[..n]);
        if self.held.len() == PIECE {
            self.send()?;
        }
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.send()
    }
}

/// One recording, as the page lists it.
#[derive(Debug, Serialize, PartialEq)]
struct Listed {
    name: String,
    bytes: u64,
    files: usize,
    /// ros2 bag writes `metadata.yaml` as it closes: without one it is still recording, or
    /// was cut off.
    complete: bool,
}

/// What `GET /api/recordings` says.
#[derive(Debug, Serialize)]
struct List {
    recordings: Vec<Listed>,
    /// Why nothing may be copied now, or null.
    not_now: Option<String>,
}

/// Every recording in `bags`, newest first (their names start with the date).
fn listed(bags: &Path) -> Vec<Listed> {
    let Ok(entries) = std::fs::read_dir(bags) else {
        return Vec::new();
    };
    let mut all: Vec<Listed> = entries
        .filter_map(Result::ok)
        .filter_map(|e| {
            let name = e.file_name().into_string().ok()?;
            let files = pieces(bags, plain(&name)?).ok()?;
            Some(Listed {
                bytes: files.iter().map(|p| p.size).sum(),
                complete: files
                    .iter()
                    .any(|p| p.name == format!("{name}/metadata.yaml")),
                files: files.len(),
                name,
            })
        })
        .filter(|r| r.files > 0)
        .collect();
    all.sort_by(|a, b| b.name.cmp(&a.name));
    all
}

fn no(code: StatusCode, why: impl Into<String>) -> Response {
    (code, [(header::CACHE_CONTROL, "no-store")], why.into()).into_response()
}

/// `GET /api/recordings/<name>.tar`.
async fn copy(bags: PathBuf, file: String, gate: Gate, room: Arc<Semaphore>) -> Response {
    let Some(name) = file.strip_suffix(".tar").and_then(plain).map(str::to_owned) else {
        return no(StatusCode::BAD_REQUEST, "a recording's name, then .tar");
    };
    if let Err(why) = allowed(&gate) {
        return no(
            StatusCode::CONFLICT,
            format!("not now: {why} (recordings are copied only while the car is parked)"),
        );
    }
    let Ok(mine) = room.try_acquire_owned() else {
        return no(
            StatusCode::TOO_MANY_REQUESTS,
            format!("{AT_ONCE} copies are running: wait for one to end"),
        );
    };
    let folder = name.clone();
    let found = tokio::task::spawn_blocking(move || {
        let files = pieces(&bags, &folder)?;
        // A name too long is found before anything is sent.
        files.iter().try_for_each(|p| header_of(p).map(drop))?;
        Ok::<_, io::Error>(files)
    })
    .await;
    let files = match found {
        Ok(Ok(files)) if !files.is_empty() => files,
        Ok(Err(e)) if e.kind() != io::ErrorKind::NotFound => {
            return no(StatusCode::INTERNAL_SERVER_ERROR, e.to_string());
        }
        _ => return no(StatusCode::NOT_FOUND, "no such recording"),
    };
    let bytes = length(&files);
    let (to, from) = mpsc::channel(WAITING);
    tokio::task::spawn_blocking(move || {
        let _mine = mine;
        let end = to.clone();
        let mut outlet = Outlet {
            to,
            gate,
            held: Vec::with_capacity(PIECE),
        };
        let done = write_tar(&files, &mut outlet).and_then(|()| outlet.flush());
        if let Err(e) = done {
            eprintln!("aav_web: the copy of {name} was cut: {e}");
            // The browser sees the copy fail; if it has gone, nobody is there to tell.
            let _ = end.blocking_send(Err(e));
        }
    });
    let mut response = Response::new(Body::from_stream(ReceiverStream::new(from)));
    let headers = response.headers_mut();
    headers.insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/x-tar"),
    );
    headers.insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    headers.insert(header::CONTENT_LENGTH, HeaderValue::from(bytes));
    // `plain` above: nothing in the name needs quoting.
    if let Ok(v) = HeaderValue::from_str(&format!("attachment; filename=\"{file}\"")) {
        headers.insert(header::CONTENT_DISPOSITION, v);
    }
    response
}

/// The two routes; none without `--places REPO`.
pub fn routes(repo: Option<&Path>, gate: Gate) -> Router {
    let Some(bags) = repo.map(|r| r.join("bags")) else {
        return Router::new();
    };
    let room = Arc::new(Semaphore::new(AT_ONCE));
    let (list_bags, list_gate) = (bags.clone(), Arc::clone(&gate));
    Router::new()
        .route(
            "/api/recordings",
            get(move || {
                let (bags, gate) = (list_bags.clone(), Arc::clone(&list_gate));
                async move {
                    let recordings = tokio::task::spawn_blocking(move || listed(&bags))
                        .await
                        .unwrap_or_default();
                    let not_now = allowed(&gate).err();
                    (
                        [(header::CACHE_CONTROL, "no-store")],
                        axum::Json(List {
                            recordings,
                            not_now,
                        }),
                    )
                }
            }),
        )
        .route(
            "/api/recordings/{file}",
            get(
                move |axum::extract::Path(file): axum::extract::Path<String>| {
                    copy(bags.clone(), file, Arc::clone(&gate), Arc::clone(&room))
                },
            ),
        )
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::http::Request;
    use tower::ServiceExt as _;

    const BAG: &str = "2026-12-29_004500_hall";

    /// A repository with one recording, and a secret beside `bags/`.
    fn repo(name: &str) -> PathBuf {
        let repo = std::env::temp_dir().join(format!("aav-download-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&repo);
        let bag = repo.join("bags").join(BAG);
        std::fs::create_dir_all(bag.join("fit/allan")).expect("folders");
        std::fs::write(bag.join("metadata.yaml"), "a: 1\n").expect("written");
        // More than one PIECE, and not a whole number of blocks.
        std::fs::write(bag.join("hall_0.mcap"), vec![7_u8; PIECE * 3 + 5]).expect("written");
        std::fs::write(bag.join("fit/allan/allan.svg"), "<svg/>").expect("written");
        std::fs::write(repo.join("secret.txt"), "no").expect("written");
        repo
    }

    fn open() -> Gate {
        Arc::new(Mutex::new(Ok(())))
    }

    async fn ask(app: &Router, uri: &str) -> Response {
        let request = Request::get(uri).body(Body::empty()).expect("a request");
        app.clone().oneshot(request).await.expect("an answer")
    }

    #[tokio::test]
    async fn a_recording_comes_back_whole() {
        let repo = repo("whole");
        let app = routes(Some(&repo), open());
        let answer = ask(&app, &format!("/api/recordings/{BAG}.tar")).await;
        assert_eq!(answer.status(), StatusCode::OK);
        let said: usize = answer.headers()[header::CONTENT_LENGTH]
            .to_str()
            .expect("text")
            .parse()
            .expect("a number");
        let body = axum::body::to_bytes(answer.into_body(), usize::MAX)
            .await
            .expect("all of it");
        assert_eq!(body.len(), said, "the length said first is the length sent");
        let mut tar = tar::Archive::new(&body[..]);
        let mut got = Vec::new();
        for entry in tar.entries().expect("a tar") {
            let mut entry = entry.expect("an entry");
            let name = entry.path().expect("a path").display().to_string();
            let mut bytes = Vec::new();
            entry.read_to_end(&mut bytes).expect("read");
            assert_eq!(
                bytes,
                std::fs::read(repo.join("bags").join(&name)).expect("the file")
            );
            got.push(name);
        }
        assert_eq!(
            got,
            ["fit/allan/allan.svg", "hall_0.mcap", "metadata.yaml"].map(|f| format!("{BAG}/{f}"))
        );
        std::fs::remove_dir_all(repo).expect("removed");
    }

    #[tokio::test]
    async fn nothing_outside_bags_can_be_read() {
        let repo = repo("outside");
        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            symlink(&repo, repo.join("bags/a-link")).expect("linked");
            symlink(
                repo.join("secret.txt"),
                repo.join("bags").join(BAG).join("link.txt"),
            )
            .expect("linked");
        }
        let app = routes(Some(&repo), open());
        for (uri, code) in [
            ("/api/recordings/..tar", 400),
            ("/api/recordings/...tar", 400),
            ("/api/recordings/..%2F..%2Fetc.tar", 400),
            ("/api/recordings/secret.txt", 400),
            ("/api/recordings/not-there.tar", 404),
            ("/api/recordings/a-link.tar", 404),
        ] {
            assert_eq!(ask(&app, uri).await.status().as_u16(), code, "{uri}");
        }
        let names: Vec<String> = pieces(&repo.join("bags"), BAG)
            .expect("listed")
            .into_iter()
            .map(|p| p.name)
            .collect();
        assert!(!names.iter().any(|n| n.contains("link.txt")), "{names:?}");
        std::fs::remove_dir_all(repo).expect("removed");
    }

    #[tokio::test]
    async fn not_while_somebody_drives() {
        let repo = repo("driving");
        let gate: Gate = Arc::new(Mutex::new(Err("someone is driving".into())));
        let app = routes(Some(&repo), Arc::clone(&gate));
        let uri = format!("/api/recordings/{BAG}.tar");
        assert_eq!(ask(&app, &uri).await.status(), StatusCode::CONFLICT);
        // One going when the driving starts fails: it doesn't end as if it were whole.
        let file = repo.join("bags").join(BAG).join("hall_0.mcap");
        std::fs::write(file, vec![7_u8; PIECE * (WAITING + 20)]).expect("written");
        *gate.lock().expect("the gate") = Ok(());
        let answer = ask(&app, &uri).await;
        assert_eq!(answer.status(), StatusCode::OK);
        *gate.lock().expect("the gate") = Err("someone is driving".into());
        assert!(axum::body::to_bytes(answer.into_body(), usize::MAX)
            .await
            .is_err());
        std::fs::remove_dir_all(repo).expect("removed");
    }

    #[test]
    fn a_file_cut_short_is_an_error() {
        let mut short = Exactly {
            file: &b"abc"[..],
            left: 5,
        };
        assert!(short.read_to_end(&mut Vec::new()).is_err());
    }

    #[test]
    fn the_list_says_which_is_complete() {
        let repo = repo("list");
        let bags = repo.join("bags");
        let newer = bags.join("2026-12-30_010000_lot");
        std::fs::create_dir(&newer).expect("a folder");
        std::fs::write(newer.join("lot_0.mcap"), "still going").expect("written");
        std::fs::create_dir(bags.join("empty")).expect("a folder");
        let all = listed(&bags);
        let said: Vec<_> = all
            .iter()
            .map(|r| (r.name.as_str(), r.files, r.complete))
            .collect();
        assert_eq!(said, [("2026-12-30_010000_lot", 1, false), (BAG, 3, true)]);
        std::fs::remove_dir_all(repo).expect("removed");
    }
}
