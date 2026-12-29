//! The map editor in the browser (`docs/map-editor.md`): the window's own editor
//! ([`map_edit::Editor`]) behind one page. No ROS, no car: a laptop with maps on it.
//!
//! | Route | Does |
//! |---|---|
//! | `GET /` | the page |
//! | `GET /api/maps` | the maps on this computer |
//! | `GET /api/map?id=` | opens one: everything drawn on it, and its edits |
//! | `GET /api/picture?id=&layer=points\|grid` | a picture of it, PNG |
//! | `POST /api/edit?id=&rev=` | an [`maps::Ask`]: do an edit, undo, redo |
//! | `POST /api/save?id=&rev=`, `/api/check?id=` | `{"by": name}`: a new map; a second person's name on it |
//! | `POST /api/close?id=` | throws the edits away |
//!
//! | Rule | Why |
//! |---|---|
//! | it listens on this computer only | the maps' files are here |
//! | a write needs this page's own `Origin`; every request this computer's `Host` | another website in the same browser can't edit a map |
//! | a map is an id out of the list, never a path; a save always a new folder | nothing outside `maps/` and `bags/` is read or written, and no map is written over |
//! | a request is [`BIGGEST`] bytes at most | |

pub mod maps;

use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use axum::extract::{DefaultBodyLimit, Query, Request, State};
use axum::http::{header, HeaderMap, Method, StatusCode};
use axum::middleware::{self, Next};
use axum::response::{Html, IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use maps::{Ask, Desk, Layer, Refused};
use serde::Deserialize;

/// The most bytes one request may bring.
pub const BIGGEST: usize = 128 * 1024;
/// Its port, beside the Garage's (8770).
pub const PORT: u16 = 8771;

/// The page, with the AAV look put in.
fn page() -> String {
    include_str!("../web/index.html")
        .replace(
            "/*AAV_CSS*/",
            include_str!("../../../../../firmware/spine/boards/esp32-umod/web/aav.css"),
        )
        .replace(
            "<!--RAVEN-->",
            include_str!("../../../../../firmware/spine/boards/esp32-umod/web/raven.svg"),
        )
}

/// The desk, and when a page last asked for anything.
#[derive(Clone)]
pub struct Shared {
    desk: Arc<Mutex<Desk>>,
    seen: Arc<Mutex<Instant>>,
}

impl Shared {
    /// A desk to share.
    #[must_use]
    pub fn new(desk: Desk) -> Self {
        Self {
            desk: Arc::new(Mutex::new(desk)),
            seen: Arc::new(Mutex::new(Instant::now())),
        }
    }

    /// Nobody asked for this long, and nothing unsaved is lost by going home?
    #[must_use]
    pub fn idle(&self, long: Duration) -> bool {
        let seen = *self.seen.lock().unwrap_or_else(PoisonError::into_inner);
        seen.elapsed() > long
            && !self
                .desk
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .unsaved()
    }
}

impl IntoResponse for Refused {
    fn into_response(self) -> Response {
        let (code, why) = match self {
            Self::NotFound(why) => (StatusCode::NOT_FOUND, why),
            Self::Conflict(why) => (StatusCode::CONFLICT, why),
            Self::Failed(why) => (StatusCode::INTERNAL_SERVER_ERROR, why),
        };
        (code, Json(serde_json::json!({ "why": why }))).into_response()
    }
}

/// Work on the desk off the web server's threads: a map takes a moment to read.
async fn at_the_desk<T: Send + 'static>(
    shared: Shared,
    work: impl FnOnce(&mut Desk) -> Result<T, Refused> + Send + 'static,
) -> Result<T, Refused> {
    tokio::task::spawn_blocking(move || {
        work(&mut shared.desk.lock().unwrap_or_else(PoisonError::into_inner))
    })
    .await
    .unwrap_or_else(|e| Err(Refused::Failed(e.to_string())))
}

#[derive(Deserialize)]
struct Which {
    id: String,
    #[serde(default)]
    rev: u64,
}

#[derive(Deserialize)]
struct Picture {
    id: String,
    layer: Layer,
}

#[derive(Deserialize)]
struct By {
    by: String,
}

/// The page and its routes, for a server on `port` of this computer.
pub fn router(shared: Shared, port: u16) -> Router {
    let guard = shared.clone();
    Router::new()
        .route("/", get(|| async { Html(page()) }))
        .route(
            "/api/maps",
            get(|State(s): State<Shared>| async move { at_the_desk(s, |d| Ok(Json(d.list()))).await }),
        )
        .route(
            "/api/map",
            get(|State(s): State<Shared>, Query(q): Query<Which>| async move {
                at_the_desk(s, move |d| d.open(&q.id).map(Json)).await
            }),
        )
        .route(
            "/api/picture",
            get(|State(s): State<Shared>, Query(q): Query<Picture>| async move {
                at_the_desk(s, move |d| d.picture(&q.id, q.layer))
                    .await
                    .map(|png| ([(header::CONTENT_TYPE, "image/png")], png))
            }),
        )
        .route(
            "/api/edit",
            post(
                |State(s): State<Shared>, Query(q): Query<Which>, Json(ask): Json<Ask>| async move {
                    at_the_desk(s, move |d| d.ask(&q.id, q.rev, ask).map(Json)).await
                },
            ),
        )
        .route(
            "/api/save",
            post(
                |State(s): State<Shared>, Query(q): Query<Which>, Json(who): Json<By>| async move {
                    at_the_desk(s, move |d| {
                        let id = d.save(&q.id, q.rev, &who.by)?;
                        Ok(Json(serde_json::json!({ "id": id })))
                    })
                    .await
                },
            ),
        )
        .route(
            "/api/check",
            post(
                |State(s): State<Shared>, Query(q): Query<Which>, Json(who): Json<By>| async move {
                    at_the_desk(s, move |d| {
                        d.check(&q.id, &who.by)?;
                        Ok(Json(serde_json::json!({})))
                    })
                    .await
                },
            ),
        )
        .route(
            "/api/close",
            post(|State(s): State<Shared>, Query(q): Query<Which>| async move {
                at_the_desk(s, move |d| {
                    d.close(&q.id);
                    Ok(Json(serde_json::json!({})))
                })
                .await
            }),
        )
        .layer(DefaultBodyLimit::max(BIGGEST))
        .layer(middleware::from_fn(move |request: Request, next: Next| {
            let guard = guard.clone();
            async move {
                *guard.seen.lock().unwrap_or_else(PoisonError::into_inner) = Instant::now();
                if let Err(why) = ours(request.method(), request.headers(), port) {
                    let body = Json(serde_json::json!({ "why": why }));
                    return (StatusCode::FORBIDDEN, body).into_response();
                }
                let mut answer = next.run(request).await;
                answer
                    .headers_mut()
                    .insert(header::CACHE_CONTROL, header::HeaderValue::from_static("no-store"));
                answer
            }
        }))
        .with_state(shared)
}

/// Is a request this page's own? Another website open in the same browser can send requests
/// here too: its `Origin` is its own, and a name of its own that points here shows in `Host`.
fn ours(method: &Method, headers: &HeaderMap, port: u16) -> Result<(), &'static str> {
    let names = [format!("127.0.0.1:{port}"), format!("localhost:{port}")];
    let text = |name| headers.get(name).and_then(|v| v.to_str().ok());
    let host = text(header::HOST).filter(|h| names.iter().any(|n| n == h));
    let Some(host) = host else {
        return Err("only from this computer");
    };
    if method == Method::GET || method == Method::HEAD {
        return Ok(());
    }
    if text(header::ORIGIN).and_then(|o| o.strip_prefix("http://")) != Some(host) {
        return Err("only from the map editor's own page");
    }
    Ok(())
}
