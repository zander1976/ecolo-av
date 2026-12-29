//! The recording that is always on (TODO A63): the KEEP card. `tools/rolling_record.py`,
//! started by the car's launch, keeps the last minutes and deletes what is older; this
//! reads what it says and hands it the page's presses, as files in `bags/.rolling`.
//!
//! | Route | |
//! |---|---|
//! | `GET /api/always` | its `status.json`, or `null` where it doesn't run |
//! | `POST /api/always?do=keep&place=<place>&words=<words>` | keep the last minutes as a bag |
//! | `POST /api/always?do=set&what=off\|light\|lidar&minutes=5\|15\|30\|60` | what, and how much |
//!
//! Recording only listens: nothing here reaches the car.

use std::{
    path::{Path, PathBuf},
    time::{Duration, SystemTime, UNIX_EPOCH},
};

use axum::{
    extract::Request,
    http::{header, HeaderMap, StatusCode, Uri},
    response::IntoResponse,
    routing::get,
    Router,
};

use crate::{drivers::value, places::mark_words, record::Place};

/// It says how it is twice a second: older than this, it has gone.
const FRESH: Duration = Duration::from_secs(10);
/// As `rolling_record.py`'s WHATS and MINUTES.
const WHATS: [&str; 3] = ["off", "light", "lidar"];
const MINUTES: [u32; 4] = [5, 15, 30, 60];

type Refusal = (StatusCode, String);

/// What it last said, while it is there.
fn status(home: &Path, now: SystemTime) -> Option<serde_json::Value> {
    let text = std::fs::read_to_string(home.join("status.json")).ok()?;
    let said: serde_json::Value = serde_json::from_str(&text).ok()?;
    let at = Duration::try_from_secs_f64(said["at"].as_f64()?).ok()?;
    let age = now.duration_since(UNIX_EPOCH + at).unwrap_or_default();
    (age <= FRESH).then_some(said)
}

/// A press, as the JSON the recorder reads.
fn press(query: &str) -> Result<serde_json::Value, Refusal> {
    let bad = |why: &str| Err((StatusCode::BAD_REQUEST, why.to_owned()));
    match value(query, "do") {
        Some("keep") => {
            let Some(place) = value(query, "place").and_then(Place::parse) else {
                return bad("place=lab, hall, test_track or campus");
            };
            let words = value(query, "words").map(mark_words).unwrap_or_default();
            Ok(serde_json::json!({"do": "keep", "place": place.name(), "words": words}))
        }
        Some("set") => {
            let what = value(query, "what").filter(|w| WHATS.contains(w));
            let minutes = value(query, "minutes")
                .and_then(|m| m.parse().ok())
                .filter(|m| MINUTES.contains(m));
            match (what, minutes) {
                (Some(what), Some(minutes)) => {
                    Ok(serde_json::json!({"do": "set", "what": what, "minutes": minutes}))
                }
                _ => bad("what=off, light or lidar; minutes=5, 15, 30 or 60"),
            }
        }
        _ => bad("do=keep or set"),
    }
}

/// Hands a press over: written whole, then named, so it is never read half written.
fn hand_over(home: &Path, ask: &serde_json::Value, now: SystemTime) -> Result<(), Refusal> {
    if status(home, now).is_none() {
        return Err((
            StatusCode::CONFLICT,
            "nothing records all the time here: the car's launch starts it".into(),
        ));
    }
    let name = now
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos()
        .to_string();
    let asks = home.join("asks");
    let new = asks.join(format!("{name}.new"));
    std::fs::write(&new, ask.to_string())
        .and_then(|()| std::fs::rename(&new, asks.join(format!("{name}.json"))))
        .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, format!("not kept: {e}")))
}

/// The routes. `repo`: where `bags/` is (`--places`); `ours`: does a write come from this
/// page, and for this page's own car?
pub fn routes(
    repo: Option<PathBuf>,
    ours: impl Fn(Option<&str>, &HeaderMap) -> Result<(), String> + Clone + Send + Sync + 'static,
) -> Router {
    let home = repo.map(|r| r.join("bags/.rolling"));
    let reads = home.clone();
    Router::new().route(
        "/api/always",
        get(move || {
            let said = reads.as_deref().and_then(|h| status(h, SystemTime::now()));
            async move { ([(header::CACHE_CONTROL, "no-store")], axum::Json(said)) }
        })
        .post(move |uri: Uri, request: Request| {
            let answer = ours(uri.query(), request.headers())
                .map_err(|why| (StatusCode::FORBIDDEN, why))
                .and_then(|()| press(uri.query().unwrap_or("")))
                .and_then(|ask| match &home {
                    Some(home) => hand_over(home, &ask, SystemTime::now()),
                    None => Err((StatusCode::FORBIDDEN, "places:=true turns it on".into())),
                });
            async move {
                match answer {
                    Ok(()) => (StatusCode::OK, "{\"ok\":true}".to_owned()),
                    Err(refused) => refused,
                }
                .into_response()
            }
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_what_the_page_offers() {
        let keep = press("do=keep&place=hall&words=hit%20a%20cone").expect("a keep");
        assert_eq!(keep["words"], "hit a cone");
        assert_eq!(
            press("do=set&what=lidar&minutes=15").expect("a set")["minutes"],
            15
        );
        for bad in [
            "",
            "do=keep&place=../x",
            "do=set&what=rm&minutes=5",
            "do=set&what=light&minutes=9999",
        ] {
            assert!(press(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn a_press_goes_only_to_a_recorder_that_is_there() {
        let home = std::env::temp_dir().join(format!("aav-always-{}", std::process::id()));
        std::fs::create_dir_all(home.join("asks")).expect("a folder");
        let now = SystemTime::now();
        let ask = press("do=keep&place=lab").expect("a keep");
        assert!(hand_over(&home, &ask, now).is_err());
        let at = now
            .duration_since(UNIX_EPOCH)
            .expect("after 1970")
            .as_secs_f64();
        std::fs::write(home.join("status.json"), format!("{{\"at\": {at}}}")).expect("written");
        assert!(hand_over(&home, &ask, now).is_ok());
        assert!(status(&home, now + FRESH * 2).is_none(), "gone quiet");
        let names: Vec<_> = std::fs::read_dir(home.join("asks"))
            .expect("asks")
            .filter_map(Result::ok)
            .map(|e| e.path())
            .collect();
        assert_eq!(names.len(), 1);
        assert!(names[0].extension().is_some_and(|e| e == "json"));
        let _ = std::fs::remove_dir_all(home);
    }

    #[test]
    fn it_offers_what_the_recorder_takes() {
        let tool = include_str!("../../../../../../tools/rolling_record.py");
        assert!(tool.contains("WHATS = ('off', 'light', 'lidar')"));
        assert!(tool.contains("MINUTES = (5, 15, 30, 60)"));
    }
}
