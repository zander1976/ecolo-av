//! Whose car it is (29 Dec): after a person took the joystick the car stays theirs until a
//! person gives it back, and ONLY TALKS keeps the computer from driving at all while it
//! goes on planning. `estop_keeper` (aav_safety) decides; this page shows it and asks.
//! No ROS here: `hand_ros` carries both.
//!
//! | Route | |
//! |---|---|
//! | `GET /api/hand` | whose it is, and what the computer would do now |
//! | `POST /api/hand?do=give_back` | the computer may drive again |
//! | `POST /api/hand?do=only_talks`, `do=may_drive` | the switch, on and off |
//!
//! It works on the real car too: like clearing an e-stop, it is a person's decision, and
//! every other lock still stands. From this page's own origin only.

use std::{
    sync::{Arc, Mutex, PoisonError},
    time::{Duration, Instant},
};

use axum::{
    extract::Request,
    http::{header, HeaderMap, StatusCode, Uri},
    response::IntoResponse,
    routing::get,
    Router,
};
use serde::Serialize;

/// `estop_keeper` says it ten times a second: quiet this long, nobody knows.
const FRESH: Duration = Duration::from_secs(1);
/// How long the keeper has to answer.
const ANSWER: Duration = Duration::from_secs(3);

/// What a person asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ask {
    /// The computer may drive again.
    GiveBack,
    /// It only talks from now on.
    OnlyTalks,
    /// It no longer only talks. The car is still the person's.
    MayDrive,
}

impl Ask {
    fn from_query(query: Option<&str>) -> Option<Self> {
        match query?.split('&').find_map(|p| p.strip_prefix("do="))? {
            "give_back" => Some(Self::GiveBack),
            "only_talks" => Some(Self::OnlyTalks),
            "may_drive" => Some(Self::MayDrive),
            _ => None,
        }
    }
}

/// What was heard, and what waits to be asked.
#[derive(Debug, Default)]
pub struct Hand {
    kept: Option<(Instant, bool)>,
    talks: Option<(Instant, bool)>,
    /// What navigation asks for: m/s, rad/s.
    would: Option<(Instant, [f64; 2])>,
    ask: Option<Ask>,
    answer: Option<Result<(), String>>,
}

/// Shared by the routes and `hand_ros`.
pub type Shared = Arc<Mutex<Hand>>;

/// What the page shows.
#[derive(Debug, Serialize, PartialEq)]
pub struct View {
    /// Every program waits. `None`: the keeper is quiet.
    kept: Option<bool>,
    only_talks: Option<bool>,
    /// What navigation would do now: m/s and rad/s.
    would: Option<[f64; 2]>,
}

fn fresh<T: Copy>(heard: Option<(Instant, T)>, now: Instant) -> Option<T> {
    heard
        .filter(|(at, _)| now.saturating_duration_since(*at) <= FRESH)
        .map(|(_, v)| v)
}

impl Hand {
    /// `/safety/hand/kept`.
    pub fn hear_kept(&mut self, kept: bool, now: Instant) {
        self.kept = Some((now, kept));
    }

    /// `/safety/hand/only_talks`.
    pub fn hear_talks(&mut self, talks: bool, now: Instant) {
        self.talks = Some((now, talks));
    }

    /// `/drivers/nav/cmd_vel`.
    pub fn hear_would(&mut self, command: [f64; 2], now: Instant) {
        self.would = Some((now, command));
    }

    /// For the page.
    #[must_use]
    pub fn view(&self, now: Instant) -> View {
        View {
            kept: fresh(self.kept, now),
            only_talks: fresh(self.talks, now),
            would: fresh(self.would, now),
        }
    }

    /// The ask to send now, once.
    pub fn take_ask(&mut self) -> Option<Ask> {
        self.ask.take()
    }

    /// The keeper answered, or nobody was there to.
    pub fn answered(&mut self, answer: Result<(), String>) {
        self.answer = Some(answer);
    }
}

fn locked(hand: &Shared) -> std::sync::MutexGuard<'_, Hand> {
    hand.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Asks, and waits for the keeper's own words.
async fn ask(hand: &Shared, what: Ask) -> Result<(), (StatusCode, String)> {
    {
        let mut h = locked(hand);
        h.answer = None;
        h.ask = Some(what);
    }
    let until = Instant::now() + ANSWER;
    while Instant::now() < until {
        tokio::time::sleep(Duration::from_millis(20)).await;
        if let Some(answer) = locked(hand).answer.take() {
            return answer.map_err(|why| (StatusCode::CONFLICT, why));
        }
    }
    locked(hand).ask = None;
    Err((
        StatusCode::GATEWAY_TIMEOUT,
        "the car did not answer: nothing changed that we know of".into(),
    ))
}

/// The routes. `ours`: does a write come from this page, and for this page's own car?
pub fn routes(
    hand: Shared,
    ours: impl Fn(Option<&str>, &HeaderMap) -> Result<(), String> + Clone + Send + Sync + 'static,
) -> Router {
    let writes = Arc::clone(&hand);
    Router::new().route(
        "/api/hand",
        get(move || {
            let view = locked(&hand).view(Instant::now());
            async move { ([(header::CACHE_CONTROL, "no-store")], axum::Json(view)) }
        })
        .post(move |uri: Uri, request: Request| {
            let checked = ours(uri.query(), request.headers())
                .map_err(|why| (StatusCode::FORBIDDEN, why))
                .and_then(|()| {
                    Ask::from_query(uri.query()).ok_or((
                        StatusCode::BAD_REQUEST,
                        "do: give_back, only_talks or may_drive".to_owned(),
                    ))
                });
            let hand = Arc::clone(&writes);
            async move {
                let answer = match checked {
                    Ok(what) => ask(&hand, what).await,
                    Err(no) => Err(no),
                };
                let (code, text) = match answer {
                    Ok(()) => (StatusCode::OK, "{\"ok\":true}".to_owned()),
                    Err(no) => no,
                };
                (code, [(header::CACHE_CONTROL, "no-store")], text).into_response()
            }
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use tower::ServiceExt;

    #[test]
    fn old_news_is_no_news() {
        let (mut h, now) = (Hand::default(), Instant::now());
        assert_eq!(h.view(now).kept, None, "never heard");
        h.hear_kept(true, now);
        h.hear_talks(false, now);
        h.hear_would([0.5, -0.1], now);
        let v = h.view(now);
        assert_eq!((v.kept, v.only_talks), (Some(true), Some(false)));
        assert_eq!(v.would, Some([0.5, -0.1]));
        let v = h.view(now + FRESH * 2);
        assert_eq!(
            (v.kept, v.would),
            (None, None),
            "a quiet keeper is not a free car"
        );
    }

    async fn post(app: &Router, query: &str) -> (StatusCode, String) {
        let r = axum::http::Request::post(format!("/api/hand?{query}"))
            .body(axum::body::Body::empty())
            .expect("a request");
        let r = app.clone().oneshot(r).await.expect("an answer");
        let code = r.status();
        let body = axum::body::to_bytes(r.into_body(), 1000).await.expect("it");
        (code, String::from_utf8_lossy(&body).into_owned())
    }

    #[tokio::test]
    async fn it_says_what_the_keeper_said() {
        let hand = Shared::default();
        let app = routes(Arc::clone(&hand), |_, _| Ok(()));
        let keeper = Arc::clone(&hand);
        let answers = tokio::spawn(async move {
            let mut asked = Vec::new();
            while asked.len() < 2 {
                tokio::time::sleep(Duration::from_millis(5)).await;
                let mut h = locked(&keeper);
                if let Some(what) = h.take_ask() {
                    h.answered(if asked.is_empty() {
                        Err("let go first".into())
                    } else {
                        Ok(())
                    });
                    asked.push(what);
                }
            }
            asked
        });
        assert_eq!(
            post(&app, "do=give_back").await,
            (StatusCode::CONFLICT, "let go first".into())
        );
        assert_eq!(post(&app, "do=only_talks").await.0, StatusCode::OK);
        assert_eq!(
            answers.await.expect("both"),
            [Ask::GiveBack, Ask::OnlyTalks]
        );
        assert_eq!(post(&app, "do=drive").await.0, StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn another_page_cant_give_the_car_away() {
        let hand = Shared::default();
        let app = routes(Arc::clone(&hand), |_, _| Err("not this page".into()));
        assert_eq!(post(&app, "do=give_back").await.0, StatusCode::FORBIDDEN);
        assert_eq!(locked(&hand).take_ask(), None, "nothing was asked");
    }
}
