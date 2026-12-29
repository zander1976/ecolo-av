//! The Tests tab's Jobs (the Garage, step 5; `docs/designs/2026-12-28_the-garage.md`, 7):
//! every job from the bench to the road, how to do it, when it counts, what is left and who
//! has it. From `docs/jobs.yaml`, built in: the Orin has no internet at the car.
//!
//! | Route | Gives |
//! |---|---|
//! | `GET /api/jobs` | the parts and the jobs, as in the file, and where their links go |
//!
//! `docs/steps-*.md`, a card for each with its picture, are made from the same file (`tools/gen_jobs.py`).
//! Taking a job is the page's: it opens a GitHub issue, filled in, for the person to send.

use axum::{http::header, response::IntoResponse, routing::get, Router};
use serde::{Deserialize, Serialize};

/// The file.
const FILE: &str = include_str!("../../../../../../docs/jobs.yaml");

/// Where the page's links go: the documents, and the code. Here, not in the page: the page
/// itself loads nothing from the internet, and a test holds it to that.
const SITE: &str = "https://aav-2025-2026.github.io/ecolo-av/";
const CODE: &str = "https://github.com/AAV-2025-2026/ecolo-av/";

/// Where a job is done.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
enum Stage {
    Laptop,
    Setup,
    Bench,
    Hall,
    Lot,
    Roads,
}

/// Jobs that go together.
#[derive(Debug, Serialize, Deserialize)]
struct Part {
    id: String,
    title: String,
    stage: Stage,
    /// Who and what it takes.
    needs: String,
    /// Who sees that it gets done; empty: nobody yet.
    #[serde(default)]
    lead: String,
    /// The folders its code is in.
    code: Vec<String>,
}

/// One job.
#[derive(Debug, Serialize, Deserialize)]
struct Job {
    id: String,
    part: String,
    job: String,
    /// The question it answers.
    ask: String,
    time: String,
    how: String,
    /// Exactly what to do, in order.
    steps: Vec<String>,
    /// When it counts.
    pass: String,
    /// What a pass proves, and what it does not.
    shows: String,
    not: String,
    /// A wrong answer that looks right.
    #[serde(default)]
    fools: String,
    /// The photo nobody has taken yet.
    #[serde(default)]
    photo: String,
    /// What nobody has done yet, in words.
    #[serde(default)]
    left: String,
    #[serde(default)]
    who: String,
    /// A date and a link to the proof; empty: not done.
    #[serde(default)]
    done: String,
    /// A driver of the Drive tab, or `test:` and its name, to rehearse it on a virtual car.
    #[serde(default, rename = "try")]
    rehearse: String,
}

/// The file, read.
#[derive(Debug, Serialize, Deserialize)]
struct Jobs {
    parts: Vec<Part>,
    jobs: Vec<Job>,
}

fn read(text: &str) -> Result<Jobs, String> {
    serde_saphyr::from_str(text).map_err(|e| format!("docs/jobs.yaml: {e}"))
}

/// The route: the file as JSON, made once.
pub fn routes() -> Router {
    let body = read(FILE)
        .map(|all| {
            serde_json::json!({
                "parts": all.parts, "jobs": all.jobs, "site": SITE, "code": CODE,
            })
        })
        .unwrap_or_else(|why| {
            eprintln!("aav_web: no Jobs list: {why}");
            serde_json::json!({ "error": why })
        })
        .to_string();
    Router::new().route(
        "/api/jobs",
        get(move || {
            let body = body.clone();
            async move {
                (
                    [
                        (header::CONTENT_TYPE, "application/json"),
                        (header::CACHE_CONTROL, "no-store"),
                    ],
                    body,
                )
                    .into_response()
            }
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_job_reads_and_has_its_part() {
        let all = read(FILE).expect("the repository's own list");
        assert!(all.jobs.len() >= 124);
        for job in &all.jobs {
            assert!(all.parts.iter().any(|p| p.id == job.part), "{}", job.id);
            assert!(!job.pass.is_empty(), "{}: when does it count?", job.id);
            assert!(!job.steps.is_empty(), "{}: how?", job.id);
            assert!(!job.not.is_empty(), "{}: what is left open?", job.id);
            assert!(
                job.rehearse.is_empty() || crate::drivers::offers(&job.rehearse),
                "{}: no driver {}",
                job.id,
                job.rehearse
            );
        }
        for stage in [
            Stage::Laptop,
            Stage::Setup,
            Stage::Bench,
            Stage::Hall,
            Stage::Lot,
            Stage::Roads,
        ] {
            assert!(all.parts.iter().any(|p| p.stage == stage), "{stage:?}");
        }
    }

    #[test]
    fn a_broken_file_is_said_not_a_panic() {
        assert!(read("parts: 3").is_err());
    }
}
