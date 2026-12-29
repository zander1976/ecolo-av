//! `map-edit-web [--repo DIR] [--port 8771]`: the map editor's page, until nobody has looked
//! at it for two hours and nothing is unsaved. The Garage starts it.

use std::net::Ipv4Addr;
use std::path::PathBuf;
use std::time::Duration;

use anyhow::{bail, Context, Result};
use map_edit_web::maps::Desk;
use map_edit_web::{router, Shared, PORT};

/// Nobody looking for this long: it goes home.
const IDLE: Duration = Duration::from_secs(2 * 60 * 60);

#[tokio::main]
async fn main() -> Result<()> {
    let (mut repo, mut port) = (PathBuf::from("."), PORT);
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut value = || args.next().with_context(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--repo" => repo = PathBuf::from(value()?),
            "--port" => port = value()?.parse().context("--port")?,
            _ => bail!("usage: map-edit-web [--repo DIR] [--port {PORT}]"),
        }
    }
    let repo = repo
        .canonicalize()
        .with_context(|| format!("{}", repo.display()))?;
    let shared = Shared::new(Desk::new(repo));
    let listener = tokio::net::TcpListener::bind((Ipv4Addr::LOCALHOST, port))
        .await
        .with_context(|| format!("port {port}: is a map editor open already?"))?;
    println!("The map editor: http://localhost:{port}/");
    let look = shared.clone();
    axum::serve(listener, router(shared, port))
        .with_graceful_shutdown(async move {
            while !look.idle(IDLE) {
                tokio::time::sleep(Duration::from_secs(30)).await;
            }
        })
        .await
        .context("serving")
}
