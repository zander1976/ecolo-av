//! The page's routes on maps on disk: the whole way through, and everything refused.

use std::fs;
use std::path::{Path, PathBuf};

use axum::body::{to_bytes, Body};
use axum::http::{Request, StatusCode};
use map_edit_web::maps::Desk;
use map_edit_web::{router, Shared, BIGGEST};
use ndt_core::Point;
use serde_json::{json, Value};
use tower::ServiceExt;

const PORT: u16 = 8771;

/// A repository with one drive's map: a wall, and a parked car at x 8-10, y 4-6.
fn repo(name: &str) -> PathBuf {
    let root = std::env::temp_dir().join(format!("map-edit-web-{}-{name}", std::process::id()));
    let _ = fs::remove_dir_all(&root);
    let map = root.join("bags/lot/map");
    fs::create_dir_all(&map).expect("a scratch folder");
    let mut points: Vec<Point> = (0..200)
        .map(|i| Point::new(f64::from(i) * 0.1, 9.0, 1.0))
        .collect();
    for i in 0..20 {
        for j in 0..20 {
            points.push(Point::new(
                8.0 + f64::from(i) * 0.1,
                4.0 + f64::from(j) * 0.1,
                1.0,
            ));
        }
    }
    let file = fs::File::create(map.join("ndt.pcd")).expect("pcd");
    ndt_core::pcd::write(std::io::BufWriter::new(file), &points).expect("written");
    let mut pgm = b"P5\n80 40\n255\n".to_vec();
    pgm.extend(vec![254u8; 80 * 40]);
    fs::write(map.join("map2d.pgm"), pgm).expect("pgm");
    fs::write(
        map.join("map2d.yaml"),
        "image: map2d.pgm\nmode: trinary\nresolution: 0.25\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n\
         occupied_thresh: 0.65\nfree_thresh: 0.25\n",
    )
    .expect("yaml");
    root
}

struct Site {
    app: axum::Router,
}

impl Site {
    fn new(root: &Path) -> Self {
        let shared = Shared::new(Desk::new(root.to_path_buf()));
        Self {
            app: router(shared, PORT),
        }
    }

    async fn send(&self, request: Request<Body>) -> (StatusCode, Vec<u8>) {
        let answer = self.app.clone().oneshot(request).await.expect("answers");
        let code = answer.status();
        let body = to_bytes(answer.into_body(), usize::MAX)
            .await
            .expect("body");
        (code, body.to_vec())
    }

    async fn get(&self, path: &str) -> (StatusCode, Vec<u8>) {
        let request = Request::get(path).header("host", format!("localhost:{PORT}"));
        self.send(request.body(Body::empty()).expect("request"))
            .await
    }

    async fn post(&self, path: &str, body: &Value) -> (StatusCode, Value) {
        let host = format!("localhost:{PORT}");
        let request = Request::post(path)
            .header("origin", format!("http://{host}"))
            .header("host", host)
            .header("content-type", "application/json")
            .body(Body::from(body.to_string()))
            .expect("request");
        let (code, body) = self.send(request).await;
        (code, serde_json::from_slice(&body).unwrap_or(Value::Null))
    }
}

#[tokio::test]
async fn a_car_deleted_a_road_drawn_saved_and_checked() {
    let root = repo("whole");
    let site = Site::new(&root);
    let (_, body) = site.get("/api/maps").await;
    let maps: Value = serde_json::from_slice(&body).expect("json");
    assert_eq!(maps[0]["id"], "bags/lot/map");
    let (code, body) = site.get("/api/map?id=bags/lot/map").await;
    assert_eq!(code, 200, "{}", String::from_utf8_lossy(&body));
    for layer in ["points", "grid"] {
        let (code, png) = site
            .get(&format!("/api/picture?id=bags/lot/map&layer={layer}"))
            .await;
        assert_eq!((code.as_u16(), &png[1..4]), (200, &b"PNG"[..]));
    }
    let (code, now) = site
        .post(
            "/api/edit?id=bags/lot/map&rev=0",
            &json!({"do": {"action": "delete", "cells": "unknown", "band": null, "region":
                {"centre_m": [9.0, 5.0], "size_m": [3.0, 3.0], "yaw_rad": 0.0}}}),
        )
        .await;
    assert_eq!((code.as_u16(), &now["removed"]), (200, &json!(400)));
    let lane = json!({"do": {"action": "road", "change": {"road": "add_lane",
        "points": [[1.0, 2.0], [15.0, 2.0]], "width_m": 3.0, "two_way": false}}});
    // Made on the page as it was before: refused.
    assert_eq!(
        site.post("/api/edit?id=bags/lot/map&rev=0", &lane).await.0,
        409
    );
    let (code, now) = site.post("/api/edit?id=bags/lot/map&rev=1", &lane).await;
    assert_eq!(
        (code.as_u16(), now["lanes"].as_array().map(Vec::len)),
        (200, Some(1))
    );
    let (_, now) = site
        .post("/api/edit?id=bags/lot/map&rev=2", &json!("undo"))
        .await;
    assert_eq!(
        (&now["can_redo"], now["edits"].as_array().map(Vec::len)),
        (&json!(true), Some(1))
    );
    assert_eq!(
        site.post("/api/edit?id=bags/lot/map&rev=3", &json!("redo"))
            .await
            .0,
        200
    );

    let save = "/api/save?id=bags/lot/map&rev=4";
    assert_eq!(
        site.post(save, &json!({"by": "  "})).await.0,
        409,
        "no name"
    );
    let (code, saved) = site.post(save, &json!({"by": "Ada"})).await;
    assert_eq!(
        (code.as_u16(), &saved["id"]),
        (200, &json!("bags/lot/map-edit-1"))
    );
    // The editor's own loader opens it; the old map is as it was.
    let new = map_edit::MapFolder::load(&root.join("bags/lot/map-edit-1")).expect("opens");
    assert_eq!((new.points.len(), new.roads.layer.lanes.len()), (200, 1));
    let old = map_edit::MapFolder::load(&root.join("bags/lot/map")).expect("opens");
    assert_eq!((old.points.len(), old.roads.layer.lanes.len()), (600, 0));

    let check = "/api/check?id=bags/lot/map-edit-1";
    assert_eq!(
        site.post(check, &json!({"by": "ada"})).await.0,
        409,
        "her own"
    );
    assert_eq!(site.post(check, &json!({"by": "Bo"})).await.0, 200);
    let (_, body) = site.get("/api/map?id=bags/lot/map-edit-1").await;
    let now: Value = serde_json::from_slice(&body).expect("json");
    assert_eq!(
        (&now["edited_by"], &now["checked_by"]),
        (&json!("Ada"), &json!("Bo"))
    );
    let _ = fs::remove_dir_all(&root);
}

#[tokio::test]
async fn nothing_outside_the_maps_and_nobody_else() {
    let root = repo("refused");
    fs::rename(root.join("bags/lot"), root.join("private")).expect("moved");
    fs::create_dir_all(root.join("maps")).expect("maps");
    let site = Site::new(&root);
    for id in [
        "private/map",
        "bags/../private/map",
        "maps/../private/map",
        "/etc",
        "",
    ] {
        assert_eq!(site.get(&format!("/api/map?id={id}")).await.0, 404, "{id}");
        let (code, _) = site
            .post(&format!("/api/check?id={id}"), &json!({"by": "Bo"}))
            .await;
        assert_eq!(code, 404, "{id}");
    }
    let post = |host: &str, origin: Option<&str>| {
        let mut r = Request::post("/api/close?id=x").header("host", host);
        if let Some(origin) = origin {
            r = r.header("origin", origin);
        }
        r.body(Body::empty()).expect("request")
    };
    let here = "localhost:8771";
    for (host, origin) in [
        (here, None),
        (here, Some("http://evil.example")),
        (here, Some("null")),
        (here, Some("http://localhost:8770")),
        ("evil.example", Some("http://evil.example")),
    ] {
        assert_eq!(
            site.send(post(host, origin)).await.0,
            403,
            "{host} {origin:?}"
        );
    }
    assert_eq!(
        site.send(post(here, Some("http://localhost:8771"))).await.0,
        200
    );
    let other = Request::get("/api/maps").header("host", "evil.example");
    let other = other.body(Body::empty()).expect("request");
    assert_eq!(site.send(other).await.0, 403);
    let big = json!({"by": "x".repeat(BIGGEST)});
    assert_eq!(site.post("/api/save?id=x", &big).await.0, 413);
    // Lining up is the window's.
    let align = json!({"do": {"action": "align", "to": {"x_m": 1.0, "y_m": 0.0, "yaw_rad": 0.0}}});
    fs::rename(root.join("private"), root.join("bags/lot"))
        .or_else(|_| {
            fs::create_dir_all(root.join("bags"))?;
            fs::rename(root.join("private"), root.join("bags/lot"))
        })
        .expect("back");
    assert_eq!(site.get("/api/map?id=bags/lot/map").await.0, 200);
    assert_eq!(
        site.post("/api/edit?id=bags/lot/map&rev=0", &align).await.0,
        409
    );
    let _ = fs::remove_dir_all(&root);
}
