//! crowd: people and cones as a peer of the world (`docs/designs/2026-12-14_p2p-world.md`
//! section 5; `pixi run crowd <course>`, which reads the course file's `people:` and cones).
//!
//! It joins only the world domain (its own context, `world_range`, `world_peers`), never a
//! car's. A crowd on the same laptop as a virtual car reaches it the same way a crowd on
//! another computer does.
//!
//! Subscribes  /world/peers (aav_interfaces/PeerInfo): for the clock check's pings
//! Publishes   /world/bodies (aav_interfaces/WorldBodies): its bodies, 20 Hz, wall stamp
//!             /world/peers: its note (kind CROWD) on start, every 2 s, `leaving` on a clean stop
//! Serves nothing. Calls nothing.
//!
//! `walkers`: JSON, `[{"id", "path": [[x, y], ...], "speed", "start_after", "then"}]`, map
//! frame. `cones`: JSON, `[[x, y], ...]`. GO is the moment the crowd starts: a walker
//! appears `start_after` s later. The physics is `peer-core` (`Walker`, `Still`).
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/crowd/health (DiagnosticArray, 1 Hz).

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::{Duration, Instant},
};

use anyhow::{anyhow, Context as _, Result};
use kept_param::Keep as _;
use peer_core::body::{Body, BodyKind, Message, Seconds, Shape, Size, State};
use peer_core::map_id::{Datum, MapId};
use peer_core::physics::{BodyPhysics, Still, Then, Walker};
use peer_core::table::{Accept, Note, PeerKind, Rules, Table};
use peer_node::{
    bodies_qos, boot, discovery, list, message_msg, note_from, note_msg, peers_qos, wall,
    world_plan, CONTRACT, WORLD_BODIES, WORLD_PEERS,
};
use rclrs::*;
use ros_env::aav_interfaces::msg::{PeerInfo, WorldBodies};
use serde::Deserialize;
use watch_rclrs::Watch;

const TICK: Duration = Duration::from_millis(50);

#[derive(Deserialize)]
struct WalkerSpec {
    id: String,
    path: Vec<(f64, f64)>,
    speed: f64,
    #[serde(default)]
    start_after: f64,
    #[serde(default = "back")]
    then: String,
}

fn back() -> String {
    "back".into()
}

/// One body the crowd owns, and its physics.
struct Owned {
    id: String,
    kind: BodyKind,
    shape: Shape,
    size: Size,
    physics: Box<dyn BodyPhysics + Send>,
}

fn crowd(peer: &str, walkers: &str, cones: &str) -> Result<Vec<Owned>> {
    let walkers: Vec<WalkerSpec> = if walkers.trim().is_empty() {
        Vec::new()
    } else {
        serde_json::from_str(walkers).context("walkers: JSON")?
    };
    let cones: Vec<(f64, f64)> = if cones.trim().is_empty() {
        Vec::new()
    } else {
        serde_json::from_str(cones).context("cones: JSON")?
    };
    let mut owned = Vec::new();
    for w in walkers {
        let then = Then::from_word(&w.then).ok_or_else(|| anyhow!("{}: then {}", w.id, w.then))?;
        let walker = Walker::new(w.path, w.speed, Seconds(w.start_after), then)
            .map_err(|e| anyhow!("{}: {e}", w.id))?;
        owned.push(Owned {
            id: format!("{peer}/{}", w.id),
            kind: BodyKind::Person,
            shape: Shape::Cylinder,
            size: Size::PERSON,
            physics: Box::new(walker),
        });
    }
    for (i, (x, y)) in cones.into_iter().enumerate() {
        owned.push(Owned {
            id: format!("{peer}/cone-{}", i + 1),
            kind: BodyKind::Cone,
            shape: Shape::Cylinder,
            size: Size::CONE,
            physics: Box::new(Still(State::at(x, y, 0.0))),
        });
    }
    Ok(owned)
}

fn main() -> Result<()> {
    // Only for its parameters: this context joins nothing (ros.sh --local keeps it here).
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("crowd")?;
    let watch = Watch::new(&node)?;
    let text = |name: &str, default: &str| -> Result<Arc<str>> {
        Ok(node
            .declare_parameter(name)
            .default(Arc::from(default))
            .read_only()?
            .keep())
    };
    let number = |name: &str, default: f64| -> Result<f64> {
        Ok(node
            .declare_parameter(name)
            .default(default)
            .read_only()?
            .keep())
    };
    let peer = text("peer", "")?.to_string();
    if !peer.contains('/') {
        return Err(anyhow!("peer:={peer:?}: '<computer>/<name>'"));
    }
    let colour = text("colour", "#911eb4")?.to_string();
    let map_id = text("map_id", "")?.to_string();
    let datum = Datum {
        lat: number("datum_lat", 0.0)?,
        lon: number("datum_lon", 0.0)?,
    };
    let mut owned = crowd(&peer, &text("walkers", "")?, &text("cones", "")?)?;
    let domain = u8::try_from(
        node.declare_parameter("world_domain")
            .default(101)
            .read_only()?
            .keep(),
    )
    .map_err(|_| anyhow!("world_domain"))?;
    let plan = world_plan(
        domain,
        discovery(&text("world_range", "LOCALHOST")?)?,
        list(&text("world_peers", "")?),
    )?;
    let logger = node.logger().clone();
    drop(node);

    let world_context = world_ros::open_context(&plan)?;
    let mut world = world_context.create_basic_executor();
    let world_node = world_ros::plan_node(&world, &plan, "crowd")?;
    let table = Arc::new(Mutex::new(Table::new(Rules {
        own_peer: peer.clone(),
        datum,
        map_id: MapId::parse(&map_id),
        accept: Accept::Everyone,
    })));
    let _notes = {
        let table = Arc::clone(&table);
        world_node.create_subscription(
            peers_qos(WORLD_PEERS),
            watch.sub(WORLD_PEERS, move |m: PeerInfo| {
                let _ = table
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .hear_note(note_from(&m), wall());
            }),
        )?
    };
    let bodies_out = world_node.create_publisher::<WorldBodies>(bodies_qos(WORLD_BODIES))?;
    let notes_out = world_node
        .create_publisher::<PeerInfo>(WORLD_PEERS.keep_last(1).reliable().transient_local())?;
    log_info!(
        &logger,
        "crowd: {peer}, {} bodies, on the world domain {domain} ({:?})",
        owned.len(),
        plan.discovery
    );

    let stop = Arc::new(AtomicBool::new(false));
    let halting = Arc::clone(&stop);
    let commands = Arc::clone(world.commands());
    ctrlc::set_handler(move || {
        halting.store(true, Ordering::Relaxed);
        commands.halt_spinning();
    })?;
    let spinning = thread::spawn(move || {
        let _keep = world_node;
        for e in world.spin(SpinOptions::default()) {
            eprintln!("crowd: {e}");
        }
    });

    let me = boot();
    let note = |leaving: bool| Note {
        stamp: wall(),
        peer: peer.clone(),
        boot: me,
        kind: PeerKind::Crowd,
        map_id: map_id.clone(),
        datum,
        physics: "walker".into(),
        contract: CONTRACT,
        slow: false,
        leaving,
        pings: table.lock().unwrap_or_else(PoisonError::into_inner).pings(),
    };
    let mut last = Instant::now();
    let mut tick: u64 = 0;
    let mut seq: u32 = 0;
    while !stop.load(Ordering::Relaxed) {
        if tick.is_multiple_of(40) {
            let _ = notes_out.publish(note_msg(&note(false)));
        }
        let dt = Seconds(last.elapsed().as_secs_f64());
        last = Instant::now();
        let bodies: Vec<Body> = owned
            .iter_mut()
            .filter_map(|o| {
                o.physics.step(dt).map(|state| Body {
                    id: o.id.clone(),
                    kind: o.kind,
                    shape: o.shape,
                    size: o.size,
                    state,
                    colour: colour.clone(),
                })
            })
            .collect();
        seq = seq.wrapping_add(1);
        let _ = bodies_out.publish(message_msg(&Message {
            stamp: wall(),
            peer: peer.clone(),
            boot: me,
            seq,
            map_id: map_id.clone(),
            bodies,
        }));
        tick += 1;
        thread::sleep(TICK);
    }
    let _ = notes_out.publish(note_msg(&note(true)));
    let _ = spinning.join();
    Ok(())
}
