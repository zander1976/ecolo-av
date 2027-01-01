//! What the peer nodes share: messages to and from `peer-core`'s types, the wall clock,
//! the world domain's context and its QoS.

use std::time::{SystemTime, UNIX_EPOCH};

use anyhow::{anyhow, Result};
use peer_core::body::{Body, BodyKind, Message, Seconds, Shape, Size, State};
use peer_core::clock::Ping;
use peer_core::hints::{Degree, Hint, Warning};
use peer_core::map_id::Datum;
use peer_core::table::{Note, PeerKind};
use rclrs::*;
use ros_env::aav_interfaces::msg::{
    Body as BodyMsg, Hint as HintMsg, PeerInfo, Warning as WarningMsg, WorldBodies,
};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::geometry_msgs::msg::{Point, Pose, Quaternion, Twist, Vector3};
use world_core::guard::{Discovery, Plan};

/// The contract number every peer sends (`PeerInfo.contract`, section 1).
pub const CONTRACT: u8 = 1;
/// `/world/bodies`.
pub const WORLD_BODIES: &str = "/world/bodies";
/// `/world/peers`.
pub const WORLD_PEERS: &str = "/world/peers";

/// `/world/hints`.
pub const WORLD_HINTS: &str = "/world/hints";

/// The wall clock (UTC), seconds.
#[must_use]
pub fn wall() -> Seconds {
    Seconds(
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0.0, |d| d.as_secs_f64()),
    )
}

/// A `Time` from seconds.
#[must_use]
pub fn time(t: Seconds) -> Time {
    let whole = t.0.floor();
    Time {
        sec: whole as i32,
        nanosec: ((t.0 - whole) * 1e9).clamp(0.0, 999_999_999.0) as u32,
    }
}

/// Seconds from a `Time`.
#[must_use]
pub fn seconds(t: &Time) -> Seconds {
    Seconds(f64::from(t.sec) + f64::from(t.nanosec) * 1e-9)
}

/// Yaw from a quaternion (level bodies).
#[must_use]
pub fn yaw_of(q: &Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

/// A level pose at (x, y, z), heading `yaw`.
#[must_use]
pub fn pose(x: f64, y: f64, z: f64, yaw: f64) -> Pose {
    let half = yaw / 2.0;
    Pose {
        position: Point { x, y, z },
        orientation: Quaternion {
            x: 0.0,
            y: 0.0,
            z: half.sin(),
            w: half.cos(),
        },
    }
}

/// A body from its message.
#[must_use]
pub fn body_from(m: &BodyMsg) -> Body {
    Body {
        id: m.id.clone(),
        kind: BodyKind::from_code(m.kind),
        shape: Shape::from_code(m.shape),
        size: size_from(&m.size),
        state: state_from(&m.pose, &m.twist),
        colour: m.colour.clone(),
    }
}

/// A body's message.
#[must_use]
pub fn body_msg(b: &Body) -> BodyMsg {
    let s = &b.state;
    BodyMsg {
        id: b.id.clone(),
        kind: b.kind.code(),
        shape: b.shape.code(),
        size: size_msg(&b.size),
        pose: pose(s.x, s.y, s.z, s.yaw),
        twist: twist_msg(s),
        colour: b.colour.clone(),
    }
}

/// Where a thing is and how it moves, from its messages.
fn state_from(at: &Pose, moves: &Twist) -> State {
    State {
        x: at.position.x,
        y: at.position.y,
        z: at.position.z,
        yaw: yaw_of(&at.orientation),
        vx: moves.linear.x,
        vy: moves.linear.y,
        vz: moves.linear.z,
        wz: moves.angular.z,
    }
}

fn size_from(m: &Vector3) -> Size {
    Size {
        length: m.x,
        width: m.y,
        height: m.z,
    }
}

fn size_msg(s: &Size) -> Vector3 {
    Vector3 {
        x: s.length,
        y: s.width,
        z: s.height,
    }
}

fn twist_msg(s: &State) -> Twist {
    Twist {
        linear: Vector3 {
            x: s.vx,
            y: s.vy,
            z: s.vz,
        },
        angular: Vector3 {
            x: 0.0,
            y: 0.0,
            z: s.wz,
        },
    }
}

/// A hint from its message, its stamp put on our clock (`ahead`: how far the sender's is
/// ahead of it). `None`: passed on too often.
#[must_use]
pub fn hint_from(m: &HintMsg, ahead: Seconds) -> Option<Hint> {
    Some(Hint {
        observer: m.observer.clone(),
        number: m.number,
        kind: BodyKind::from_code(m.kind),
        seen_at: Seconds(seconds(&m.seen_at).0 - ahead.0),
        state: state_from(&m.pose, &m.twist),
        size: size_from(&m.size),
        sigma: f64::from(m.position_sigma),
        confidence: f64::from(m.confidence),
        degree: Degree::from_hops(m.hops)?,
    })
}

/// A hint's message.
#[must_use]
pub fn hint_msg(h: &Hint) -> HintMsg {
    let s = &h.state;
    HintMsg {
        observer: h.observer.clone(),
        number: h.number,
        kind: h.kind.code(),
        seen_at: time(h.seen_at),
        pose: pose(s.x, s.y, s.z, s.yaw),
        twist: twist_msg(s),
        size: size_msg(&h.size),
        position_sigma: h.sigma as f32,
        confidence: h.confidence as f32,
        hops: h.degree.hops(),
    }
}

/// A warning's message.
#[must_use]
pub fn warning_msg(w: &Warning) -> WarningMsg {
    let s = &w.state;
    WarningMsg {
        number: w.number,
        kind: w.kind.code(),
        pose: pose(s.x, s.y, s.z, s.yaw),
        twist: twist_msg(s),
        size: size_msg(&w.size),
        position_sigma: w.sigma as f32,
        trust: w.trust as f32,
        // As people say it: the first is my own eyes.
        degree: w.degree.hops() + 2,
        age: w.age.0 as f32,
        observers: w.observers.clone(),
        empty: w.empty as f32,
    }
}

/// One peer's bodies from its message.
#[must_use]
pub fn message_from(m: &WorldBodies) -> Message {
    Message {
        stamp: seconds(&m.stamp),
        peer: m.peer.clone(),
        boot: m.boot,
        seq: m.seq,
        map_id: m.map_id.clone(),
        bodies: m.bodies.iter().map(body_from).collect(),
    }
}

/// One peer's bodies as a message.
#[must_use]
pub fn message_msg(m: &Message) -> WorldBodies {
    WorldBodies {
        stamp: time(m.stamp),
        peer: m.peer.clone(),
        boot: m.boot,
        seq: m.seq,
        map_id: m.map_id.clone(),
        bodies: m.bodies.iter().map(body_msg).collect(),
    }
}

/// A peer's note from its message.
#[must_use]
pub fn note_from(m: &PeerInfo) -> Note {
    let pings = m
        .ping_peer
        .iter()
        .zip(&m.ping_sent)
        .zip(&m.ping_heard)
        .map(|((peer, sent), heard)| Ping {
            peer: peer.clone(),
            sent: seconds(sent),
            heard: seconds(heard),
        })
        .collect();
    Note {
        stamp: seconds(&m.stamp),
        peer: m.peer.clone(),
        boot: m.boot,
        kind: PeerKind::from_code(m.kind),
        map_id: m.map_id.clone(),
        datum: Datum {
            lat: m.datum_lat,
            lon: m.datum_lon,
        },
        physics: m.physics.clone(),
        contract: m.contract,
        slow: m.slow,
        leaving: m.leaving,
        pings,
    }
}

/// A note as a message.
#[must_use]
pub fn note_msg(n: &Note) -> PeerInfo {
    PeerInfo {
        stamp: time(n.stamp),
        peer: n.peer.clone(),
        boot: n.boot,
        kind: n.kind.code(),
        map_id: n.map_id.clone(),
        datum_lat: n.datum.lat,
        datum_lon: n.datum.lon,
        physics: n.physics.clone(),
        contract: n.contract,
        slow: n.slow,
        leaving: n.leaving,
        ping_peer: n.pings.iter().map(|p| p.peer.clone()).collect(),
        ping_sent: n.pings.iter().map(|p| time(p.sent)).collect(),
        ping_heard: n.pings.iter().map(|p| time(p.heard)).collect(),
    }
}

/// A boot number: random enough that a restart is a new boot.
#[must_use]
pub fn boot() -> u32 {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.subsec_nanos());
    nanos ^ std::process::id().rotate_left(16)
}

/// The world domain's discovery: `LOCALHOST` (one computer, a test) or `SUBNET`.
///
/// # Errors
///
/// Any other word.
pub fn discovery(word: &str) -> Result<Discovery> {
    match word {
        "LOCALHOST" => Ok(Discovery::Localhost),
        "SUBNET" => Ok(Discovery::Subnet),
        other => Err(anyhow!("world_range: LOCALHOST or SUBNET, not {other:?}")),
    }
}

/// A comma-separated list, blanks dropped.
#[must_use]
pub fn list(text: &str) -> Vec<String> {
    text.split(',')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .collect()
}

/// Refuse to start on the real car's domain. Called before any ROS: a program for virtual
/// cars never joins that domain, not even to say no.
///
/// # Errors
///
/// `ROS_DOMAIN_ID` is the real car's; `because` ends the sentence.
pub fn refuse_the_real_cars_domain(because: &str) -> Result<()> {
    let own = std::env::var("ROS_DOMAIN_ID")
        .ok()
        .and_then(|d| d.trim().parse().ok())
        .unwrap_or(0);
    if world_core::cars::Kind::of_domain(own) == Some(world_core::cars::Kind::Real) {
        return Err(anyhow!("domain {own} is the real car's: {because}"));
    }
    Ok(())
}

/// The world domain's plan on `domain` (101, or a test's), checked by the guard.
///
/// # Errors
///
/// The guard refuses it.
pub fn world_plan(domain: u8, range: Discovery, peers: Vec<String>) -> Result<Plan> {
    let plan = Plan::world_on(domain, range, peers);
    plan.check().map_err(|e| anyhow!("{e:?}"))?;
    Ok(plan)
}

/// `/world/bodies`' QoS: best-effort, volatile, depth 64 (section 1).
#[must_use]
pub fn bodies_qos(topic: &str) -> PrimitiveOptions<'_> {
    topic.keep_last(64).best_effort().volatile()
}

/// `/world/peers`' QoS: reliable, transient local; a reader keeps 64 (one per writer).
#[must_use]
pub fn peers_qos(topic: &str) -> PrimitiveOptions<'_> {
    topic.keep_last(64).reliable().transient_local()
}
