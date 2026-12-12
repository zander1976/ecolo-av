//! One rclrs context per watched domain, made from its [`Plan`] (world-core's guard) and
//! nothing else: the world sim's (`aav_world`) and `aav_web`'s extra domains (the screens in
//! the browser, step 2). No Bevy and no message types.
//!
//! | Function | Makes |
//! |---|---|
//! | [`open_context`] | a context on the plan's domain, with the plan's discovery range |
//! | [`plan_node`] | a node in it: rosout and parameter services as the plan says (off), no global arguments |
//! | [`qos`] | a topic's QoS, from the plan: `None` if the plan has no such subscription |
//! | [`publisher_qos`] | a publisher's QoS (latched): `None` if the plan has no such publisher (the real car's has none) |
//!
//! rcl reads `ROS_AUTOMATIC_DISCOVERY_RANGE` at each context's start (and Cyclone DDS makes
//! one DDS domain per domain id, with that range: DQ5, measured 3 Dec), so the range is put
//! in the process's environment only while a context starts, behind one lock. Open every
//! context before other threads start ROS (`aav_web` opens them before its feed and before
//! tokio): another thread's own `Context::new` reads the same environment.

use std::sync::{Mutex, PoisonError};

use rclrs::{
    Context, Executor, InitOptions, IntoNodeOptions as _, Node, NodeOptions, QoSProfile, RclrsError,
};
use world_core::guard::{Discovery, Durability, Plan, Reliability, When};

/// The environment variable rcl reads at each context's start.
const RANGE: &str = "ROS_AUTOMATIC_DISCOVERY_RANGE";
/// Static peers reach other computers whatever the range says (as `tools/ros.sh --local`).
const PEERS: &str = "ROS_STATIC_PEERS";

/// The environment is the process's: one context made at a time.
static ENVIRONMENT: Mutex<()> = Mutex::new(());

/// A context on the plan's domain, with the plan's discovery range. The range is put in the
/// environment only while rcl starts the context, then put back as it was.
pub fn open_context(plan: &Plan) -> Result<Context, RclrsError> {
    let _one = ENVIRONMENT.lock().unwrap_or_else(PoisonError::into_inner);
    let range = std::env::var_os(RANGE);
    let peers = std::env::var_os(PEERS);
    std::env::set_var(RANGE, plan.discovery.env_value());
    if plan.discovery == Discovery::Localhost {
        std::env::remove_var(PEERS);
    }
    let context = Context::new(
        std::iter::empty::<String>(),
        InitOptions::new().with_domain_id(Some(usize::from(plan.domain))),
    );
    match range {
        Some(value) => std::env::set_var(RANGE, value),
        None => std::env::remove_var(RANGE),
    }
    if let Some(value) = peers {
        std::env::set_var(PEERS, value);
    }
    context
}

/// A node named `name`, as the plan allows: rosout and parameter services as it says (off),
/// and none of the process's own `--ros-args` (a launch's remaps are its own node's).
pub fn plan_node(executor: &Executor, plan: &Plan, name: &str) -> Result<Node, RclrsError> {
    executor.create_node(node_options(plan, name))
}

/// The options [`plan_node`] makes a node with (for a node made through an executor's
/// commands while it spins).
pub fn node_options<'a>(plan: &Plan, name: &'a str) -> NodeOptions<'a> {
    NodeOptions::new(name)
        .use_global_arguments(false)
        .enable_rosout(plan.rosout)
        .start_parameter_services(plan.parameter_services)
}

/// A topic's QoS, from the plan. `None`: the plan has no such subscription.
pub fn qos(plan: &Plan, topic: &str) -> Option<QoSProfile> {
    let s = plan.held(When::Attached).find(|s| s.topic == topic)?;
    let base = match s.durability {
        Durability::TransientLocal => QoSProfile::topics_default().keep_last(1).transient_local(),
        Durability::Volatile => QoSProfile::topics_default().keep_last(2).volatile(),
    };
    Some(match s.reliability {
        Reliability::BestEffort => base.best_effort(),
        Reliability::Reliable => base.reliable(),
    })
}

/// A publisher's QoS, from the plan: latched (reliable, transient local, depth 1), as the
/// world sim's only one, the sky, is. `None`: the plan has no such publisher, and the real
/// car's plan has none at all (`Plan::check`).
pub fn publisher_qos(plan: &Plan, topic: &str) -> Option<QoSProfile> {
    if plan.check().is_err() || !plan.publishers.contains(&topic) {
        return None;
    }
    Some(
        QoSProfile::topics_default()
            .keep_last(1)
            .reliable()
            .transient_local(),
    )
}
