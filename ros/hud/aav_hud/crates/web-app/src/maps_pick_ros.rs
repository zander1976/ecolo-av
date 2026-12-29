//! Which maps the nodes loaded, from ROS (TODO T4): a node of its own, `web_place`. It only
//! listens.
//!
//! | Direction | Topic | Type |
//! |---|---|---|
//! | sub | `/system/maps_loaded` (latched) | diagnostic_msgs/DiagnosticStatus: one node's map, said once it has it |
//! | sub | `/drivers/nav/navigator/status` | diagnostic_msgs/DiagnosticStatus: is a goal running |

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, PoisonError,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::Result;
use rclrs::*;
use ros_env::diagnostic_msgs::msg::DiagnosticStatus;

use crate::maps_pick::{Loaded, Shared};

/// Its node.
pub const NODE: &str = "web_place";
/// One spin: how long the thread takes to notice the stop.
const SPIN: Duration = Duration::from_millis(100);

/// Starts it, until `stop`.
///
/// # Errors
///
/// rclrs couldn't make the context or the node.
pub fn start_own(picker: &Shared, stop: &Arc<AtomicBool>) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(NODE)?;
    let heard = Arc::clone(picker);
    let maps = node.create_subscription(
        "/system/maps_loaded".qos(
            QoSProfile::topics_default()
                .reliable()
                .transient_local()
                .keep_last(20),
        ),
        move |m: DiagnosticStatus| {
            let path = m.values.into_iter().find(|v| v.key == "path");
            heard.lock().unwrap_or_else(PoisonError::into_inner).hear(
                m.name,
                Loaded {
                    node: m.hardware_id,
                    path: path.map(|v| v.value).unwrap_or_default(),
                    what: m.message,
                    ok: m.level == DiagnosticStatus::OK,
                },
            );
        },
    )?;
    let heard = Arc::clone(picker);
    let goal = node.create_subscription(
        "/drivers/nav/navigator/status"
            .qos(QoSProfile::topics_default().best_effort().keep_last(1)),
        move |m: DiagnosticStatus| {
            let step = m.values.into_iter().find(|v| v.key == "step");
            heard
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .hear_goal(step.map_or(m.message, |v| v.value), Instant::now());
        },
    )?;
    let stop = Arc::clone(stop);
    Ok(thread::Builder::new().name("place".into()).spawn(move || {
        let _keep = (node, maps, goal);
        while !stop.load(Ordering::SeqCst) {
            let _ = executor.spin(SpinOptions::default().timeout(SPIN));
        }
    })?)
}
