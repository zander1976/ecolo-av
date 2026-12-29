//! The controller pick's ROS (the Garage, step 6): a node of its own, `web_pads`, only with
//! `--drive`, and never on the real car's domain.
//!
//! | Direction | Topic | Type |
//! |---|---|---|
//! | sub | `/drivers/joy/pads` | diagnostic_msgs/DiagnosticStatus: the controllers there, and the picked one |
//! | pub | `/drivers/joy/pick` | std_msgs/String: the page's pick |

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
use ros_env::{diagnostic_msgs::msg::DiagnosticStatus, std_msgs::msg::String as StringMsg};

use crate::pads::Shared;

/// Its node.
pub const NODE: &str = "web_pads";
/// One spin: a pick waits this long at most.
const SPIN: Duration = Duration::from_millis(100);

/// Starts it, until `stop`; `None` on the real car's domain.
///
/// # Errors
///
/// rclrs couldn't make the context or the node.
pub fn start_own(
    pads: Shared,
    stop: &Arc<AtomicBool>,
    domain: u8,
) -> Result<Option<JoinHandle<()>>> {
    if world_core::cars::Kind::of_domain(domain) == Some(world_core::cars::Kind::Real) {
        return Ok(None);
    }
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(NODE)?;
    let pick: Publisher<StringMsg> = node.create_publisher("/drivers/joy/pick")?;
    let heard = Arc::clone(&pads);
    let sub = node.create_subscription(
        "/drivers/joy/pads".qos(QoSProfile::topics_default().best_effort().keep_last(1)),
        move |m: DiagnosticStatus| {
            let there = m.values.into_iter().map(|v| v.key).collect();
            heard.lock().unwrap_or_else(PoisonError::into_inner).hear(
                m.message,
                there,
                Instant::now(),
            );
        },
    )?;
    let stop = Arc::clone(stop);
    Ok(Some(thread::Builder::new().name("pads".into()).spawn(
        move || {
            let _keep = (node, sub);
            while !stop.load(Ordering::SeqCst) {
                let _ = executor.spin(SpinOptions::default().timeout(SPIN));
                let picked = pads
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .take_pick();
                if let Some(data) = picked {
                    let _ = pick.publish(StringMsg { data });
                }
            }
        },
    )?))
}
