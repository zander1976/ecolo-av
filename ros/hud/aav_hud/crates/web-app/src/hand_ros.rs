//! Whose car it is: the ROS half ([`crate::hand`]), a node of its own, `web_hand`.
//!
//! | Direction | Name | Type |
//! |---|---|---|
//! | sub | `/safety/hand/kept`, `/safety/hand/only_talks` | std_msgs/Bool |
//! | sub | `/drivers/nav/cmd_vel` | geometry_msgs/TwistStamped: what navigation would do |
//! | calls | `/safety/hand/give_back` | std_srvs/Trigger |
//! | calls | `/safety/hand/set_only_talks` | std_srvs/SetBool |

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
use ros_env::{
    geometry_msgs::msg::TwistStamped,
    std_msgs::msg::Bool,
    std_srvs::srv::{
        SetBool, SetBool_Request, SetBool_Response, Trigger, Trigger_Request, Trigger_Response,
    },
};

use crate::hand::{Ask, Hand, Shared};

/// Its node.
pub const NODE: &str = "web_hand";
/// One spin: an ask waits this long at most.
const SPIN: Duration = Duration::from_millis(50);

fn tell(hand: &Shared, f: impl FnOnce(&mut Hand)) {
    f(&mut hand.lock().unwrap_or_else(PoisonError::into_inner));
}

fn answer(success: bool, message: String) -> Result<(), String> {
    if success {
        Ok(())
    } else {
        Err(message)
    }
}

/// Starts it, until `stop`.
///
/// # Errors
///
/// rclrs couldn't make the context or the node.
pub fn start_own(hand: Shared, stop: &Arc<AtomicBool>) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(NODE)?;
    let newest = || QoSProfile::topics_default().best_effort().keep_last(1);
    let h = Arc::clone(&hand);
    let kept = node.create_subscription("/safety/hand/kept".qos(newest()), move |m: Bool| {
        tell(&h, |h| h.hear_kept(m.data, Instant::now()));
    })?;
    let h = Arc::clone(&hand);
    let talks = node
        .create_subscription("/safety/hand/only_talks".qos(newest()), move |m: Bool| {
            tell(&h, |h| h.hear_talks(m.data, Instant::now()))
        })?;
    let h = Arc::clone(&hand);
    let would = node.create_subscription(
        "/drivers/nav/cmd_vel".qos(newest()),
        move |m: TwistStamped| {
            let command = [m.twist.linear.x, m.twist.angular.z];
            tell(&h, |h| h.hear_would(command, Instant::now()));
        },
    )?;
    let give_back = node.create_client::<Trigger>("/safety/hand/give_back")?;
    let only_talks = node.create_client::<SetBool>("/safety/hand/set_only_talks")?;
    let stop = Arc::clone(stop);
    Ok(thread::Builder::new().name("hand".into()).spawn(move || {
        let _keep = (node, kept, talks, would);
        while !stop.load(Ordering::SeqCst) {
            let _ = executor.spin(SpinOptions::default().timeout(SPIN));
            let ask = hand
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .take_ask();
            let Some(ask) = ask else {
                continue;
            };
            let h = Arc::clone(&hand);
            let sent = match ask {
                Ask::GiveBack => give_back
                    .call_then(&Trigger_Request::default(), move |r: Trigger_Response| {
                        tell(&h, |h| h.answered(answer(r.success, r.message.to_string())));
                    })
                    .map(drop),
                Ask::OnlyTalks | Ask::MayDrive => only_talks
                    .call_then(
                        &SetBool_Request {
                            data: ask == Ask::OnlyTalks,
                        },
                        move |r: SetBool_Response| {
                            tell(&h, |h| h.answered(answer(r.success, r.message.to_string())));
                        },
                    )
                    .map(drop),
            };
            if let Err(e) = sent {
                tell(&hand, |h| h.answered(Err(format!("not asked: {e}"))));
            }
        }
    })?)
}
