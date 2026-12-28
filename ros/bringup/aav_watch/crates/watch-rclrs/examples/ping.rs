//! ping: one node sends `watch_ping` at 50 Hz and takes it back, both watched and traced:
//! does the trace's publish sit next to DDS's source stamp, so `watch-trace merge` draws
//! the arrow? (docs/designs/2026-12-21_watching-ros.md, step 4)
//!
//! ROS_DOMAIN_ID=213 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
//!   cargo run --example ping -- --ros-args -p trace:=true -p trace_dir:=/tmp/ping
//! then: watch-trace merge /tmp/ping > ping.json  (it says how many takes were joined)
//!
//! Publishes watch_ping (std_msgs/String); subscribes the same. Stops after 3 s.

use std::sync::Arc;
use std::time::Duration;

use rclrs::{Context, CreateBasicExecutor, IntoTimerOptions, RclrsErrorFilter, SpinOptions};
use ros_env::std_msgs::msg::String as Text;
use watch_rclrs::Watch;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("watch_ping")?;
    let watch = Watch::new(&node)?;
    let publisher = node.create_publisher::<Text>("watch_ping")?;
    let _sub = node.create_subscription("watch_ping", watch.sub("watch_ping", |_m: Text| {}))?;
    let period = Duration::from_millis(20);
    let sent = watch.clone();
    let _timer = node.create_timer_repeating(
        period.steady_time(),
        watch.timer("ping", period, move || {
            if publisher
                .publish(Text {
                    data: "ping".into(),
                })
                .is_ok()
            {
                sent.published("watch_ping");
            }
        }),
    )?;
    let commands = Arc::clone(executor.commands());
    std::thread::spawn(move || {
        std::thread::sleep(Duration::from_secs(3));
        commands.halt_spinning();
    });
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
