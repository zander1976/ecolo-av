//! mock_battery: the bench's battery, a steady drain (bench mode; Ravensim borrows it).
//!
//! The Python node's port (`aav_bench` sensors.py, until 17 Dec), with its node name,
//! parameters, topic, QoS and fields.
//!
//! Publishes   /vehicle/battery  sensor_msgs/BatteryState, 1 Hz on the node's clock,
//!                               base_link: the voltage from full to empty over `hours`,
//!                               the percentage from it, DISCHARGING, present
//!             /system/source    aav_interfaces/DataSource, latched, once: battery
//!                               (/vehicle/battery) is BENCH, or SIM with source sim
//! Parameters  full_voltage (50.9 V), empty_voltage (46.0 V), hours (2.0), source (bench;
//!             sim: Ravensim borrowing it, sim.launch.py esp32:=true). Never REAL.
//! No services, no calls.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/mock_battery/health (DiagnosticArray, 1 Hz).

use std::time::Duration;

use anyhow::{bail, Result};
use car_timer::CarTime;
use rclrs::*;
use ros_env::sensor_msgs::msg::BatteryState;
use sim_node::{announce, now_stamp, spin, Source};
use sim_parts::battery;
use watch_rclrs::Watch;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("mock_battery")?;
    let watch = Watch::new(&node)?;
    let full_p: ReadOnlyParameter<f64> = node
        .declare_parameter("full_voltage")
        .default(50.9)
        .read_only()?;
    let empty_p: ReadOnlyParameter<f64> = node
        .declare_parameter("empty_voltage")
        .default(46.0)
        .read_only()?;
    let hours_p: ReadOnlyParameter<f64> =
        node.declare_parameter("hours").default(2.0).read_only()?;
    let (full, empty, hours) = (full_p.get(), empty_p.get(), hours_p.get());
    if !(hours > 0.0 && full > empty) {
        bail!(
            "hours:={hours} must be above 0, and full_voltage:={full} above empty_voltage:={empty}"
        );
    }
    let (source, _source_p) = Source::declare(
        &node,
        "bench",
        &[("bench", Source::Bench), ("sim", Source::Sim)],
    )?;

    let publisher = node.create_publisher::<BatteryState>("/vehicle/battery")?;
    let start = node.get_clock().now().nsec;
    let ticking = node.clone();
    let _timer = node.create_timer_repeating(
        Duration::from_secs(1).car_time(&node),
        watch.timer("tick", Duration::from_secs(1), move || {
            let now = ticking.get_clock().now().nsec;
            let driven = (now - start) as f64 / 3.6e12;
            let mut msg = BatteryState::default();
            msg.header.stamp = now_stamp(&ticking);
            msg.header.frame_id = "base_link".into();
            let volts = battery::voltage(driven, full, empty, hours);
            msg.voltage = volts as f32;
            msg.percentage = battery::percentage(volts, full, empty) as f32;
            msg.current = f32::NAN;
            msg.charge = f32::NAN;
            msg.capacity = f32::NAN;
            msg.design_capacity = f32::NAN;
            msg.power_supply_status = BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
            msg.present = true;
            if let Err(e) = publisher.publish(msg) {
                log_warn!(ticking.logger(), "the battery: {e}");
            }
        }),
    )?;
    let _announced = announce(
        &node,
        "/system/source",
        source,
        &[("battery", "/vehicle/battery")],
    )?;
    spin(executor)
}
