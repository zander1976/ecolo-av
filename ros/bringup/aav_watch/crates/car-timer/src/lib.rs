//! The clock a node's timers follow.
//!
//! A timer on the node's clock follows the wall clock on the car, and the wall clock can
//! jump (chrony, a GPS fix, a person setting the date). Back by 20 s, such a timer stays
//! silent for 20 s: the watchdogs stop watching, and the bridge leaves the ESP32 holding
//! its last throttle. So a car node's timers run on the steady clock. With `use_sim_time`
//! they still follow the simulator's clock, which may pause or run slowly.
//!
//! ```ignore
//! use car_timer::CarTime;
//! node.create_timer_repeating(period.car_time(&node), move || { ... })?;
//! ```
//!
//! `tools/tests/test_timer_clocks.py` keeps every node on it.

use std::time::Duration;

use rclrs::{ClockType, IntoTimerOptions, NodeState, TimerOptions};

/// A timer's period on the clock a car node should follow.
pub trait CarTime {
    /// This period on the steady clock, or on the simulator's when `node` runs with
    /// `use_sim_time`.
    fn car_time(self, node: &NodeState) -> TimerOptions<'static>;
}

impl CarTime for Duration {
    fn car_time(self, node: &NodeState) -> TimerOptions<'static> {
        match node.get_clock().clock_type() {
            ClockType::RosTime => self.node_time(),
            ClockType::SystemTime | ClockType::SteadyTime => self.steady_time(),
        }
    }
}

#[cfg(test)]
mod tests {
    use rclrs::{Context, CreateBasicExecutor, InitOptions, TimerClock};

    use super::*;

    fn clock_with(args: &[&str]) -> TimerClock<'static> {
        let args = args.iter().map(|a| (*a).to_string());
        let context = Context::new(args, InitOptions::default()).expect("a context");
        let node = context
            .create_basic_executor()
            .create_node("car_timer_test")
            .expect("a node");
        Duration::from_millis(20).car_time(&node).clock
    }

    #[test]
    fn on_the_car_a_timer_ignores_the_wall_clock() {
        assert!(matches!(clock_with(&[]), TimerClock::SteadyTime));
    }

    #[test]
    fn in_the_simulator_a_timer_follows_its_clock() {
        let sim = ["--ros-args", "-p", "use_sim_time:=true"];
        assert!(matches!(clock_with(&sim), TimerClock::NodeTime));
    }
}
