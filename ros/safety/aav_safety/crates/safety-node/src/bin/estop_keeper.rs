//! estop_keeper: the one owner of the e-stop (the audit, 23 Dec, row 1.3). A press
//! latches it; only a person's clear lets go; it is said ten times a second, so a node
//! that restarts hears it again, and silence means stopped (twist_mux's estop_state lock).
//!
//! Subscribes  /safety/estop            std_msgs/Bool: true = a press (every e-stop button
//!                                      as before); false is ignored, logged
//!             /drivers/joy/joy         sensor_msgs/Joy: the deadman (joy_enable_button)
//!             /vehicle/rc              aav_interfaces/RcSticks: the RC's mode switch
//!             /drivers/joy/cmd_vel, /drivers/rc/cmd_vel
//!                                      geometry_msgs/TwistStamped: that they still come
//! Publishes   /safety/estop/state      std_msgs/Bool, at rate_hz and on each change: true
//!                                      while pressed. twist_mux's estop_state lock (255,
//!                                      0.5 s: silence locks), ego and the bridges
//!             /safety/hand/lock        std_msgs/Bool, at rate_hz: true once a person who
//!                                      held the car is lost, not let go: the joystick
//!                                      unplugged, or the nodes behind it or the RC dead.
//!                                      twist_mux's hand_lost lock (61): every program held
//!                                      until the person holds and lets go, or clears it
//! Serves      /safety/estop/clear      std_srvs/Trigger: a person clears it (pixi run
//!                                      clear estop); refused within still_pressed s of a
//!                                      press. It clears the lost hand too
//! Parameters  rate_hz (10), still_pressed (s, 1.0), state_file ('' = not kept: a restart
//!             starts clear; the real car sets one, so a restart remembers a press). The
//!             rule is safety-core's estop module.
//!             joy_enable_button (0, as teleop_twist_joy.yaml's), hand_quiet (s, 0.3:
//!             under twist_mux's 0.5): safety-core's hand module.
//!
//! Times come from the steady clock.

use std::any::Any;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::{bail, Result};
use car_timer::CarTime;
use rclrs::*;
use ros_env::aav_interfaces::msg::RcSticks;
use ros_env::geometry_msgs::msg::TwistStamped;
use ros_env::sensor_msgs::msg::Joy;
use ros_env::std_msgs::msg::Bool;
use ros_env::std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response};
use safety_core::estop::{Estop, Heard};
use safety_core::hand::Hand;
use safety_node::{lock, run, Params};

struct Keeper {
    estop: Estop,
    start: Instant,
    file: Option<PathBuf>,
    logger: Logger,
    out: Publisher<Bool>,
    joy: Hand,
    rc: Hand,
    hand_was: bool,
    hand_out: Publisher<Bool>,
}

impl Keeper {
    fn now(&self) -> f64 {
        self.start.elapsed().as_secs_f64()
    }

    fn say(&self) {
        if let Err(e) = self.out.publish(Bool {
            data: self.estop.pressed(),
        }) {
            log_warn!(
                self.logger.throttle(Duration::from_secs(2)),
                "/safety/estop/state: {e}"
            );
        }
    }

    /// Say whether a person who held the car is lost; log each change.
    fn say_hand(&mut self) {
        let now = self.now();
        let (joy, rc) = (self.joy.lost(now), self.rc.lost(now));
        let lost = joy || rc;
        if lost != self.hand_was {
            if lost {
                log_error!(
                    &self.logger,
                    "{} was lost while a person held the car: the programs are held until they \
                     hold it and let go, or clear it (pixi run clear estop)",
                    if joy { "the joystick" } else { "the RC" }
                );
            } else {
                log_warn!(&self.logger, "the person is back: the programs may drive");
            }
            self.hand_was = lost;
        }
        if let Err(e) = self.hand_out.publish(Bool { data: lost }) {
            log_warn!(
                self.logger.throttle(Duration::from_secs(2)),
                "/safety/hand/lock: {e}"
            );
        }
    }

    fn save(&self) {
        let Some(file) = &self.file else {
            return;
        };
        if let Some(dir) = file.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        if let Err(e) = std::fs::write(file, self.estop.saved()) {
            log_error!(&self.logger, "{}: {e}", file.display());
        }
    }

    fn heard(&mut self, data: bool) {
        let was = self.estop.pressed();
        let now = self.now();
        match self.estop.heard(now, data) {
            Heard::Pressed => {
                if !was {
                    log_warn!(
                        &self.logger,
                        "E-STOP pressed: held until a person clears it"
                    );
                    self.save();
                    self.say();
                }
            }
            Heard::IgnoredFalse => log_warn!(
                self.logger.throttle(Duration::from_secs(5)),
                "a false on /safety/estop: ignored (a person clears it: pixi run clear estop)"
            ),
        }
    }

    fn clear(&mut self) -> Trigger_Response {
        let now = self.now();
        match self.estop.clear(now) {
            Ok(()) => {
                log_warn!(&self.logger, "e-stop cleared by a person");
                self.save();
                self.say();
                self.joy.clear();
                self.rc.clear();
                self.say_hand();
                Trigger_Response {
                    success: true,
                    message: "e-stop cleared".into(),
                }
            }
            Err(why) => {
                log_error!(&self.logger, "clear refused: {why}");
                Trigger_Response {
                    success: false,
                    message: why.to_string(),
                }
            }
        }
    }
}

fn start(node: &Node) -> Result<Vec<Box<dyn Any>>> {
    let mut p = Params::new(node);
    let rate = p.number("rate_hz", 10.0)?;
    if rate.is_nan() || rate <= 0.0 {
        bail!("rate_hz:={rate}: a rate must be above 0 Hz");
    }
    let still_pressed = p.number("still_pressed", 1.0)?;
    let state_file = p.text("state_file", "")?;
    let quiet = p.number("hand_quiet", 0.3)?;
    if quiet.is_nan() || quiet <= 0.0 {
        bail!("hand_quiet:={quiet}: a time must be above 0 s");
    }
    let button = p.number("joy_enable_button", 0.0)?;
    if button < 0.0 || button.fract() != 0.0 {
        bail!("joy_enable_button:={button}: a button's number, 0 or more");
    }
    let button = button as usize;
    let mut keep = p.into_keep();
    let file = (!state_file.is_empty()).then(|| {
        let path = match state_file.strip_prefix("~/") {
            Some(rest) => std::env::var_os("HOME").map_or_else(
                || PathBuf::from(&state_file),
                |home| PathBuf::from(home).join(rest),
            ),
            None => PathBuf::from(&state_file),
        };
        path
    });
    let mut estop = Estop::new(still_pressed);
    let logger = node.logger().clone();
    if let Some(file) = &file {
        if let Ok(text) = std::fs::read_to_string(file) {
            estop.restore(&text);
            if estop.pressed() {
                log_warn!(
                    &logger,
                    "the e-stop was pressed before this restart ({}): still held",
                    file.display()
                );
            }
        }
    }
    let me = Arc::new(Mutex::new(Keeper {
        estop,
        start: Instant::now(),
        file,
        logger,
        out: node.create_publisher("/safety/estop/state")?,
        joy: Hand::new(quiet),
        rc: Hand::new(quiet),
        hand_was: false,
        hand_out: node.create_publisher("/safety/hand/lock")?,
    }));
    let m = Arc::clone(&me);
    keep.push(Box::new(
        node.create_subscription("/safety/estop", move |msg: Bool| lock(&m).heard(msg.data))?,
    ));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_service::<Trigger, _>(
        "/safety/estop/clear",
        move |_: Trigger_Request| lock(&m).clear(),
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_timer_repeating(
        Duration::from_secs_f64(1.0 / rate).car_time(node),
        move || {
            let mut k = lock(&m);
            k.say();
            k.say_hand();
        },
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/drivers/joy/joy",
        move |msg: Joy| {
            let mut k = lock(&m);
            let now = k.now();
            k.joy
                .says(now, msg.buttons.get(button).is_some_and(|&b| b != 0));
        },
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/drivers/joy/cmd_vel",
        move |_: TwistStamped| {
            let mut k = lock(&m);
            let now = k.now();
            k.joy.commands(now);
        },
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/vehicle/rc",
        move |msg: RcSticks| {
            let mut k = lock(&m);
            let now = k.now();
            match msg.mode_switch {
                RcSticks::SWITCH_RC_VIA_ROS => k.rc.says(now, true),
                // No signal: where the switch is, nobody knows. rc_driver holds a stop.
                RcSticks::SWITCH_NONE => {}
                _ => k.rc.handed_over(now),
            }
        },
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_subscription(
        "/drivers/rc/cmd_vel",
        move |_: TwistStamped| {
            let mut k = lock(&m);
            let now = k.now();
            k.rc.commands(now);
        },
    )?));
    keep.push(Box::new(me));
    Ok(keep)
}

fn main() -> Result<()> {
    run("estop_keeper", start)
}
