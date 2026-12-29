//! pad_link: a controller plugged into any computer drives this virtual car, once a person
//! picks it (the Garage, step 6; `docs/designs/2026-12-28_the-garage.md`, 4).
//!
//! ```text
//! joy_node on any computer ─/world/controllers/<computer>/joy─> [domain 101]
//!        ─> pad_link (only the picked one) ─/drivers/joy/joy─> joy_alive ─> as any joystick
//! ```
//!
//! Two contexts, as `world_link`: the car's own domain, and the world domain
//! (`world_domain`, `world_range`, `world_peers`).
//!
//! Subscribes  /drivers/joy/pick (std_msgs/String): a pad's name, or empty for nobody
//!             world domain: /world/controllers/<picked>/joy (sensor_msgs/Joy), best effort
//! Publishes   /drivers/joy/joy (sensor_msgs/Joy): the picked pad's messages, as they come
//!             /drivers/joy/pads (diagnostic_msgs/DiagnosticStatus), 2 Hz: the message is
//!             the picked pad; a value for each pad there now
//!
//! **A virtual car only**: it refuses to start on the real car's domain. It makes no
//! message of its own: a pad that goes quiet is `joy_alive`'s to stop (0.5 s), and drives
//! again only once its trigger was let go.

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::Duration,
};

use anyhow::{anyhow, Result};
use peer_core::pads::{topic_of, Pads, Pick};
use peer_node::{discovery, list, refuse_the_real_cars_domain, world_plan};
use rclrs::*;
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::sensor_msgs::msg::Joy;
use ros_env::std_msgs::msg::String as StringMsg;

/// `/drivers/joy/pads` at 2 Hz.
const TICK: Duration = Duration::from_millis(500);

fn main() -> Result<()> {
    refuse_the_real_cars_domain("no controller from the network drives it")?;
    let context = Context::default_from_env()?;
    let mut private = context.create_basic_executor();
    let node = private.create_node("pad_link")?;
    // Each handle kept to the end: dropped, `ros2 param` no longer sees it.
    let text = |name: &str, default: &str| -> Result<ReadOnlyParameter<Arc<str>>> {
        let p = node
            .declare_parameter(name)
            .default(Arc::<str>::from(default));
        Ok(p.read_only()?)
    };
    let (range, peers) = (text("world_range", "LOCALHOST")?, text("world_peers", "")?);
    let domain = node
        .declare_parameter::<i64>("world_domain")
        .default(101)
        .read_only()?;
    let plan = world_plan(
        u8::try_from(domain.get()).map_err(|_| anyhow!("world_domain"))?,
        discovery(&range.get())?,
        list(&peers.get()),
    )?;
    let world_context = world_ros::open_context(&plan)?;
    let mut world = world_context.create_basic_executor();
    let world_node = world_ros::plan_node(&world, &plan, "pad_link")?;

    let pads = Arc::new(Mutex::new(Pads::default()));
    let joy: Publisher<Joy> = node.create_publisher("/drivers/joy/joy")?;
    let says: Publisher<DiagnosticStatus> = node.create_publisher("/drivers/joy/pads")?;
    // The picked pad's subscription: a new pick drops the last one first.
    let hearing: Arc<Mutex<Option<Subscription<Joy>>>> = Arc::default();
    let _picks = {
        let (pads, hearing) = (Arc::clone(&pads), Arc::clone(&hearing));
        let (world_node, logger) = (world_node.clone(), node.logger().clone());
        node.create_subscription("/drivers/joy/pick", move |m: StringMsg| {
            let picked = pads
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .pick(&m.data);
            let mut hearing = hearing.lock().unwrap_or_else(PoisonError::into_inner);
            match picked {
                Err(why) => log_warn!(&logger, "{:?} not picked: {why}", m.data),
                Ok(Pick::Nobody) => {
                    *hearing = None;
                    log_info!(&logger, "no controller drives this car now");
                }
                Ok(Pick::Pad(pad)) => {
                    *hearing = None;
                    let Some(topic) = topic_of(&pad) else { return };
                    let joy = joy.clone();
                    let sub = world_node.create_subscription(
                        topic.as_str().keep_last(1).best_effort(),
                        move |m: Joy| {
                            let _ = joy.publish(m);
                        },
                    );
                    match sub {
                        Ok(sub) => {
                            *hearing = Some(sub);
                            log_info!(&logger, "{pad}'s controller drives this car now");
                        }
                        Err(e) => log_error!(&logger, "{pad}: {e}"),
                    }
                }
            }
        })?
    };

    let stop = Arc::new(AtomicBool::new(false));
    let world_commands = Arc::clone(world.commands());
    let world_thread = thread::Builder::new().name("world".into()).spawn(move || {
        let _context = world_context;
        for e in world.spin(SpinOptions::default()) {
            eprintln!("pad_link: world domain: {e}");
        }
    })?;
    let looking = {
        let stop = Arc::clone(&stop);
        thread::Builder::new().name("pads".into()).spawn(move || {
            while !stop.load(Ordering::Relaxed) {
                if let Ok(topics) = world_node.get_topic_names_and_types() {
                    let mut pads = pads.lock().unwrap_or_else(PoisonError::into_inner);
                    // Our own subscription keeps a gone pad's topic listed: only one that
                    // somebody publishes is there.
                    pads.look(
                        topics
                            .keys()
                            .map(String::as_str)
                            .filter(|t| world_node.count_publishers(t).is_ok_and(|n| n > 0)),
                    );
                    let _ = says.publish(status(&pads));
                }
                thread::sleep(TICK);
            }
        })?
    };
    let commands = Arc::clone(private.commands());
    let (halting, world_halt) = (Arc::clone(&stop), Arc::clone(&world_commands));
    ctrlc::set_handler(move || {
        halting.store(true, Ordering::Relaxed);
        commands.halt_spinning();
        world_halt.halt_spinning();
    })?;
    private.spin(SpinOptions::default()).first_error()?;
    stop.store(true, Ordering::Relaxed);
    let _ = looking.join();
    world_commands.halt_spinning();
    let _ = world_thread.join();
    Ok(())
}

fn status(pads: &Pads) -> DiagnosticStatus {
    let picked = pads.picked().unwrap_or("");
    let away = !picked.is_empty() && !pads.there().iter().any(|p| p == picked);
    DiagnosticStatus {
        level: if away {
            DiagnosticStatus::WARN
        } else {
            DiagnosticStatus::OK
        },
        name: "pad_link".into(),
        message: picked.to_owned(),
        hardware_id: String::new(),
        values: pads
            .there()
            .iter()
            .map(|p| KeyValue {
                key: p.clone(),
                value: "there".into(),
            })
            .collect(),
    }
}
