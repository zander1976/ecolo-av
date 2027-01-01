//! parts_keeper: swaps a virtual car's parts while it drives
//! (docs/designs/2026-12-03_digital-twin.md, section 5; step 3).
//!
//! sim.launch.py starts it with keeper:=true. The launch leaves the swappable slots (the
//! gps and the follower) out and hands their launch arguments to the keeper, which starts
//! each one's part as its own process group (`ros2 launch <its launch file>`) and owns it
//! from then on. A swap: SIGINT, 3 s, SIGTERM, 2 s, SIGKILL to the old part's group; wait
//! (at most 5 s) until its nodes leave the graph, so a topic never has two publishers;
//! start the new part; wait (at most 10 s) for its first message on ready_topic and, for
//! a sensor, its announcement on /system/source. Else FAILED: the new part is stopped and
//! the slot stays empty. The order and the limits are parts-core's `swap`.
//!
//! No safety lock changes: while a sensor is silent the sensor watchdog holds the car
//! (through twist_mux) and lets go by itself once it sends again.
//!
//! The real car runs no keeper: given a real car file it refuses to start.
//!
//! Subscribes  /system/source       aav_interfaces/DataSource, latched: who announced what
//!             each held slot's ready_topic (any type, as its publisher has it): the
//!                                  new part's first message
//! Publishes   /system/parts        aav_interfaces/Parts, latched (reliable, transient
//!                                  local, depth 1), at start and on each change
//! Serves      /system/swap_part    aav_interfaces/SwapPart: accepted, or refused with why
//! Reads       the graph, 10 times a second: who publishes each held slot's topics
//! Runs        ros2 launch <package> <file> <the launch's arguments> <switch>:=<part>,
//!             one process group per held slot
//! Parameters  car_file (string, required): the car file
//!             arguments (string array): "<slot> <name>:=<value>", the launch's own
//!                                  arguments for each slot it left to the keeper; the
//!                                  keeper holds exactly these slots
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/parts_keeper/health (DiagnosticArray, 1 Hz).

use std::collections::{BTreeMap, HashSet};
use std::os::unix::process::CommandExt as _;
use std::process::{Child, Command};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use anyhow::{bail, Context as _, Result};
use kept_param::Keep as _;
use parts_core::{slot_arguments, slots_from_yaml, Car, Keeper, Kind, Order, Seen, Signal};
use parts_node::{parts_msg, wall_now, PARTS_TOPIC};
use rclrs::IntoTimerOptions;
use rclrs::*;
use ros_env::aav_interfaces::msg::{DataSource, Parts};
use ros_env::aav_interfaces::srv::{SwapPart, SwapPart_Request, SwapPart_Response};
use watch_rclrs::Watch;

/// How often the keeper looks at its parts.
const TICK: Duration = Duration::from_millis(100);
/// At shut-down: s between SIGINT and SIGKILL for every part.
const SHUTDOWN_GRACE: Duration = Duration::from_secs(5);

struct Inner {
    /// Itself, for the ready topics' callbacks.
    me: std::sync::Weak<Mutex<Inner>>,
    node: Node,
    keeper: Keeper,
    /// The launch's own arguments per held slot.
    given: BTreeMap<String, Vec<(String, String)>>,
    /// Each held slot's running part.
    running: BTreeMap<String, Child>,
    /// The ready topics already subscribed (their type known once a publisher appeared).
    listening: HashSet<String>,
    subscriptions: Vec<DynamicSubscription>,
    parts_out: Publisher<Parts>,
}

fn lock(inner: &Mutex<Inner>) -> MutexGuard<'_, Inner> {
    inner.lock().unwrap_or_else(|p| p.into_inner())
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("parts_keeper")?;
    let (inner, keep) = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    // Ends when halted (Ctrl-C) or the context ends. rclrs waits out rcl_wait's early
    // timeout itself (our fork, docs/languages.md): until 20 Dec this spun again on it, as
    // the keeper had exited 4 s into a busy `pixi run test` (18 Dec).
    let errors = executor.spin(SpinOptions::default());
    drop(keep);
    lock(&inner).stop_all();
    match errors.into_iter().next() {
        Some(e) => Err(e.into()),
        None => Ok(()),
    }
}

type Keep = Vec<Box<dyn std::any::Any>>;

fn start(node: &Node) -> Result<(Arc<Mutex<Inner>>, Keep)> {
    let path = node
        .declare_parameter::<Arc<str>>("car_file")
        .default("".into())
        .read_only()?
        .keep()
        .to_string();
    if path.is_empty() {
        bail!("car_file is empty: give the car file's path (sim.launch.py keeper:=true)");
    }
    let entries: Vec<String> = node
        .declare_parameter::<Arc<[Arc<str>]>>("arguments")
        .default(Arc::from(Vec::<Arc<str>>::new()))
        .read_only()?
        .keep()
        .iter()
        .map(|s| s.to_string())
        .collect();
    let text = std::fs::read_to_string(&path).with_context(|| format!("reading {path}"))?;
    let car = Car::from_yaml(&text).with_context(|| format!("in {path}"))?;
    if car.kind == Kind::Real {
        bail!(
            "car '{}' is real: the real car runs no parts keeper, it changes parts by \
             restarting with another car file",
            car.name
        );
    }
    let slots = slots_from_yaml(&text).with_context(|| format!("in {path}"))?;
    let given = slot_arguments(&entries)?;
    let held: Vec<String> = given.keys().cloned().collect();
    for name in &held {
        let slot = slots
            .iter()
            .find(|s| &s.name == name)
            .with_context(|| format!("arguments name slot {name}, which {path} doesn't have"))?;
        if slot.launch.is_none() {
            bail!("slot {name} names no launch file in {path}");
        }
    }
    let keeper = Keeper::new(car.kind, slots, &held);
    let latched = || PARTS_TOPIC.keep_last(1).reliable().transient_local();
    let parts_out = node.create_publisher::<Parts>(latched())?;
    let logger = node.logger().clone();
    log_info!(
        &logger,
        "car '{}': keeping {} from {path}",
        car.name,
        if held.is_empty() {
            "no slot".to_owned()
        } else {
            held.join(", ")
        }
    );
    let inner = Arc::new_cyclic(|me| {
        Mutex::new(Inner {
            me: me.clone(),
            node: node.clone(),
            keeper,
            given,
            running: BTreeMap::new(),
            listening: HashSet::new(),
            subscriptions: Vec::new(),
            parts_out,
        })
    });
    {
        // Each held slot's first part: the one the launch's switch names (typed by hand,
        // or the car file's), else the car file's.
        let mut g = lock(&inner);
        let now = wall_now();
        for name in &held {
            let first = g.keeper.held().find(|s| &s.name == name).and_then(|s| {
                let value = g
                    .given
                    .get(name)?
                    .iter()
                    .find(|(n, _)| *n == s.switch)
                    .map(|(_, v)| v.clone())?;
                s.part_for_value(&value).map(str::to_owned)
            });
            g.keeper.start(name, first.as_deref(), now);
        }
        g.publish();
    }

    let mut keep: Keep = Vec::new();
    let watch = Watch::new(node)?;
    let i = Arc::clone(&inner);
    keep.push(Box::new(node.create_subscription(
        // One latched message per announcer: deep enough for them all.
        "/system/source".keep_last(50).reliable().transient_local(),
        watch.sub("/system/source", move |m: DataSource| {
            let entries = m
                .sensors
                .iter()
                .map(|s| (s.topic.clone(), s.source))
                .collect();
            lock(&i)
                .keeper
                .hear_announcement(&m.announcer, entries, wall_now());
        }),
    )?));
    let i = Arc::clone(&inner);
    keep.push(Box::new(node.create_service::<SwapPart, _>(
        "/system/swap_part",
        move |req: SwapPart_Request| lock(&i).swap(&req),
    )?));
    let i = Arc::clone(&inner);
    // Wall time: it must tick before the simulator's clock starts.
    keep.push(Box::new(node.create_timer_repeating(
        TICK.steady_time(),
        watch.timer("tick", TICK, move || lock(&i).tick()),
    )?));
    keep.push(Box::new(watch));
    Ok((inner, keep))
}

impl Inner {
    fn publish(&mut self) {
        if self.keeper.take_changed() {
            let msg = parts_msg(&self.keeper.views(), wall_now());
            if let Err(e) = self.parts_out.publish(msg) {
                log_error!(self.node.logger(), "publishing {PARTS_TOPIC}: {e}");
            }
        }
    }

    /// Who publishes `slot`'s topics now, and whether its part's process still runs.
    fn seen(&mut self, slot: &str) -> Seen {
        let topics = self
            .keeper
            .held()
            .find(|s| s.name == slot)
            .map(|s| s.topics.clone())
            .unwrap_or_default();
        let mut publishers: Vec<String> = topics
            .iter()
            .flat_map(|t| {
                self.node
                    .get_publishers_info_by_topic(t)
                    .unwrap_or_default()
            })
            .map(|info| info.node_name)
            .collect();
        publishers.sort();
        publishers.dedup();
        let old_running = match self.running.get_mut(slot) {
            Some(child) => matches!(child.try_wait(), Ok(None)),
            None => false,
        };
        if !old_running {
            self.running.remove(slot);
        }
        Seen {
            old_running,
            publishers,
        }
    }

    fn swap(&mut self, req: &SwapPart_Request) -> SwapPart_Response {
        let seen = self.seen(&req.slot);
        let who = if req.who.trim().is_empty() {
            "someone"
        } else {
            req.who.trim()
        };
        let reply = match self
            .keeper
            .request(&req.slot, &req.part, who, wall_now(), &seen)
        {
            Ok(orders) => {
                log_info!(
                    self.node.logger(),
                    "swap {} -> {} (asked by {who})",
                    req.slot,
                    req.part
                );
                self.apply(&req.slot.clone(), orders);
                SwapPart_Response {
                    accepted: true,
                    why: format!(
                        "swapping {} to {}: /system/parts says LIVE or FAILED",
                        req.slot, req.part
                    ),
                }
            }
            Err(refusal) => {
                log_warn!(
                    self.node.logger(),
                    "refused: swap {} -> {} (asked by {who}): {refusal}",
                    req.slot,
                    req.part
                );
                SwapPart_Response {
                    accepted: false,
                    why: refusal.to_string(),
                }
            }
        };
        self.publish();
        reply
    }

    fn tick(&mut self) {
        let names: Vec<String> = self.keeper.held().map(|s| s.name.clone()).collect();
        for name in names {
            self.listen_for_ready(&name);
            let seen = self.seen(&name);
            let before = self.keeper.views();
            let orders = self.keeper.tick(&name, wall_now(), &seen);
            self.apply(&name, orders);
            let after = self.keeper.views();
            if let (Some(b), Some(a)) = (
                before.iter().find(|v| v.slot == name),
                after.iter().find(|v| v.slot == name),
            ) {
                if b.state != a.state {
                    let why = if a.why.is_empty() {
                        String::new()
                    } else {
                        format!(" ({})", a.why)
                    };
                    let line = format!("{name}: {} {}{why}", a.part, a.state);
                    match a.state {
                        parts_core::State::Failed => log_error!(self.node.logger(), "{line}"),
                        _ => log_info!(self.node.logger(), "{line}"),
                    }
                }
            }
        }
        self.publish();
    }

    /// Subscribes a held slot's ready_topic once its type is known (a publisher has it).
    fn listen_for_ready(&mut self, slot: &str) {
        let Some(topic) = self
            .keeper
            .held()
            .find(|s| s.name == slot)
            .and_then(|s| s.ready_topic.clone())
        else {
            return;
        };
        if self.listening.contains(&topic) {
            return;
        }
        let Some(kind) = self
            .node
            .get_publishers_info_by_topic(&topic)
            .ok()
            .and_then(|infos| infos.into_iter().next())
            .map(|info| info.topic_type)
        else {
            return;
        };
        let Ok(type_name) = MessageTypeName::try_from(kind.as_str()) else {
            log_warn!(self.node.logger(), "{topic}: type {kind} not understood");
            self.listening.insert(topic);
            return;
        };
        let me = self.me.clone();
        let heard = topic.clone();
        // Best effort, so it hears a best-effort sensor as well as a reliable one.
        match self.node.create_dynamic_subscription(
            type_name,
            topic.as_str().keep_last(1).best_effort(),
            move |_m: DynamicMessage, _info: MessageInfo| {
                if let Some(inner) = me.upgrade() {
                    lock(&inner).keeper.hear_message(&heard, wall_now());
                }
            },
        ) {
            Ok(sub) => self.subscriptions.push(sub),
            Err(e) => log_warn!(self.node.logger(), "{topic}: can't listen ({e})"),
        }
        self.listening.insert(topic);
    }

    fn apply(&mut self, slot: &str, orders: Vec<Order>) {
        for order in orders {
            match order {
                Order::Signal(signal) => self.signal(slot, signal),
                // The new part that didn't come up: stopped as an old one is, so the
                // slot is empty; a group that ignores SIGINT is taken down by the next
                // swap's ladder.
                Order::Stop => self.signal(slot, Signal::Interrupt),
                Order::Start(part) => self.start_part(slot, &part),
            }
        }
    }

    fn start_part(&mut self, slot: &str, part: &str) {
        let given = self.given.get(slot).cloned().unwrap_or_default();
        let Some(args) = self
            .keeper
            .held()
            .find(|s| s.name == slot)
            .and_then(|s| s.command(part, &given))
        else {
            return;
        };
        log_info!(self.node.logger(), "{slot}: ros2 {}", args.join(" "));
        // Its own process group: the keeper stops all of it, and a Ctrl-C in the launch's
        // terminal reaches it only through the keeper.
        match Command::new("ros2").args(&args).process_group(0).spawn() {
            Ok(child) => {
                self.running.insert(slot.to_owned(), child);
            }
            Err(e) => log_error!(self.node.logger(), "{slot}: can't run ros2 ({e})"),
        }
    }

    fn signal(&mut self, slot: &str, signal: Signal) {
        let Some(child) = self.running.get_mut(slot) else {
            return;
        };
        // Once its leader is reaped, the group's number is free for the system to give to a
        // new process, maybe our next part: forget it, and never signal it again. (`ros2
        // launch` exits only after the nodes it started, so its group is empty by then.)
        if !matches!(child.try_wait(), Ok(None)) {
            self.running.remove(slot);
            return;
        }
        let Ok(group) = i32::try_from(child.id()) else {
            return;
        };
        let number = match signal {
            Signal::Interrupt => libc::SIGINT,
            Signal::Terminate => libc::SIGTERM,
            Signal::Kill => libc::SIGKILL,
        };
        log_info!(self.node.logger(), "{slot}: {signal:?} to its part");
        // SAFETY: killpg only sends a signal; no memory is shared. The group is the child's
        // own (its pid, from process_group(0)), and its leader isn't reaped yet (checked
        // above, and we hold the Child), so the number can't belong to anyone else.
        unsafe {
            libc::killpg(group, number);
        }
        if signal == Signal::Kill {
            // SIGKILL ends the whole group at once: reap its leader and forget it.
            let _ = child.wait();
            self.running.remove(slot);
        }
    }

    /// At shut-down: every part's group gets SIGINT, then SIGKILL after the grace.
    fn stop_all(&mut self) {
        let slots: Vec<String> = self.running.keys().cloned().collect();
        for slot in &slots {
            self.signal(slot, Signal::Interrupt);
        }
        let until = Instant::now() + SHUTDOWN_GRACE;
        while Instant::now() < until
            && self
                .running
                .values_mut()
                .any(|c| matches!(c.try_wait(), Ok(None)))
        {
            std::thread::sleep(Duration::from_millis(100));
        }
        for slot in &slots {
            if let Some(child) = self.running.get_mut(slot) {
                if matches!(child.try_wait(), Ok(None)) {
                    self.signal(slot, Signal::Kill);
                }
            }
        }
    }
}
