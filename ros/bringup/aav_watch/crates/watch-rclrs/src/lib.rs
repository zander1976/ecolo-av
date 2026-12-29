//! A Rust ROS node watching itself (docs/designs/2026-12-21_watching-ros.md).
//!
//! Wrap a node's callbacks; nothing else in the node changes:
//!
//! ```ignore
//! let watch = Watch::new(&node)?;                       // watch:=false, trace:=false
//! worker.create_subscription("vehicle/odom".keep_last(50),
//!     watch.worker_sub("vehicle/odom", |s: &mut State, m: Odometry| { ... }))?;
//! node.create_timer_repeating(period.steady_time(), watch.timer("tick", period, move || { ... }))?;
//! publisher.publish(msg)?;
//! watch.published("system/algorithms");
//! ```
//!
//! Parameters (read once, at start):
//!
//! | Parameter | Default | Means |
//! |---|---|---|
//! | `watch` | false | count, and publish `/system/<node>/health` once a second |
//! | `trace` | false | also write `<trace_dir>/<node>-<pid>.json` (turns `watch` on) |
//! | `trace_dir` | `~/aav-tests/trace` | where; `watch-trace merge <dir>` joins a run's files |
//!
//! Publishes  /system/<node>/health  diagnostic_msgs/DiagnosticArray, 1 Hz (steady clock),
//!            best effort, depth 1: one status per topic taken, per callback, per topic
//!            sent, and the process (watch-core's `Report`). Only with `watch:=true`.
//!
//! Off, each wrapped callback costs one branch. The numbers are `watch-core` (no ROS).

use std::collections::hash_map::DefaultHasher;
use std::fs::File;
use std::hash::{Hash, Hasher};
use std::io::BufWriter;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use rclrs::{
    log_warn, IntoPrimitiveOptions, IntoTimerOptions, MessageInfo, Node, Publisher,
    QoSReliabilityPolicy, RclrsError, ReadOnlyParameter, Timer,
};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::diagnostic_msgs::msg::{DiagnosticArray, DiagnosticStatus, KeyValue};
use ros_env::std_msgs::msg::Header;
use watch_core::trace::{now_us, thread_id, wall_us, TraceWriter};
use watch_core::{Level, Report, Take, Watcher};

struct State {
    watcher: Watcher,
    trace: Option<TraceWriter<BufWriter<File>>>,
}

struct Inner {
    on: bool,
    state: Mutex<State>,
}

impl Inner {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Runs a subscription's callback, timed, then counts the take.
    fn take(&self, topic: &str, info: &MessageInfo, run: impl FnOnce()) {
        if !self.on {
            run();
            return;
        }
        let start = Instant::now();
        let wall = now_us();
        run();
        let took = start.elapsed();
        let mut gid = DefaultHasher::new();
        info.publisher_gid.data.hash(&mut gid);
        let take = Take {
            age: info
                .received_timestamp
                .zip(info.source_timestamp)
                .and_then(|(r, s)| r.duration_since(s).ok()),
            publisher: gid.finish(),
            seq: info.publication_sequence_number,
        };
        let mut s = self.lock();
        s.watcher.took(topic, start, &take);
        s.watcher.ran(topic, took, None);
        if let Some(t) = &mut s.trace {
            let source = info.source_timestamp.map(wall_us);
            // A trace line lost to a full disk is not worth stopping the node for.
            let _ = t.take(topic, thread_id(), wall, took.as_secs_f64() * 1e6, source);
        }
    }

    /// Runs a timer's callback, timed against its period.
    fn timer(&self, name: &str, period: Duration, run: impl FnOnce()) {
        if !self.on {
            run();
            return;
        }
        let start = Instant::now();
        let wall = now_us();
        run();
        let took = start.elapsed();
        let mut s = self.lock();
        s.watcher.ran(name, took, Some(period));
        if let Some(t) = &mut s.trace {
            let _ = t.timer(name, thread_id(), wall, took.as_secs_f64() * 1e6);
        }
    }
}

/// The three parameters, kept: rclrs 0.8 undeclares a parameter when its handle drops
/// (issue 720), and `ros2 param get <node> watch` should still answer.
struct Params {
    watch: ReadOnlyParameter<bool>,
    trace: ReadOnlyParameter<bool>,
    trace_dir: ReadOnlyParameter<Arc<str>>,
}

/// One node's watch: wrap its callbacks with it, and keep it as long as the node. Cheap
/// to clone.
#[derive(Clone)]
pub struct Watch {
    inner: Arc<Inner>,
    _params: Arc<Params>,
    _tick: Option<(Publisher<DiagnosticArray>, Timer)>,
}

/// What [`Watch::new`] can fail on.
#[derive(Debug)]
pub enum WatchError {
    /// rclrs refused a parameter, the publisher or the timer.
    Ros(RclrsError),
    /// A parameter rclrs refused to declare (its message).
    Parameter(String),
    /// The trace file couldn't be made.
    Trace(PathBuf, std::io::Error),
}

impl std::fmt::Display for WatchError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Ros(e) => write!(f, "watch: {e}"),
            Self::Parameter(e) => write!(f, "watch: a parameter: {e}"),
            Self::Trace(p, e) => write!(f, "watch: the trace file {}: {e}", p.display()),
        }
    }
}

impl std::error::Error for WatchError {}

impl From<RclrsError> for WatchError {
    fn from(e: RclrsError) -> Self {
        Self::Ros(e)
    }
}

fn flag(node: &Node, name: &str) -> Result<ReadOnlyParameter<bool>, WatchError> {
    node.declare_parameter::<bool>(name)
        .default(false)
        .read_only()
        .map_err(|e| WatchError::Parameter(format!("{name}: {e}")))
}

fn trace_dir_param(node: &Node) -> Result<ReadOnlyParameter<Arc<str>>, WatchError> {
    node.declare_parameter::<Arc<str>>("trace_dir")
        .default("".into())
        .read_only()
        .map_err(|e| WatchError::Parameter(format!("trace_dir: {e}")))
}

fn trace_dir(dir: &str) -> PathBuf {
    if dir.is_empty() {
        std::env::var_os("HOME")
            .map_or_else(|| PathBuf::from("."), PathBuf::from)
            .join("aav-tests/trace")
    } else {
        PathBuf::from(dir)
    }
}

fn open_trace(
    dir: &std::path::Path,
    node: &str,
) -> Result<TraceWriter<BufWriter<File>>, WatchError> {
    let pid = std::process::id();
    let path = dir.join(format!("{node}-{pid}.json"));
    let fail = |e| WatchError::Trace(path.clone(), e);
    std::fs::create_dir_all(dir).map_err(fail)?;
    let file = File::create(&path).map_err(fail)?;
    TraceWriter::new(BufWriter::with_capacity(1 << 20, file), pid, node).map_err(fail)
}

fn stamp(ns: i64) -> Time {
    Time {
        sec: i32::try_from(ns.div_euclid(1_000_000_000)).unwrap_or(i32::MAX),
        nanosec: u32::try_from(ns.rem_euclid(1_000_000_000)).unwrap_or(0),
    }
}

/// The report as ROS's diagnostics: one status per item, named `<node>: <item>`.
#[must_use]
pub fn diagnostics(node: &str, report: &Report, header: Header) -> DiagnosticArray {
    DiagnosticArray {
        header,
        status: report
            .items
            .iter()
            .map(|i| DiagnosticStatus {
                level: match i.level {
                    Level::Ok => DiagnosticStatus::OK,
                    Level::Warn => DiagnosticStatus::WARN,
                },
                name: format!("{node}: {}", i.name),
                message: i.message.clone(),
                hardware_id: node.to_owned(),
                values: i
                    .values
                    .iter()
                    .map(|(key, value)| KeyValue {
                        key: key.clone(),
                        value: value.clone(),
                    })
                    .collect(),
            })
            .collect(),
    }
}

impl Watch {
    /// Reads `watch`, `trace` and `trace_dir`; when on, starts the 1 Hz health topic (and
    /// the trace file).
    ///
    /// # Errors
    /// A parameter, the publisher, the timer or the trace file.
    pub fn new(node: &Node) -> Result<Self, WatchError> {
        let params = Arc::new(Params {
            trace: flag(node, "trace")?,
            watch: flag(node, "watch")?,
            trace_dir: trace_dir_param(node)?,
        });
        let trace = params.trace.get();
        let on = params.watch.get() || trace;
        let dir = trace_dir(&params.trace_dir.get());
        let name = node.name();
        let state = State {
            watcher: Watcher::new(Instant::now()),
            trace: if trace {
                Some(open_trace(&dir, &name)?)
            } else {
                None
            },
        };
        let inner = Arc::new(Inner {
            on,
            state: Mutex::new(state),
        });
        if !on {
            return Ok(Self {
                inner,
                _params: params,
                _tick: None,
            });
        }
        let topic = format!("/system/{name}/health");
        let publisher: Publisher<DiagnosticArray> = node.create_publisher(
            topic
                .as_str()
                .keep_last(1)
                .reliability(QoSReliabilityPolicy::BestEffort),
        )?;
        let (clock, logger) = (node.get_clock(), node.logger().clone());
        let (tick_inner, tick_pub) = (Arc::clone(&inner), Arc::clone(&publisher));
        let timer =
            node.create_timer_repeating(Duration::from_secs(1).steady_time(), move || {
                let report = {
                    let mut s = tick_inner.lock();
                    if let Some(t) = &mut s.trace {
                        let _ = t.flush();
                    }
                    s.watcher.report(Instant::now())
                };
                let header = Header {
                    stamp: stamp(clock.now().nsec),
                    frame_id: String::new(),
                };
                if let Err(e) = tick_pub.publish(diagnostics(&name, &report, header)) {
                    log_warn!(&logger, "watch: could not publish its health: {e}");
                }
            })?;
        Ok(Self {
            inner,
            _params: params,
            _tick: Some((publisher, timer)),
        })
    }

    /// Whether this node watches itself (`watch:=true` or `trace:=true`).
    #[must_use]
    pub fn is_on(&self) -> bool {
        self.inner.on
    }

    /// A node subscription's callback, watched: hand the result to `create_subscription`.
    pub fn sub<T, F>(&self, topic: &str, f: F) -> impl Fn(T, MessageInfo) + Send + Sync + 'static
    where
        T: 'static,
        F: Fn(T) + Send + Sync + 'static,
    {
        let (inner, topic) = (Arc::clone(&self.inner), topic.to_owned());
        move |m: T, info: MessageInfo| inner.take(&topic, &info, || f(m))
    }

    /// A worker subscription's callback, watched.
    pub fn worker_sub<P, T, F>(
        &self,
        topic: &str,
        mut f: F,
    ) -> impl FnMut(&mut P, T, MessageInfo) + Send + 'static
    where
        T: 'static,
        F: FnMut(&mut P, T) + Send + 'static,
    {
        let (inner, topic) = (Arc::clone(&self.inner), topic.to_owned());
        move |p: &mut P, m: T, info: MessageInfo| inner.take(&topic, &info, || f(p, m))
    }

    /// A node timer's callback, watched against its `period` (overruns).
    pub fn timer<F>(&self, name: &str, period: Duration, mut f: F) -> impl FnMut() + Send + 'static
    where
        F: FnMut() + Send + 'static,
    {
        let (inner, name) = (Arc::clone(&self.inner), name.to_owned());
        move || inner.timer(&name, period, &mut f)
    }

    /// A worker timer's callback, watched against its `period`.
    pub fn worker_timer<P, F>(
        &self,
        name: &str,
        period: Duration,
        mut f: F,
    ) -> impl FnMut(&mut P) + Send + 'static
    where
        F: FnMut(&mut P) + Send + 'static,
    {
        let (inner, name) = (Arc::clone(&self.inner), name.to_owned());
        move |p: &mut P| inner.timer(&name, period, || f(p))
    }

    /// Say this after each publish on `topic`: counted, and the start of the trace's arrow.
    pub fn published(&self, topic: &str) {
        if !self.inner.on {
            return;
        }
        let wall = now_us();
        let mut s = self.inner.lock();
        s.watcher.sent(topic);
        if let Some(t) = &mut s.trace {
            let _ = t.publish(topic, thread_id(), wall);
        }
    }
}
