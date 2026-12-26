//! pcl_pub: the TI IWR6843AOP radar as a point cloud, in Rust. The 2025-26 team's Python
//! driver's port (`pc_publisher.py`, `TI.py`; PROVENANCE.md), with its node name,
//! parameters, topics, fields and QoS.
//!
//! Node        iwr6843aop (sensors.launch.py names it radar)
//! Publishes   <topic>          sensor_msgs/PointCloud2  x, y, z, intensity, velocity (f32)
//!             <topic>_target   sensor_msgs/PointCloud2  the tracked targets (tracking mode,
//!                              with publish_target_tracker)
//!             Both best effort, keep last (one per CPU, as the Python).
//! Parameters  cfg_path (the installed cfg/base.cfg), command_port (/dev/aav/radar_cmd),
//!             data_port (/dev/aav/radar_data), topic (ti_mmwave_0), frame_id (radar_link),
//!             roi ('' or xl_xu;yl_yu;zl_zu), publish_target_tracker (false),
//!             command_baud (115200), data_baud (921600; 0 leaves a speed alone, for a
//!             pseudo-terminal in a test)
//!
//! It sends the cfg to the command port (10 ms a line), then reads frames from the data
//! port. It exits with an error when no whole frame comes for 5 s, or 21 frames in a row
//! fail, as the Python did; on the way out it sends `sensorStop`.
//!
//! Where it differs from the Python, on purpose (ti-mmwave's docs say why): the heat-map
//! windows and debug timing are gone (`output_RA_heatmap`, `output_RD_heatmap`,
//! `debug_mode` warn if set); a frame with no points is an empty cloud; no frame is lost
//! when one read holds two; a tracking frame's second target is read where it is.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/iwr6843aop/health (DiagnosticArray, 1 Hz).

use std::{
    io::{ErrorKind, Write as _},
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

use anyhow::{bail, Context as _, Result};
use rclrs::*;
use ros_env::sensor_msgs::msg::{PointCloud2, PointField};
use ti_mmwave::{
    parse_frame, points_bytes, targets_bytes, FrameSplitter, Mode, RadarCfg, Roi, POINT_FIELDS,
    TARGET_FIELDS,
};
use watch_rclrs::Watch;

/// How long a read waits before checking whether the node is stopping.
const READ_TIMEOUT: Duration = Duration::from_millis(50);
/// How long a cfg line may take to go out on the command port.
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);
/// No whole frame for this long, and the radar has stopped (the Python's timeout).
const NO_FRAME: Duration = Duration::from_secs(5);
/// More bad frames in a row than this, and the radar is broken (the Python's 20).
const BAD_IN_A_ROW: u32 = 20;

/// A cloud of `f32` fields, one row.
fn cloud(
    names: &[&str],
    data: Vec<u8>,
    width: usize,
    frame_id: &str,
    stamp: &Time,
    dense: bool,
) -> PointCloud2 {
    let mut msg = PointCloud2::default();
    msg.header.stamp = stamp.to_ros_msg().unwrap_or_default();
    msg.header.frame_id = frame_id.to_owned();
    msg.height = 1;
    msg.width = u32::try_from(width).unwrap_or(u32::MAX);
    msg.fields = (0u32..)
        .zip(names)
        .map(|(i, name)| PointField {
            name: (*name).to_owned(),
            offset: 4 * i,
            datatype: PointField::FLOAT32,
            count: 1,
        })
        .collect();
    msg.is_bigendian = false;
    msg.point_step = 4 * u32::try_from(names.len()).unwrap_or(0);
    msg.row_step = msg.point_step * msg.width;
    msg.is_dense = dense;
    msg.data = data;
    msg
}

/// The installed cfg/base.cfg, found on AMENT_PREFIX_PATH (as ament_index does).
fn default_cfg() -> String {
    std::env::var("AMENT_PREFIX_PATH")
        .unwrap_or_default()
        .split(':')
        .map(|p| PathBuf::from(p).join("share/aav_radar_ti/cfg/base.cfg"))
        .find(|p| p.exists())
        .map(|p| p.to_string_lossy().into_owned())
        .unwrap_or_default()
}

struct Params {
    cfg_path: ReadOnlyParameter<Arc<str>>,
    command_port: ReadOnlyParameter<Arc<str>>,
    data_port: ReadOnlyParameter<Arc<str>>,
    topic: ReadOnlyParameter<Arc<str>>,
    frame_id: ReadOnlyParameter<Arc<str>>,
    roi: ReadOnlyParameter<Arc<str>>,
    publish_target_tracker: ReadOnlyParameter<bool>,
    command_baud: ReadOnlyParameter<i64>,
    data_baud: ReadOnlyParameter<i64>,
    /// The Python's, kept so a launch file that sets them still starts; unused.
    gone: Vec<ReadOnlyParameter<bool>>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        fn param<T: ParameterVariant + 'static>(
            node: &Node,
            name: &str,
            default: T,
        ) -> Result<ReadOnlyParameter<T>> {
            Ok(node.declare_parameter(name).default(default).read_only()?)
        }
        let gone = ["output_RA_heatmap", "output_RD_heatmap", "debug_mode"]
            .into_iter()
            .map(|name| param(node, name, false))
            .collect::<Result<Vec<_>>>()?;
        Ok(Self {
            cfg_path: param(node, "cfg_path", default_cfg().into())?,
            // The udev names from tools/udev/99-aav.rules.
            command_port: param(node, "command_port", "/dev/aav/radar_cmd".into())?,
            data_port: param(node, "data_port", "/dev/aav/radar_data".into())?,
            topic: param(node, "topic", "ti_mmwave_0".into())?,
            frame_id: param(node, "frame_id", "radar_link".into())?,
            roi: param(node, "roi", "".into())?,
            publish_target_tracker: param(node, "publish_target_tracker", false)?,
            command_baud: param(node, "command_baud", 115_200)?,
            data_baud: param(node, "data_baud", 921_600)?,
            gone,
        })
    }
}

fn open(port: &str, baud: i64, timeout: Duration) -> Result<Box<dyn serialport::SerialPort>> {
    let baud = u32::try_from(baud).with_context(|| format!("{baud} is not a baud rate"))?;
    serialport::new(port, baud)
        .timeout(timeout)
        .open()
        .with_context(|| {
            format!(
                "cannot open the radar port {port}. Are the udev rules \
                 (tools/udev/99-aav.rules) installed?"
            )
        })
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("iwr6843aop")?;
    let params = Params::declare(&node)?;
    for p in &params.gone {
        if p.get() {
            log_warn!(
                node.logger(),
                "the heat maps and debug timing are not in the Rust driver: ignored"
            );
        }
    }

    let cfg_path = params.cfg_path.get();
    let text = std::fs::read_to_string(&*cfg_path)
        .with_context(|| format!("cannot read the radar cfg {cfg_path:?}"))?;
    let cfg = RadarCfg::parse(&cfg_path, &text).context("cfg parameters wrong")?;
    let roi = Roi::parse(&params.roi.get())?;
    let targets_on = params.publish_target_tracker.get() && cfg.mode == Mode::Tracking;
    if params.publish_target_tracker.get() && !targets_on {
        log_warn!(
            node.logger(),
            "publish_target_tracker needs a tracking cfg: no targets"
        );
    }

    let mut command = open(
        &params.command_port.get(),
        params.command_baud.get(),
        WRITE_TIMEOUT,
    )?;
    let mut data = open(
        &params.data_port.get(),
        params.data_baud.get(),
        READ_TIMEOUT,
    )?;
    for line in &cfg.lines {
        command
            .write_all(format!("{line}\n").as_bytes())
            .context("writing the cfg to the radar's command port")?;
        thread::sleep(Duration::from_millis(10));
    }
    log_info!(node.logger(), "Configuration done: {cfg_path}");

    let depth = thread::available_parallelism().map_or(1, usize::from);
    let topic = params.topic.get();
    let depth = u32::try_from(depth).unwrap_or(1);
    let points: Publisher<PointCloud2> =
        node.create_publisher(topic.as_ref().keep_last(depth).best_effort())?;
    let target_topic = format!("{topic}_target");
    let targets: Option<Publisher<PointCloud2>> = if targets_on {
        Some(node.create_publisher(target_topic.as_str().keep_last(depth).best_effort())?)
    } else {
        None
    };
    let frame_id = params.frame_id.get().to_string();
    let watch = Watch::new(&node)?;
    let sent = watch.clone();

    let running = Arc::new(AtomicBool::new(true));
    let commands = Arc::clone(executor.commands());
    {
        let running = Arc::clone(&running);
        let commands = Arc::clone(&commands);
        ctrlc::set_handler(move || {
            running.store(false, Ordering::SeqCst);
            commands.halt_spinning();
        })?;
    }

    let reader = {
        let node = Arc::clone(&node);
        let running = Arc::clone(&running);
        thread::spawn(move || {
            // `came`: when the frame's first bytes did, which is when the radar looked.
            let mut publish = |frame: ti_mmwave::Frame, came: Instant| -> Result<(), RclrsError> {
                let stamp = node.get_clock().now() - came.elapsed();
                let n = frame.points.len();
                points.publish(cloud(
                    &POINT_FIELDS,
                    points_bytes(&frame.points),
                    n,
                    &frame_id,
                    &stamp,
                    n > 0,
                ))?;
                sent.published(&topic);
                if let Some(targets) = &targets {
                    let t = frame.targets.len();
                    targets.publish(cloud(
                        &TARGET_FIELDS,
                        targets_bytes(&frame.targets),
                        t,
                        &frame_id,
                        &stamp,
                        true,
                    ))?;
                }
                Ok(())
            };
            let result = read_loop(
                &node,
                data.as_mut(),
                &cfg,
                roi.as_ref(),
                &running,
                &mut publish,
            );
            if let Err(e) = &result {
                log_error!(node.logger(), "{e:#}");
            }
            running.store(false, Ordering::SeqCst);
            commands.halt_spinning();
            result
        })
    };

    executor.spin(SpinOptions::default()).first_error()?;
    running.store(false, Ordering::SeqCst);
    let result = match reader.join() {
        Ok(result) => result,
        Err(_) => bail!("the reader thread panicked"),
    };
    // As the Python's close(): stop the radar sending.
    let _ = command.write_all(b"sensorStop\n");
    result
}

/// Reads frames until the node stops, the radar falls silent or keeps sending bad frames.
fn read_loop(
    node: &Node,
    port: &mut dyn serialport::SerialPort,
    cfg: &RadarCfg,
    roi: Option<&Roi>,
    running: &AtomicBool,
    publish: &mut dyn FnMut(ti_mmwave::Frame, Instant) -> Result<(), RclrsError>,
) -> Result<()> {
    let mut splitter = FrameSplitter::default();
    let mut buf = [0u8; 4096];
    let mut last_frame = Instant::now();
    let mut bad = 0u32;
    while running.load(Ordering::SeqCst) {
        if last_frame.elapsed() > NO_FRAME {
            bail!("The radar stopped sending: no frame for {NO_FRAME:?}");
        }
        match port.read(&mut buf) {
            Ok(0) => thread::sleep(Duration::from_secs_f64(cfg.ms_per_frame / 1000.0)),
            Ok(n) => splitter.push(&buf[..n], Instant::now()),
            Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::Interrupted) => continue,
            Err(e) => return Err(e).context("reading the radar's data port"),
        }
        while let Some((bytes, came)) = splitter.next_frame() {
            last_frame = Instant::now();
            match parse_frame(&bytes, cfg.mode, roi) {
                Ok(frame) => {
                    bad = 0;
                    publish(frame, came)?;
                }
                Err(e) => {
                    bad += 1;
                    log_warn!(node.logger(), "{bad}: a frame skipped: {e}");
                    if bad > BAD_IN_A_ROW {
                        bail!("No data received for more than {BAD_IN_A_ROW} frames");
                    }
                }
            }
        }
    }
    Ok(())
}
