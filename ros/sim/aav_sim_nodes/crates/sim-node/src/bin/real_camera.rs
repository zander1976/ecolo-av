//! real_camera: a real camera as a virtual car's front left one.
//!
//! At each of Ravensim's pictures, the newest real one instead, redrawn through the virtual
//! camera's lens (sim-parts real.rs), with Ravensim's stamp and frame. So the detector, the
//! things' names and a stop sign's distance read it as the car's own.
//!
//! Subscribes  vehicle/sim/camera/front_left/image_raw       sensor_msgs/Image, reliable, the
//!                                                          newest only: Ravensim's picture
//!             vehicle/sim/real/camera/front_left/image_raw  sensor_msgs/Image, reliable, the
//!                                                          newest only: the real one
//!             sensors/camera/front_left/camera_info         sensor_msgs/CameraInfo: the
//!                                                          virtual camera's lens
//! Publishes   sensors/camera/front_left/image_raw           sensor_msgs/Image, rgb8,
//!                                                          reliable, the newest only
//! Parameters  view (rad across the real picture, 1.2), max_age (s, 1.0)
//! No services, no calls. Only with cameras:=real (sim.launch.py). It saves no picture.
//!
//! The real camera silent for max_age: nothing is published, and the watchdog says so.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/real_camera/health (DiagnosticArray, 1 Hz).

use std::time::{Duration, Instant};

use anyhow::Result;
use rclrs::*;
use ros_env::sensor_msgs::msg::{CameraInfo, Image};
use sim_node::spin;
use sim_parts::real::{Lens, Picture, RealError, Redraw};
use watch_rclrs::Watch;

const WARN_EVERY: Duration = Duration::from_secs(5);

struct State {
    view: f64,
    max_age: Duration,
    lens: Option<Lens>,
    real: Option<(Instant, Image)>,
    redraw: Option<Redraw>,
    publisher: Publisher<Image>,
    logger: Logger,
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let executor = context.create_basic_executor();
    let node = executor.create_node("real_camera")?;
    let watch = Watch::new(&node)?;
    let number = |name: &str, default: f64| -> Result<f64> {
        let p: ReadOnlyParameter<f64> =
            node.declare_parameter(name).default(default).read_only()?;
        Ok(p.get())
    };
    let state = State {
        view: number("view", 1.2)?,
        max_age: Duration::try_from_secs_f64(number("max_age", 1.0)?)?,
        lens: None,
        real: None,
        redraw: None,
        publisher: node.create_publisher::<Image>(
            "sensors/camera/front_left/image_raw"
                .keep_last(1)
                .reliable(),
        )?,
        logger: node.logger().clone(),
    };
    let worker = node.create_worker(state);
    let _lens = worker.create_subscription(
        "sensors/camera/front_left/camera_info",
        watch.worker_sub(
            "sensors/camera/front_left/camera_info",
            |s: &mut State, m: CameraInfo| {
                s.lens = Some(Lens {
                    focal: [m.k[0], m.k[4]],
                    centre: [m.k[2], m.k[5]],
                    size: [m.width as usize, m.height as usize],
                });
            },
        ),
    )?;
    let _real = worker.create_subscription(
        "vehicle/sim/real/camera/front_left/image_raw"
            .keep_last(1)
            .reliable(),
        watch.worker_sub(
            "vehicle/sim/real/camera/front_left/image_raw",
            |s: &mut State, m: Image| s.real = Some((Instant::now(), m)),
        ),
    )?;
    let _sim = worker.create_subscription(
        "vehicle/sim/camera/front_left/image_raw"
            .keep_last(1)
            .reliable(),
        watch.worker_sub(
            "vehicle/sim/camera/front_left/image_raw",
            |s: &mut State, m: Image| s.on_sim(m),
        ),
    )?;
    spin(executor)
}

impl State {
    fn on_sim(&mut self, sim: Image) {
        let Some(lens) = self.lens else { return };
        let fresh = self
            .real
            .as_ref()
            .is_some_and(|(came, _)| came.elapsed() <= self.max_age);
        if !fresh {
            log_warn!(
                self.logger.throttle(WARN_EVERY),
                "no real camera: no picture goes on"
            );
            return;
        }
        match self.draw(lens) {
            Ok(data) => {
                let [width, height] = lens.size.map(|n| n as u32);
                let picture = Image {
                    header: sim.header,
                    height,
                    width,
                    encoding: "rgb8".into(),
                    is_bigendian: 0,
                    step: 3 * width,
                    data,
                };
                if let Err(e) = self.publisher.publish(picture) {
                    log_warn!(self.logger.throttle(WARN_EVERY), "the camera: {e}");
                }
            }
            Err(e) => log_warn!(self.logger.throttle(WARN_EVERY), "the real camera: {e}"),
        }
    }

    fn draw(&mut self, lens: Lens) -> Result<Vec<u8>, RealError> {
        let Some((_, real)) = &self.real else {
            return Err(RealError::Picture);
        };
        let size = [real.width as usize, real.height as usize];
        let redraw = match self.redraw.take().filter(|r| r.fits(size, &lens)) {
            Some(built) => built,
            None => Redraw::new(size, self.view, lens)?,
        };
        let drawn = redraw.draw(&Picture {
            size,
            step: real.step as usize,
            encoding: &real.encoding,
            data: &real.data,
        });
        self.redraw = Some(redraw);
        drawn
    }
}
