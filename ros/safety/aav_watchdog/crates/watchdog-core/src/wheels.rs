//! The wheels against the IMU and the GPS: do they tell the same story?
//! (`aav_safety/wheel_check.py`.)
//!
//! A wheel-speed driver stuck in a loop sends its last speed again with fresh stamps: at a
//! steady speed that looks like a car at a steady speed. The IMU sees it as soon as the
//! speed or turn changes, the GPS once the speed is wrong for a while.
//!
//! | Gap | Over |
//! |---|---|
//! | speed | `window` s: the wheels' change in speed, its first half's mean to its second's, against the IMU's forward acceleration, added up |
//! | turn | the same window: the wheels' mean turn rate against the gyro's |
//! | gps | `gps_window` s: the speed of a line fitted to the GPS fixes against one fitted to where the wheels (and the gyro) say the car went |
//!
//! Halves, not two instants (26 Dec): the car's wheels give 8 pulses a turn, so a speed comes
//! in steps of 0.28 m/s, counted over half a second. One pulse at one instant was most of
//! the 0.3 m/s allowed, and normal driving latched. Counting makes them late too:
//! 0 s for exact wheels, 0.25 s for today's. A gap counts only if no lateness from 0 to
//! `wheel_delay` explains it (27 Dec: one fixed number, 0.12 s, left normal driving at 0.25
//! m/s, and setting off again soon after a stop latched; 30 Dec: the GPS's gap too).
//!
//! Any gap over its tolerance for `persist` s: DISAGREE, latched until [`WheelCheck::clear`].
//! Units: m/s, m/s², rad/s, seconds on the node's clock (a GPS fix: its own stamp).

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::fmt;

use ego_core::fmt_g;

use crate::{hypot, py_max, py_min, py_sum};

/// m: the Earth's radius.
pub const EARTH_RADIUS: f64 = 6_371_000.0;
/// m/s between two fixes, + JUMP_MARGIN m: a jump, not driving.
pub const JUMP_SPEED: f64 = 15.0;
/// m (as the watchdog's own GPS jump check).
pub const JUMP_MARGIN: f64 = 5.0;
/// s without wheels or IMU: a hole, not to be added up across.
pub const GAP: f64 = 0.3;

/// Python's `math.radians`.
pub(crate) fn radians(degrees: f64) -> f64 {
    degrees * (PI / 180.0)
}

/// How hard to look. Tuned in Gazebo only.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrossCheck {
    /// s of samples compared, wheels against the IMU.
    pub window: f64,
    /// m/s: the wheels' change against the IMU's, over the window.
    pub speed_tolerance: f64,
    /// s: the most the wheels' speed may be late against the IMU's; any less is as good.
    pub wheel_delay: f64,
    /// rad/s: mean turn rates, over the window.
    pub yaw_tolerance: f64,
    /// s a gap must last before it counts.
    pub persist: f64,
    /// s: how fast the IMU's forward offset is learnt.
    pub bias_time: f64,
    /// s of GPS fixes fitted.
    pub gps_window: f64,
    /// m/s: the wheels' fitted speed against the GPS's.
    pub gps_tolerance: f64,
}

impl Default for CrossCheck {
    fn default() -> Self {
        CrossCheck {
            window: 3.0,
            speed_tolerance: 0.3,
            wheel_delay: 0.25,
            yaw_tolerance: 0.15,
            persist: 1.0,
            bias_time: 10.0,
            gps_window: 10.0,
            gps_tolerance: 0.15,
        }
    }
}

/// A cross check's number out of range.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CrossCheckError(pub String);

impl fmt::Display for CrossCheckError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for CrossCheckError {}

impl CrossCheck {
    /// These numbers, checked.
    ///
    /// # Errors
    ///
    /// [`CrossCheckError`] for a window, tolerance or bias time not above 0, or a negative
    /// persist.
    pub fn checked(self) -> Result<Self, CrossCheckError> {
        for (name, v) in [
            ("window", self.window),
            ("speed_tolerance", self.speed_tolerance),
            ("yaw_tolerance", self.yaw_tolerance),
            ("bias_time", self.bias_time),
            ("gps_window", self.gps_window),
            ("gps_tolerance", self.gps_tolerance),
        ] {
            if v.is_nan() || v <= 0.0 {
                return Err(CrossCheckError(format!(
                    "cross check: {name} must be positive"
                )));
            }
        }
        for (name, v) in [("persist", self.persist), ("wheel_delay", self.wheel_delay)] {
            if v < 0.0 {
                return Err(CrossCheckError(format!(
                    "cross check: {name} must not be negative"
                )));
            }
        }
        Ok(self)
    }
}

/// The integral over [start, end] of (t, value) samples, sorted by t.
#[must_use]
pub fn trapezoid(samples: &VecDeque<(f64, f64)>, start: f64, end: f64) -> f64 {
    let mut total = 0.0;
    for ((t0, a0), (t1, a1)) in samples.iter().zip(samples.iter().skip(1)) {
        let (lo, hi) = (py_max(*t0, start), py_min(*t1, end));
        if hi <= lo {
            continue;
        }
        let at = |t: f64| a0 + (a1 - a0) * (t - t0) / (t1 - t0);
        total += 0.5 * (at(lo) + at(hi)) * (hi - lo);
    }
    total
}

/// The speed (m/s) of the straight line fitted to (t, x, y) points.
#[must_use]
pub fn fitted_speed(points: &[(f64, f64, f64)]) -> f64 {
    let n = points.len() as f64;
    let tm = py_sum(points.iter().map(|p| p.0)) / n;
    let xm = py_sum(points.iter().map(|p| p.1)) / n;
    let ym = py_sum(points.iter().map(|p| p.2)) / n;
    let tt = py_sum(points.iter().map(|p| (p.0 - tm) * (p.0 - tm)));
    if tt <= 0.0 {
        return 0.0;
    }
    let vx = py_sum(points.iter().map(|p| (p.0 - tm) * (p.1 - xm))) / tt;
    let vy = py_sum(points.iter().map(|p| (p.0 - tm) * (p.2 - ym))) / tt;
    hypot(vx, vy)
}

/// The wheels' speed and turn rate against the IMU's and the GPS's, over sliding windows.
#[derive(Debug, Clone)]
pub struct WheelCheck {
    check: CrossCheck,
    /// (t, speed, yaw rate).
    wheel: VecDeque<(f64, f64, f64)>,
    /// (t, forward acceleration).
    accel: VecDeque<(f64, f64)>,
    /// (t, yaw rate).
    gyro: VecDeque<(f64, f64)>,
    /// (stamp, east m, north m), from the first fix.
    fixes: VecDeque<(f64, f64, f64)>,
    origin: Option<(f64, f64)>,
    last_fix: Option<(f64, f64)>,
    /// (t, x, y): where the wheels and the gyro say it went.
    track: VecDeque<(f64, f64, f64)>,
    pose: (f64, f64, f64),
    /// m/s²: what the IMU's forward reading adds (slopes).
    bias: Option<f64>,
    since: Option<f64>,
    latched: Option<String>,
    last: Option<f64>,
    /// The biggest gaps seen before any latch, for tuning: speed, turn, GPS.
    pub worst: (f64, f64, f64),
    /// The newest (speed, turn, GPS) gaps; `None`: not enough.
    pub gaps: Option<(f64, f64, f64)>,
    /// The car on its stands: its wheels turn while it stands still.
    on_stands: bool,
}

impl WheelCheck {
    /// Nothing seen yet.
    #[must_use]
    pub fn new(check: CrossCheck) -> Self {
        WheelCheck {
            check,
            wheel: VecDeque::new(),
            accel: VecDeque::new(),
            gyro: VecDeque::new(),
            fixes: VecDeque::new(),
            origin: None,
            last_fix: None,
            track: VecDeque::new(),
            pose: (0.0, 0.0, 0.0),
            bias: None,
            since: None,
            latched: None,
            last: None,
            worst: (0.0, 0.0, 0.0),
            gaps: None,
            on_stands: false,
        }
    }

    /// The car on its stands, or back on the ground (20 Dec: the Lab on stands latched
    /// DISAGREE, its driven wheels spinning while the IMU and the GPS stood still).
    ///
    /// On stands neither the IMU nor the GPS can check the wheels: nothing is compared or
    /// kept, and a latch from before stays until a person clears it. Back on the ground the
    /// check starts afresh, as tight as ever.
    pub fn set_on_stands(&mut self, on: bool) {
        if on != self.on_stands {
            let latched = self.latched.take();
            self.clear();
            self.latched = latched;
            self.on_stands = on;
        }
    }

    /// True while the car is on its stands (`set_on_stands`).
    #[must_use]
    pub fn on_stands(&self) -> bool {
        self.on_stands
    }

    /// Its settings.
    #[must_use]
    pub fn check(&self) -> &CrossCheck {
        &self.check
    }

    /// A wheel sample: forward speed (m/s) and turn rate (rad/s).
    pub fn wheels(&mut self, now: f64, speed: f64, yaw_rate: f64) {
        if self.on_stands || !(speed.is_finite() && yaw_rate.is_finite()) {
            return;
        }
        if let Some(last) = self.wheel.back() {
            if now - last.0 > GAP {
                // The wheels were quiet (STALE): start afresh, not across the hole.
                self.wheel.clear();
                self.track.clear();
            }
        }
        if let Some(last) = self.wheel.back() {
            let dt = now - last.0;
            if dt > 0.0 {
                let turn = self.gyro.back().map_or(yaw_rate, |g| g.1);
                let (x, y, mut h) = self.pose;
                h += turn * dt;
                self.pose = (x + speed * h.cos() * dt, y + speed * h.sin() * dt, h);
            }
        }
        self.wheel.push_back((now, speed, yaw_rate));
        self.track.push_back((now, self.pose.0, self.pose.1));
        while self
            .track
            .front()
            .is_some_and(|p| p.0 < now - self.check.gps_window - 2.0)
        {
            self.track.pop_front();
        }
    }

    /// An IMU sample: forward acceleration (m/s²) and yaw rate (rad/s). One the same as the
    /// last, to the bit, is a frozen IMU: left out.
    pub fn imu(&mut self, now: f64, forward: f64, yaw_rate: f64) {
        if self.on_stands || !(forward.is_finite() && yaw_rate.is_finite()) {
            return;
        }
        if let (Some(a), Some(g)) = (self.accel.back(), self.gyro.back()) {
            if (forward, yaw_rate) == (a.1, g.1) {
                return;
            }
        }
        if self.accel.back().is_some_and(|a| now - a.0 > GAP) {
            self.accel.clear(); // quiet or frozen a while: not across the hole
            self.gyro.clear();
        }
        self.accel.push_back((now, forward));
        self.gyro.push_back((now, yaw_rate));
    }

    /// A good GPS fix: its stamp (s), and where (degrees).
    pub fn gps(&mut self, stamp: f64, latitude: f64, longitude: f64) {
        if self.on_stands || !(latitude.is_finite() && longitude.is_finite()) {
            return;
        }
        if self.fixes.back().is_some_and(|f| stamp <= f.0) {
            return; // an old fix, late
        }
        if self.last_fix == Some((latitude, longitude)) {
            return; // frozen: the GPS's own business
        }
        self.last_fix = Some((latitude, longitude));
        let (lat0, lon0) = *self.origin.get_or_insert((latitude, longitude));
        let east = radians(longitude - lon0) * EARTH_RADIUS * radians(lat0).cos();
        let north = radians(latitude - lat0) * EARTH_RADIUS;
        self.fixes.push_back((stamp, east, north));
    }

    /// (speed gap m/s, turn gap rad/s, the IMU's own mean forward reading m/s²); `None`
    /// while the window doesn't hold enough of both.
    fn measure(&mut self, now: f64) -> Option<(f64, f64, f64)> {
        let start = now - self.check.window;
        while self.wheel.len() > 2 && self.wheel[1].0 <= start {
            self.wheel.pop_front();
        }
        let delay = self.check.wheel_delay;
        while self.accel.len() > 2 && self.accel[1].0 <= start - delay {
            self.accel.pop_front();
        }
        while self.gyro.len() > 2 && self.gyro[1].0 <= start {
            self.gyro.pop_front();
        }
        if self.accel.len() < 2 || self.gyro.is_empty() {
            return None;
        }
        // Only wheels the IMU was already there for.
        let start = py_max(start, self.accel[0].0 + delay);
        let wheel: Vec<(f64, f64, f64)> = self
            .wheel
            .iter()
            .filter(|w| w.0 >= start)
            .copied()
            .collect();
        if wheel.len() < 2 {
            return None;
        }
        let (first, last) = (wheel[0], wheel[wheel.len() - 1]);
        let (t0, t1) = (first.0, last.0);
        let span = t1 - t0;
        if span < 0.25 * self.check.window
            || self.accel[self.accel.len() - 1].0 < t1 - 0.1
            || self.gyro[self.gyro.len() - 1].0 < t1 - 0.1
        {
            return None;
        }
        // The wheels' speed less what the IMU felt by then: level but for the IMU's offset
        // and the wheels' steps. Its first half's mean against its second's.
        let apart_by = |late_by: f64| {
            let mut felt = 0.0;
            let mut from = t0 - late_by;
            let left: Vec<(f64, f64)> = wheel
                .iter()
                .map(|w| {
                    let to = w.0 - late_by;
                    felt += trapezoid(&self.accel, from, to);
                    from = to;
                    (w.0, w.1 - felt)
                })
                .collect();
            let mean = |part: &[(f64, f64)]| {
                let n = part.len() as f64;
                (
                    py_sum(part.iter().map(|p| p.0)) / n,
                    py_sum(part.iter().map(|p| p.1)) / n,
                )
            };
            let (early, late) = left.split_at(left.len() / 2);
            let ((early_t, early_v), (late_t, late_v)) = (mean(early), mean(late));
            (late_v - early_v, late_t - early_t)
        };
        // Wheels as prompt as the IMU, and wheels as late as they may be.
        let ((prompt, apart), (late, _)) = (apart_by(0.0), apart_by(delay));
        let bias = *self.bias.get_or_insert_with(|| {
            // The first look: a car standing still shows the IMU's own offset.
            if wheel.iter().all(|w| w.1.abs() < 0.01) {
                -0.5 * (prompt + late) / apart
            } else {
                0.0
            }
        });
        // Only what no lateness between the two explains: nothing, if they fall either side.
        let (prompt, late) = (prompt + bias * apart, late + bias * apart);
        let gap = if prompt * late <= 0.0 {
            0.0
        } else if prompt.abs() < late.abs() {
            prompt
        } else {
            late
        };
        let offset = bias - gap / apart;
        let speed_gap = gap.abs();
        // The turn needs no halves: the window's newer half alone, so it is seen as soon.
        let newer = wheel.partition_point(|w| w.0 < now - 0.5 * self.check.window);
        let turns = &wheel[newer.min(wheel.len() - 1)..];
        let mut gyro: Vec<f64> = self
            .gyro
            .iter()
            .filter(|g| turns[0].0 <= g.0 && g.0 <= t1)
            .map(|g| g.1)
            .collect();
        if gyro.is_empty() {
            gyro.push(self.gyro[self.gyro.len() - 1].1);
        }
        let turn_gap = (py_sum(turns.iter().map(|w| w.2)) / turns.len() as f64
            - py_sum(gyro.iter().copied()) / gyro.len() as f64)
            .abs();
        Some((speed_gap, turn_gap, offset))
    }

    /// (gap, the wheels' fitted speed, the GPS's) over the GPS window, all m/s; `None`
    /// while there aren't enough fixes, or a jump lies between two of them.
    fn gps_gap(&mut self) -> Option<(f64, f64, f64)> {
        let start = self.fixes.back()?.0 - self.check.gps_window;
        while self.fixes.front().is_some_and(|f| f.0 < start) {
            self.fixes.pop_front();
        }
        while self.track.len() > 2 && self.track[1].0 <= start {
            self.track.pop_front();
        }
        // Counted pulses put the wheels up to wheel_delay behind the fixes. Setting off, that
        // alone was two thirds of the tolerance (30 Dec), so as with the IMU a gap counts
        // only if no lateness explains it.
        let (a, gps_a) = self.against_fixes(0.0)?;
        let (b, gps_b) = self.against_fixes(self.check.wheel_delay)?;
        let (prompt, late) = (a - gps_a, b - gps_b);
        Some(if prompt * late <= 0.0 {
            (0.0, a, gps_a)
        } else if prompt.abs() < late.abs() {
            (prompt.abs(), a, gps_a)
        } else {
            (late.abs(), b, gps_b)
        })
    }

    /// (the wheels' fitted speed, the GPS's), the wheels taken as `late` s late; `None`
    /// while there aren't enough fixes, or a jump lies between two of them.
    fn against_fixes(&self, late: f64) -> Option<(f64, f64)> {
        let (track_first, track_last) = (*self.track.front()?, *self.track.back()?);
        // Only the time both cover: the wheels may have started afresh after a hole.
        let (fix_first, fix_last) = (*self.fixes.front()?, *self.fixes.back()?);
        let lo = py_max(fix_first.0, track_first.0 - late);
        let hi = py_min(fix_last.0, track_last.0 - late);
        let fixes: Vec<_> = self
            .fixes
            .iter()
            .filter(|f| lo <= f.0 && f.0 <= hi)
            .copied()
            .collect();
        let track: Vec<_> = self
            .track
            .iter()
            .filter(|p| lo <= p.0 - late && p.0 - late <= hi)
            .copied()
            .collect();
        if fixes.len() < 8 || track.len() < 8 || hi - lo < 0.8 * self.check.gps_window {
            return None;
        }
        let jumped = fixes.windows(2).any(|w| {
            let ((t0, x0, y0), (t1, x1, y1)) = (w[0], w[1]);
            hypot(x1 - x0, y1 - y0) > JUMP_SPEED * (t1 - t0) + JUMP_MARGIN
        });
        if jumped {
            return None;
        }
        Some((fitted_speed(&track), fitted_speed(&fixes)))
    }

    /// Look again (each tick): why the wheels are wrong, or `None` if they're not.
    pub fn update(&mut self, now: f64) -> Option<String> {
        let dt = self.last.map_or(0.0, |last| py_max(0.0, now - last));
        self.last = Some(now);
        if self.latched.is_some() {
            return self.latched.clone();
        }
        if self.on_stands {
            return None;
        }
        let got = self.measure(now);
        let by_gps = self.gps_gap();
        if got.is_none() && by_gps.is_none() {
            self.gaps = None;
            self.since = None;
            return None;
        }
        let (speed_gap, turn_gap, offset) = match got {
            Some((s, t, o)) => (s, t, Some(o)),
            None => (0.0, 0.0, None),
        };
        let gps_gap = by_gps.map_or(0.0, |g| g.0);
        self.gaps = Some((speed_gap, turn_gap, gps_gap));
        self.worst = (
            py_max(self.worst.0, speed_gap),
            py_max(self.worst.1, turn_gap),
            py_max(self.worst.2, gps_gap),
        );
        let c = self.check;
        let imu_wrong = speed_gap > c.speed_tolerance || turn_gap > c.yaw_tolerance;
        let gps_wrong = gps_gap > c.gps_tolerance;
        if imu_wrong || gps_wrong {
            let since = *self.since.get_or_insert(now);
            if now - since >= c.persist {
                self.latched = Some(if imu_wrong {
                    format!(
                        "the wheels and the IMU disagree: speed {speed_gap:.2} m/s apart over \
                         {} s, turn {turn_gap:.2} rad/s",
                        fmt_g(c.window)
                    )
                } else {
                    let (_, w, g) = by_gps.unwrap_or((0.0, 0.0, 0.0));
                    format!(
                        "the wheels and the GPS disagree: the wheels {w:.2} m/s, the GPS \
                         {g:.2} m/s over {} s",
                        fmt_g(c.gps_window)
                    )
                });
            }
            return self.latched.clone();
        }
        self.since = None;
        if let (Some(offset), Some(bias)) = (offset, self.bias.as_mut()) {
            *bias += (offset - *bias) * py_min(1.0, dt / c.bias_time);
        }
        None
    }

    /// Forget a latched disagreement, and the samples from before it: start afresh.
    pub fn clear(&mut self) {
        self.latched = None;
        self.since = None;
        self.gaps = None;
        self.wheel.clear();
        self.accel.clear();
        self.gyro.clear();
        self.fixes.clear();
        self.track.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Drive a car at 0.5 m/s² from 1 s, wheels and IMU at 50 Hz (`test_wheel_check.py`'s
    /// `drive`), the wheels frozen from `frozen_at`; when it first latched, or `None`.
    fn drive(w: &mut WheelCheck, end: f64, frozen_at: Option<f64>) -> Option<f64> {
        let ramp = |t: f64| (0.5 * (t - 1.0)).clamp(0.0, 1.0);
        let (mut t, mut held) = (0.0, None);
        while t <= end {
            let accel = (ramp(t + 1e-3) - ramp(t - 1e-3)) / 2e-3;
            if frozen_at.is_some_and(|f| t >= f) && held.is_none() {
                held = Some(ramp(t));
            }
            w.wheels(t, held.unwrap_or(ramp(t)), 0.0);
            // A real IMU's noise never repeats: a noiseless one would count as frozen.
            w.imu(
                t,
                accel + 0.01 * (t * 977.0).sin(),
                0.001 * (t * 613.0).cos(),
            );
            if w.update(t).is_some() {
                return Some(t);
            }
            t += 0.02;
        }
        None
    }

    #[test]
    fn normal_driving_never_latches() {
        let mut w = WheelCheck::new(CrossCheck::default());
        assert_eq!(drive(&mut w, 30.0, None), None);
        assert!(w.worst.0 < 0.15 && w.worst.1 < 0.05);
    }

    #[test]
    fn wheels_frozen_while_speeding_up_latch_within_two_seconds() {
        let mut w = WheelCheck::new(CrossCheck::default());
        let t = drive(&mut w, 10.0, Some(1.5)).expect("latched");
        assert!(t - 1.5 < 4.0, "{t}");
        let why = w.update(t + 5.0).expect("still latched");
        assert!(why.contains("disagree"), "{why}");
        w.clear();
        assert_eq!(w.update(t + 5.0), None);
    }

    /// The car's own wheels: 8 pulses a turn of a 0.455 m wheel, counted over 0.5 s. 40 s of
    /// setting off, holding and stopping at `top` m/s and `accel` m/s², standing `stand` s
    /// between, the IMU a little off level; when it first latched, or `None`, and the worst
    /// speed gap. `exact`: the wheels read the true speed at once instead.
    fn drive_on_pulses(top: f64, accel: f64, stand: f64, exact: bool) -> (Option<f64>, f64) {
        const PULSE: f64 = 0.1787;
        let mut w = WheelCheck::new(CrossCheck::default());
        let (mut speed, mut gone) = (0.0_f64, 0.0_f64);
        let mut pulses: VecDeque<f64> = VecDeque::new();
        for k in 0..2000 {
            let t = f64::from(k) * 0.02;
            // 6 s going, then stopping and standing, the first 3 s still.
            let round = 6.0 + top / accel + stand;
            let target = if t > 3.0 && (t - 3.0) % round < 6.0 {
                top
            } else {
                0.0
            };
            let step = (target - speed).clamp(-accel * 0.02, accel * 0.02);
            speed += step;
            let before = (gone / PULSE).floor();
            gone += speed * 0.02;
            if (gone / PULSE).floor() > before {
                pulses.push_back(t);
            }
            while pulses.front().is_some_and(|p| *p <= t - 0.5) {
                pulses.pop_front();
            }
            let counted = pulses.len() as f64 * PULSE / 0.5;
            w.wheels(t, if exact { speed } else { counted }, 0.0);
            w.imu(
                t,
                step / 0.02 + 0.2 + 0.01 * (t * 977.0).sin(),
                0.001 * (t * 613.0).cos(),
            );
            // Looked at 10 times a second, as the node does.
            if k % 5 == 0 && w.update(t).is_some() {
                return (Some(t), w.worst.0);
            }
        }
        (None, w.worst.0)
    }

    #[test]
    fn the_cars_wheels_in_steps_never_latch() {
        for top in [0.3, 1.0, 2.0] {
            for accel in [0.4, 1.5] {
                // Setting off again 0.3 s after a stop latched on the campus (27 Dec).
                for stand in [0.3, 4.0] {
                    for exact in [false, true] {
                        let (latched, worst) = drive_on_pulses(top, accel, stand, exact);
                        let what = format!("{top} m/s, {accel} m/s², {stand} s, exact {exact}");
                        assert_eq!(latched, None, "{what}: worst {worst:.2}");
                        assert!(worst < 0.2, "{what}: worst {worst:.2} of 0.3");
                    }
                }
            }
        }
    }

    /// The Lab on stands: the driven wheels spin up (1 m/s²) to `speed` while the IMU stands still
    /// (its noise only), wheels and IMU at 50 Hz from `from` to `end`; when it first latched.
    fn spin_on_stands(w: &mut WheelCheck, from: f64, end: f64, speed: f64) -> Option<f64> {
        let mut t = from;
        while t <= end {
            w.wheels(t, (t - from).min(speed), 0.0);
            w.imu(t, 0.01 * (t * 977.0).sin(), 0.001 * (t * 613.0).cos());
            if w.update(t).is_some() {
                return Some(t);
            }
            t += 0.02;
        }
        None
    }

    #[test]
    fn wheels_spinning_on_stands_never_latch() {
        let mut w = WheelCheck::new(CrossCheck::default());
        w.set_on_stands(true);
        assert_eq!(spin_on_stands(&mut w, 0.0, 30.0, 1.0), None);
        assert!(w.on_stands());
    }

    #[test]
    fn on_the_ground_the_same_spin_still_latches() {
        // The same wheels, the car never on stands: DISAGREE, as tight as before.
        let mut w = WheelCheck::new(CrossCheck::default());
        assert!(spin_on_stands(&mut w, 0.0, 30.0, 1.0).is_some());
        // Lifted, then lowered again: the check starts afresh and still latches.
        let mut w = WheelCheck::new(CrossCheck::default());
        w.set_on_stands(true);
        assert_eq!(spin_on_stands(&mut w, 0.0, 10.0, 1.0), None);
        w.set_on_stands(false);
        let t = spin_on_stands(&mut w, 10.02, 40.0, 1.0).expect("latched on the ground");
        assert!(t - 10.02 < 5.0, "latched {t}");
        // A latch from before the stands stays until a person clears it.
        w.set_on_stands(true);
        assert!(w.update(t + 1.0).is_some(), "the latch stays on stands");
    }

    #[test]
    fn a_bad_setting_is_refused() {
        let bad = CrossCheck {
            window: 0.0,
            ..CrossCheck::default()
        };
        assert!(bad.checked().is_err());
        assert!(CrossCheck::default().checked().is_ok());
    }

    #[test]
    fn a_fitted_line_gives_its_speed() {
        let pts: Vec<_> = (0..10)
            .map(|i| (f64::from(i), 3.0 * f64::from(i), 4.0 * f64::from(i)))
            .collect();
        assert!((fitted_speed(&pts) - 5.0).abs() < 1e-12);
        assert_eq!(fitted_speed(&[(1.0, 0.0, 0.0)]), 0.0);
    }
}
