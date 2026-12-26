//! The TI IWR6843AOP mmWave radar's config and UART frames, with no ROS and no I/O.
//!
//! The Rust port of the 2025-26 team's Python driver (`TI.py`, `pc_publisher.py`,
//! `mock_radar_publisher.py`; PROVENANCE.md), rule for rule, except where a rule is marked
//! "differs" below.
//!
//! | Item | Does |
//! |---|---|
//! | [`RadarCfg::parse`] | the lines to send, out-of-box or tracking mode, the frame period |
//! | [`Roi::parse`] | the `roi` parameter, `xl_xu;yl_yu;zl_zu` |
//! | [`FrameSplitter`] | finds whole frames in the data port's bytes, by the header's length, and when each began |
//! | [`parse_frame`] | one frame to its points (and, in tracking mode, its targets) |
//! | [`points_bytes`], [`targets_bytes`] | the `PointCloud2` data, little-endian `f32` |
//! | [`mock_points`] | the pretend radar's clusters (`mock_radar_publisher`) |
//!
//! TI's frame format: <https://dev.ti.com/tirex/explore/content/radar_toolbox_2_00_00_06/docs/software_guides/Understanding_UART_Data_Output_Format.html>

use std::f64::consts::PI;
use std::fmt;

/// Every frame starts with these 8 bytes.
pub const MAGIC: [u8; 8] = [0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07];

/// The frame header's length: the magic word, 5 words of version and timing, then
/// the point count, the TLV count and the subframe number.
pub const HEADER_LEN: usize = 40;

/// The point fields, in their order in the cloud, all `f32`.
pub const POINT_FIELDS: [&str; 5] = ["x", "y", "z", "intensity", "velocity"];

/// The tracked target fields, in their order in the cloud, all `f32`.
pub const TARGET_FIELDS: [&str; 9] = [
    "x",
    "y",
    "z",
    "velocity_x",
    "velocity_y",
    "velocity_z",
    "acceleration_x",
    "acceleration_y",
    "acceleration_z",
];

/// What went wrong, in the config or in a frame.
#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    /// The config has no `profileCfg` or no `frameCfg`.
    CfgMissing(&'static str),
    /// A config word that isn't a number.
    CfgWord { line: String, index: usize },
    /// The `roi` parameter isn't `xl_xu;yl_yu;zl_zu`.
    Roi(String),
    /// The frame ended before what it said it held.
    Short,
    /// The point count and the first TLV's length disagree.
    PointCount { header: u32, tlv: i64 },
    /// A TLV of the wrong type where another was due.
    Tlv { expected: u32, found: u32 },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CfgMissing(what) => write!(f, "the cfg has no {what} line"),
            Self::CfgWord { line, index } => {
                write!(f, "word {index} of the cfg line {line:?} is not a number")
            }
            Self::Roi(roi) => write!(f, "roi {roi:?} is not xl_xu;yl_yu;zl_zu"),
            Self::Short => write!(f, "the frame is shorter than its header says"),
            Self::PointCount { header, tlv } => {
                write!(f, "the header says {header} points, the TLV holds {tlv}")
            }
            Self::Tlv { expected, found } => write!(f, "TLV {found} where TLV {expected} was due"),
        }
    }
}

impl std::error::Error for Error {}

/// Which kind of config the radar runs, from the cfg file's name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// TI's out-of-box demo (`base.cfg`): points, turned to x forward, y left.
    OutOfBox,
    /// TI's 3D people tracking: compressed points in TI's axes (x right, y forward), and
    /// tracked targets.
    Tracking,
}

impl Mode {
    /// "tracking" before the path's first `.` (the Python's test, a `.` in a folder name
    /// included).
    pub fn from_path(path: &str) -> Self {
        let stem = path.split('.').next().unwrap_or_default();
        if stem.contains("tracking") {
            Self::Tracking
        } else {
            Self::OutOfBox
        }
    }
}

/// A radar config, ready to send.
#[derive(Debug, Clone, PartialEq)]
pub struct RadarCfg {
    /// The lines to write to the command port, each followed by `\n`; `%` comments out.
    pub lines: Vec<String>,
    /// The mode, from the file's path.
    pub mode: Mode,
    /// `frameCfg`'s period, ms: how long to wait when the data port has nothing.
    pub ms_per_frame: f64,
}

impl RadarCfg {
    /// Reads a cfg file's text; `path` picks the mode.
    ///
    /// # Errors
    ///
    /// [`Error::CfgMissing`] without a `profileCfg` and a `frameCfg` line;
    /// [`Error::CfgWord`] when the frame period isn't a number.
    pub fn parse(path: &str, text: &str) -> Result<Self, Error> {
        let lines: Vec<String> = text
            .split_inclusive('\n')
            .filter(|l| !l.starts_with('%'))
            .map(|l| l.trim_end_matches(['\r', '\n']).to_owned())
            .collect();
        let first = |name: &str| {
            lines
                .iter()
                .find(|l| l.split(' ').next().is_some_and(|w| w.contains(name)))
        };
        first("profileCfg").ok_or(Error::CfgMissing("profileCfg"))?;
        let frame = first("frameCfg").ok_or(Error::CfgMissing("frameCfg"))?;
        let ms_per_frame = frame
            .split(' ')
            .nth(5)
            .and_then(|w| w.parse::<f64>().ok())
            .ok_or_else(|| Error::CfgWord {
                line: frame.clone(),
                index: 5,
            })?;
        Ok(Self {
            lines,
            mode: Mode::from_path(path),
            ms_per_frame,
        })
    }
}

/// A box the points must be in, metres, in the published axes. Bounds included.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Roi {
    /// x's lower and upper bound.
    pub x: (f64, f64),
    /// y's.
    pub y: (f64, f64),
    /// z's.
    pub z: (f64, f64),
}

impl Roi {
    /// The `roi` parameter: '' for none, or `xl_xu;yl_yu;zl_zu`.
    ///
    /// # Errors
    ///
    /// [`Error::Roi`] for anything else. (The Python warned and ran with no box when
    /// the parts weren't three, and crashed on a bad number.)
    pub fn parse(text: &str) -> Result<Option<Self>, Error> {
        if text.is_empty() {
            return Ok(None);
        }
        let bad = || Error::Roi(text.to_owned());
        let bounds = text
            .split(';')
            .map(|part| {
                let (l, u) = part.trim().split_once('_').ok_or_else(bad)?;
                let l = l.trim().parse::<f64>().map_err(|_| bad())?;
                let u = u.trim().parse::<f64>().map_err(|_| bad())?;
                Ok((l, u))
            })
            .collect::<Result<Vec<_>, Error>>()?;
        match bounds.as_slice() {
            &[x, y, z] => Ok(Some(Self { x, y, z })),
            _ => Err(bad()),
        }
    }

    /// True when the point is inside, bounds included.
    pub fn contains(&self, p: &Point) -> bool {
        let within = |v: f64, (l, u): (f64, f64)| l <= v && v <= u;
        within(p.x, self.x) && within(p.y, self.y) && within(p.z, self.z)
    }
}

/// One point, as published.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m.
    pub z: f64,
    /// The signal to noise ratio, dB.
    pub intensity: f64,
    /// The radial velocity, m/s.
    pub velocity: f64,
}

/// A tracked target: position (m), velocity (m/s), acceleration (m/s²), x, y, z each.
pub type Target = [f64; 9];

/// What one frame holds.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    /// The points, after the region of interest.
    pub points: Vec<Point>,
    /// The tracked targets (tracking mode only).
    pub targets: Vec<Target>,
}

/// Little-endian reads that fail at the end of the frame.
struct Reader<'a> {
    buf: &'a [u8],
    at: usize,
}

impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> Result<[u8; N], Error> {
        let bytes = self
            .buf
            .get(self.at..self.at + N)
            .and_then(|b| <[u8; N]>::try_from(b).ok())
            .ok_or(Error::Short)?;
        self.at += N;
        Ok(bytes)
    }
    fn u8(&mut self) -> Result<u8, Error> {
        self.take::<1>().map(|[b]| b)
    }
    fn u16(&mut self) -> Result<u16, Error> {
        self.take().map(u16::from_le_bytes)
    }
    fn u32(&mut self) -> Result<u32, Error> {
        self.take().map(u32::from_le_bytes)
    }
    fn f32(&mut self) -> Result<f64, Error> {
        self.take().map(|b| f64::from(f32::from_le_bytes(b)))
    }
    fn skip(&mut self, n: usize) -> Result<(), Error> {
        if self.at + n > self.buf.len() {
            return Err(Error::Short);
        }
        self.at += n;
        Ok(())
    }
    fn tlv(&mut self) -> Result<(u32, u32), Error> {
        Ok((self.u32()?, self.u32()?))
    }
}

/// One frame, from its magic word to the next one's.
///
/// # Errors
///
/// [`Error`] when the frame is short, its counts disagree or a TLV is out of place: drop
/// the frame.
pub fn parse_frame(frame: &[u8], mode: Mode, roi: Option<&Roi>) -> Result<Frame, Error> {
    let mut r = Reader { buf: frame, at: 28 };
    let num_points = r.u32()?;
    let num_tlvs = r.u32()?;
    let _subframe = r.u32()?;
    let mut out = match mode {
        Mode::OutOfBox => out_of_box(&mut r, num_points, num_tlvs)?,
        Mode::Tracking => tracking(&mut r, num_points)?,
    };
    if let Some(roi) = roi {
        out.points.retain(|p| roi.contains(p));
    }
    Ok(out)
}

/// TLV 1 (the points, TI's x right, y forward) and TLV 7 (their SNR). Extra TLVs (heat
/// maps) are left: the Python only drew them.
fn out_of_box(r: &mut Reader<'_>, num_points: u32, num_tlvs: u32) -> Result<Frame, Error> {
    // Differs: a frame with nothing in it is an empty cloud (the contract's "an empty
    // cloud when it sees nothing"); the Python dropped it.
    if num_points == 0 || num_tlvs == 0 {
        return Ok(Frame {
            points: Vec::new(),
            targets: Vec::new(),
        });
    }
    let (kind, len) = r.tlv()?;
    if num_points != len / 16 {
        return Err(Error::PointCount {
            header: num_points,
            tlv: i64::from(len / 16),
        });
    }
    if kind != 1 {
        return Err(Error::Tlv {
            expected: 1,
            found: kind,
        });
    }
    let mut points = (0..num_points)
        .map(|_| {
            let (x, y, z, velocity) = (r.f32()?, r.f32()?, r.f32()?, r.f32()?);
            // To REP-103: forward is TI's y, left is TI's -x.
            Ok(Point {
                x: y,
                y: -x,
                z,
                intensity: 0.0,
                velocity,
            })
        })
        .collect::<Result<Vec<_>, Error>>()?;
    let (kind, _) = r.tlv()?;
    if kind != 7 {
        return Err(Error::Tlv {
            expected: 7,
            found: kind,
        });
    }
    for p in &mut points {
        let snr = r.u16()?;
        let _noise = r.u16()?;
        p.intensity = f64::from(snr) / 10.0;
    }
    Ok(Frame {
        points,
        targets: Vec::new(),
    })
}

/// TLV 1020 (compressed points, in spherical units) and TLV 1010 (the targets).
fn tracking(r: &mut Reader<'_>, num_points: u32) -> Result<Frame, Error> {
    let (kind, len) = r.tlv()?;
    // The Python's int((len - 20) / 8): toward zero.
    let in_tlv = (i64::from(len) - 20) / 8;
    if i64::from(num_points) != in_tlv {
        return Err(Error::PointCount {
            header: num_points,
            tlv: in_tlv,
        });
    }
    if kind != 1020 {
        return Err(Error::Tlv {
            expected: 1020,
            found: kind,
        });
    }
    let (elevation_unit, azimuth_unit) = (r.f32()?, r.f32()?);
    let (vel_unit, range_unit, snr_unit) = (r.f32()?, r.f32()?, r.f32()?);
    let points = (0..num_points)
        .map(|_| {
            let elevation = f64::from(r.u8()? as i8) * elevation_unit;
            let azimuth = f64::from(r.u8()? as i8) * azimuth_unit;
            let vel = f64::from(r.u16()? as i16);
            let range = f64::from(r.u16()?) * range_unit;
            let snr = f64::from(r.u16()?);
            // TI's axes, as the Python left them: x right, y forward.
            Ok(Point {
                x: range * elevation.cos() * azimuth.sin(),
                y: range * elevation.cos() * azimuth.cos(),
                z: range * elevation.sin(),
                intensity: snr * snr_unit / 10.0,
                velocity: vel * vel_unit,
            })
        })
        .collect::<Result<Vec<_>, Error>>()?;
    // Differs: a frame without the target TLV has no targets (the Python dropped the
    // frame), and each target is 112 bytes apart (the Python read 56 and lost its place
    // after the first): id, 9 state floats, a 4x4 matrix, gain, confidence.
    let targets = match r.tlv() {
        Ok((1010, len)) if len % 112 == 0 => (0..len / 112)
            .map(|_| {
                let start = r.at;
                r.skip(4)?;
                let mut state = [0.0; 9];
                for s in &mut state {
                    *s = r.f32()?;
                }
                r.at = start;
                r.skip(112)?;
                Ok(state)
            })
            .collect::<Result<Vec<_>, Error>>()?,
        _ => Vec::new(),
    };
    Ok(Frame { points, targets })
}

/// Finds whole frames in the data port's bytes: each as long as its header says, or, where
/// that can't be right, from one magic word to the next.
///
/// Differs (26 Dec): the Python, and this until then, cut a frame only when the next one
/// began, so every frame went out a frame (100 ms) late. `T`: when bytes arrived (an
/// `Instant` in the node); each frame comes with its first bytes' time.
#[derive(Debug, Clone)]
pub struct FrameSplitter<T> {
    buf: Vec<u8>,
    /// (Where each push's bytes begin in `buf`, when they came), oldest first.
    arrivals: Vec<(usize, T)>,
}

impl<T> Default for FrameSplitter<T> {
    fn default() -> Self {
        Self {
            buf: Vec::new(),
            arrivals: Vec::new(),
        }
    }
}

/// Where the header holds the whole frame's length in bytes, padding included.
const LENGTH_AT: usize = 12;

impl<T: Copy> FrameSplitter<T> {
    /// The most kept while no whole frame comes, so noise can't grow it forever.
    pub const MAX_BUFFER: usize = 1 << 20;
    /// The longest frame the header's length is believed for: the radar's own is a few kB
    /// (heat maps: 32 kB).
    pub const MAX_FRAME: usize = 1 << 16;

    /// Adds bytes from the port, read `at`.
    pub fn push(&mut self, bytes: &[u8], at: T) {
        if bytes.is_empty() {
            return;
        }
        self.arrivals.push((self.buf.len(), at));
        self.buf.extend_from_slice(bytes);
        self.drop_front(self.buf.len().saturating_sub(Self::MAX_BUFFER));
    }

    /// The next whole frame and when its first bytes came. Differs: the bytes after the
    /// frame stay, so the next frame isn't lost (the Python emptied its buffer, and lost
    /// every other frame when a read held more than one).
    pub fn next_frame(&mut self) -> Option<(Vec<u8>, T)> {
        let start = find(&self.buf, 0)?;
        let next = find(&self.buf, start + 1);
        let end = match self.length_at(start) {
            // A frame whose bytes were lost runs into the next one: cut there.
            Some(length) => next.map_or(start + length, |n| n.min(start + length)),
            None => next?,
        };
        let frame = self.buf.get(start..end)?.to_vec();
        let at = self
            .arrivals
            .iter()
            .rev()
            .find(|(from, _)| *from <= start)?
            .1;
        self.drop_front(end);
        Some((frame, at))
    }

    /// The length the header at `start` gives, if it is in and could be one.
    fn length_at(&self, start: usize) -> Option<usize> {
        let at = start + LENGTH_AT;
        let word = <[u8; 4]>::try_from(self.buf.get(at..at + 4)?).ok()?;
        usize::try_from(u32::from_le_bytes(word))
            .ok()
            .filter(|n| (HEADER_LEN..=Self::MAX_FRAME).contains(n))
    }

    /// Forgets the first `n` bytes.
    fn drop_front(&mut self, n: usize) {
        if n == 0 {
            return;
        }
        self.buf.drain(..n);
        // The push that holds the new first byte is the oldest one kept.
        let keep = self.arrivals.iter().rposition(|(from, _)| *from <= n);
        self.arrivals.drain(..keep.unwrap_or(0));
        for (from, _) in &mut self.arrivals {
            *from = from.saturating_sub(n);
        }
        if self.buf.is_empty() {
            self.arrivals.clear();
        }
    }
}

fn find(buf: &[u8], from: usize) -> Option<usize> {
    buf.get(from..)?
        .windows(MAGIC.len())
        .position(|w| w == MAGIC)
        .map(|i| i + from)
}

/// The points as `PointCloud2` data: x, y, z, intensity, velocity, `f32` little-endian,
/// 20 bytes a point.
pub fn points_bytes(points: &[Point]) -> Vec<u8> {
    points
        .iter()
        .flat_map(|p| [p.x, p.y, p.z, p.intensity, p.velocity])
        .flat_map(|v| (v as f32).to_le_bytes())
        .collect()
}

/// The targets as `PointCloud2` data: [`TARGET_FIELDS`], `f32` little-endian, 36 bytes
/// a target.
pub fn targets_bytes(targets: &[Target]) -> Vec<u8> {
    targets
        .iter()
        .flatten()
        .flat_map(|&v| (v as f32).to_le_bytes())
        .collect()
}

/// The pretend radar's kind of clusters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MockMode {
    /// Three clusters that sway.
    Moving,
    /// Three clusters that stay put.
    Static,
}

impl MockMode {
    /// `static`, or anything else: moving (as the Python).
    pub fn from_name(name: &str) -> Self {
        if name == "static" {
            Self::Static
        } else {
            Self::Moving
        }
    }
}

/// The pretend radar's points at `t` seconds: three clusters of 10, 12 and 14 points.
pub fn mock_points(mode: MockMode, t: f64) -> Vec<Point> {
    let clusters: [(f64, f64, f64, f64, u32, f64); 3] = match mode {
        MockMode::Static => [
            (2.2, 1.2, 0.0, 0.15, 10, 0.0),
            (2.4, -1.0, 0.0, 0.18, 12, 0.0),
            (5.0, 0.2, 0.0, 0.22, 14, 0.0),
        ],
        MockMode::Moving => [
            (2.0 + 0.6 * (0.6 * t).sin(), 1.0, 0.0, 0.14, 10, 0.8),
            (2.5, -1.2 + 0.4 * (0.9 * t).sin(), 0.0, 0.16, 12, -0.5),
            (4.7 + 0.3 * (0.4 * t).sin(), 0.1, 0.0, 0.20, 14, 0.3),
        ],
    };
    clusters
        .iter()
        .flat_map(|&(cx, cy, cz, spread, count, velocity)| {
            (0..count).map(move |i| {
                let angle = 2.0 * PI * f64::from(i) / f64::from(count.max(1));
                let radius = spread * (0.55 + 0.45 * (f64::from(i % 3) / 2.0));
                Point {
                    x: cx + radius * angle.cos(),
                    y: cy + radius * angle.sin(),
                    z: cz + 0.03 * (angle * 2.0).sin(),
                    intensity: 1.0 + f64::from(i % 4) * 0.2,
                    velocity,
                }
            })
        })
        .collect()
}

#[cfg(test)]
mod tests;
