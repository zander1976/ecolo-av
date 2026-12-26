//! Latitude and longitude to the map frame, and back, exactly as navsat_transform does it.
//!
//! navsat_transform (robot_localization, `use_local_cartesian: true` since 26 Dec) puts a
//! GPS fix on the map with GeographicLib's `LocalCartesian`: the flat plane that touches
//! the Earth at the datum, in **true metres**, x east and y north there. [`Datum`] does the
//! same, so a street drawn from OpenStreetMap lands where navsat_transform puts the car.
//!
//! Until then it was UTM, whose metre is 0.036 % short at our datum: 0.33 m off at 900 m
//! from the lane map, the lidar map and the simulator, which were in true metres all along
//! (the audit of 23 Dec, 2.2). The tests check this against GeographicLib's `CartConvert`.
//!
//! The plane leaves the round Earth slowly: a place d m away is d^3 / 2.4e14 m short (under
//! a millimetre at 5 km), and its height under the plane isn't given.

use std::f64::consts::PI;

use serde::Deserialize;
use thiserror::Error;

use crate::geom::Point;

/// WGS 84: the GPS ellipsoid. Equatorial radius (m) and flattening.
const A: f64 = 6_378_137.0;
const F: f64 = 1.0 / 298.257_223_563;
/// The first eccentricity, squared.
const E2: f64 = F * (2.0 - F);
/// A place on the Earth, in degrees (WGS 84).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LatLon {
    /// Degrees north.
    pub lat: f64,
    /// Degrees east.
    pub lon: f64,
}

impl LatLon {
    /// A place from its latitude and longitude (degrees).
    #[must_use]
    pub const fn new(lat: f64, lon: f64) -> Self {
        Self { lat, lon }
    }

    /// On the globe: finite, |lat| <= 90, |lon| <= 180.
    #[must_use]
    pub fn is_valid(self) -> bool {
        self.lat.is_finite()
            && self.lon.is_finite()
            && self.lat.abs() <= 90.0
            && self.lon.abs() <= 180.0
    }
}

/// A place `up` m over the ellipsoid, from the Earth's centre (m): x through Greenwich on
/// the equator, z through the north pole.
fn from_centre(p: LatLon, up: f64) -> [f64; 3] {
    let ((sin, cos), (sin_lon, cos_lon)) =
        (p.lat.to_radians().sin_cos(), p.lon.to_radians().sin_cos());
    let normal = A / (1.0 - E2 * sin * sin).sqrt();
    let r = (normal + up) * cos;
    [r * cos_lon, r * sin_lon, (normal * (1.0 - E2) + up) * sin]
}

/// Why a datum can't be used.
#[derive(Debug, Error)]
pub enum DatumError {
    /// The text isn't a navsat_transform parameters file with a datum.
    #[error("not a navsat_transform parameters file with a datum: {0}")]
    Yaml(#[from] serde_saphyr::Error),
    /// The datum isn't three numbers.
    #[error("the datum must be [lat, lon, yaw]: {0:?}")]
    Shape(Vec<f64>),
    /// The datum isn't a place on the Earth.
    #[error("the datum isn't on the globe: {0:?}")]
    OffTheGlobe(LatLon),
}

/// navsat_transform's parameters (aav_localization's `config/navsat.yaml`), built in:
/// the datum when no `--navsat` file is given.
pub const BUILT_IN_NAVSAT_YAML: &str =
    include_str!("../../../../../pose/aav_localization/config/navsat.yaml");

/// The map frame's anchor on the Earth: map (0, 0) is the datum, x east, y north.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Datum {
    /// Map (0, 0) on the Earth.
    pub origin: LatLon,
    /// The datum from the Earth's centre, m.
    centre: [f64; 3],
    /// The datum's own yaw, radians: how far the map is turned from true east.
    turn: f64,
}

#[derive(Deserialize)]
struct NavsatFile {
    navsat_transform: NavsatNode,
}

#[derive(Deserialize)]
struct NavsatNode {
    #[serde(rename = "ros__parameters")]
    params: NavsatParams,
}

#[derive(Deserialize)]
struct NavsatParams {
    datum: Vec<f64>,
}

impl Datum {
    /// A datum at `origin`, with the map's x axis east (yaw 0).
    ///
    /// # Errors
    ///
    /// [`DatumError::OffTheGlobe`] if `origin` isn't a place on the Earth.
    pub fn new(origin: LatLon) -> Result<Self, DatumError> {
        Self::with_yaw(origin, 0.0)
    }

    /// A datum with navsat_transform's third number, the yaw (radians): it turns the map
    /// frame. Our navsat.yaml keeps it 0.
    ///
    /// # Errors
    ///
    /// [`DatumError::OffTheGlobe`] if `origin` isn't a place on the Earth, or `yaw` isn't a number.
    pub fn with_yaw(origin: LatLon, yaw: f64) -> Result<Self, DatumError> {
        if !(origin.is_valid() && yaw.is_finite()) {
            return Err(DatumError::OffTheGlobe(origin));
        }
        Ok(Self {
            origin,
            centre: from_centre(origin, 0.0),
            turn: yaw,
        })
    }

    /// From navsat_transform's parameters file (`navsat.yaml`):
    /// `navsat_transform: ros__parameters: datum: [lat, lon, yaw]`.
    ///
    /// # Errors
    ///
    /// [`DatumError`] if the file has no datum, it isn't three numbers, or it isn't on the Earth.
    pub fn from_navsat_yaml(text: &str) -> Result<Self, DatumError> {
        let file: NavsatFile = serde_saphyr::from_str(text)?;
        match file.navsat_transform.params.datum.as_slice() {
            &[lat, lon, yaw] => Self::with_yaw(LatLon::new(lat, lon), yaw),
            &[lat, lon] => Self::new(LatLon::new(lat, lon)),
            other => Err(DatumError::Shape(other.to_vec())),
        }
    }

    /// A place on the map, in metres from the datum.
    #[must_use]
    pub fn to_map(&self, p: LatLon) -> Point {
        let at = from_centre(p, 0.0);
        let [x, y, z] = std::array::from_fn(|i| at[i] - self.centre[i]);
        let ((sin, cos), (sin_lon, cos_lon)) = self.sines();
        let out = cos_lon * x + sin_lon * y;
        Point::new(cos_lon * y - sin_lon * x, cos * z - sin * out).rotated(-self.turn)
    }

    /// A map point on the Earth: the opposite of [`Datum::to_map`].
    #[must_use]
    pub fn to_lat_lon(&self, p: Point) -> LatLon {
        // Newton on the forward way: the ellipsoid's own radii at the datum give the step.
        // Each round shrinks the error a thousandfold or more near the datum.
        let sin = self.origin.lat.to_radians().sin();
        let w = 1.0 - E2 * sin * sin;
        let per_lat = (A * (1.0 - E2) / w.powf(1.5)).to_radians();
        let per_lon = (A / w.sqrt()).to_radians();
        let mut at = self.origin;
        for _ in 0..20 {
            let here = self.to_map(at);
            let off = Point::new(p.x - here.x, p.y - here.y).rotated(self.turn);
            at.lat += off.y / per_lat;
            at.lon += off.x / (per_lon * at.lat.to_radians().cos());
            if off.x.hypot(off.y) < 1e-6 {
                break;
            }
        }
        at
    }

    fn sines(&self) -> ((f64, f64), (f64, f64)) {
        (
            self.origin.lat.to_radians().sin_cos(),
            self.origin.lon.to_radians().sin_cos(),
        )
    }
}

/// Web Mercator (the tiles' projection): x and y from 0 to 1 across the world, y down.
#[must_use]
pub fn to_web_mercator(p: LatLon) -> (f64, f64) {
    let lat = p.lat.clamp(-85.051_128_78, 85.051_128_78).to_radians();
    let x = (p.lon + 180.0) / 360.0;
    let y = (1.0 - (lat.tan() + 1.0 / lat.cos()).ln() / PI) / 2.0;
    (x, y)
}

/// The opposite of [`to_web_mercator`].
#[must_use]
pub fn from_web_mercator(x: f64, y: f64) -> LatLon {
    let lat = (PI * (1.0 - 2.0 * y)).sinh().atan().to_degrees();
    LatLon::new(lat, x * 360.0 - 180.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Our navsat.yaml's datum: roughly Carleton University.
    const DATUM: LatLon = LatLon::new(45.3860, -75.6960);

    /// The map frame, as navsat_transform makes it. The answers are GeographicLib's
    /// (`CartConvert -l 45.3860 -75.6960 0 -p 6`), the library it calls.
    const CARTCONVERT: [(LatLon, f64, f64); 5] = [
        // Carleton University, 1.35 km north-east, Parliament Hill, the extract's corners.
        (LatLon::new(45.3835, -75.6974), -109.646_719, -277.847_288),
        (LatLon::new(45.3950, -75.6845), 900.486_846, 1_000.319_005),
        (LatLon::new(45.4215, -75.6972), -93.919_918, 3_945.458_654),
        (LatLon::new(45.2, -76.0), -23_885.790_833, -20_626.431_408),
        (LatLon::new(45.55, -75.4), 23_114.198_584, 18_269.588_616),
    ];

    #[test]
    fn the_map_frame_matches_navsat_transform() {
        let d = Datum::new(DATUM).expect("a valid datum");
        assert_eq!(d.to_map(DATUM), Point::new(0.0, 0.0));
        for (p, x, y) in CARTCONVERT {
            let m = d.to_map(p);
            assert!(
                (m.x - x).abs() < 1e-4 && (m.y - y).abs() < 1e-4,
                "{p:?}: {m:?}"
            );
            let back = d.to_lat_lon(m);
            // 1e-10 degrees is about 0.01 mm.
            assert!(
                (back.lat - p.lat).abs() < 1e-10 && (back.lon - p.lon).abs() < 1e-10,
                "{p:?}: {back:?}"
            );
        }
    }

    /// A kilometre on the ground is a kilometre on the map (UTM said 999.64 m).
    #[test]
    fn a_kilometre_is_a_kilometre() {
        let d = Datum::new(DATUM).expect("a valid datum");
        let sin2 = DATUM.lat.to_radians().sin().powi(2);
        let normal = A / (1.0 - E2 * sin2).sqrt();
        let lon = (1000.0 / (normal * DATUM.lat.to_radians().cos())).to_degrees();
        let east = d.to_map(LatLon::new(DATUM.lat, DATUM.lon + lon));
        assert!((east.x - 1000.0).abs() < 0.001, "{east:?}");
        let north = d.to_map(LatLon::new(DATUM.lat + 0.01, DATUM.lon));
        assert!(north.x.abs() < 1e-6, "{north:?}");
    }

    #[test]
    fn the_datums_yaw_turns_the_map() {
        let d = Datum::with_yaw(DATUM, 0.3).expect("a valid datum");
        let (p, x, y) = CARTCONVERT[1];
        let m = d.to_map(p);
        let want = Point::new(x, y).rotated(-0.3);
        assert!(m.distance(want).0 < 1e-3, "{m:?}");
        let back = d.to_lat_lon(m);
        assert!((back.lat - p.lat).abs() < 1e-10 && (back.lon - p.lon).abs() < 1e-10);
    }

    #[test]
    fn the_datum_comes_from_navsat_yaml() {
        let d = Datum::from_navsat_yaml(BUILT_IN_NAVSAT_YAML).expect("navsat.yaml has a datum");
        assert_eq!(d.origin, DATUM);
        let bad = "navsat_transform:\n  ros__parameters:\n    datum: [45.0]\n";
        assert!(matches!(
            Datum::from_navsat_yaml(bad),
            Err(DatumError::Shape(_))
        ));
        let off = "navsat_transform:\n  ros__parameters:\n    datum: [95.0, 0.0, 0.0]\n";
        assert!(matches!(
            Datum::from_navsat_yaml(off),
            Err(DatumError::OffTheGlobe(_))
        ));
        assert!(Datum::from_navsat_yaml("ekf: {}").is_err());
    }

    #[test]
    fn web_mercator_there_and_back() {
        assert_eq!(to_web_mercator(LatLon::new(0.0, 0.0)), (0.5, 0.5));
        let p = LatLon::new(45.3835, -75.6974);
        let (x, y) = to_web_mercator(p);
        let back = from_web_mercator(x, y);
        assert!((back.lat - p.lat).abs() < 1e-10 && (back.lon - p.lon).abs() < 1e-10);
        // North is up: smaller y.
        assert!(to_web_mercator(LatLon::new(46.0, p.lon)).1 < y);
    }
}
