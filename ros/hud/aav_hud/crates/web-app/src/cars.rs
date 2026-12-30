//! The car picker (the screens in the browser, step 2; the design's sections 6 and 7), with
//! no ROS: which cars this page lists, by id, in which order, and which one it opens on.
//!
//! | | |
//! |---|---|
//! | a car's id ([`CarId`]) | its domain (`61`) on a domain this `aav_web` joins; `61@<laptop>` for a relayed one (step 10) |
//! | who is listed | every car heard by its `/system/car` on a joined domain (world-core's `Registry`); the real car (42) when joined, heard or not; the page's own car, heard or not, whatever its domain (R7) |
//! | the order | the real car, the page's own car, the rest by domain |
//! | the default | the real car if heard, else the page's own car |
//!
//! `heard_s` is kept here: world-core's `Car` keeps no time.

use std::{collections::BTreeMap, fmt, str::FromStr, time::Instant};

use views_wire::Car as Row;
use world_core::cars::{Announcement, Kind, Part, Registry, REAL_DOMAIN};

/// How a page names a car: `/ws/car/<id>`, `?car=<id>`, `/api/snapshot?car=<id>`.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CarId {
    /// The domain it was heard on.
    pub domain: u8,
    /// The laptop that relays it (step 10); `None`: a domain this `aav_web` joins.
    pub relayed_from: Option<String>,
}

impl CarId {
    /// A car on a joined domain.
    #[must_use]
    pub fn on(domain: u8) -> Self {
        Self {
            domain,
            relayed_from: None,
        }
    }
}

impl fmt::Display for CarId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.relayed_from {
            Some(from) => write!(f, "{}@{from}", self.domain),
            None => write!(f, "{}", self.domain),
        }
    }
}

impl FromStr for CarId {
    type Err = String;

    /// `61`, or `61@bens-mbp` (a computer's name: letters, digits, `-` and `.`); `%40` is `@`.
    fn from_str(text: &str) -> Result<Self, String> {
        let text = text.replace("%40", "@");
        let (domain, from) = match text.split_once('@') {
            Some((d, f)) => (d, Some(f)),
            None => (text.as_str(), None),
        };
        let domain = domain
            .parse::<u8>()
            .map_err(|_| format!("car {text}: a domain number first (42, 61...)"))?;
        if let Some(f) = from {
            let fine = !f.is_empty()
                && f.len() <= 64
                && f.bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'.');
            if !fine {
                return Err(format!("car {text}: after @, a computer's name"));
            }
        }
        Ok(Self {
            domain,
            relayed_from: from.map(str::to_owned),
        })
    }
}

/// The topic whose messages say a car is there: its pose, in the map.
pub const POSE: &str = "/localization/odom/global";
/// Grey: a car not heard yet.
const UNHEARD_COLOUR: &str = "#a0a0a0";

/// Every car the page lists.
#[derive(Debug)]
pub struct Cars {
    own: u8,
    joined: Vec<u8>,
    registry: Registry,
    /// When each domain's `/system/car` or pose was last heard.
    heard: BTreeMap<u8, Instant>,
    /// Each domain whose `/system/car` was refused, and why (said once).
    refused: BTreeMap<u8, String>,
}

impl Cars {
    /// The page's own domain (its `ROS_DOMAIN_ID`) and the others it joins (`--domains`).
    #[must_use]
    pub fn new(own: u8, others: &[u8]) -> Self {
        let mut joined = vec![own];
        joined.extend(others.iter().copied().filter(|d| *d != own));
        Self {
            own,
            joined,
            registry: Registry::default(),
            heard: BTreeMap::new(),
            refused: BTreeMap::new(),
        }
    }

    /// The page's own domain.
    #[must_use]
    pub fn own(&self) -> u8 {
        self.own
    }

    /// Whether the page joins `domain`.
    #[must_use]
    pub fn joins(&self, domain: u8) -> bool {
        self.joined.contains(&domain)
    }

    /// A `/system/car` heard on `domain`. `Err`: refused (the domain rule), with why, the
    /// first time only (`None` after).
    pub fn hear_car(
        &mut self,
        domain: u8,
        said: Announcement,
        now: Instant,
    ) -> Result<(), Option<String>> {
        let taken = if domain == self.own {
            self.registry.hear_own_car(domain, said)
        } else {
            self.registry.hear_car(domain, said)
        };
        match taken {
            Ok(_) => {
                self.heard.insert(domain, now);
                Ok(())
            }
            Err(why) => {
                let why = why.to_string();
                let new = self.refused.insert(domain, why.clone()).as_ref() != Some(&why);
                Err(new.then_some(why))
            }
        }
    }

    /// `/system/parts` from `domain` (dropped while no car is announced there).
    pub fn hear_parts(&mut self, domain: u8, parts: Vec<Part>) {
        self.registry.hear_parts(domain, parts);
    }

    /// The car's parts on `domain` (the `parts` frame); empty until `/system/parts` is heard.
    #[must_use]
    pub fn parts(&self, domain: u8) -> views_wire::Parts {
        let list = self
            .registry
            .car(domain)
            .map(|car| {
                car.parts
                    .iter()
                    .map(|p| views_wire::Part {
                        slot: p.slot.clone(),
                        part: p.part.clone(),
                        source: p.source,
                    })
                    .collect()
            })
            .unwrap_or_default();
        views_wire::Parts { list }
    }

    /// The car's pose was heard on `domain`: only its time is kept here.
    pub fn hear_pose(&mut self, domain: u8, now: Instant) {
        if self.joins(domain) {
            self.heard.insert(domain, now);
        }
    }

    fn heard_s(&self, domain: u8, now: Instant) -> Option<f64> {
        self.heard
            .get(&domain)
            .map(|t| now.saturating_duration_since(*t).as_secs_f64())
    }

    /// One car's row, if it is listed.
    #[must_use]
    pub fn row(&self, id: &CarId, now: Instant) -> Option<Row> {
        if id.relayed_from.is_some() || !self.joins(id.domain) {
            return None;
        }
        let domain = id.domain;
        let own = domain == self.own;
        let heard_s = self.heard_s(domain, now);
        if let Some(car) = self.registry.car(domain) {
            let [r, g, b] = car.colour;
            return Some(Row {
                id: id.to_string(),
                own,
                name: car.name.clone(),
                domain,
                kind: car.kind.word().to_owned(),
                colour: format!("#{r:02x}{g:02x}{b:02x}"),
                car_file: car.car_file.clone(),
                fake_parts: car.has_fake_part(),
                heard_s,
                relayed_from: None,
            });
        }
        let name = if domain == REAL_DOMAIN {
            "the real car"
        } else if own {
            "this page's car"
        } else {
            return None;
        };
        Some(Row {
            id: id.to_string(),
            own,
            name: name.to_owned(),
            domain,
            kind: Kind::of_domain(domain)
                .unwrap_or(Kind::Virtual)
                .word()
                .to_owned(),
            colour: UNHEARD_COLOUR.to_owned(),
            car_file: String::new(),
            fake_parts: false,
            heard_s,
            relayed_from: None,
        })
    }

    /// Every listed car: the real car, the page's own car, then the rest by domain.
    #[must_use]
    pub fn rows(&self, now: Instant) -> Vec<Row> {
        let mut domains = self.joined.clone();
        domains.sort_by_key(|d| (*d != REAL_DOMAIN, *d != self.own, *d));
        domains
            .into_iter()
            .filter_map(|d| self.row(&CarId::on(d), now))
            .collect()
    }

    /// `/api/cars`: every listed car ([`Cars::rows`]), the one a page opens on marked.
    #[must_use]
    pub fn listed(&self, now: Instant) -> Vec<Listed> {
        let default = self.default_car(now).to_string();
        self.rows(now)
            .into_iter()
            .map(|car| Listed {
                default: car.id == default,
                car,
            })
            .collect()
    }

    /// The car a page opens on: the real car if heard (and joined), else the page's own.
    #[must_use]
    pub fn default_car(&self, now: Instant) -> CarId {
        let real = CarId::on(REAL_DOMAIN);
        let heard = self.joins(REAL_DOMAIN)
            && self.registry.car(REAL_DOMAIN).is_some()
            && self.heard_s(REAL_DOMAIN, now).is_some();
        if heard {
            real
        } else {
            CarId::on(self.own)
        }
    }

    /// The domain a page may follow for `id`, or why not.
    pub fn follow(&self, id: &CarId) -> Result<u8, String> {
        if id.relayed_from.is_some() {
            return Err(format!(
                "car {id}: relayed cars come with the relay (step 10)"
            ));
        }
        if !self.joins(id.domain) {
            return Err(format!(
                "car {id}: this page doesn't join domain {} (aav_web --domains)",
                id.domain
            ));
        }
        Ok(id.domain)
    }
}

/// One row of `/api/cars`: the car, and whether a page opens on it.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct Listed {
    #[serde(flatten)]
    pub car: Row,
    /// The car a page without `?car=` opens on ([`Cars::default_car`]).
    pub default: bool,
}

/// `?car=<id>` in a query (`car=61&x=1`); `None`: no car named.
#[must_use]
pub fn query_car(query: Option<&str>) -> Option<&str> {
    query?.split('&').find_map(|pair| pair.strip_prefix("car="))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn said(name: &str, kind: u8, domain: u8) -> Announcement {
        Announcement {
            name: name.into(),
            colour: "#e6194b".into(),
            kind,
            domain,
            car_file: "virtual.yaml".into(),
        }
    }

    #[test]
    fn a_car_id_is_its_domain_or_domain_at_laptop() {
        assert_eq!("61".parse::<CarId>(), Ok(CarId::on(61)));
        let relayed: CarId = "61@bens-mbp".parse().unwrap();
        assert_eq!(relayed.relayed_from.as_deref(), Some("bens-mbp"));
        assert_eq!(relayed.to_string(), "61@bens-mbp");
        assert_eq!("61%40bens-mbp".parse::<CarId>(), Ok(relayed));
        for bad in ["", "x", "256", "61@", "61@a/b", "61@a b", "-1"] {
            assert!(bad.parse::<CarId>().is_err(), "{bad}");
        }
        assert_eq!(query_car(Some("x=1&car=62")), Some("62"));
        assert_eq!(query_car(Some("x=1")), None);
        assert_eq!(query_car(None), None);
    }

    #[test]
    fn by_default_the_page_lists_only_its_own_car() {
        let now = Instant::now();
        let cars = Cars::new(61, &[]);
        let rows = cars.rows(now);
        assert_eq!(rows.len(), 1);
        assert_eq!((rows[0].id.as_str(), rows[0].own), ("61", true));
        assert_eq!(rows[0].name, "this page's car");
        assert_eq!(rows[0].heard_s, None);
        assert_eq!(cars.default_car(now), CarId::on(61));
    }

    #[test]
    fn the_real_car_is_listed_first_even_unheard_and_the_default_once_heard() {
        let t0 = Instant::now();
        let mut cars = Cars::new(61, &[42, 62, 61]);
        cars.hear_car(62, said("mpc-2", 1, 62), t0).unwrap();
        cars.hear_car(61, said("twin-1", 1, 61), t0).unwrap();
        let rows = cars.rows(t0);
        let ids: Vec<_> = rows.iter().map(|r| r.id.as_str()).collect();
        assert_eq!(ids, ["42", "61", "62"]);
        assert_eq!(rows[0].name, "the real car");
        assert_eq!(rows[0].kind, "real");
        assert_eq!(rows[0].heard_s, None);
        // Not heard: the page opens on its own car.
        assert_eq!(cars.default_car(t0), CarId::on(61));
        let t1 = t0 + Duration::from_secs(3);
        cars.hear_car(42, said("orin", 0, 42), t1).unwrap();
        assert_eq!(cars.default_car(t1), CarId::on(42));
        let row = cars.row(&CarId::on(62), t1).unwrap();
        assert_eq!(row.colour, "#e6194b");
        assert_eq!(row.kind, "virtual");
        assert!(!row.own);
        assert!((row.heard_s.unwrap() - 3.0).abs() < 1e-6);
    }

    #[test]
    fn the_pages_own_car_on_a_test_domain_is_listed() {
        let now = Instant::now();
        let mut cars = Cars::new(140, &[]);
        cars.hear_car(140, said("dry-run", 1, 140), now).unwrap();
        let rows = cars.rows(now);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].name, "dry-run");
        assert_eq!(rows[0].heard_s, Some(0.0));
    }

    #[test]
    fn the_domain_rule_still_holds_on_the_other_domains() {
        let now = Instant::now();
        let mut cars = Cars::new(61, &[42, 62]);
        // A virtual car claiming the real car's domain: refused, said once.
        assert!(matches!(
            cars.hear_car(42, said("fake", 1, 42), now),
            Err(Some(_))
        ));
        assert_eq!(cars.hear_car(42, said("fake", 1, 42), now), Err(None));
        assert_eq!(cars.row(&CarId::on(42), now).unwrap().name, "the real car");
        // A domain it doesn't join can't be followed, nor a relayed car yet.
        assert!(cars.follow(&CarId::on(63)).is_err());
        assert!(cars.follow(&"62@x".parse().unwrap()).is_err());
        assert_eq!(cars.follow(&CarId::on(62)), Ok(62));
        assert_eq!(cars.row(&CarId::on(63), now), None);
    }

    #[test]
    fn a_fake_part_shows() {
        let now = Instant::now();
        let mut cars = Cars::new(61, &[]);
        cars.hear_car(61, said("twin-1", 1, 61), now).unwrap();
        cars.hear_parts(
            61,
            vec![Part {
                slot: "gps".into(),
                part: "world".into(),
                source: 1,
            }],
        );
        assert!(cars.row(&CarId::on(61), now).unwrap().fake_parts);
        let json = serde_json::to_value(cars.listed(now)).unwrap();
        for field in [
            "id",
            "own",
            "name",
            "domain",
            "kind",
            "colour",
            "car_file",
            "fake_parts",
            "heard_s",
            "relayed_from",
            "default",
        ] {
            assert!(json[0].get(field).is_some(), "{field}");
        }
    }
}
