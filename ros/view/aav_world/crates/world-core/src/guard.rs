//! What the world sim may make in each domain (section 6). The ROS side makes every
//! context, node and subscription from a [`Plan`], and only from one, so these rules are
//! the whole of what it can do there:
//!
//! | | the real car (42) | a virtual car (61-80) |
//! |---|---|---|
//! | discovery | SUBNET: over the car's WiFi | LOCALHOST: this computer only |
//! | publishers, service clients | **none** | the other cars' bodies (step 5): `spawn_entity`, `set_entity_state` |
//! | rosout, parameter services | **off** | off |
//! | subscriptions | **best-effort only**: a slow WiFi reader never holds back the car's publishers | best-effort; the latched two reliable; Ravensim's truth |
//!
//! The attached car's lidar and voxels are subscribed only while it is attached (only
//! they cross the WiFi; the rest is poses at 10 Hz).
//!
//! The **world domain** (101, the peer-to-peer world, `docs/designs/2026-12-14_p2p-world.md`)
//! is a third kind: [`Plan::world`]. Only `/world/bodies`, `/world/peers` and `/world/hints` live there;
//! its discovery is SUBNET with the static peers the car file lists ([`Plan::peers`], set
//! for that context alone by world-ros), or LOCALHOST for a test on one computer.
//!
//! `aav_web` (the screens in the browser, step 2) joins its extra domains (`--domains`)
//! with [`Plan::watch_only`]: the same rules, with no clients and no truth at all, each
//! subscription held only [`When`] its car is listed, selected or attached.

use std::fmt;

use crate::cars::{Kind, WORLD_DOMAIN};

/// Who's who (`aav_interfaces/CarInfo`), latched.
pub const CAR: &str = "/system/car";
/// Each slot's part (`aav_interfaces/Parts`), latched.
pub const PARTS: &str = "/system/parts";
/// The algorithms its launch chose (`diagnostic_msgs/DiagnosticStatus`), latched and said
/// again every 2 s: `aav_web`'s Parts tab.
pub const ALGORITHMS: &str = "/system/algorithms";
/// The car on the map (`nav_msgs/Odometry`, EKF global).
pub const POSE: &str = "/localization/odom/global";
/// The attached car's lidar (`sensor_msgs/PointCloud2`).
pub const LIDAR: &str = "/sensors/lidar/points";
/// The attached car's voxels (`sensor_msgs/PointCloud2`, base_link).
pub const VOXELS: &str = "/perception/voxels/cubes";
/// The car in odom (`nav_msgs/Odometry`, EKF local): the browser views' things onto the map.
pub const LOCAL_POSE: &str = "/localization/odom/local";
/// Its path (`nav_msgs/Path`, map).
pub const PATH: &str = "/plan";
/// The things near it (`aav_interfaces/Things`, odom).
pub const THINGS: &str = "/world/things";
/// What other vehicles see and it doesn't (`aav_interfaces/Warnings`, map): for screens only.
pub const WARNINGS: &str = "/world/warnings";
/// The models a virtual car's Ravensim placed (`visualization_msgs/MarkerArray`), latched.
pub const ENTITIES: &str = "/vehicle/sim/entities";
/// Where they stand (`geometry_msgs/PoseArray`, map), latched.
pub const ENTITY_POSES: &str = "/vehicle/sim/entity_poses";
/// A virtual car's real place (`nav_msgs/Odometry`, map): where its body goes in the others.
pub const TRUTH: &str = "/vehicle/sim/truth";
/// Ravensim's service: put another car's body in (`simulation_interfaces/SpawnEntity`).
pub const SPAWN: &str = "/vehicle/sim/spawn_entity";
/// Ravensim's service: move it (`simulation_interfaces/SetEntityState`).
pub const SET_STATE: &str = "/vehicle/sim/set_entity_state";
/// The world domain: every peer's bodies (`aav_interfaces/WorldBodies`), 20 Hz each.
pub const WORLD_BODIES: &str = "/world/bodies";
/// The world domain: every peer's note (`aav_interfaces/PeerInfo`), latched, every 2 s.
pub const WORLD_PEERS: &str = "/world/peers";
/// The world domain: what each vehicle sees, as hints (`aav_interfaces/Hints`), 5 Hz each.
pub const WORLD_HINTS: &str = "/world/hints";

/// How far discovery reaches: `ROS_AUTOMATIC_DISCOVERY_RANGE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Discovery {
    /// This computer only.
    Localhost,
    /// The network it's on.
    Subnet,
}

impl Discovery {
    /// The value of `ROS_AUTOMATIC_DISCOVERY_RANGE`.
    pub fn env_value(self) -> &'static str {
        match self {
            Discovery::Localhost => "LOCALHOST",
            Discovery::Subnet => "SUBNET",
        }
    }
}

/// A subscription's reliability.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reliability {
    BestEffort,
    Reliable,
}

/// A subscription's durability: latched topics are transient-local.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Durability {
    Volatile,
    TransientLocal,
}

/// When a subscription is held, by how far a screen has gone with its car.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum When {
    /// Always: the car is listed (who it is, its parts, where it is).
    Always,
    /// While a screen has the car selected (`aav_web`'s tabs and views follow it).
    Selected,
    /// While a screen is attached to it: its heavy streams (the lidar).
    Attached,
}

/// One subscription the world sim makes in a domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Subscription {
    pub topic: &'static str,
    pub reliability: Reliability,
    pub durability: Durability,
    /// How far a screen must go with the car before it is held.
    pub when: When,
}

/// Everything the world sim makes in one domain.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Plan {
    pub domain: u8,
    pub kind: Kind,
    pub discovery: Discovery,
    /// The node logs to `/rosout` (a publisher).
    pub rosout: bool,
    /// The node serves its parameters (six services).
    pub parameter_services: bool,
    /// Topics the world sim publishes here.
    pub publishers: Vec<&'static str>,
    /// Services the world sim calls here (a request is a write).
    pub clients: Vec<&'static str>,
    pub subscriptions: Vec<Subscription>,
    /// Static peers for this context alone (`ROS_STATIC_PEERS`: computer names or
    /// addresses), from the car file's `world.peers`. Only the world domain has any; a
    /// car's context never reaches past its own range through them.
    pub peers: Vec<String>,
}

/// Why a plan was refused.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GuardError {
    /// The world sim watches only 42 and 61-80.
    NotWatched(u8),
    /// A rule for the real car's domain broken: in words.
    WritesIntoRealCar(String),
    /// A rule for the world domain broken: in words.
    World(String),
}

impl fmt::Display for GuardError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GuardError::NotWatched(d) => write!(f, "domain {d} isn't watched (42, 61-80)"),
            GuardError::WritesIntoRealCar(why) => write!(f, "the real car's domain: {why}"),
            GuardError::World(why) => write!(f, "the world domain: {why}"),
        }
    }
}

/// `42,61-80` as domains, each once, in order; each must be watched (42, 61-80): the
/// world sim's `--domains` and `aav_web`'s.
///
/// # Errors
///
/// Why, in words, for a domain that is not a number or not watched, or an empty list.
pub fn parse_domains(text: &str) -> Result<Vec<u8>, String> {
    let mut domains = Vec::new();
    for piece in text.split(',').map(str::trim).filter(|p| !p.is_empty()) {
        let number = |t: &str| {
            t.trim()
                .parse::<u8>()
                .map_err(|_| format!("--domains: {t} isn't a domain"))
        };
        let (from, to) = match piece.split_once('-') {
            Some((a, b)) => (number(a)?, number(b)?),
            None => (number(piece)?, number(piece)?),
        };
        for domain in from..=to {
            if Kind::of_domain(domain).is_none() {
                return Err(format!("--domains: {}", GuardError::NotWatched(domain)));
            }
            if !domains.contains(&domain) {
                domains.push(domain);
            }
        }
    }
    if domains.is_empty() {
        return Err("--domains: none given".to_owned());
    }
    Ok(domains)
}

/// The plan for a watched domain: 42 is the real car's, 61-80 virtual cars', 101 the
/// world's (with no static peers: [`Plan::world`] gives them).
///
/// # Errors
///
/// [`GuardError::NotWatched`] when the domain is not watched, or an error from [`Plan::check`].
pub fn plan(domain: u8) -> Result<Plan, GuardError> {
    if domain == WORLD_DOMAIN {
        return Plan::world(Discovery::Subnet, Vec::new());
    }
    let kind = Kind::of_domain(domain).ok_or(GuardError::NotWatched(domain))?;
    let discovery = match kind {
        Kind::Real => Discovery::Subnet,
        Kind::Virtual | Kind::World => Discovery::Localhost,
    };
    let plan = Plan::for_kind(kind, domain, discovery);
    plan.check()?;
    Ok(plan)
}

impl Plan {
    /// A kind's rules on any domain. [`plan`] is the one to use; this is for tests, which
    /// keep the real car's rules on a test domain on this computer.
    pub fn for_kind(kind: Kind, domain: u8, discovery: Discovery) -> Self {
        // A latched topic. On the real car's domain even these are best-effort: a
        // best-effort reader never gets the message kept from before it joined (measured
        // 3 Dec, Cyclone DDS: the design's DQ5 row), so car_announcer says both again
        // every 2 s.
        let latched_reliability = match kind {
            Kind::Real => Reliability::BestEffort,
            Kind::Virtual | Kind::World => Reliability::Reliable,
        };
        let latched = |topic| Subscription {
            topic,
            reliability: latched_reliability,
            durability: Durability::TransientLocal,
            when: When::Always,
        };
        let stream = |topic, when| Subscription {
            topic,
            reliability: Reliability::BestEffort,
            durability: Durability::Volatile,
            when,
        };
        let subscriptions = vec![
            latched(CAR),
            latched(PARTS),
            stream(POSE, When::Always),
            stream(LIDAR, When::Attached),
            stream(VOXELS, When::Attached),
        ];
        // Watch only, on every car's domain (the peer-to-peer world, step 3): each virtual
        // car's own sim_bodies places the others now (aav_peer), not the world sim.
        let clients = Vec::new();
        Self {
            domain,
            kind,
            discovery,
            rosout: false,
            parameter_services: false,
            publishers: Vec::new(),
            clients,
            subscriptions,
            peers: Vec::new(),
        }
    }

    /// The world domain's plan ([`WORLD_DOMAIN`]): `/world/bodies`, `/world/peers` and
    /// `/world/hints` published and read, nothing else; rosout and parameter services off. `discovery`:
    /// SUBNET (with `peers`, the car file's `world.peers`, where multicast is blocked), or
    /// LOCALHOST for a test on one computer, which takes no peers.
    ///
    /// # Errors
    ///
    /// An error from [`Plan::check`].
    pub fn world(discovery: Discovery, peers: Vec<String>) -> Result<Self, GuardError> {
        let plan = Self::world_on(WORLD_DOMAIN, discovery, peers);
        plan.check()?;
        Ok(plan)
    }

    /// The world's rules on any domain. [`Plan::world`] is the one to use; this is for
    /// tests, which may keep the world on a test domain.
    pub fn world_on(domain: u8, discovery: Discovery, peers: Vec<String>) -> Self {
        let bodies = Subscription {
            topic: WORLD_BODIES,
            reliability: Reliability::BestEffort,
            durability: Durability::Volatile,
            when: When::Always,
        };
        let hints = Subscription {
            topic: WORLD_HINTS,
            ..bodies
        };
        let notes = Subscription {
            topic: WORLD_PEERS,
            reliability: Reliability::Reliable,
            durability: Durability::TransientLocal,
            when: When::Always,
        };
        Self {
            domain,
            kind: Kind::World,
            discovery,
            rosout: false,
            parameter_services: false,
            publishers: vec![WORLD_BODIES, WORLD_PEERS, WORLD_HINTS],
            clients: Vec::new(),
            subscriptions: vec![bodies, notes, hints],
            peers,
        }
    }

    /// The plan for one of `aav_web`'s extra domains (`--domains`; the screens in the
    /// browser, step 2): watch only, whatever the kind. No publishers, no clients (not even
    /// a virtual car's bodies), no truth, rosout and parameter services off; best-effort
    /// streams; the latched topics as [`Plan::for_kind`] has them. 42 SUBNET, 61-80
    /// LOCALHOST; any other domain refused.
    ///
    /// # Errors
    ///
    /// [`GuardError::NotWatched`] when the domain is not watched, or an error from [`Plan::check`].
    pub fn watch_only(domain: u8) -> Result<Self, GuardError> {
        let kind = Kind::of_domain(domain).ok_or(GuardError::NotWatched(domain))?;
        let discovery = match kind {
            Kind::Real => Discovery::Subnet,
            // of_domain never gives World.
            Kind::Virtual | Kind::World => Discovery::Localhost,
        };
        let plan = Self::watch_only_for_kind(kind, domain, discovery);
        plan.check()?;
        Ok(plan)
    }

    /// A kind's watch-only rules on any domain. [`Plan::watch_only`] is the one to use; this
    /// is for tests, which keep the real car's rules on a test domain on this computer.
    pub fn watch_only_for_kind(kind: Kind, domain: u8, discovery: Discovery) -> Self {
        let mut plan = Self::for_kind(kind, domain, discovery);
        plan.clients.clear();
        plan.subscriptions.retain(|s| s.topic != TRUTH);
        let stream = |topic, when| Subscription {
            topic,
            reliability: Reliability::BestEffort,
            durability: Durability::Volatile,
            when,
        };
        // What the browser views draw while the car is selected; the lidar and the voxels
        // stay behind Attach (the screens in the browser, step 4). The attached cameras
        // and info pages' topics follow the same rule in aav_web (best-effort on the real
        // car), as panel-feed's listener does.
        // Which algorithms it runs: latched, as /system/parts is.
        if let Some(parts) = plan
            .subscriptions
            .iter()
            .find(|s| s.topic == PARTS)
            .copied()
        {
            plan.subscriptions.push(Subscription {
                topic: ALGORITHMS,
                ..parts
            });
        }
        plan.subscriptions.extend([
            stream(LOCAL_POSE, When::Selected),
            stream(PATH, When::Selected),
            stream(THINGS, When::Selected),
            stream(WARNINGS, When::Selected),
        ]);
        // A virtual car's Ravensim: the other cars' bodies in it (latched, as /system/car).
        if kind == Kind::Virtual {
            plan.subscriptions
                .extend([ENTITIES, ENTITY_POSES].map(|topic| Subscription {
                    topic,
                    reliability: Reliability::Reliable,
                    durability: Durability::TransientLocal,
                    when: When::Selected,
                }));
        }
        plan
    }

    /// The subscriptions to hold: those for every car, and the attached car's own.
    pub fn subscriptions(&self, attached: bool) -> impl Iterator<Item = &Subscription> {
        self.held(if attached {
            When::Attached
        } else {
            When::Always
        })
    }

    /// The subscriptions held when a screen has gone as far as `upto` with this car.
    pub fn held(&self, upto: When) -> impl Iterator<Item = &Subscription> {
        self.subscriptions.iter().filter(move |s| s.when <= upto)
    }

    /// Whether the plan writes anything into its domain: a publisher, a service client,
    /// rosout or the parameter services.
    pub fn writes(&self) -> bool {
        !self.publishers.is_empty()
            || !self.clients.is_empty()
            || self.rosout
            || self.parameter_services
    }

    /// The real car's rules: nothing written into its domain, nothing that can hold it back.
    /// The world's: only its two topics, no services, and static peers only there.
    ///
    /// # Errors
    ///
    /// A [`GuardError`] when the plan breaks the world's rules or could write into the real car's
    /// domain.
    pub fn check(&self) -> Result<(), GuardError> {
        if self.kind == Kind::World {
            return self.check_world();
        }
        if !self.peers.is_empty() {
            return Err(GuardError::World(format!(
                "static peers on domain {}: only the world domain has any",
                self.domain
            )));
        }
        if self.kind != Kind::Real {
            return Ok(());
        }
        let broken = |why: String| Err(GuardError::WritesIntoRealCar(why));
        if let Some(topic) = self.publishers.first() {
            return broken(format!("a publisher on {topic}"));
        }
        if let Some(service) = self.clients.first() {
            return broken(format!("a client of {service}"));
        }
        if self.rosout {
            return broken("/rosout on (a publisher)".to_owned());
        }
        if self.parameter_services {
            return broken("parameter services on".to_owned());
        }
        if let Some(s) = self
            .subscriptions
            .iter()
            .find(|s| s.reliability != Reliability::BestEffort)
        {
            return broken(format!(
                "{} is reliable: it could hold the car back",
                s.topic
            ));
        }
        Ok(())
    }

    /// Only bodies, peer notes and hints cross (the design's privacy NFR).
    fn check_world(&self) -> Result<(), GuardError> {
        let world = |why: String| Err(GuardError::World(why));
        let allowed = [WORLD_BODIES, WORLD_PEERS, WORLD_HINTS];
        if let Some(topic) = self.publishers.iter().find(|t| !allowed.contains(t)) {
            return world(format!(
                "a publisher on {topic}: only bodies, peers and hints cross"
            ));
        }
        if let Some(s) = self
            .subscriptions
            .iter()
            .find(|s| !allowed.contains(&s.topic))
        {
            return world(format!("a subscription to {}", s.topic));
        }
        if let Some(service) = self.clients.first() {
            return world(format!("a client of {service}"));
        }
        if self.rosout || self.parameter_services {
            return world("rosout or parameter services on".to_owned());
        }
        if self.discovery == Discovery::Localhost && !self.peers.is_empty() {
            return world("LOCALHOST with static peers: they'd reach other computers".to_owned());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_real_car_context_has_no_publishers_and_only_best_effort_subscriptions() {
        let plan = plan(42).unwrap();
        assert_eq!(plan.kind, Kind::Real);
        assert_eq!(plan.discovery, Discovery::Subnet);
        assert!(plan.publishers.is_empty());
        assert!(
            plan.clients.is_empty(),
            "no other car's body goes into the real car"
        );
        assert!(!plan.rosout, "rosout is a publisher");
        assert!(!plan.parameter_services);
        for attached in [false, true] {
            assert!(plan
                .subscriptions(attached)
                .all(|s| s.reliability == Reliability::BestEffort));
        }
        // On a test domain, the same rules.
        let test = Plan::for_kind(Kind::Real, 140, Discovery::Localhost);
        assert_eq!(test.publishers, plan.publishers);
        assert_eq!(test.subscriptions, plan.subscriptions);
    }

    #[test]
    fn the_guard_refuses_anything_written_into_the_real_car() {
        let ok = plan(42).unwrap();
        let mut publisher = ok.clone();
        publisher.publishers.push("/world/others");
        assert!(publisher.check().is_err());
        let mut rosout = ok.clone();
        rosout.rosout = true;
        assert!(rosout.check().is_err());
        let mut client = ok.clone();
        client.clients.push(SET_STATE);
        assert!(client.check().is_err());
        let mut parameters = ok.clone();
        parameters.parameter_services = true;
        assert!(parameters.check().is_err());
        let mut reliable = ok;
        reliable.subscriptions[2].reliability = Reliability::Reliable;
        assert!(reliable.check().is_err());
    }

    #[test]
    fn virtual_cars_stay_on_this_computer() {
        for domain in 61..=80 {
            let plan = plan(domain).unwrap();
            assert_eq!(plan.kind, Kind::Virtual);
            assert_eq!(plan.discovery, Discovery::Localhost);
        }
        assert_eq!(plan(140), Err(GuardError::NotWatched(140)));
        assert_eq!(plan(0), Err(GuardError::NotWatched(0)));
    }

    #[test]
    fn a_watch_only_plan_writes_nothing_anywhere() {
        for domain in std::iter::once(42).chain(61..=80) {
            let plan = Plan::watch_only(domain).unwrap();
            assert!(!plan.writes(), "domain {domain}: {plan:?}");
            assert!(plan.subscriptions.iter().all(|s| s.topic != TRUTH));
            assert!(plan.check().is_ok());
        }
        let real = Plan::watch_only(42).unwrap();
        assert_eq!(real.discovery, Discovery::Subnet);
        assert!(real
            .held(When::Attached)
            .all(|s| s.reliability == Reliability::BestEffort));
        assert_eq!(
            Plan::watch_only(61).unwrap().discovery,
            Discovery::Localhost
        );
        assert_eq!(Plan::watch_only(140), Err(GuardError::NotWatched(140)));
        // On a test domain, the real car's rules.
        let test = Plan::watch_only_for_kind(Kind::Real, 140, Discovery::Localhost);
        assert_eq!(test.subscriptions, real.subscriptions);
    }

    #[test]
    fn a_watch_only_plan_holds_more_as_a_screen_goes_further() {
        let plan = Plan::watch_only(61).unwrap();
        let topics = |upto| -> Vec<_> { plan.held(upto).map(|s| s.topic).collect() };
        assert_eq!(topics(When::Always), vec![CAR, PARTS, POSE, ALGORITHMS]);
        let selected = topics(When::Selected);
        for t in [LOCAL_POSE, PATH, THINGS, WARNINGS, ENTITIES, ENTITY_POSES] {
            assert!(selected.contains(&t), "{t}");
        }
        // The heavy streams only behind Attach (the screens in the browser, step 4).
        for t in [LIDAR, VOXELS] {
            assert!(!selected.contains(&t), "{t}");
            assert!(topics(When::Attached).contains(&t), "{t}");
        }
        // The real car's Ravensim topics don't exist: not asked for.
        let real = Plan::watch_only(42).unwrap();
        assert!(real.held(When::Attached).all(|s| s.topic != ENTITIES));
    }

    #[test]
    fn the_world_domain_carries_only_bodies_peers_and_hints() {
        let world = plan(WORLD_DOMAIN).unwrap();
        assert_eq!(world.kind, Kind::World);
        assert_eq!(world.discovery, Discovery::Subnet);
        assert_eq!(
            world.publishers,
            vec![WORLD_BODIES, WORLD_PEERS, WORLD_HINTS]
        );
        assert!(world.clients.is_empty());
        assert!(!world.rosout && !world.parameter_services);
        let with_peers = Plan::world(Discovery::Subnet, vec!["ben-mbp.local".into()]).unwrap();
        assert_eq!(with_peers.peers, vec!["ben-mbp.local".to_owned()]);
        // Anything else crossing is refused.
        let mut leak = world.clone();
        leak.publishers.push(POSE);
        assert!(leak.check().is_err());
        let mut reads = world.clone();
        reads.subscriptions[0].topic = LIDAR;
        assert!(reads.check().is_err());
        // LOCALHOST takes no peers; a car's context never has any.
        assert!(Plan::world(Discovery::Localhost, vec!["x".into()]).is_err());
        let mut car = plan(61).unwrap();
        car.peers.push("ben-mbp.local".into());
        assert!(car.check().is_err());
        // Not a car's domain: the screens' --domains still refuse it.
        assert!(parse_domains("101").is_err());
        assert_eq!(
            Plan::watch_only(WORLD_DOMAIN),
            Err(GuardError::NotWatched(WORLD_DOMAIN))
        );
    }

    #[test]
    fn reads_domains() {
        assert_eq!(parse_domains("61,62").unwrap(), vec![61, 62]);
        assert_eq!(parse_domains("42, 61-63").unwrap(), vec![42, 61, 62, 63]);
        assert_eq!(parse_domains("42,42,61").unwrap(), vec![42, 61]);
        assert!(parse_domains("140").is_err());
        assert!(parse_domains("60-61").is_err());
        assert!(parse_domains("").is_err());
    }

    #[test]
    fn only_the_attached_car_sends_its_lidar() {
        let plan = plan(61).unwrap();
        let topics =
            |attached| -> Vec<_> { plan.subscriptions(attached).map(|s| s.topic).collect() };
        assert_eq!(topics(false), vec![CAR, PARTS, POSE]);
        assert_eq!(topics(true), vec![CAR, PARTS, POSE, LIDAR, VOXELS]);
    }

    #[test]
    fn the_world_sim_places_nothing_in_any_car_any_more() {
        // Step 3 of the peer-to-peer world: each car's sim_bodies does that itself.
        for domain in std::iter::once(42).chain(61..=80) {
            let plan = plan(domain).unwrap();
            assert!(!plan.writes(), "domain {domain}: {plan:?}");
            assert!(plan.subscriptions.iter().all(|s| s.topic != TRUTH));
        }
        let world = plan(WORLD_DOMAIN).unwrap();
        assert_eq!(world.kind, Kind::World);
        assert!(world.clients.is_empty());
    }
}
