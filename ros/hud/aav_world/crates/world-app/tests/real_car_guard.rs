//! The real car's rules, in ROS itself (section 6: "a test counts the context's publishers"):
//! a context made from a REAL_CAR plan has no publishers and no services, and every
//! subscription it makes is best-effort, attached or not, even when the run sends a sky
//! (W2). A virtual car's context sends the sky, latched, and nothing else.
//!
//! The virtual car's test runs on `ROS_DOMAIN_ID` + 1, so the two nodes never meet.
//!
//! Runs on `ROS_DOMAIN_ID` (a test domain, kept on this computer), never 42:
//!
//! ```text
//! ROS_DOMAIN_ID=140 tools/ros.sh --local cargo test --release --features ros --test real_car_guard
//! ```

use std::time::{Duration, Instant};

use rclrs::QoSReliabilityPolicy;
use world_app::{
    link::Watch,
    ros::{RosWatch, SkySend, NODE_NAME},
};
use world_core::{
    cars::Kind,
    guard::{self, Discovery, Plan},
    sky::Sky,
};

/// The test domain, never 42 (and its neighbour free under 233: Fast DDS's limit).
fn test_domain() -> Option<u8> {
    std::env::var("ROS_DOMAIN_ID")
        .ok()
        .and_then(|d| d.parse::<u8>().ok())
        .filter(|d| *d != 42 && *d != 41 && *d < 232)
}

fn sky() -> SkySend {
    SkySend::now(Sky::default_file().expect("sky.yaml"))
}

#[test]
fn a_real_car_context_publishes_nothing_and_holds_nothing_back() {
    let Some(domain) = std::env::var("ROS_DOMAIN_ID")
        .ok()
        .and_then(|d| d.parse::<u8>().ok())
        .filter(|d| *d != guard::plan(42).map_or(42, |p| p.domain))
    else {
        eprintln!("skipped: set ROS_DOMAIN_ID to a test domain (not 42)");
        return;
    };
    let plan = Plan::for_kind(Kind::Real, domain, Discovery::Localhost);
    let mut watch = RosWatch::start_plans(vec![plan], Some(sky())).expect("the context starts");
    watch.attach(Some(domain)).expect("attached");
    let (_, node) = watch.nodes().next().expect("one node");

    // The node's own endpoints reach its graph within moments.
    let topics = [
        guard::CAR,
        guard::PARTS,
        guard::POSE,
        guard::LIDAR,
        guard::VOXELS,
    ];
    let deadline = Instant::now() + Duration::from_secs(5);
    let subscriptions = loop {
        let found: Vec<_> = topics
            .iter()
            .flat_map(|t| node.get_subscriptions_info_by_topic(t).unwrap_or_default())
            .filter(|info| info.node_name == NODE_NAME)
            .collect();
        if found.len() == topics.len() || Instant::now() > deadline {
            break found;
        }
        std::thread::sleep(Duration::from_millis(100));
    };
    assert_eq!(subscriptions.len(), topics.len(), "{subscriptions:?}");
    for info in &subscriptions {
        assert_eq!(
            info.qos_profile.reliability,
            QoSReliabilityPolicy::BestEffort,
            "{info:?}"
        );
    }
    let publishers = node
        .get_publisher_names_and_types_by_node(NODE_NAME, "/")
        .expect("its publishers");
    assert!(publishers.is_empty(), "publishers: {publishers:?}");
    let services = node
        .get_service_names_and_types_by_node(NODE_NAME, "/")
        .expect("its services");
    assert!(services.is_empty(), "services: {services:?}");
}

#[test]
fn a_virtual_car_context_sends_the_sky_and_nothing_else() {
    let Some(domain) = test_domain().map(|d| d + 1) else {
        eprintln!("skipped: set ROS_DOMAIN_ID to a test domain (not 42)");
        return;
    };
    let publishers = |sky: Option<SkySend>, domain: u8| {
        let plan = Plan::for_kind(Kind::Virtual, domain, Discovery::Localhost);
        let watch = RosWatch::start_plans(vec![plan], sky).expect("the context starts");
        let (_, node) = watch.nodes().next().expect("one node");
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let found = node
                .get_publisher_names_and_types_by_node(NODE_NAME, "/")
                .expect("its publishers");
            if !found.is_empty() || Instant::now() > deadline {
                break found.into_keys().collect::<Vec<_>>();
            }
            std::thread::sleep(Duration::from_millis(100));
        }
    };
    assert_eq!(publishers(Some(sky()), domain), vec![guard::SKY.to_owned()]);
}
