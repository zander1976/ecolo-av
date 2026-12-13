//! The real car's rules, in ROS itself (section 6: "a test counts the context's publishers"):
//! a context made from a REAL_CAR plan has no publishers and no services, and every
//! subscription it makes is best-effort, attached or not.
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
    ros::{RosWatch, NODE_NAME},
};
use world_core::{
    cars::Kind,
    guard::{self, Discovery, Plan},
};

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
    let mut watch = RosWatch::start_plans(vec![plan]).expect("the context starts");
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
