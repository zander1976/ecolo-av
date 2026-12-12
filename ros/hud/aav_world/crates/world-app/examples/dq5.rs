//! DQ5, measured (`docs/designs/2026-12-03_digital-twin.md`, Open Questions): can one process
//! keep some domains on this computer (LOCALHOST) and reach the network on another (SUBNET)?
//!
//! ```text
//! cargo run --release --features ros --example dq5 -- SECONDS DOMAIN:RANGE...
//! cargo run --release --features ros --example dq5 -- 20 61:LOCALHOST 62:SUBNET
//! ```
//!
//! Opens the world sim's own contexts (`world_app::ros`), with the real car's rules (no
//! publishers, every subscription best-effort; `DQ5_RULES=virtual`: a virtual car's) on each, prints its process id and
//! everything heard, for SECONDS. Look at it from outside meanwhile: `lsof -nP -p PID`
//! (which UDP ports each domain opened), and Cyclone's own log of each domain's settings
//! (`Tracing`, `${CYCLONEDDS_DOMAIN_ID}` in the file name).

use std::time::{Duration, Instant};

use world_app::{link::Watch, ros::RosWatch};
use world_core::{
    cars::Kind,
    guard::{Discovery, Plan},
};

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let seconds: u64 = args
        .next()
        .and_then(|s| s.parse().ok())
        .ok_or("usage: dq5 SECONDS DOMAIN:RANGE...")?;
    let plans = args
        .map(|arg| {
            let (domain, range) = arg.split_once(':').ok_or(format!("{arg}: DOMAIN:RANGE"))?;
            let domain: u8 = domain.parse().map_err(|_| format!("{arg}: a domain"))?;
            let discovery = match range {
                "LOCALHOST" => Discovery::Localhost,
                "SUBNET" => Discovery::Subnet,
                _ => return Err(format!("{arg}: LOCALHOST or SUBNET")),
            };
            // DQ5_RULES=virtual: a virtual car's rules (the latched two reliable).
            let kind = match std::env::var("DQ5_RULES").as_deref() {
                Ok("virtual") => Kind::Virtual,
                _ => Kind::Real,
            };
            Ok(Plan::for_kind(kind, domain, discovery))
        })
        .collect::<Result<Vec<_>, String>>()?;
    for plan in &plans {
        println!("domain {}: {}", plan.domain, plan.discovery.env_value());
    }
    let mut watch = RosWatch::start_plans(plans, None)?;
    println!("pid {}", std::process::id());
    let end = Instant::now() + Duration::from_secs(seconds);
    while Instant::now() < end {
        for (domain, news) in watch.drain() {
            println!("domain {domain}: {news:?}");
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    Ok(())
}
