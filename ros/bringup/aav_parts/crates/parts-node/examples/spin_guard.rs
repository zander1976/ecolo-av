//! spin_guard: does a node spin on, under load, with no timeout asked for?
//!
//! rclrs 0.8.0 ended a spin when rcl_wait woke for a timer a moment before the timer
//! counted as ready and said RCL_RET_TIMEOUT (ros2-rust issue 741; docs/languages.md). Our
//! nodes spun again by hand until 20 Dec, when rclrs from Ben's fork waited it out
//! itself. This is the test that keeps it so: `--nodes` nodes, each with its own
//! executor on its own thread and steady timers of 1, 10 and 100 ms (parts_keeper ticks
//! every 100 ms, aav_web's sending timer every 10 ms), spin with no timeout while
//! `--load` threads keep every core busy. After `--seconds` they are halted. Any spin
//! that ended before that, with any error, fails the test (exit 1).
//!
//! On unpatched rclrs 0.8.0, on Ben's Mac (16 cores, 20 Dec): the defaults (8 nodes,
//! 45 s, 4 busy threads) failed 5 runs of 5, a node or more each, the first after
//! 2-35 s; with no busy threads, 3 runs of 3 passed (docs/languages.md).
//!
//! cargo run --release --example spin_guard -- [--nodes 8] [--seconds 45] [--load 4]
//! Publishes, subscribes, serves: nothing. Its nodes are spin_guard_<n>.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{bail, Context as _, Result};
use rclrs::IntoTimerOptions;
use rclrs::*;

/// The timers each node holds.
const PERIODS: [Duration; 3] = [
    Duration::from_millis(1),
    Duration::from_millis(10),
    Duration::from_millis(100),
];

struct Options {
    nodes: usize,
    seconds: u64,
    load: usize,
}

fn options() -> Result<Options> {
    let mut o = Options {
        nodes: 8,
        seconds: 45,
        load: 4,
    };
    let mut args = std::env::args().skip(1);
    while let Some(flag) = args.next() {
        let value = args
            .next()
            .with_context(|| format!("{flag} needs a value"))?;
        match flag.as_str() {
            "--nodes" => o.nodes = value.parse()?,
            "--seconds" => o.seconds = value.parse()?,
            "--load" => o.load = value.parse()?,
            _ => bail!("unknown flag {flag}: --nodes N --seconds S --load THREADS"),
        }
    }
    Ok(o)
}

/// One node spinning until halted: when its spin ended (s from the start) and why.
fn node(n: usize, start: Instant, halt: Arc<AtomicBool>) -> Result<(f64, Vec<RclrsError>)> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(&format!("spin_guard_{n}"))?;
    let _timers = PERIODS
        .iter()
        .map(|&p| node.create_timer_repeating(p.steady_time(), || {}))
        .collect::<Result<Vec<_>, _>>()?;
    let commands = Arc::clone(executor.commands());
    let watcher = thread::spawn(move || {
        while !halt.load(Ordering::Acquire) {
            thread::sleep(Duration::from_millis(20));
        }
        commands.halt_spinning();
    });
    let errors = executor.spin(SpinOptions::default());
    let ended = start.elapsed().as_secs_f64();
    drop(watcher);
    Ok((ended, errors))
}

fn main() -> Result<()> {
    let o = options()?;
    let start = Instant::now();
    let halt = Arc::new(AtomicBool::new(false));
    let busy: Vec<_> = (0..o.load)
        .map(|_| {
            let halt = Arc::clone(&halt);
            thread::spawn(move || {
                let mut x = 0u64;
                while !halt.load(Ordering::Relaxed) {
                    x = std::hint::black_box(
                        x.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1),
                    );
                }
            })
        })
        .collect();
    let nodes: Vec<_> = (0..o.nodes)
        .map(|n| {
            let halt = Arc::clone(&halt);
            thread::spawn(move || node(n, start, halt))
        })
        .collect();
    println!(
        "spin_guard: {} nodes, timers {PERIODS:?}, {} busy threads, {} s",
        o.nodes, o.load, o.seconds
    );
    let deadline = start + Duration::from_secs(o.seconds);
    // Stop early once every node has ended: nothing left to watch.
    while Instant::now() < deadline && nodes.iter().any(|t| !t.is_finished()) {
        thread::sleep(Duration::from_millis(100));
    }
    halt.store(true, Ordering::Release);
    for t in busy {
        let _ = t.join();
    }
    let mut failed = 0;
    for (n, t) in nodes.into_iter().enumerate() {
        let (ended, errors) = t
            .join()
            .map_err(|_| anyhow::anyhow!("node {n}'s thread panicked"))??;
        let early = ended + 0.5 < o.seconds as f64;
        if early || !errors.is_empty() {
            failed += 1;
            println!("node {n}: its spin ended at {ended:.1} s with {errors:?}");
        } else {
            println!("node {n}: spun the whole {} s", o.seconds);
        }
    }
    if failed > 0 {
        bail!(
            "{failed} of {} nodes stopped spinning on their own",
            o.nodes
        );
    }
    println!("spin_guard: PASS");
    Ok(())
}
