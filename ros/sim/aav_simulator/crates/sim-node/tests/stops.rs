//! The simulator ends with its run: on SIGINT or SIGTERM, and when the process that
//! started it dies. A simulator left behind holds its ROS domain until killed by hand.
//!
//! Starts the real binary (`simulator`, on the empty world), so ROS must be sourced, as
//! for building it. Each test kills what it started, whatever happens.

use std::fs;
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

/// How long the simulator may take to end, from the signal or the parent's death.
const ENDS_WITHIN: Duration = Duration::from_secs(3);
/// How long it may take to start (a new binary is checked by macOS the first time).
const STARTS_WITHIN: Duration = Duration::from_secs(60);

fn world() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../aav_sim_models/worlds/empty.sdf")
}

fn log_file(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("aav-sim-stops-{}-{name}.log", std::process::id()))
}

/// A process this test started: SIGKILLed when the test ends, unless it is known gone
/// (its pid may then be someone else's).
struct Started(Option<u32>);

impl Started {
    fn gone(&mut self) {
        self.0 = None;
    }
}

impl Drop for Started {
    fn drop(&mut self) {
        if let Some(pid) = self.0 {
            let _ = signal(pid, "KILL");
        }
    }
}

fn signal(pid: u32, name: &str) -> bool {
    Command::new("kill")
        .arg(format!("-{name}"))
        .arg(pid.to_string())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|s| s.success())
}

fn running(pid: u32) -> bool {
    signal(pid, "0")
}

/// Wait until the simulator's signal and parent handlers are in place (its "running" line;
/// its world is read well before them, and a signal then killed it outright).
fn wait_ready(log: &Path) {
    let start = Instant::now();
    while start.elapsed() < STARTS_WITHIN {
        if fs::read_to_string(log).is_ok_and(|text| text.contains("simulator: running: stops on")) {
            return;
        }
        thread::sleep(Duration::from_millis(100));
    }
    panic!(
        "the simulator didn't start in {STARTS_WITHIN:?}:\n{}",
        fs::read_to_string(log).unwrap_or_default()
    );
}

/// How long `pid` took to end, or None if it still runs after ENDS_WITHIN.
fn ended(pid: u32) -> Option<Duration> {
    let start = Instant::now();
    while start.elapsed() < ENDS_WITHIN {
        if !running(pid) {
            return Some(start.elapsed());
        }
        thread::sleep(Duration::from_millis(50));
    }
    None
}

fn stops_on(sig: &str) {
    let log = log_file(sig);
    let out = fs::File::create(&log).expect("a log file");
    let mut child = Command::new(env!("CARGO_BIN_EXE_simulator"))
        .args(["--ros-args", "-p"])
        .arg(format!("world:={}", world().display()))
        .stdout(out.try_clone().expect("the log twice"))
        .stderr(out)
        .spawn()
        .expect("the simulator starts");
    let mut guard = Started(Some(child.id()));
    wait_ready(&log);
    assert!(signal(child.id(), sig));
    let start = Instant::now();
    while start.elapsed() < ENDS_WITHIN {
        if let Some(status) = child.try_wait().expect("its status") {
            guard.gone();
            let _ = fs::remove_file(&log);
            assert!(status.success(), "a clean stop on SIG{sig}: {status}");
            return;
        }
        thread::sleep(Duration::from_millis(50));
    }
    let _ = child.kill();
    let _ = child.wait();
    guard.gone();
    panic!(
        "still running {ENDS_WITHIN:?} after SIG{sig}:\n{}",
        fs::read_to_string(&log).unwrap_or_default()
    );
}

#[test]
fn stops_on_sigint() {
    stops_on("INT");
}

#[test]
fn stops_on_sigterm() {
    stops_on("TERM");
}

#[test]
fn stops_when_its_parent_dies() {
    let log = log_file("orphan");
    // A shell stands in for the launch: it starts the simulator, says its pid, waits.
    // macOS strips DYLD_LIBRARY_PATH from /bin/sh (a protected program), and the simulator
    // finds aav_interfaces' library in install/ only through it (12 Dec, the sky's
    // message): the shell sets it again for the simulator. Elsewhere it is set as it was.
    let mut parent = Command::new("/bin/sh")
        .arg("-c")
        .arg(r#"DYLD_LIBRARY_PATH="$3" "$0" --ros-args -p "world:=$1" > "$2" 2>&1 & echo $!; wait"#)
        .arg(env!("CARGO_BIN_EXE_simulator"))
        .arg(world())
        .arg(&log)
        .arg(std::env::var("DYLD_LIBRARY_PATH").unwrap_or_default())
        .stdout(Stdio::piped())
        .spawn()
        .expect("the shell starts");
    let mut parent_guard = Started(Some(parent.id()));
    let mut line = String::new();
    BufReader::new(parent.stdout.take().expect("its stdout"))
        .read_line(&mut line)
        .expect("the simulator's pid");
    let pid: u32 = line.trim().parse().expect("a pid");
    let mut guard = Started(Some(pid));
    wait_ready(&log);
    // SIGKILL: the parent gets no chance to pass anything on, as a launch killed hard.
    parent.kill().expect("the shell killed");
    parent.wait().expect("the shell reaped");
    parent_guard.gone();
    match ended(pid) {
        Some(_) => {
            guard.gone();
            let _ = fs::remove_file(&log);
        }
        None => panic!(
            "still running {ENDS_WITHIN:?} after its parent died:\n{}",
            fs::read_to_string(&log).unwrap_or_default()
        ),
    }
}
