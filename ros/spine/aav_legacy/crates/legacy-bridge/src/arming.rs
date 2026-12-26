//! Who lets the UART car drive: a person, with `/spine/arm` (the audit of 23 Dec, row 1.4).
//!
//! ```text
//!   /spine/arm true ──> gate OPEN? self-test READY? no e-stop? ego fresh? ──> armed
//!   an e-stop, a second sender, or a stale command ─────────────────────────> not armed
//! ```
//!
//! Not armed, every frame is a stop. Before, the car drove off by itself as soon as a stop
//! that nobody had cleared went away. The CAN spine has always worked so; the gates are its
//! own (`spine-bridge`), and so are the words of a refusal.
//!
//! The ESP32 keeps its own latch (a lost heartbeat, a driver fault), which this bridge
//! can't see without the uplink. It lets go only on an armed bit going from 0 to 1, so
//! arming always starts with [`EDGE_FRAMES`] frames not armed, even when already armed.

use std::fmt;
use std::time::{Duration, Instant};

use spine_bridge::{GateShut, NotReady, OutputGate, ReadyGate};

pub use spine_bridge::{stranger, Target};

/// Not-armed frames sent on every arming, for the ESP32's own latch. It counts only frames
/// with a new counter, so more than one.
pub const EDGE_FRAMES: u8 = 5;

/// Why `/spine/arm` refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ArmRefusal {
    /// The e-stop is on.
    Estop,
    /// The output mux isn't OPEN for the car, or is quiet.
    GateShut(GateShut),
    /// The boot self-test hasn't said READY.
    NotReady(NotReady),
    /// Ego sends nothing: armed now, the next tick would only disarm.
    NoCommand,
}

impl fmt::Display for ArmRefusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ArmRefusal::Estop => f.write_str("e-stop is active; clear it first"),
            ArmRefusal::GateShut(why) => why.fmt(f),
            ArmRefusal::NotReady(why) => why.fmt(f),
            ArmRefusal::NoCommand => f.write_str("no fresh command from ego; is ego running?"),
        }
    }
}

impl std::error::Error for ArmRefusal {}

/// What took the arming away.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Disarmed {
    /// The e-stop.
    Estop,
    /// Someone besides the output mux sends the commands or their counter.
    Stranger,
    /// Ego's command went stale: ego, the output mux or the network stopped.
    Stale,
    /// Throttle, and the wheels read 0 ([`crate::Relay::wheels_dead`]).
    WheelsDead,
}

impl fmt::Display for Disarmed {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Disarmed::Estop => "the e-stop",
            Disarmed::Stranger => "a second sender of its commands",
            Disarmed::WheelsDead => {
                "throttle for 3 s and the wheels still read 0 (a wheel sensor?)"
            }
            Disarmed::Stale => "no fresh command from ego and the output mux",
        })
    }
}

/// The bridge's arming. Its times are a steady clock's, never the simulator's.
#[derive(Debug, Clone)]
pub struct ArmLatch {
    gate: OutputGate,
    ready: Option<ReadyGate>,
    by_person: bool,
    armed: bool,
    edge: u8,
}

impl ArmLatch {
    /// A latch a person must arm. `target`: whose output mux must be OPEN (the car's, or
    /// the simulator's); `gate_timeout`: an older word from it counts as silence.
    #[must_use]
    pub fn by_person(target: Target, gate_timeout: Duration) -> Self {
        ArmLatch {
            gate: OutputGate::new(target, gate_timeout),
            ready: None,
            by_person: true,
            armed: false,
            edge: 0,
        }
    }

    /// Always armed: the simulator's stand-in, where nobody is there to press a button.
    #[must_use]
    pub fn automatic() -> Self {
        ArmLatch {
            by_person: false,
            armed: true,
            ..ArmLatch::by_person(Target::Sim, Duration::ZERO)
        }
    }

    /// The same latch, refusing until the boot self-test says READY within `timeout`.
    #[must_use]
    pub fn with_ready_gate(mut self, timeout: Duration) -> Self {
        self.ready = Some(ReadyGate::new(timeout));
        self
    }

    /// `/safety/output_mux/state`, heard at `at`.
    pub fn output_mux_state(&mut self, line: &str, at: Instant) {
        self.gate.heard(line, at);
    }

    /// Who else sends the commands or their counter ([`stranger`]), looked up in the ROS
    /// graph: anyone, and the next [`ArmLatch::tick`] disarms.
    pub fn senders(&mut self, stranger: Option<String>) {
        self.gate.senders(stranger);
    }

    /// `/safety/self_test/status`, heard at `at`.
    pub fn self_test(&mut self, ready: bool, message: &str, at: Instant) {
        if let Some(gate) = self.ready.as_mut() {
            gate.heard(ready, message, at);
        }
    }

    /// `/spine/arm` true. `estop`: it is on; `fresh`: ego's command is.
    ///
    /// # Errors
    ///
    /// [`ArmRefusal`]: why not. The arming is then as it was.
    pub fn arm(&mut self, estop: bool, fresh: bool, now: Instant) -> Result<(), ArmRefusal> {
        if estop {
            return Err(ArmRefusal::Estop);
        }
        if self.by_person {
            self.gate.check(now).map_err(ArmRefusal::GateShut)?;
            if let Some(ready) = &self.ready {
                ready.check(now).map_err(ArmRefusal::NotReady)?;
            }
        }
        if !fresh {
            return Err(ArmRefusal::NoCommand);
        }
        self.armed = true;
        self.edge = EDGE_FRAMES;
        Ok(())
    }

    /// `/spine/arm` false: always works. An [`ArmLatch::automatic`] one stays disarmed
    /// until it is asked to arm.
    pub fn disarm(&mut self) {
        self.armed = false;
    }

    /// One frame's tick, before the frame. Some: the arming was just lost, and to what.
    pub fn tick(&mut self, estop: bool, fresh: bool) -> Option<Disarmed> {
        let why = if estop {
            Disarmed::Estop
        } else if self.gate.stranger().is_some() {
            Disarmed::Stranger
        } else if !fresh {
            Disarmed::Stale
        } else {
            return None;
        };
        (self.by_person && std::mem::take(&mut self.armed)).then_some(why)
    }

    /// The throttle pushes and the wheels read 0: disarm. Some: it was armed.
    pub fn wheels_dead(&mut self) -> Option<Disarmed> {
        (self.by_person && std::mem::take(&mut self.armed)).then_some(Disarmed::WheelsDead)
    }

    /// True if this tick's frame may drive. Call it once a frame: it counts the edge.
    pub fn may_drive(&mut self) -> bool {
        let edge = self.edge > 0;
        self.edge = self.edge.saturating_sub(1);
        self.armed && !edge
    }

    /// True once a person has armed it, until something takes it away.
    #[must_use]
    pub fn armed(&self) -> bool {
        self.armed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const OPEN: &str = "OPEN - car: every source REAL";

    fn open(at: Instant) -> ArmLatch {
        let mut l = ArmLatch::by_person(Target::Car, Duration::from_secs(2));
        l.output_mux_state(OPEN, at);
        l
    }

    #[test]
    fn it_starts_not_armed_and_a_person_arms_it_after_the_edge() {
        let now = Instant::now();
        let mut l = open(now);
        assert!(!l.may_drive());
        assert_eq!(l.arm(false, true, now), Ok(()));
        for _ in 0..EDGE_FRAMES {
            assert!(!l.may_drive(), "the edge: not armed first");
        }
        assert!(l.may_drive() && l.armed());
    }

    #[test]
    fn an_estop_and_a_stale_command_each_take_it_away_for_good() {
        for (estop, fresh, why) in [
            (true, true, Disarmed::Estop),
            (false, false, Disarmed::Stale),
        ] {
            let now = Instant::now();
            let mut l = open(now);
            l.arm(false, true, now).expect("armed");
            assert_eq!(l.tick(false, true), None);
            assert_eq!(l.tick(estop, fresh), Some(why));
            assert_eq!(l.tick(estop, fresh), None, "said once");
            l.tick(false, true);
            for _ in 0..100 {
                assert!(!l.may_drive(), "all well again, and still not armed");
            }
        }
    }

    #[test]
    fn a_second_sender_of_the_commands_disarms_and_keeps_it_so_until_gone() {
        let now = Instant::now();
        let mut l = open(now);
        l.arm(false, true, now).expect("armed");
        let names = |n: &[&str]| n.iter().map(ToString::to_string).collect::<Vec<_>>();
        l.senders(stranger("/c", &names(&["output_mux"])));
        assert_eq!(l.tick(false, true), None);
        for wrong in [
            names(&["output_mux", "rosbag2_player"]),
            names(&["output_mux", "output_mux"]),
            names(&["rosbag2_player"]),
        ] {
            l.senders(stranger("/c", &wrong));
            assert_eq!(l.tick(false, true), Some(Disarmed::Stranger));
            assert!(matches!(
                l.arm(false, true, now),
                Err(ArmRefusal::GateShut(GateShut::Stranger(_)))
            ));
            l.senders(None);
            assert_eq!(l.arm(false, true, now), Ok(()));
        }
    }

    #[test]
    fn arming_again_while_armed_makes_the_edge_the_esp32_needs() {
        let now = Instant::now();
        let mut l = open(now);
        l.arm(false, true, now).expect("armed");
        while !l.may_drive() {}
        l.arm(false, true, now).expect("armed again");
        assert!(!l.may_drive());
    }

    #[test]
    fn it_refuses_during_an_estop_behind_a_shut_gate_and_with_no_command() {
        let now = Instant::now();
        let mut l = ArmLatch::by_person(Target::Car, Duration::from_secs(2));
        assert_eq!(
            l.arm(false, true, now),
            Err(ArmRefusal::GateShut(GateShut::NotHeard))
        );
        l.output_mux_state("STOP - car: camera SIM", now);
        assert!(matches!(
            l.arm(false, true, now),
            Err(ArmRefusal::GateShut(GateShut::Shut(_)))
        ));
        l.output_mux_state(OPEN, now);
        assert_eq!(l.arm(true, true, now), Err(ArmRefusal::Estop));
        assert_eq!(l.arm(false, false, now), Err(ArmRefusal::NoCommand));
        assert!(!l.armed());
        let later = now + Duration::from_secs(3);
        assert!(matches!(
            l.arm(false, true, later),
            Err(ArmRefusal::GateShut(GateShut::Quiet(_)))
        ));
    }

    #[test]
    fn it_arms_only_behind_its_own_targets_gate() {
        let now = Instant::now();
        let sim = "OPEN - sim: every source SIM";
        for (target, line, ok) in [
            (Target::Car, OPEN, true),
            (Target::Car, sim, false),
            (Target::Sim, sim, true),
            (Target::Sim, OPEN, false),
        ] {
            let mut l = ArmLatch::by_person(target, Duration::from_secs(2));
            l.output_mux_state(line, now);
            assert_eq!(l.arm(false, true, now).is_ok(), ok, "{target} {line}");
        }
    }

    #[test]
    fn with_the_ready_gate_it_waits_for_the_self_test() {
        let now = Instant::now();
        let mut l = open(now).with_ready_gate(Duration::from_secs(2));
        assert_eq!(
            l.arm(false, true, now),
            Err(ArmRefusal::NotReady(NotReady::NotHeard))
        );
        l.self_test(false, "NOT READY: the lidar", now);
        assert!(l.arm(false, true, now).is_err());
        l.self_test(true, "READY", now);
        assert_eq!(l.arm(false, true, now), Ok(()));
    }

    #[test]
    fn the_stand_in_stays_armed_through_stops_as_before() {
        let mut l = ArmLatch::automatic();
        assert!(l.may_drive());
        assert_eq!(l.tick(true, false), None);
        assert!(l.may_drive());
    }
}
