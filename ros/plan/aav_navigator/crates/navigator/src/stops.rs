//! The stops after which navigation waits for a person (the audit, 23 Dec, row 1.2; Ben,
//! 24 Dec: "after an e-stop or a fault"). A normal stop (a stop sign, a person crossing,
//! traffic) lets the car carry on by itself; these end the running goal, so nothing
//! drives again until a person sends a new one.

/// Which safety topic a line came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// `/safety/sensor_watchdog/state`: "STOP: gps JUMP (...); ..."
    Watchdog,
    /// `/safety/geofence/state`: "OUTSIDE: ..." or "JUMP: ..."
    Geofence,
    /// `/safety/output_mux/state`: "STOP - ..." (latched)
    OutputMux,
}

/// The watchdog's latched states (a person clears them).
const WATCHDOG_LATCHED: [&str; 5] = ["JUMP", "DISAGREE", "STUCK", "OVERSPEED", "LOST"];
/// The geofence's latched states.
const GEOFENCE_LATCHED: [&str; 3] = ["OUTSIDE", "JUMP", "MOVED"];

/// The latched fault a line says, or `None` (OK, or one that lets go by itself).
#[must_use]
pub fn latched(source: Source, line: &str) -> Option<&'static str> {
    let first = line
        .split([':', ' ', '-'])
        .find(|w| !w.is_empty())
        .unwrap_or("");
    match source {
        Source::Watchdog => {
            if first != "STOP" {
                return None;
            }
            line.split(|c: char| !c.is_ascii_alphabetic())
                .find_map(|w| WATCHDOG_LATCHED.iter().copied().find(|l| *l == w))
        }
        Source::Geofence => GEOFENCE_LATCHED.iter().copied().find(|l| *l == first),
        Source::OutputMux => (first == "STOP").then_some("STOP"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_watchdog_s_latched_faults_but_not_one_that_lets_go() {
        let jump = "STOP: gps JUMP (40 m in 0.1 s); imu OK";
        assert_eq!(latched(Source::Watchdog, jump), Some("JUMP"));
        let stale = "STOP: gps STALE (nothing for 2.3 s (more than 2 s))";
        assert_eq!(latched(Source::Watchdog, stale), None);
        assert_eq!(latched(Source::Watchdog, "OK"), None);
        assert_eq!(
            latched(Source::Watchdog, "WARN: radar LOST (gone)"),
            None,
            "warn only"
        );
        assert_eq!(
            latched(Source::Watchdog, "STOP: hud LOST (no beat)"),
            Some("LOST")
        );
    }

    #[test]
    fn the_geofence_and_the_gate() {
        assert_eq!(
            latched(Source::Geofence, "OUTSIDE: 2 m past the edge"),
            Some("OUTSIDE")
        );
        assert_eq!(latched(Source::Geofence, "NEAR - a stopping path"), None);
        assert_eq!(
            latched(Source::Geofence, "LOST: no pose"),
            None,
            "lets go by itself"
        );
        let stop = "STOP - target car needs REAL - camera is SIM";
        assert_eq!(latched(Source::OutputMux, stop), Some("STOP"));
        assert_eq!(latched(Source::OutputMux, "WAIT - settling"), None);
        assert_eq!(latched(Source::OutputMux, "OPEN - car"), None);
    }
}
