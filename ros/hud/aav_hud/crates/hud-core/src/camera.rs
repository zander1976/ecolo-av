//! Whether the cameras look for stop signs (`/perception/camera/status`,
//! diagnostic_msgs/DiagnosticStatus, latched, one per machine that runs a camera part).
//!
//! The camera stays optional on the car: a missing model, PyTorch or decoder skips the
//! camera part and the car still drives. So the screens say it loudly, in red, so nobody
//! thinks stop signs are being seen.
//!
//! | Heard | Shown |
//! |---|---|
//! | never (a run with no camera part) | nothing |
//! | every machine says OK | nothing |
//! | any machine says ERROR (or worse) | `NO CAMERA`, red, and the first machine's why |

use std::collections::BTreeMap;

/// The words on the screens.
pub const NO_CAMERA: &str = "NO CAMERA";

/// diagnostic_msgs/DiagnosticStatus's ERROR level: this level and above is no camera.
const LEVEL_ERROR: u8 = 2;

/// One machine's say.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Said {
    /// Its cameras look for stop signs (the words after `OK - `).
    Looking(String),
    /// They don't, and why (the words after `NO CAMERA - `).
    Missing(String),
}

impl Said {
    /// From the message's level and text.
    #[must_use]
    pub fn from_status(level: u8, message: &str) -> Self {
        let words = |prefix: &str| {
            message
                .strip_prefix(prefix)
                .unwrap_or(message)
                .trim_start_matches([' ', '-', ':'])
                .trim()
                .to_owned()
        };
        if level >= LEVEL_ERROR {
            Self::Missing(words(NO_CAMERA))
        } else {
            Self::Looking(words("OK"))
        }
    }
}

/// Every machine's latest say, by machine (the message's `hardware_id`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Cameras {
    by_machine: BTreeMap<String, Said>,
}

impl Cameras {
    /// Takes one machine's newest say; it replaces that machine's last.
    pub fn hear(&mut self, machine: &str, said: Said) {
        self.by_machine.insert(machine.to_owned(), said);
    }

    /// Whether anything has been heard.
    #[must_use]
    pub fn heard(&self) -> bool {
        !self.by_machine.is_empty()
    }

    /// Why there is no camera, if any machine says so: the first one's words (machine
    /// first, when there are several machines). None: every camera heard looks.
    #[must_use]
    pub fn missing(&self) -> Option<String> {
        let several = self.by_machine.len() > 1;
        self.by_machine
            .iter()
            .find_map(|(machine, said)| match said {
                Said::Missing(why) if several => Some(format!("{machine}: {why}")),
                Said::Missing(why) => Some(why.clone()),
                Said::Looking(_) => None,
            })
    }

    /// The line for a screen: `NO CAMERA - why`, or `NO CAMERA` alone.
    #[must_use]
    pub fn banner(&self) -> Option<String> {
        self.missing().map(|why| {
            if why.is_empty() {
                NO_CAMERA.to_owned()
            } else {
                format!("{NO_CAMERA} - {why}")
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nothing_heard_shows_nothing() {
        let c = Cameras::default();
        assert!(!c.heard());
        assert_eq!(c.missing(), None);
        assert_eq!(c.banner(), None);
    }

    #[test]
    fn a_missing_model_is_no_camera_with_its_why() {
        let mut c = Cameras::default();
        c.hear(
            "orin",
            Said::from_status(
                2,
                "NO CAMERA - the camera streams did not start: no models/rf-detr-nano.engine",
            ),
        );
        assert_eq!(
            c.banner().as_deref(),
            Some("NO CAMERA - the camera streams did not start: no models/rf-detr-nano.engine")
        );
    }

    #[test]
    fn ok_shows_nothing_and_a_later_ok_clears_it() {
        let mut c = Cameras::default();
        c.hear("orin", Said::from_status(2, "NO CAMERA - no torch"));
        assert!(c.missing().is_some());
        c.hear(
            "orin",
            Said::from_status(0, "OK - front_left: looking for stop signs"),
        );
        assert_eq!(
            c,
            Cameras {
                by_machine: [(
                    "orin".to_owned(),
                    Said::Looking("front_left: looking for stop signs".into())
                )]
                .into()
            }
        );
        assert_eq!(c.banner(), None);
    }

    #[test]
    fn any_machine_without_its_camera_is_no_camera() {
        let mut c = Cameras::default();
        c.hear("laptop", Said::from_status(0, "OK - the detector"));
        c.hear("orin", Said::from_status(3, "NO CAMERA - no decoder"));
        assert_eq!(c.missing().as_deref(), Some("orin: no decoder"));
        // A warning is not no camera; nor is a message without words.
        assert_eq!(Said::from_status(1, "OK"), Said::Looking(String::new()));
        let mut bare = Cameras::default();
        bare.hear("all", Said::from_status(2, ""));
        assert_eq!(bare.banner().as_deref(), Some(NO_CAMERA));
    }
}
