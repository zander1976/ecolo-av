//! Which controller drives this virtual car (the Garage, step 6): what `pad_link` last said,
//! and the pick waiting to go to it. No ROS here: `pads_ros` carries both.

use std::{
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use serde::Serialize;

/// `pad_link` says it twice a second: quiet this long, it isn't there.
const FRESH: Duration = Duration::from_secs(3);

/// The controllers, as heard.
#[derive(Debug, Default)]
pub struct Pads {
    heard: Option<(Instant, String, Vec<String>)>,
    /// The page's pick, until `pads_ros` has sent it.
    pick: Option<String>,
}

/// Shared by the routes and `pads_ros`.
pub type Shared = Arc<Mutex<Pads>>;

/// What the page shows. `None` of it: this car takes no controller from the network.
#[derive(Debug, Serialize, PartialEq)]
pub struct View {
    there: Vec<String>,
    /// Empty: nobody's.
    picked: String,
}

impl Pads {
    /// `/drivers/joy/pads`: the picked one, and the ones there.
    pub fn hear(&mut self, picked: String, there: Vec<String>, now: Instant) {
        self.heard = Some((now, picked, there));
    }

    /// For the page.
    #[must_use]
    pub fn view(&self, now: Instant) -> Option<View> {
        self.heard
            .as_ref()
            .filter(|(at, ..)| now.saturating_duration_since(*at) <= FRESH)
            .map(|(_, picked, there)| View {
                there: there.clone(),
                picked: picked.clone(),
            })
    }

    /// The page picked `name` (empty: nobody).
    ///
    /// # Errors
    ///
    /// Why not, in words.
    pub fn pick(&mut self, name: &str, now: Instant) -> Result<(), String> {
        let seen = self
            .view(now)
            .ok_or("this car takes no controller from the network")?;
        if !name.is_empty() && !seen.there.iter().any(|p| p == name) {
            return Err("no such controller here now".into());
        }
        self.pick = Some(name.to_owned());
        Ok(())
    }

    /// The pick to send now, once.
    pub fn take_pick(&mut self) -> Option<String> {
        self.pick.take()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_controller_that_is_there_and_sent_once() {
        let (mut pads, now) = (Pads::default(), Instant::now());
        assert!(pads.view(now).is_none() && pads.pick("", now).is_err());
        pads.hear(String::new(), vec!["lab_mac".into()], now);
        assert!(pads.pick("moon", now).is_err());
        assert_eq!(pads.take_pick(), None);
        assert_eq!(pads.pick("lab_mac", now), Ok(()));
        assert_eq!(pads.take_pick().as_deref(), Some("lab_mac"));
        assert_eq!(pads.take_pick(), None);
        assert_eq!(pads.pick("", now), Ok(()), "nobody is always a choice");
        assert!(pads.view(now + FRESH * 2).is_none(), "pad_link went quiet");
    }
}
