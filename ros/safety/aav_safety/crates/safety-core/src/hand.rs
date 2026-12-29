//! A person's hand on the car, lost: the programs stay held until the person is back.
//!
//! A person who holds the joystick's deadman, or drives by RC, outranks every program.
//! Letting go hands the car back. But a pad unplugged, its battery flat, or its nodes dead
//! goes quiet just the same, and twist_mux passed the next program 0.5 s later: a script
//! the person was holding drove off (27 Dec). [`Hand`] tells the two apart.
//!
//! | Happens | The programs |
//! |---|---|
//! | the person lets go, and we hear it | drive on |
//! | the person's commands stop while the last word was "held" | held |
//! | the commands come back, the person still holding | free of this lock (the person drives) |
//! | the person lets go, the pad heard all along | drive on |
//! | the pad comes back released, after a gap | held: hold it and let go once |
//! | a person clears it (with the e-stop's clear) | drive on |
//!
//! [`Kept`] is the other half (29 Dec): letting go of the joystick no longer hands the car
//! back. Whoever took it keeps it until a person gives it back, as the RC's right stick has
//! always done at the motor board. Before, the program drove on half a second later.

/// One person's control: the joystick or the RC transmitter.
#[derive(Debug, Clone, PartialEq)]
pub struct Hand {
    /// s without a command, or without a word, that count as quiet.
    quiet: f64,
    held: bool,
    /// The last word from the control itself.
    word: Option<f64>,
    /// The last command, or the moment the holding began: both start the wait.
    command: f64,
    lost: bool,
}

impl Hand {
    /// Nobody holding. `quiet` must be under twist_mux's 0.5 s, or a program slips in.
    #[must_use]
    pub fn new(quiet: f64) -> Self {
        Self {
            quiet,
            held: false,
            word: None,
            command: f64::NEG_INFINITY,
            lost: false,
        }
    }

    /// The control says at `now` whether a person holds it.
    pub fn says(&mut self, now: f64, held: bool) {
        let heard = self.word.is_some_and(|at| now - at <= self.quiet);
        if self.held && !held && heard {
            self.lost = false; // let go, and we saw it
        }
        // A gap while held: it came back released, but nobody was seen to let go.
        if self.held && !heard {
            self.lost = true;
        }
        if held && !self.held {
            self.command = now;
        }
        self.held = held;
        self.word = Some(now);
    }

    /// The person's switch says at `now` that the computer drives. A switch stays where it
    /// is put, so this is a person's word even after a gap.
    pub fn handed_over(&mut self, now: f64) {
        self.held = false;
        self.lost = false;
        self.word = Some(now);
    }

    /// The person's command reached the mux at `now`.
    pub fn commands(&mut self, now: f64) {
        self.command = now;
        if self.held {
            self.lost = false;
        }
    }

    /// Whether the programs must wait at `now`: the person was holding, and went quiet.
    pub fn lost(&mut self, now: f64) -> bool {
        if self.held && now - self.command > self.quiet {
            self.lost = true;
        }
        self.lost
    }

    /// A person clears it: the pad is gone for good, say.
    pub fn clear(&mut self) {
        self.held = false;
        self.lost = false;
    }
}

/// Whose car it is after a person let go of the joystick: theirs, until given back.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Kept {
    holding: bool,
    kept: bool,
    only_talks: bool,
}

/// Why the car can't be given back now.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StillHeld {
    /// The deadman is held this moment.
    Holding,
    /// The computer only talks: a person drives, for as long as that switch is on.
    OnlyTalks,
}

impl std::fmt::Display for StillHeld {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Holding => "a person is holding the joystick: let go of it first",
            Self::OnlyTalks => "the computer only talks: switch that off first",
        })
    }
}

impl Kept {
    /// The joystick says whether a person holds it. Taking it is enough to keep it.
    pub fn says(&mut self, held: bool) {
        self.holding = held;
        self.kept |= held;
    }

    /// Whether every program must wait.
    #[must_use]
    pub fn kept(self) -> bool {
        self.kept || self.only_talks
    }

    /// A person gives the car back to the computer.
    ///
    /// # Errors
    ///
    /// Somebody holds it this moment, or the computer only talks.
    pub fn give_back(&mut self) -> Result<(), StillHeld> {
        if self.holding {
            return Err(StillHeld::Holding);
        }
        if self.only_talks {
            return Err(StillHeld::OnlyTalks);
        }
        self.kept = false;
        Ok(())
    }

    /// The computer only talks (`on`): it plans and says what it would do, and never drives.
    /// Off again, the car is still the person's until they give it back.
    pub fn set_only_talks(&mut self, on: bool) {
        self.only_talks = on;
        self.kept = true;
    }

    /// Whether the computer only talks.
    #[must_use]
    pub fn only_talks(self) -> bool {
        self.only_talks
    }

    /// The joystick is gone, and a person said so: nobody holds it. The car stays theirs.
    pub fn gone(&mut self) {
        self.holding = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whoever_took_the_car_keeps_it_until_it_is_given_back() {
        let mut k = Kept::default();
        k.says(false);
        assert!(!k.kept(), "a pad lying there takes nothing");
        k.says(true);
        assert!(k.kept());
        assert_eq!(k.give_back(), Err(StillHeld::Holding));
        assert!(k.kept(), "refused: still theirs");
        k.says(false);
        assert!(k.kept(), "let go is not given back");
        assert_eq!(k.give_back(), Ok(()));
        assert!(!k.kept());
        k.says(false);
        assert!(!k.kept());
    }

    #[test]
    fn a_computer_that_only_talks_never_drives_and_switching_it_off_is_not_giving_it_the_car() {
        let mut k = Kept::default();
        k.set_only_talks(true);
        assert!(k.kept() && k.only_talks());
        assert_eq!(k.give_back(), Err(StillHeld::OnlyTalks));
        k.set_only_talks(false);
        assert!(k.kept() && !k.only_talks());
        assert_eq!(k.give_back(), Ok(()));
        assert!(!k.kept());
    }

    #[test]
    fn a_pad_pulled_out_while_held_can_still_be_given_back() {
        let mut k = Kept::default();
        k.says(true);
        k.gone();
        assert!(k.kept());
        assert_eq!(k.give_back(), Ok(()));
    }

    /// Held from 0 to 1 s, a word and a command every 50 ms.
    fn holding() -> Hand {
        let mut h = Hand::new(0.3);
        for i in 0..=20 {
            let t = f64::from(i) * 0.05;
            h.says(t, true);
            h.commands(t);
            assert!(!h.lost(t));
        }
        h
    }

    #[test]
    fn nobody_holding_never_holds_the_programs() {
        let mut h = Hand::new(0.3);
        assert!(!h.lost(100.0));
        h.says(100.0, false);
        assert!(!h.lost(200.0));
    }

    #[test]
    fn letting_go_hands_the_car_back() {
        let mut h = holding();
        h.says(1.05, false);
        assert!(!h.lost(1.05));
        assert!(!h.lost(10.0));
    }

    #[test]
    fn unplugged_while_held_stays_held_until_a_person_is_back() {
        let mut h = holding();
        assert!(!h.lost(1.2));
        assert!(h.lost(1.4), "before twist_mux's 0.5 s");
        assert!(h.lost(1000.0));
        // Plugged in again, nobody holding: still nobody let go.
        for i in 0..20 {
            h.says(1001.0 + f64::from(i) * 0.05, false);
        }
        assert!(h.lost(1002.0));
        // Held, driving, let go.
        h.says(1002.1, true);
        h.commands(1002.1);
        assert!(!h.lost(1002.1));
        h.says(1002.15, false);
        assert!(!h.lost(1010.0));
    }

    #[test]
    fn a_gap_no_tick_saw_is_still_a_loss() {
        let mut h = holding();
        h.says(2.0, false);
        assert!(h.lost(2.0));
    }

    #[test]
    fn a_node_dead_between_the_pad_and_the_mux_holds_until_they_let_go() {
        let mut h = holding();
        for i in 1..=20 {
            h.says(1.0 + f64::from(i) * 0.05, true); // the pad lives, no commands
        }
        assert!(h.lost(2.0));
        h.says(2.05, false);
        assert!(!h.lost(2.05), "seen to let go");
    }

    #[test]
    fn its_commands_back_while_held_free_the_lock() {
        let mut h = holding();
        for i in 1..=20 {
            h.says(1.0 + f64::from(i) * 0.05, true);
        }
        assert!(h.lost(2.0));
        h.commands(2.0);
        assert!(!h.lost(2.0));
    }

    #[test]
    fn a_switch_on_computer_and_a_persons_clear_let_go() {
        let mut h = holding();
        assert!(h.lost(5.0));
        h.handed_over(5.0);
        assert!(!h.lost(6.0));
        let mut h = holding();
        assert!(h.lost(5.0));
        h.clear();
        assert!(!h.lost(6.0));
    }
}
