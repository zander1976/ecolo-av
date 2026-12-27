//! File work off the thread that sends the commands and the e-stop (audit of 23 Dec, A59):
//! `df` or a slow disk can take half a second, twist_mux's whole timeout. [`Behind`] does
//! one look at a time on a thread of its own; the feed only ever asks and collects.

use std::sync::mpsc::{channel, Receiver, TryRecvError};

/// One piece of work at a time, on a thread of its own.
#[derive(Debug)]
pub struct Behind<T> {
    answer: Option<Receiver<T>>,
}

impl<T> Default for Behind<T> {
    fn default() -> Self {
        Self { answer: None }
    }
}

impl<T: Send + 'static> Behind<T> {
    /// Start `work`, unless the last one hasn't answered yet: false then.
    pub fn ask(&mut self, work: impl FnOnce() -> T + Send + 'static) -> bool {
        if self.busy() {
            return false;
        }
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            // Nobody waiting any more: the page is closing.
            let _ = tx.send(work());
        });
        self.answer = Some(rx);
        true
    }

    /// Its answer, once. Never waits. Work that panicked answers nothing, and frees the way.
    pub fn take(&mut self) -> Option<T> {
        match self.answer.as_ref()?.try_recv() {
            Ok(answer) => {
                self.answer = None;
                Some(answer)
            }
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                self.answer = None;
                None
            }
        }
    }

    /// Still at it.
    #[must_use]
    pub fn busy(&self) -> bool {
        self.answer.is_some()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    #[test]
    fn slow_work_never_holds_the_caller_and_runs_one_at_a_time() {
        let mut b = Behind::default();
        let began = Instant::now();
        assert!(b.ask(|| {
            std::thread::sleep(Duration::from_millis(300));
            7
        }));
        assert_eq!(b.take(), None);
        assert!(!b.ask(|| 8), "the first is still at it");
        assert!(began.elapsed() < Duration::from_millis(200));
        while b.busy() {
            if let Some(n) = b.take() {
                assert_eq!(n, 7);
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(b.ask(|| 9), "free again");
    }
}
