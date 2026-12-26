//! A thread that keeps a decoder running and reads it as fast as frames come (`reader.py`).
//!
//! Each frame goes into a [`Latest`] slot with its arrival time (wall clock, ns). When the
//! stream ends (the Pi restarts, the network drops), the decoder stops and starts again
//! after a pause that grows from `retry` to `retry_max` s, so a missing camera costs little.
//!
//! A decoder can also go quiet without ending (the camera Pi loses its power and the socket
//! never closes): with no frame for `stall` s it is stopped and started again (the audit of
//! 23 Dec, 9 pose 8; before, that camera stayed dead until the node restarted).

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::latest::{next_pause, Latest};
use crate::pipe::{PipeSource, Stopper};

/// A picture and when it arrived (wall clock, ns since 1970).
pub type Arrival = (Vec<u8>, i64);

/// The wall clock in ns since 1970, as Python's `time.time_ns()`.
pub fn wall_ns() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| i64::try_from(d.as_nanos()).unwrap_or(i64::MAX))
}

/// s between looks at a quiet decoder.
const STALL_CHECK: f64 = 0.1;

/// What the reader thread and the node share.
#[derive(Default)]
struct Shared {
    connected: AtomicBool,
    frames: AtomicU64,
    starts: AtomicU64,
    stopping: Mutex<bool>,
    wake: Condvar,
    current: Mutex<Option<Stopper>>,
    /// When the running decoder's next frame is due, at the latest.
    due: Mutex<Option<Instant>>,
    /// The running decoder was stopped for going quiet.
    stalled: AtomicBool,
}

impl Shared {
    fn stopping(&self) -> bool {
        *self.stopping.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn set_due(&self, due: Option<Instant>) {
        *self.due.lock().unwrap_or_else(PoisonError::into_inner) = due;
    }

    /// Stops the decoder if its frame is overdue. True if it did.
    fn stop_if_stalled(&self) -> bool {
        let mut due = self.due.lock().unwrap_or_else(PoisonError::into_inner);
        if due.is_none_or(|d| Instant::now() < d) {
            return false;
        }
        *due = None;
        drop(due);
        self.stalled.store(true, Ordering::Relaxed);
        let current = self
            .current
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        if let Some(stopper) = current {
            stopper.stop(); // the blocked read ends, and the reader starts another
        }
        true
    }

    /// Wait `pause` s, or less if stopped meanwhile.
    fn wait(&self, pause: f64) {
        let stopping = self.stopping.lock().unwrap_or_else(PoisonError::into_inner);
        drop(
            self.wake
                .wait_timeout_while(stopping, Duration::from_secs_f64(pause), |s| !*s)
                .unwrap_or_else(PoisonError::into_inner),
        );
    }
}

/// Keeps a decoder running on its own thread.
pub struct Reader {
    shared: Arc<Shared>,
    threads: Vec<JoinHandle<()>>,
}

/// The pauses between decoder starts, and how long a running one may be quiet (s).
#[derive(Debug, Clone, Copy)]
pub struct Retry {
    pub first: f64,
    pub max: f64,
    /// Without a frame this long, after the first one: started again.
    pub stall: f64,
    /// The first frame may take this long (the connection, the hardware decoder).
    pub first_frame: f64,
}

impl Default for Retry {
    fn default() -> Self {
        Retry {
            first: 1.0,
            max: 5.0,
            stall: 2.0,
            first_frame: 15.0,
        }
    }
}

impl Reader {
    /// Start reading: `make_source` makes a new decoder for each start; `log` says what
    /// happens.
    ///
    /// # Errors
    ///
    /// An error when a thread cannot be started.
    pub fn start(
        make_source: impl Fn() -> PipeSource + Send + 'static,
        latest: Arc<Latest<Arrival>>,
        retry: Retry,
        log: impl Fn(&str) + Send + 'static,
    ) -> std::io::Result<Self> {
        let shared = Arc::new(Shared::default());
        let me = Arc::clone(&shared);
        let thread = std::thread::Builder::new()
            .name("stream-reader".into())
            .spawn(move || run(&me, make_source, &latest, retry, log))?;
        let mut reader = Reader {
            shared,
            threads: vec![thread],
        };
        let me = Arc::clone(&reader.shared);
        let watcher = std::thread::Builder::new()
            .name("stream-stall".into())
            .spawn(move || {
                while !me.stopping() {
                    me.stop_if_stalled();
                    me.wait(STALL_CHECK);
                }
            })?;
        reader.threads.push(watcher);
        Ok(reader)
    }

    pub fn connected(&self) -> bool {
        self.shared.connected.load(Ordering::Relaxed)
    }

    /// Frames read, all starts together.
    pub fn frames(&self) -> u64 {
        self.shared.frames.load(Ordering::Relaxed)
    }

    /// Decoder starts.
    pub fn starts(&self) -> u64 {
        self.shared.starts.load(Ordering::Relaxed)
    }

    /// Stop the decoder and the threads (waits for them).
    pub fn stop(&mut self) {
        *self
            .shared
            .stopping
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = true;
        self.shared.wake.notify_all();
        let current = self
            .shared
            .current
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        if let Some(stopper) = current {
            stopper.stop(); // unblocks a read waiting on the pipe
        }
        for thread in self.threads.drain(..) {
            thread.join().ok();
        }
    }
}

impl Drop for Reader {
    fn drop(&mut self) {
        self.stop();
    }
}

/// The time `s` from now; None (never) if that isn't a time.
fn after(s: f64) -> Option<Instant> {
    Instant::now().checked_add(Duration::try_from_secs_f64(s).ok()?)
}

fn run(
    shared: &Shared,
    make_source: impl Fn() -> PipeSource,
    latest: &Latest<Arrival>,
    retry: Retry,
    log: impl Fn(&str),
) {
    let mut pause = retry.first;
    while !shared.stopping() {
        let mut source = make_source();
        *shared
            .current
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = Some(source.stopper());
        shared.starts.fetch_add(1, Ordering::Relaxed);
        let mut got = 0u64;
        let outcome = source.start().and_then(|()| {
            shared.set_due(after(retry.first_frame));
            while !shared.stopping() {
                let Some(frame) = source.read()? else {
                    break;
                };
                if !shared.connected.swap(true, Ordering::Relaxed) {
                    log("stream: pictures coming");
                }
                shared.set_due(after(retry.stall));
                got += 1;
                shared.frames.fetch_add(1, Ordering::Relaxed);
                latest.put((frame, wall_ns()));
            }
            Ok(())
        });
        shared.set_due(None);
        if shared.stalled.swap(false, Ordering::Relaxed) {
            log("stream: quiet too long: the decoder is started again");
        }
        if let Err(e) = outcome {
            log(&format!("stream: {e}"));
        }
        source.stop();
        *shared
            .current
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = None;
        if shared.stopping() {
            break;
        }
        if shared.connected.swap(false, Ordering::Relaxed) {
            log("stream: ended; trying again");
        }
        pause = next_pause(pause, got > 0, retry.first, retry.max);
        shared.wait(pause);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    #[test]
    fn frames_arrive_and_a_dead_decoder_is_started_again() {
        let latest = Arc::new(Latest::default());
        let env: crate::decoders::Env = std::env::vars().collect();
        let make = move || {
            let argv = ["sh", "-c", "printf 'abcdef'"].map(String::from).to_vec();
            PipeSource::new(argv, 2, 1, env.clone())
        };
        let retry = Retry {
            first: 0.05,
            max: 0.2,
            ..Retry::default()
        };
        let mut reader = Reader::start(make, Arc::clone(&latest), retry, |_| {}).expect("a thread");
        let start = Instant::now();
        // Wait for both: the third start can come before its frames are read.
        while (reader.starts() < 3 || reader.frames() < 3)
            && start.elapsed() < Duration::from_secs(5)
        {
            std::thread::sleep(Duration::from_millis(10));
        }
        reader.stop();
        assert!(reader.starts() >= 3);
        assert!(reader.frames() >= 3);
        assert_eq!(
            latest.take(Duration::ZERO).map(|(f, _)| f),
            Some(b"abcdef".to_vec())
        );
    }

    #[test]
    fn a_decoder_that_goes_quiet_is_started_again() {
        // One picture, then silence with the pipe open: the camera Pi without its power.
        let env: crate::decoders::Env = std::env::vars().collect();
        let make = move || {
            let argv = ["sh", "-c", "printf 'abcdef'; sleep 60"]
                .map(String::from)
                .to_vec();
            PipeSource::new(argv, 2, 1, env.clone())
        };
        let retry = Retry {
            first: 0.05,
            max: 0.2,
            stall: 0.3,
            first_frame: 5.0,
        };
        let latest = Arc::new(Latest::default());
        let mut reader = Reader::start(make, latest, retry, |_| {}).expect("a thread");
        let start = Instant::now();
        while reader.frames() < 3 && start.elapsed() < Duration::from_secs(10) {
            std::thread::sleep(Duration::from_millis(10));
        }
        reader.stop();
        assert!(reader.frames() >= 3, "{} frames", reader.frames());
    }
}
