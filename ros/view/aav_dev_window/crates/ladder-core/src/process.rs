//! The tool as a child process: a long run whose lines are read as they come and which is
//! stopped by its process group, and a short call whose whole answer comes back at once.
//! Neither blocks the window: threads read, the window polls.

use std::{
    io::{self, BufRead, BufReader, Read, Write},
    process::{Child, ChildStdin, Command, ExitStatus, Stdio},
    sync::mpsc::{self, Receiver, Sender},
    thread,
    time::{Duration, Instant},
};

/// A short call's whole answer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Answer {
    /// The exit code; `None`: a signal ended it.
    pub code: Option<i32>,
    pub stdout: String,
    pub stderr: String,
}

impl Answer {
    #[must_use]
    pub fn succeeded(&self) -> bool {
        self.code == Some(0)
    }
}

/// Start a short call on its own thread. The answer arrives once; `Err`: it did not start.
#[must_use]
pub fn ask(mut process: Command) -> Receiver<Result<Answer, String>> {
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let answer = process
            .stdin(Stdio::null())
            .output()
            .map(|out| Answer {
                code: out.status.code(),
                stdout: String::from_utf8_lossy(&out.stdout).into_owned(),
                stderr: String::from_utf8_lossy(&out.stderr).into_owned(),
            })
            .map_err(|why| format!("{:?} did not start: {why}", process.get_program()));
        // The window may have closed: then nobody is waiting.
        let _ = tx.send(answer);
    });
    rx
}

/// How hard to stop a run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Signal {
    /// Ctrl-C, as a person at the terminal would: what the recorders
    /// (`tools/record.sh`, `record_drive.py`) wait for to close their bag.
    Interrupt,
    /// Ask: the child and everything it started may tidy up.
    Terminate,
    /// Do not ask.
    Kill,
}

/// A run in progress: the child, in a process group of its own.
#[derive(Debug)]
pub struct Running {
    child: Child,
    lines: Receiver<String>,
    /// Where its answers go, of a run that asks.
    answers: Option<ChildStdin>,
}

impl Running {
    /// Start it, its output piped here, as the leader of a new process group, so a stop
    /// reaches everything it starts (the tool's own child, a simulator) and nothing else.
    ///
    /// # Errors
    /// When the program cannot be started.
    pub fn start(process: Command) -> io::Result<Self> {
        Self::start_with(process, Stdio::null())
    }

    /// Start one that asks questions: [`Self::answer`] writes to its standard input.
    ///
    /// # Errors
    /// When the program cannot be started.
    pub fn start_asking(process: Command) -> io::Result<Self> {
        Self::start_with(process, Stdio::piped())
    }

    fn start_with(mut process: Command, stdin: Stdio) -> io::Result<Self> {
        process
            .stdin(stdin)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        #[cfg(unix)]
        std::os::unix::process::CommandExt::process_group(&mut process, 0);
        let mut child = process.spawn()?;
        let (tx, lines) = mpsc::channel();
        if let Some(out) = child.stdout.take() {
            read_lines(out, tx.clone());
        }
        if let Some(err) = child.stderr.take() {
            read_lines(err, tx);
        }
        let answers = child.stdin.take();
        Ok(Self {
            child,
            lines,
            answers,
        })
    }

    /// One line to its standard input.
    ///
    /// # Errors
    /// It takes no answers ([`Self::start`]), or it has gone.
    pub fn answer(&mut self, line: &str) -> io::Result<()> {
        let to = self
            .answers
            .as_mut()
            .ok_or_else(|| io::Error::other("this run asks nothing"))?;
        writeln!(to, "{line}")?;
        to.flush()
    }

    /// The lines printed since the last call, both streams.
    pub fn new_lines(&mut self) -> impl Iterator<Item = String> + '_ {
        self.lines.try_iter()
    }

    /// Has it ended? `None`: still running.
    ///
    /// # Errors
    /// When the system cannot say.
    pub fn ended(&mut self) -> io::Result<Option<ExitStatus>> {
        self.child.try_wait()
    }

    /// Once it has ended, the lines still on their way: the threads may not have read its
    /// last ones when its exit is seen. Waits until both streams close, or `within`.
    pub fn last_lines(&mut self, within: Duration) -> Vec<String> {
        let until = Instant::now() + within;
        let mut lines = Vec::new();
        while let Some(left) = until.checked_duration_since(Instant::now()) {
            match self.lines.recv_timeout(left) {
                Ok(line) => lines.push(line),
                // Both streams closed, or out of time.
                Err(_) => break,
            }
        }
        lines
    }

    /// Signal the whole process group.
    ///
    /// # Errors
    /// When the signal could not be sent (the group has already gone, mostly).
    pub fn stop(&mut self, signal: Signal) -> io::Result<()> {
        #[cfg(unix)]
        {
            let name = match signal {
                Signal::Interrupt => "-INT",
                Signal::Terminate => "-TERM",
                Signal::Kill => "-KILL",
            };
            // The group's id is the child's: it was started as its leader.
            let group = format!("-{}", self.child.id());
            let sent = Command::new("kill")
                .args([name, "--", &group])
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status()?;
            if sent.success() {
                Ok(())
            } else {
                Err(io::Error::other(format!("kill {name} {group}: {sent}")))
            }
        }
        #[cfg(not(unix))]
        {
            let _ = signal;
            self.child.kill()
        }
    }
}

impl Drop for Running {
    /// A window that closes takes its run with it: no simulator is left behind.
    fn drop(&mut self) {
        if matches!(self.child.try_wait(), Ok(None)) {
            let _ = self.stop(Signal::Terminate);
        }
    }
}

fn read_lines(stream: impl Read + Send + 'static, tx: Sender<String>) {
    thread::spawn(move || {
        let lines = BufReader::new(stream).split(b'\n');
        for line in lines.map_while(Result::ok) {
            let text = String::from_utf8_lossy(&line).trim_end().to_owned();
            if tx.send(text).is_err() {
                break;
            }
        }
    });
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    fn sh(script: &str) -> Command {
        let mut command = Command::new("sh");
        command.args(["-c", script]);
        command
    }

    /// Poll until `done` says so, or five seconds.
    fn wait_for(mut done: impl FnMut() -> bool) -> bool {
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(5) {
            if done() {
                return true;
            }
            thread::sleep(Duration::from_millis(20));
        }
        false
    }

    fn alive(pid: &str) -> bool {
        Command::new("kill")
            .args(["-0", pid])
            .stderr(Stdio::null())
            .status()
            .is_ok_and(|s| s.success())
    }

    #[test]
    fn a_short_call_gives_its_code_and_both_streams() {
        let answer = ask(sh("echo out; echo why >&2; exit 2"))
            .recv_timeout(Duration::from_secs(5))
            .expect("an answer")
            .expect("sh starts");
        assert_eq!(answer.code, Some(2));
        assert!(!answer.succeeded());
        assert_eq!(answer.stdout, "out\n");
        assert_eq!(answer.stderr, "why\n");
    }

    #[test]
    fn a_program_that_is_not_there_is_an_error_in_words() {
        let answer = ask(Command::new("/no/such/program"))
            .recv_timeout(Duration::from_secs(5))
            .expect("an answer");
        assert!(answer.is_err_and(|why| why.contains("did not start")));
        assert!(Running::start(Command::new("/no/such/program")).is_err());
    }

    #[test]
    fn a_runs_lines_come_as_it_prints_them_and_it_ends() {
        let mut run = Running::start(sh("echo one; echo two >&2")).expect("sh starts");
        let mut lines = Vec::new();
        assert!(wait_for(|| {
            lines.extend(run.new_lines());
            lines.len() == 2
        }));
        lines.sort();
        assert_eq!(lines, ["one", "two"]);
        let mut status = None;
        assert!(wait_for(|| {
            status = run.ended().ok().flatten();
            status.is_some()
        }));
        assert!(status.is_some_and(|s| s.success()));
    }

    #[test]
    fn one_that_asks_gets_its_answer() {
        let mut run =
            Running::start_asking(sh("echo ask; read a; echo got $a")).expect("sh starts");
        assert!(wait_for(|| run.new_lines().any(|l| l == "ask")));
        run.answer("7 yes").expect("it listens");
        assert!(wait_for(|| run.new_lines().any(|l| l == "got 7 yes")));
        let mut quiet = Running::start(sh("sleep 1")).expect("sh starts");
        assert!(quiet.answer("x").is_err());
    }

    #[test]
    fn its_last_lines_are_read_after_it_ends() {
        let mut run = Running::start(sh("echo last; exit 2")).expect("sh starts");
        let mut status = None;
        assert!(wait_for(|| {
            status = run.ended().ok().flatten();
            status.is_some()
        }));
        let mut lines: Vec<String> = run.new_lines().collect();
        lines.extend(run.last_lines(Duration::from_secs(2)));
        assert_eq!(lines, ["last"]);
        assert!(
            run.last_lines(Duration::from_secs(2)).is_empty(),
            "both streams closed"
        );
    }

    #[test]
    fn a_stop_ends_the_child_and_what_it_started() {
        // The shell starts a grandchild, says its pid, and waits on it.
        let mut run = Running::start(sh("sleep 60 & echo $!; wait")).expect("sh starts");
        let mut grandchild = None;
        assert!(wait_for(|| {
            grandchild = grandchild.take().or_else(|| run.new_lines().next());
            grandchild.is_some()
        }));
        let grandchild = grandchild.expect("the pid was printed");
        assert!(alive(&grandchild));

        run.stop(Signal::Terminate).expect("the group is there");
        let mut status = None;
        assert!(wait_for(|| {
            status = run.ended().ok().flatten();
            status.is_some()
        }));
        assert!(
            status.is_some_and(|s| s.code().is_none()),
            "a signal ended it"
        );
        assert!(wait_for(|| !alive(&grandchild)), "the grandchild went too");
    }

    #[test]
    fn an_interrupt_is_a_ctrl_c_the_child_can_answer() {
        // Like the recorders: tidy up on Ctrl-C, say so, end with a code of its own.
        let mut run = Running::start(sh(
            "trap 'echo tidied; exit 3' INT; echo ready; while :; do sleep 0.1; done",
        ))
        .expect("sh starts");
        assert!(wait_for(|| run.new_lines().any(|l| l == "ready")));
        run.stop(Signal::Interrupt).expect("the group is there");
        let mut status = None;
        assert!(wait_for(|| {
            status = run.ended().ok().flatten();
            status.is_some()
        }));
        assert_eq!(
            status.and_then(|s| s.code()),
            Some(3),
            "its own exit, not a kill"
        );
    }

    #[test]
    fn dropping_a_run_stops_it() {
        let mut run = Running::start(sh("sleep 60 & echo $!; wait")).expect("sh starts");
        let mut grandchild = None;
        assert!(wait_for(|| {
            grandchild = grandchild.take().or_else(|| run.new_lines().next());
            grandchild.is_some()
        }));
        let grandchild = grandchild.expect("the pid was printed");
        drop(run);
        assert!(wait_for(|| !alive(&grandchild)));
    }
}
