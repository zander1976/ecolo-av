//! The first models of a process, opened on several threads at once. Alone in its file: a
//! process starts ONNX Runtime only once, so no other test may start it first.

use std::path::Path;
use std::sync::Barrier;

use onnx_session::{open, Options, Provider};

/// Two threads once each started ONNX Runtime. The later one was refused, or its logger
/// was freed while ONNX Runtime still wrote to it: a crash, now and then.
#[test]
fn many_threads_may_open_the_first_model() {
    const THREADS: usize = 16;
    let not_a_model = Path::new(env!("CARGO_MANIFEST_DIR")).join("Cargo.toml");
    let together = Barrier::new(THREADS);
    std::thread::scope(|scope| {
        for _ in 0..THREADS {
            scope.spawn(|| {
                together.wait();
                let error = open(&not_a_model, Provider::Cpu, &Options::default())
                    .expect_err("a Cargo.toml opened as a model")
                    .to_string();
                // ort's words when a second one is started.
                assert!(!error.contains("only one environment"), "{error}");
            });
        }
    });
}
