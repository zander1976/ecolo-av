//! A script a test writes and then runs.
//!
//! Tests run side by side. A program one test starts is, for an instant, a copy of this
//! process with every file it has open. If another test is writing its script just then,
//! running that script fails on Linux: "Text file busy". So this process never opens the
//! script for writing: `install`, a program of its own, puts it there.

use std::{path::Path, process::Command};

/// Puts `text` at `script`, ready to run.
pub fn write(script: &Path, text: &str) {
    let draft = script.with_extension("draft");
    std::fs::write(&draft, text).expect("the script's text");
    let done = Command::new("install")
        .args(["-m", "755"])
        .args([&draft, script])
        .status()
        .expect("install runs");
    assert!(done.success(), "install: {done}");
    std::fs::remove_file(&draft).expect("the draft goes");
}
