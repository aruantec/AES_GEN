//! Shared helpers for the test-ROM suites.
#![allow(dead_code)]

use std::path::PathBuf;

/// `%LOCALAPPDATA%/AruanGEN/testdata` (or `MD_TEST_ROMS`), when present.
pub fn testdata() -> Option<PathBuf> {
    let dir = match std::env::var("MD_TEST_ROMS") {
        Ok(d) => PathBuf::from(d),
        Err(_) => PathBuf::from(std::env::var("LOCALAPPDATA").ok()?)
            .join("AruanGEN")
            .join("testdata"),
    };
    dir.is_dir().then_some(dir)
}

/// A test ROM by file name, or None (with a note) when it is absent.
pub fn rom(name: &str) -> Option<PathBuf> {
    let p = testdata()?.join(name);
    if p.is_file() {
        Some(p)
    } else {
        eprintln!("skipping: {} not found", p.display());
        None
    }
}
