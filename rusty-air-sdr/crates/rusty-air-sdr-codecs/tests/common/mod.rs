// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Builds the fake codec plug-in (crates/rusty-air-sdr-codec-fake) for the tests and
//! puts copies of it, under codec ids, in a new folder.

#![allow(dead_code)]

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

/// Builds the fake plug-in (once per test binary) and gives the file.
fn build(wrong_abi: bool) -> PathBuf {
    let here = Path::new(env!("CARGO_MANIFEST_DIR"));
    let ws = here.parent().and_then(Path::parent).expect("workspace");
    // a target folder of its own: the cargo that runs these tests may still lock its own
    let exe = std::env::current_exe().expect("test exe");
    let base = exe
        .ancestors()
        .find(|a| {
            a.file_name()
                .is_some_and(|n| n == "debug" || n == "release")
        })
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .unwrap_or_else(std::env::temp_dir);
    let dir = base.join(if wrong_abi {
        "fake-codec-abi"
    } else {
        "fake-codec"
    });
    let cargo = std::env::var("CARGO").unwrap_or_else(|_| "cargo".into());
    let mut cmd = Command::new(cargo);
    cmd.current_dir(ws)
        .args(["build", "--quiet", "-p", "rusty-air-sdr-codec-fake", "--target-dir"])
        .arg(&dir)
        .env("CARGO_INCREMENTAL", "0");
    if wrong_abi {
        cmd.args(["--features", "wrong-abi"]);
    }
    let st = cmd.status().expect("cargo build of the fake codec");
    assert!(st.success(), "the fake codec did not build");
    let name = format!(
        "{}rusty_air_sdr_codec_fake.{}",
        std::env::consts::DLL_PREFIX,
        std::env::consts::DLL_EXTENSION
    );
    let f = dir.join("debug").join(name);
    assert!(f.is_file(), "{} missing", f.display());
    f
}

pub fn fake() -> &'static Path {
    static P: OnceLock<PathBuf> = OnceLock::new();
    P.get_or_init(|| build(false))
}

pub fn fake_wrong_abi() -> &'static Path {
    static P: OnceLock<PathBuf> = OnceLock::new();
    P.get_or_init(|| build(true))
}

/// A new empty folder for one test.
pub fn temp_dir(tag: &str) -> PathBuf {
    // The plug-ins run in the helper program of this crate. Cargo builds it for these tests and gives its
    // path; where it puts a copy (beside the test program or not) differs between the ways to run the tests.
    rusty_air_sdr_codecs::guard::set_host_program(Some(env!("CARGO_BIN_EXE_rusty-air-sdr-codec-host").into()));
    let d = std::env::temp_dir().join(format!("rusty-air-sdr-codecs-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Copies the plug-in `src` into `dir` as the plug-in of `id`.
pub fn put(src: &Path, dir: &Path, id: &str) -> PathBuf {
    let p = dir.join(rusty_air_sdr_codecs::file_name(id));
    std::fs::copy(src, &p).unwrap();
    p
}
