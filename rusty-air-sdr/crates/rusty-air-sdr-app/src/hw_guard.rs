// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test builds only: the interlock of the UI audit on a real radio
//! (`AUDIT_DEVICE`). While it is on, the app refuses at the source to
//! switch on the RF amp or the bias-tee and to open a radio for transmit,
//! whatever control or setting asked for it.

use std::sync::atomic::{AtomicBool, Ordering};

static ON: AtomicBool = AtomicBool::new(false);

/// Arm the interlock for the rest of the test run.
pub fn arm() {
    ON.store(true, Ordering::SeqCst);
}

/// Stop the whole run (not only the probe) if the interlock is on.
pub fn refuse(what: &str) {
    if ON.load(Ordering::SeqCst) {
        eprintln!("hardware interlock: refused {what}; the audit stops here");
        std::process::abort();
    }
}

/// The command is one a receive-only run must never send.
pub fn check(cmd: &rusty_air_sdr_engine::Command) {
    use rusty_air_sdr_engine::Command;
    match cmd {
        Command::SetAmp(true) => refuse("the RF amp"),
        Command::SetBiasTee(true) => refuse("the bias-tee"),
        // no driver names the amp as a stage today (hackrf.lna/vga, airspy.lna/mixer/vga,
        // mirics.lna/mixer/if); refuse one that would
        Command::SetGainStage {
            key,
            value: Some(_),
        } if key.to_ascii_lowercase().contains("amp") => refuse("an amp gain stage"),
        Command::SetSource(rusty_air_sdr_core::SourceKind::Device { args, .. })
            if unsafe_args(args) =>
        {
            refuse("device arguments that switch the amp or the bias-tee on")
        }
        _ => {}
    }
}

/// Device arguments ("amp=1", "bias=true") that would switch either on.
pub fn unsafe_args(args: &str) -> bool {
    args.split([',', ' ', ';']).any(|kv| {
        let (k, v) = kv.split_once('=').unwrap_or((kv, ""));
        let k = k.trim().to_ascii_lowercase();
        let v = v.trim().to_ascii_lowercase();
        (k == "amp" || k == "bias") && !matches!(v.as_str(), "0" | "false" | "off" | "no")
    })
}

#[test]
fn unsafe_device_arguments() {
    for a in ["amp=1", "serial=1234,bias=true", "bias", "amp=on"] {
        assert!(unsafe_args(a), "{a}");
    }
    for a in ["", "serial=1234", "amp=0", "bias=false", "lna=16"] {
        assert!(!unsafe_args(a), "{a}");
    }
}
