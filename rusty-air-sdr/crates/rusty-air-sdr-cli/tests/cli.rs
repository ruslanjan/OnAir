// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use std::process::Command;

fn cli() -> Command {
    Command::new(env!("CARGO_BIN_EXE_rustyairsdr-cli"))
}

#[test]
fn list_modes() {
    let o = cli().arg("--list-modes").output().unwrap();
    assert!(o.status.success());
    let s = String::from_utf8_lossy(&o.stdout);
    assert_eq!(s.lines().count(), rusty_air_sdr_modes::registry::all().len());
    assert!(s.contains("ais") && s.contains("ADS-B") && s.contains("Maritime"));
}

#[test]
fn unknown_mode_is_a_usage_error() {
    let o = cli()
        .args(["--mode", "no-such-mode", "--test-signal", "--duration", "1"])
        .output()
        .unwrap();
    assert_eq!(o.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&o.stderr).contains("unknown mode"));
    // a bad setting is reported, not fatal
    let o = cli()
        .args([
            "--mode",
            "ADS-B",
            "--test-signal",
            "--duration",
            "0.2",
            "--param",
            "nope=1",
        ])
        .output()
        .unwrap();
    let err = String::from_utf8_lossy(&o.stderr);
    assert!(o.status.success(), "{err}");
    assert!(
        err.contains("ADS-B") && err.contains("setting nope"),
        "{err}"
    );
}

#[test]
fn test_signal_runs_for_duration() {
    let o = cli()
        .args([
            "--mode",
            "ais",
            "--test-signal",
            "--duration",
            "2",
            "--json",
        ])
        .output()
        .unwrap();
    let err = String::from_utf8_lossy(&o.stderr);
    assert!(err.contains("Test signal: AIS"), "{err}");
    assert!(o.status.success(), "{err}");
    assert!(err.contains("s of signal"), "{err}");
    let out = String::from_utf8_lossy(&o.stdout);
    assert!(out.lines().count() >= 10, "too few AIS decodes: {out}");
    for line in out.lines() {
        let v: serde_json::Value = serde_json::from_str(line).unwrap();
        assert!(v["summary"].is_string());
    }
}

#[test]
fn file_decode_ends_at_file_end() {
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-cli-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("x.cu8");
    // 0.5 s at 2.4 MS/s: a tone at +25 kHz
    let n = 1_200_000usize;
    let mut b = Vec::with_capacity(2 * n);
    for i in 0..n {
        let ph = std::f64::consts::TAU * 25_000.0 * i as f64 / 2.4e6;
        b.push((127.5 + 100.0 * ph.cos()) as u8);
        b.push((127.5 + 100.0 * ph.sin()) as u8);
    }
    std::fs::write(&p, &b).unwrap();
    let o = cli()
        .args([
            "--mode",
            "ais",
            "--file",
            p.to_str().unwrap(),
            "--rate",
            "2400000",
            "--center",
            "162e6",
            "--offset",
            "25000",
        ])
        .output()
        .unwrap();
    let err = String::from_utf8_lossy(&o.stderr);
    assert!(o.status.success(), "{err}");
    assert!(
        err.contains("end of file") && err.contains("0.50 s of signal"),
        "{err}"
    );
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn missing_file_fails_softly() {
    let o = cli()
        .args(["--mode", "ais", "--file", "/no/such.cu8", "--rate", "1e6"])
        .output()
        .unwrap();
    let err = String::from_utf8_lossy(&o.stderr);
    assert_eq!(o.status.code(), Some(1), "{err}");
    assert!(err.contains("error: source"), "{err}");
}

#[test]
fn list_rtl_never_fails() {
    let o = cli().arg("--list-rtl").output().unwrap();
    assert!(o.status.success(), "{}", String::from_utf8_lossy(&o.stderr));
}

#[test]
fn rtl_usb_needs_duration_and_a_dongle() {
    let o = cli()
        .args(["--mode", "fm", "--rtl-usb", "999"])
        .output()
        .unwrap();
    assert_eq!(o.status.code(), Some(2));
    let o = cli()
        .args(["--mode", "fm", "--rtl-usb", "999", "--duration", "1"])
        .output()
        .unwrap();
    let err = String::from_utf8_lossy(&o.stderr);
    assert_eq!(o.status.code(), Some(1), "{err}");
    assert!(err.contains("RTL-SDR"), "{err}");
}
