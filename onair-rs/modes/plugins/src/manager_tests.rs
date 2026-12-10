// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the plugin manager (in a temporary folder; no plugin is started).

use super::*;

fn temp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("rustyair-plugins-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

const GOOD: &str = r#"{"id":"burst-finder","name":"Burst finder","version":"1.0","author":"A\nB","program":"bin/finder","args":["--fast"],"input":"audio"}"#;

#[test]
fn manifests_are_checked() {
    let m = parse_manifest(GOOD).unwrap();
    assert_eq!(
        (m.id.as_str(), m.author.as_str(), m.input.as_str()),
        ("burst-finder", "A B", "fm audio")
    );
    assert_eq!(
        parse_manifest(r#"{"id":"x","program":"p"}"#).unwrap().name,
        "x"
    );
    for bad in [
        "[]",
        "{",
        r#"{"id":"Bad Id","program":"p"}"#,
        r#"{"id":"x"}"#,
        r#"{"id":"x","program":"../evil"}"#,
        r#"{"id":"x","program":"/bin/sh"}"#,
        r#"{"id":"x","program":"a b"}"#,
        r#"{"id":"x","program":"p","args":"-a"}"#,
        r#"{"id":"x","program":"p","args":["a b"]}"#,
        r#"{"id":"x","program":"p","input":"video"}"#,
    ] {
        assert!(parse_manifest(bad).is_err(), "{bad}");
    }
    assert!(
        valid_id("a.b_c-9") && !valid_id(".hidden") && !valid_id("") && !valid_id(&"a".repeat(65))
    );
}

#[test]
fn install_enable_safe_mode_and_remove() {
    let root = temp("mgr");
    let src = root.join("download");
    std::fs::create_dir_all(src.join("bin")).unwrap();
    std::fs::write(src.join("manifest.json"), GOOD).unwrap();
    std::fs::write(src.join("bin/finder"), b"#!/bin/sh\n").unwrap();
    let dir = root.join("plugins");
    let mut m = Manager::open(dir.clone());
    assert!(m.list().is_empty());
    assert_eq!(
        m.install_from(&src.join("manifest.json")).unwrap(),
        "burst-finder"
    );
    assert!(dir.join("burst-finder/bin/finder").is_file());
    assert_eq!(m.list().len(), 1);
    let (cmd, input) = m.command_for("burst-finder").unwrap();
    assert!(
        cmd.ends_with("burst-finder/bin/finder --fast")
            || cmd.ends_with("burst-finder\\bin/finder --fast"),
        "{cmd}"
    );
    assert_eq!(input, "fm audio");
    // Installed again: replaced, not doubled.
    m.install_from(&src).unwrap();
    assert_eq!(m.list().len(), 1);
    m.set_enabled("burst-finder", false).unwrap();
    assert!(m.command_for("burst-finder").is_err());
    m.set_enabled("burst-finder", true).unwrap();
    m.set_safe_mode(true).unwrap();
    assert!(
        m.command_for("burst-finder")
            .unwrap_err()
            .starts_with("Safe mode")
    );
    // The state is kept.
    let m2 = Manager::open(dir.clone());
    assert!(m2.safe_mode() && m2.list()[0].enabled);
    m.set_safe_mode(false).unwrap();
    // A bad plugin is listed with its error and cannot start.
    std::fs::create_dir_all(dir.join("broken")).unwrap();
    m.scan();
    assert!(
        m.list()
            .iter()
            .any(|p| p.folder == "broken" && p.manifest.is_err())
    );
    assert!(m.command_for("broken").is_err());
    m.remove("burst-finder").unwrap();
    assert!(!dir.join("burst-finder").exists());
    assert!(m.install_from(&root.join("nothing")).is_err());
    let _ = std::fs::remove_dir_all(root);
}
