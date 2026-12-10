// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Plugins window. No plugin is started.

use super::plugins::*;
use super::tests::{draw, temp_dir, with_cx};
use onair_core::Station;
use onair_engine::Command;

#[test]
fn install_use_and_safe_mode() {
    let dir = temp_dir("plugins");
    let src = dir.join("dl");
    std::fs::create_dir_all(&src).unwrap();
    std::fs::write(src.join("manifest.json"), r#"{"id":"tones","name":"Tones","program":"tone-finder","input":"iq"}"#).unwrap();
    std::fs::write(src.join("tone-finder"), b"x").unwrap();
    let mut p = PluginsPanel::new(dir.clone());
    let st = Station::default();
    draw(&mut p, &st);
    p.install(&src.join("manifest.json"));
    assert!(p.note.starts_with("Installed tones"), "{}", p.note);
    assert_eq!(p.sel.as_deref(), Some("tones"));
    draw(&mut p, &st);
    let (_, r) = with_cx(&[], &st, 100e6, |cx| p.use_plugin("tones", cx));
    assert_eq!(r.mode, Some(PLUGINS_MODE));
    match r.commands.as_slice() {
        [Command::SetParam { key: k1, value: v1 }, Command::SetParam { key: k2, value: v2 }] => {
            assert_eq!((k1.as_str(), v1.as_str(), k2.as_str()), ("input", "iq", "command"));
            assert!(v2.ends_with("tone-finder"), "{v2}");
        }
        c => panic!("{c:?}"),
    }
    // Safe mode: nothing starts, and a running plugin of the current mode stops.
    let (_, r) = with_cx(&[], &st, 100e6, |cx| {
        cx.mode = PLUGINS_MODE;
        p.set_safe_mode(true, cx)
    });
    assert!(matches!(r.commands.as_slice(), [Command::SetParam { key, value }] if key == "command" && value.is_empty()));
    let (_, r) = with_cx(&[], &st, 100e6, |cx| p.use_plugin("tones", cx));
    assert!(r.mode.is_none() && p.note.starts_with("Safe mode"));
    draw(&mut p, &st);
    let _ = std::fs::remove_dir_all(dir);
}
