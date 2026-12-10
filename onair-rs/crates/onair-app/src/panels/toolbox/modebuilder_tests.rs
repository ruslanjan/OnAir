// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Mode Builder window.

use super::modebuilder::*;
use super::tests::{draw, temp_dir, with_cx};
use crate::panels::Panel;
use onair_core::Station;
use onair_engine::Command;
use onair_mode_modebuilder::{EXAMPLES, ID, parse_definition};

#[test]
fn the_examples_pass_the_test_on_generated_signals() {
    for (name, text) in EXAMPLES.iter().take(2) {
        let d = parse_definition(text).def;
        let r = run_test(&d, 30.0, 1);
        assert_eq!((r.sent, r.false_frames), (8, 0), "{name}");
        assert!(r.matched >= 7, "{name}: {r:?}");
    }
}

#[test]
fn check_save_load_and_use_in_the_receiver() {
    let dir = temp_dir("mb");
    let mut p = ModeBuilderPanel::new(dir.clone());
    p.load("not json");
    assert!(p.check().is_some(), "the default text is a good example");
    p.save_def();
    assert!(p.note.starts_with("Saved"), "{}", p.note);
    let list = saved_list(&dir.join("modebuilder"));
    assert_eq!(list, ["ook-433-sensor"]);
    let st = Station::default();
    let (_, r) = with_cx(&[], &st, 433.92e6, |cx| p.use_in_receiver(cx));
    assert_eq!(r.mode, Some(ID));
    assert!(matches!(r.commands.as_slice(), [Command::SetParam { key, .. }] if key == "definition"));
    // A definition with errors is not used.
    p.set_text("{\"id\": 3");
    assert!(p.check().is_none() && p.issues.iter().any(|i| i.0));
    let (_, r) = with_cx(&[], &st, 433.92e6, |cx| p.use_in_receiver(cx));
    assert!(r.mode.is_none() && r.commands.is_empty());
    p.load_def("ook-433-sensor");
    assert!(p.check().is_some());
    let saved = p.save().unwrap();
    p.load(&saved);
    draw(&mut p, &st);
    assert_eq!(file_name("My Mode/../x"), "mymodex.json");
    assert_eq!(file_name("///"), "definition.json");
    let _ = std::fs::remove_dir_all(dir);
}
