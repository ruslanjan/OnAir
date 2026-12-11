// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Mode Builder window.

use super::modebuilder::*;
use super::modebuilder_form_frame::{new_field, set_crc};
use super::modebuilder_run::{GenSet, frames_csv, frames_json, run_generated, run_recording, save_signal};
use super::tests::{draw, temp_dir, with_cx};
use crate::panels::Panel;
use rusty_air_sdr_core::Station;
use rusty_air_sdr_engine::Command;
use rusty_air_sdr_mode_modebuilder::{EXAMPLES, ID, parse_definition};

#[test]
fn the_examples_pass_the_test_on_generated_signals() {
    for (name, text) in EXAMPLES.iter().take(2) {
        let d = parse_definition(text).def;
        let r = run_generated(&d, &GenSet { snr_db: 30.0, ..GenSet::default() }, 1);
        assert_eq!((r.sent, r.false_frames), (8, 0), "{name}");
        assert!(r.text.starts_with("Test signal: 8 frames sent"), "{}", r.text);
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

#[test]
fn the_form_writes_the_text_and_tidy_keeps_the_definition() {
    let mut p = ModeBuilderPanel::new(temp_dir("mb-form"));
    let before = parse_definition(&p.s.text).def;
    // A change in the form goes into the JSON text.
    let d = p.form_def().expect("the default example goes into the form");
    d.name = "Garden sensor".into();
    let f = new_field(d);
    d.fields.push(f);
    p.form_changed();
    let after = parse_definition(&p.s.text);
    assert!(after.ok, "{:?}", p.issues);
    assert_eq!(after.def.name, "Garden sensor");
    assert_eq!(after.def.fields.len(), before.fields.len() + 1);
    // A check value from the list.
    let d = p.form_def().unwrap();
    set_crc(d, "CRC-16/CCITT-FALSE");
    p.form_changed();
    assert!(p.s.text.contains("CRC-16/CCITT-FALSE") || p.s.text.contains("\"poly\""), "{}", p.s.text);
    // Tidy does not change a text that the form wrote.
    let text = p.s.text.clone();
    p.tidy();
    assert_eq!(p.s.text, text);
    // The form does not show a text with syntax errors; the window stays usable.
    let st = Station::default();
    draw(&mut p, &st);
    p.set_text("{\"id\": 3");
    assert!(p.form_def().is_none());
    p.tidy();
    assert_eq!(p.note, "Fix the errors first.");
    draw(&mut p, &st);
    p.s.form = false;
    draw(&mut p, &st);
}

#[test]
fn a_saved_test_signal_decodes_as_a_recording_and_exports() {
    let dir = temp_dir("mb-rec");
    let (_, text) = EXAMPLES[0];
    let d = parse_definition(text).def;
    let g = GenSet { frames: 5, snr_db: 30.0, ..GenSet::default() };
    let path = dir.join(format!("{}_{:.0}sps.cf32", d.id, d.sample_rate));
    let note = save_signal(&d, &g, 3, &path).unwrap();
    assert!(note.starts_with("Wrote"), "{note}");
    // The rate comes from the file name; then a rate that the person gives.
    for rate in [0.0, d.sample_rate] {
        let r = run_recording(&d, &path, rate, 0.0).unwrap();
        let good = r.frames.iter().filter(|f| f.good()).count();
        assert!(good >= 4, "{}", r.text);
        assert!(r.text.contains("s of recording"), "{}", r.text);
        let csv = frames_csv(&r.def, &r.frames);
        assert!(csv.starts_with("time_s,crc,sync_errors,fec_corrected,snr_db"));
        assert_eq!(csv.lines().count(), r.frames.len() + 1);
        let v: serde_json::Value = serde_json::from_str(&frames_json(&r.def, &r.frames)).unwrap();
        assert_eq!(v["mode"], d.id.as_str());
        assert_eq!(v["frames"].as_array().unwrap().len(), r.frames.len());
        assert!(v["frames"][0]["hex"].is_string() && v["frames"][0]["fields"].is_object());
    }
    assert!(run_recording(&d, &dir.join("none.cf32"), 0.0, 0.0).is_err());
    // The window shows the result.
    let mut p = ModeBuilderPanel::new(dir.clone());
    p.job.lock().unwrap().result = Some(run_recording(&d, &path, 0.0, 0.0).unwrap());
    draw(&mut p, &Station::default());
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn the_signal_view_of_a_test_goes_into_the_definition() {
    use super::modebuilder_signal::{can_apply, lines};
    let dir = temp_dir("mb-sig");
    let mut p = ModeBuilderPanel::new(dir.clone());
    let st = Station::default();
    for (name, text) in EXAMPLES {
        let d = parse_definition(text).def;
        let g = GenSet { frames: 12, snr_db: 30.0, cfo_hz: if name.contains("fsk4") { 300.0 } else { 0.0 }, ..GenSet::default() };
        let r = run_generated(&d, &g, 4);
        assert!(r.signal.have && r.signal.resolved, "{name}: {:?}", r.signal);
        assert!(lines(&r.signal)[0].contains("level clusters found"), "{name}");
        p.set_text(text);
        if can_apply(&r.signal) {
            p.use_measured(&r.signal);
            let after = parse_definition(&p.s.text);
            assert!(after.ok, "{name}: {:?}", p.issues);
            assert!((after.def.offset_hz - d.offset_hz - r.signal.offset_hz).abs() <= 0.5, "{name}");
            if name.contains("fsk4") {
                assert!((after.def.offset_hz - d.offset_hz - 300.0).abs() < 60.0, "{}", after.def.offset_hz);
                assert!((after.def.deviation_hz - r.signal.deviation_hz).abs() <= 0.5);
            }
        } else {
            assert!(name.contains("ook"), "{name}");
        }
        // The window draws the histogram or the constellation.
        p.job.lock().unwrap().result = Some(r);
        draw(&mut p, &st);
    }
    let _ = std::fs::remove_dir_all(dir);
}
