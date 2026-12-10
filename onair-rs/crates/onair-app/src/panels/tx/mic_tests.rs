// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the microphone stream and device list. No microphone is opened.

use super::mic::{MIC_IDLE, mic_should_close};
use super::*;
use egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Duration;

static READS: AtomicUsize = AtomicUsize::new(0);

fn fake_devices() -> Vec<String> {
    READS.fetch_add(1, Ordering::SeqCst);
    vec!["Fake mic A".into(), "Fake mic B".into()]
}

#[test]
fn the_stream_closes_when_idle_or_not_drawn() {
    assert!(!mic_should_close(true, false, Duration::ZERO));
    assert!(mic_should_close(true, false, MIC_IDLE));
    assert!(mic_should_close(false, false, Duration::ZERO));
    // never while push to talk or a transmission uses it
    assert!(!mic_should_close(false, true, MIC_IDLE * 10));
}

#[test]
fn the_device_list_is_read_once_when_it_opens() {
    let mut p = TxPanel::default();
    p.mic_state.list = fake_devices;
    let mut h = Harness::builder()
        .with_size(egui::vec2(800.0, 600.0))
        .with_accessibility_check(false)
        .build_ui_state(|ui, p: &mut TxPanel| p.mic_device_ui(ui), p);
    h.run_steps(3);
    assert_eq!(
        READS.load(Ordering::SeqCst),
        0,
        "not read while the list is closed"
    );
    h.get_by(|n| n.role() == Role::ComboBox && n.value().is_some_and(|v| v == "the default"))
        .click();
    h.run_steps(10);
    h.get_by_label("Fake mic B");
    assert_eq!(
        READS.load(Ordering::SeqCst),
        1,
        "read once while the list is open"
    );
    assert!(h.state().mic_state.devices.is_some());
    // the panel is not drawn: the tick forgets the list
    let p = h.state_mut();
    p.mic_state.drawn = false;
    p.mic_tick();
    assert!(p.mic_state.devices.is_none());
}
