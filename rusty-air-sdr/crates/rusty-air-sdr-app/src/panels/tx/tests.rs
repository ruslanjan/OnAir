// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Transmit panel.

use super::*;

#[test]
fn saved_settings_never_enable_radio_output() {
    let mut p = TxPanel::default();
    p.s.safety.radio_output = true;
    p.s.target = Target::Radio;
    let t = p.save().unwrap();
    let mut q = TxPanel::default();
    q.load(&t);
    assert!(!q.s.safety.radio_output);
    assert_eq!(q.s.target, Target::Radio);
    q.load("not json");
    assert_eq!(TxPanel::default().s.target, Target::DummyLoad);
    assert!(!modes_with_generator().is_empty());
}
