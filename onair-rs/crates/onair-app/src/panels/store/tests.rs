// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the store panels.

use super::*;

#[test]
fn panels_are_cheap_and_well_named() {
    let p = panels();
    assert_eq!(p.len(), 7);
    for x in &p {
        assert!(x.id().starts_with("store_"));
        assert_eq!(x.group(), PanelGroup::Data);
    }
    // nothing opened the data folder
    let h = HistoryPanel::new(Rc::default());
    assert!(h.sh.borrow().store.is_none() && h.sh.borrow().root.is_none());
}

#[test]
fn settings_round_trip() {
    let h = HistoryPanel::new(Rc::default());
    h.sh.borrow_mut().settings.max_days = 7;
    let s = h.save().unwrap();
    let mut h2 = HistoryPanel::new(Rc::default());
    h2.load(&s);
    assert_eq!(h2.sh.borrow().settings.max_days, 7);
    h2.load("garbage");
    assert_eq!(h2.sh.borrow().settings.retention().max_days, 7);
}
