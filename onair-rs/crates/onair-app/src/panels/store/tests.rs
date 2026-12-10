// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the store panels.

use super::*;

#[test]
fn panels_are_cheap_and_well_named() {
    let p = panels();
    assert_eq!(p.len(), 9);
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

#[test]
fn the_star_stores_and_removes_a_bookmark() {
    let dir = std::env::temp_dir().join(format!("onair-star-test-{}", std::process::id()));
    let sh: Sh = Rc::default();
    sh.borrow_mut().root = Some(dir.clone());
    let mut p = memories::MemoriesPanel::new(sh);
    let star = NewMemory {
        freq_hz: 446.00625e6,
        mode: "nfm".into(),
        name: "NFM 446.0063 MHz".into(),
        toggle: true,
        ..NewMemory::default()
    };
    assert!(!p.starred(446.00625e6, "nfm"));
    p.take_new(std::slice::from_ref(&star));
    assert_eq!(p.status, "Bookmark stored.");
    assert!(p.starred(446.00625e6, "nfm"));
    // another mode on the same frequency is another bookmark
    assert!(!p.starred(446.00625e6, "dmr") && !p.starred(446.0e6, "nfm"));
    // a save from the Sweep does not remove it
    p.take_new(&[NewMemory {
        toggle: false,
        ..star.clone()
    }]);
    assert!(p.starred(446.00625e6, "nfm"));
    p.take_new(&[star]);
    assert_eq!(p.status, "Bookmark removed.");
    assert!(!p.starred(446.00625e6, "nfm"));
    assert!(p.bank().is_empty());
    let _ = std::fs::remove_dir_all(dir);
}
