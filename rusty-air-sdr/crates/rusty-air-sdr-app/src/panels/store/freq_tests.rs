// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Frequencies window.

use super::frequencies::FrequenciesPanel;
use super::*;
use rusty_air_sdr_store::freqdb::FreqEntry;
use rusty_air_sdr_store::freqdb_user as user;

fn panel(tag: &str) -> (FrequenciesPanel, PathBuf) {
    let dir = std::env::temp_dir().join(format!(
        "rustyairsdr-freq-test-{tag}-{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    let sh: Sh = Rc::default();
    sh.borrow_mut().root = Some(dir.clone());
    (FrequenciesPanel::new(sh), dir)
}

#[test]
fn filters_stars_and_own_entries() {
    let (mut p, dir) = panel("a");
    p.load_data();
    assert!(p.n_builtin > 300 && p.mine().is_empty());
    let all = p.matches().len();
    p.text = "1090".into();
    let hits = p.matches();
    assert!(!hits.is_empty() && hits.len() < all);
    p.text.clear();

    let e = FreqEntry {
        hz: 433_920_000,
        mode: "nfm".into(),
        name: "My gate".into(),
        ..Default::default()
    };
    assert!(p.add_entry(e.clone()));
    assert!(!p.add_entry(e.clone()), "the same frequency and mode twice");
    p.saved.mine_only = true;
    assert_eq!(p.matches().len(), 1);
    p.toggle_star(&e);
    p.saved.stars_only = true;
    assert_eq!(p.matches().len(), 1);

    // the stars and the filters come back from the settings
    let saved = p.save().unwrap();
    let (mut p2, _) = panel("a2");
    p2.load(&saved);
    assert!(p2.saved.stars.contains(&user::key(&e)) && p2.saved.mine_only);
    p2.load("garbage");
    assert!(p2.saved.mine_only);

    // a built-in entry cannot be deleted; an own entry can
    let builtin_key = user::key(&p.all[0]);
    p.delete(&builtin_key);
    assert_eq!(p.all.len(), p.n_builtin + 1);
    p.delete(&user::key(&e));
    assert!(p.mine().is_empty() && p.saved.stars.is_empty());
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn import_skips_what_is_there() {
    let (mut p, dir) = panel("b");
    p.load_data();
    let b = p.all[0].clone();
    let text = format!("{},{}\n433.92,Gate\n", memory::freq_mhz_text(b.hz), b.name);
    p.import_text(&text);
    let n = p.mine().len();
    assert!(n >= 1 && p.status.starts_with("Imported"), "{}", p.status);
    p.import_text(&text);
    assert_eq!(p.mine().len(), n);
    p.import_text("");
    assert_eq!(p.status, "Nothing to import in this file.");
    let _ = std::fs::remove_dir_all(dir);
}
