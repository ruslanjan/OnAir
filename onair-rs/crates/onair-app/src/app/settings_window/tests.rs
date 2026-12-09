// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the settings window.

use super::*;

#[test]
fn every_category_has_rows_and_search_works() {
    let r = rows();
    for c in Category::ALL {
        assert!(r.iter().any(|x| x.cat == c), "{} has no rows", c.name());
    }
    let hits = search(&r, "bias");
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].cat, Category::Radio);
    assert!(search(&r, "zzzz").is_empty());
    assert_eq!(search(&r, "").len(), r.len());
    // a default settings file differs in nothing
    let d = Settings::default();
    assert!(r.iter().all(|x| !(x.differs)(&d, &d)));
}

#[test]
fn reset_a_page() {
    let mut s = Settings {
        ppm: 12.0,
        bias_tee: true,
        volume: 0.1,
        ..Settings::default()
    };
    reset_page(&mut s, Category::Radio);
    assert_eq!((s.ppm, s.bias_tee, s.volume), (0.0, false, 0.1));
}

/// Draw the window for each page and for a search, headless.
#[test]
fn window_draws_every_page() {
    let ctx = egui::Context::default();
    let mut s = Settings::default();
    let rows = rows();
    for c in Category::ALL {
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            for r in rows.iter().filter(|r| r.cat == c) {
                ui.push_id(r.label, |ui| (r.ui)(ui, &mut s));
            }
        });
        out.textures_delta.clear();
    }
    assert_eq!(s, Settings::default());
}
