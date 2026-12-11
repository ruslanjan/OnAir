// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the geo panels.

use super::*;

#[test]
fn ids_and_settings() {
    let p = panels();
    assert!(p.iter().all(|p| p.id().starts_with("geo_")));
    let mut m = MapPanel::new(Rc::default());
    assert!(!m.s.download, "tile downloads are off by default");
    m.load("{\"lat\": 1e400, \"download\": true}");
    m.load("not json");
    m.load("{\"lat\": 54.0, \"lon\": 25.0, \"zoom\": 99}");
    assert_eq!(m.view.zoom, 19.0);
    let s = m.save().unwrap();
    assert!(s.contains("\"download\":false"));
    let mut ps = PassesPanel::new(Rc::default());
    ps.load("{\"tle_text\": \"garbage\"}");
    assert!(ps.sh.borrow().sats.is_empty());
    assert_eq!(nice_length(1234.0), 1000.0);
    assert_eq!(nice_length(0.0), 1.0);
    assert_eq!(age_text(3725.0), "1 h 2 min");
    assert_eq!(civil_from_days(0), (1970, 1, 1));
    assert_eq!(civil_from_days(20_796), (2026, 12, 9));
    let mut pp = PropPanel::default();
    pp.load("{\"noise_env\": 9, \"month\": 40, \"target\": \"KO24\"}");
    assert_eq!(
        (pp.s.noise_env, pp.s.month, pp.s.target.as_str()),
        (3, 12, "KO24")
    );
    assert!(pp.save().unwrap().contains("KO24"));
}
