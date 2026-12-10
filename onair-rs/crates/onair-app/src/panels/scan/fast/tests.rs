// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Sweep tab.

use super::plot::{columns, nice_step};
use onair_scan::fastscan::{NO_DB, Traces};

#[test]
fn nice_steps() {
    assert_eq!(nice_step(300.0, 15.0), 20.0);
    assert_eq!(nice_step(10.0, 5.0), 2.0);
    assert_eq!(nice_step(0.0, 5.0), 1.0);
}

#[test]
fn columns_take_the_highest_bin() {
    let t = Traces {
        start_hz: 100e6,
        bin_hz: 1e6,
        max: vec![-50.0, -20.0, -60.0, NO_DB],
        mask: vec![false; 4],
        ..Traces::default()
    };
    let mut t = t;
    t.cur = t.max.clone();
    let c = columns(&t, &t.max, 100.0, 104.0, 2);
    assert_eq!(c, vec![-20.0, -60.0]);
    // zoomed in: each column has at least one bin
    let c = columns(&t, &t.max, 101.0, 101.5, 4);
    assert!(c.iter().all(|v| *v == -20.0));
}

#[test]
fn tune_selects_a_mode_that_fits_the_channel() {
    use super::table::tune_mode;
    let id = |hz, hint| onair_modes::registry::lookup(tune_mode(hz, hint)).map(|d| d.info.name);
    assert_eq!(id(98.0e6, "WFM broadcast"), Some("FM broadcast"));
    // a digital channel outside the broadcast band is not FM broadcast
    assert_eq!(id(428.85e6, "digital"), Some("Digital voice (auto)"));
    assert_eq!(tune_mode(446.0e6, "NFM voice (keyed)"), "nfm");
    assert_eq!(tune_mode(121.5e6, "AM"), "am");
    assert_eq!(tune_mode(121.5e6, ""), "am");
    assert_eq!(tune_mode(600e6, "wide digital (DAB/TV/LTE)"), "nfm");
    for m in ["fm", "am", "nfm"] {
        assert!(onair_modes::registry::lookup(m).is_some(), "{m}");
    }
}
