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
    let t = Traces { start_hz: 100e6, bin_hz: 1e6, max: vec![-50.0, -20.0, -60.0, NO_DB], mask: vec![false; 4], ..Traces::default() };
    let mut t = t;
    t.cur = t.max.clone();
    let c = columns(&t, &t.max, 100.0, 104.0, 2);
    assert_eq!(c, vec![-20.0, -60.0]);
    // zoomed in: each column has at least one bin
    let c = columns(&t, &t.max, 101.0, 101.5, 4);
    assert!(c.iter().all(|v| *v == -20.0));
}
