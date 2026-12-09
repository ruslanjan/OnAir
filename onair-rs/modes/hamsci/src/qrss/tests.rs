// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::testutil::*;
const FS: f64 = 12000.0;

fn run(text: &str, dot: f64, dfcw: bool, noise: f64, tail: f64) -> QrssState {
    let mut x = generate(text, dot, FS, 1000.0, dfcw, 1.5, 0.3, 5.0);
    x.extend(vec![0f32; (tail * FS) as usize]);
    let n = noise_only(x.len(), noise, 7);
    for (a, b) in x.iter_mut().zip(n) {
        *a += b;
    }
    let mut g = QrssGrabber::new(FS, dfcw);
    for c in x.chunks(4096) {
        g.feed(c);
    }
    g.state().clone()
}

#[test]
fn qrss3_and_dfcw() {
    let s = run("CQ", 3.0, false, 0.01, 40.0);
    assert!(s.locked && (s.centre_hz - 1000.0).abs() < 1.0, "{s:?}");
    assert!((s.dot_sec - 3.0).abs() < 0.4, "dot {}", s.dot_sec);
    assert_eq!(s.text, "CQ");
    assert!(!s.rows.is_empty());
    let s = run("CQ", 6.0, true, 0.01, 72.0);
    assert!((s.dot_sec - 6.0).abs() < 0.8, "dot {}", s.dot_sec);
    assert_eq!(s.text, "CQ");
}

#[test]
fn noise_alone() {
    let mut g = QrssGrabber::new(FS, false);
    g.feed(&noise_only((90.0 * FS) as usize, 0.05, 3));
    assert!(!g.state().locked && g.state().text.is_empty());
}
