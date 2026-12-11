// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the waterfall: the ring, the reduction and the finer history.

use super::*;

#[test]
fn reduce_keeps_peaks() {
    let mut s = vec![-100.0f32; 16];
    s[5] = -10.0;
    let r = reduce_max(&s, 4);
    assert_eq!(r, vec![-100.0, -10.0, -100.0, -100.0]);
    assert_eq!(reduce_max(&s, 32), s);
    assert!(reduce_max(&s, 0).is_empty());
    assert_eq!(reduce_max(&[f32::NAN, 1.0], 1), vec![1.0]);
    assert_eq!(
        reduce_max(&(0..10).map(|v| v as f32).collect::<Vec<_>>(), 3),
        vec![2.0, 5.0, 9.0]
    );
}

#[test]
fn ring_order() {
    let mut r = Ring::new(2, 3);
    for v in 1..=4 {
        r.push(&[v as f32, v as f32]);
    }
    assert_eq!(r.row_by_age(0), &[4.0, 4.0]);
    assert_eq!(r.row_by_age(1), &[3.0, 3.0]);
    assert_eq!(r.row_by_age(2), &[2.0, 2.0]);
    // short rows are padded, long rows cut
    r.push(&[9.0]);
    assert_eq!(r.row_by_age(0), &[9.0, f32::NEG_INFINITY]);
    r.push(&[1.0, 2.0, 3.0]);
    assert_eq!(r.row_by_age(0), &[1.0, 2.0]);
}

#[test]
fn resize_keeps_newest() {
    let mut r = Ring::new(1, 4);
    for v in 1..=6 {
        r.push(&[v as f32]);
    }
    r.set_height(2);
    assert_eq!((r.row_by_age(0)[0], r.row_by_age(1)[0]), (6.0, 5.0));
    r.set_height(5);
    assert_eq!(r.height(), 5);
    assert_eq!((r.row_by_age(0)[0], r.row_by_age(1)[0]), (6.0, 5.0));
    assert_eq!(r.row_by_age(2)[0], f32::NEG_INFINITY);
    r.push(&[7.0]);
    assert_eq!(
        (r.row_by_age(0)[0], r.row_by_age(1)[0], r.row_by_age(2)[0]),
        (7.0, 6.0, 5.0)
    );
}

#[test]
fn feed_once_per_seq() {
    let mut w = Waterfall::default();
    let s = vec![-50.0f32; 8192];
    assert!(w.feed(&s, 1, None));
    assert!(!w.feed(&s, 1, None));
    assert_eq!(w.ring.width(), RING_COLUMNS);
    assert!(w.feed(&s[..512], 2, None));
    assert_eq!(w.ring.width(), 512);
    assert!(!w.feed(&[], 3, None));
}

#[test]
fn columns_of_a_view() {
    assert_eq!(view_columns(1000, 0.0, 1.0), 0..1000);
    assert_eq!(view_columns(1000, 0.25, 0.5), 250..500);
    // part columns are whole columns
    assert_eq!(view_columns(1000, 0.2504, 0.2506), 250..251);
    assert_eq!(view_columns(1000, 0.9999, 1.5), 999..1000);
    assert_eq!(view_columns(1000, f64::NAN, 1.0), 0..1000);
    assert_eq!(view_columns(0, 0.0, 1.0), 0..1);
}

#[test]
fn row_of_the_view() {
    let mut w = Waterfall::default();
    let mut s = vec![-100.0f32; 1000];
    s[300] = -10.0;
    w.feed(&s, 1, None);
    w.shown = (250..350, 50);
    w.render_row(w.ring.head(), -100.0, 0.0);
    assert_eq!(w.scratch.len(), 50);
    // bin 300 is column 25 of the 50
    let bright = w.scratch.iter().position(|&c| c == w.lut[230]);
    assert_eq!(bright, Some(25));
}

#[test]
fn a_detail_makes_a_finer_history() {
    let mut w = Waterfall::default();
    let band = vec![-90.0f32; 1024];
    w.feed(&band, 1, None);
    assert!(w.fine.is_none());
    // 2048 bins of the part 0.5..0.625 (an FFT of 16384), a carrier in bin 1000
    let mut db = vec![-102.0f32; 2048];
    db[1000] = -10.0;
    let d = DetailRow { db: &db, span: (0.5, 0.625), fft: 16384, fresh: true };
    w.feed(&band, 2, Some(d));
    let f = w.fine.as_ref().unwrap();
    assert_eq!((f.ring.width(), f.ring.head()), (2048, w.ring.head()));
    assert_eq!(f.ring.row_by_age(0)[1000], -10.0);
    // the row before is from the band, 12 dB down (the bins are 16 times narrower)
    assert!((f.ring.row_by_age(1)[1000] + 102.04).abs() < 0.01);
    // the same detail again: the history stays, a row is added
    w.feed(&band, 3, Some(d));
    assert_eq!(w.fine.as_ref().unwrap().ring.row_by_age(1)[1000], -10.0);
    // a retune and the end of the detail drop it
    w.shift(3);
    assert!(w.fine.is_none());
    w.feed(&band, 4, Some(d));
    assert!(w.fine.is_some());
    w.feed(&band, 5, None);
    assert!(w.fine.is_none() && !w.fine_shown());
    w.feed(&band, 6, Some(DetailRow { db: &[], ..d }));
    assert!(w.fine.is_none());
}

#[test]
fn shift_moves_the_rows() {
    let mut r = Ring::new(4, 2);
    r.push(&[1.0, 2.0, 3.0, 4.0]);
    r.shift(1);
    assert_eq!(r.row_by_age(0), &[f32::NEG_INFINITY, 1.0, 2.0, 3.0]);
    r.shift(-2);
    assert_eq!(r.row_by_age(0), &[2.0, 3.0, f32::NEG_INFINITY, f32::NEG_INFINITY]);
    r.shift(9);
    assert!(r.row_by_age(0).iter().all(|v| *v == f32::NEG_INFINITY));
}
