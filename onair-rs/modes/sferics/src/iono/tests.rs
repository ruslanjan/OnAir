// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the ionospheric sounder mode: the two test sounders through the receiver.

use super::*;

const FS: f64 = 500_000.0;
const FC: f64 = 2.0e6;

/// Runs the test signal (amplitude amp, optional carrier offset) through the receiver; the timeline (start, rate).
fn run(secs: f64, block: usize, amp: f64, cfo: f64) -> (IonoRx, Vec<(f64, f64)>) {
    let mut g = IonoGen::new(FS, FC, amp, 7);
    let mut rx = IonoRx::new(FS).stream_time();
    rx.set_tuning(FC, 0.0);
    let total = (secs * FS) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut ev = Vec::new();
    let mut done = 0;
    let mut ph = 0.0f64;
    let w = 2.0 * PI * cfo / FS;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        if cfo != 0.0 {
            for v in buf[..n].iter_mut() {
                *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
                ph = (ph + w) % (2.0 * PI);
            }
        }
        out.clear();
        rx.process(&buf[..n], &mut out);
        for d in &out.decodes {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|f| f.0 == k)
                    .unwrap()
                    .1
                    .parse::<f64>()
                    .unwrap()
            };
            ev.push((f("start_s"), f("rate_khz_s")));
        }
        for i in &out.images {
            assert!(i.is_valid());
        }
        done += n;
    }
    (rx, ev)
}

fn check_sounders(rx: &IonoRx) {
    let s = rx.processor().sounders();
    assert_eq!(s.len(), 2, "{s:?}");
    let a = s
        .iter()
        .find(|x| x.rate_hz == 100e3)
        .expect("100 kHz/s sounder");
    let b = s
        .iter()
        .find(|x| x.rate_hz == 500e3)
        .expect("500 kHz/s sounder");
    assert_eq!(a.period_s, 30.0);
    assert!((a.offset_s - 2.0).abs() < 1e-6, "{}", a.offset_s);
    assert_eq!(b.period_s, 20.0);
    assert!((b.offset_s - 7.0).abs() < 1e-6, "{}", b.offset_s);
}

/// The ionogram row with the strongest echo in the swept columns, and the second one away from it.
fn echo_rows(rx: &IonoRx, rate: f64) -> (usize, usize) {
    let p = rx.processor();
    let k = p.sounders().iter().position(|x| x.rate_hz == rate).unwrap();
    let io = p.ionogram(k).unwrap();
    let mut prof = vec![0.0f64; ROWS];
    let mut n = 0;
    for c in 0..COLS {
        if !io.swept[c] {
            continue;
        }
        n += 1;
        for j in 0..ROWS {
            prof[j] += io.db[j * COLS + c] as f64;
        }
    }
    assert!(n >= 4, "{n} columns");
    let best = (0..ROWS)
        .max_by(|&a, &b| prof[a].total_cmp(&prof[b]))
        .unwrap();
    let second = (0..ROWS)
        .filter(|&j| j.abs_diff(best) > 3)
        .max_by(|&a, &b| prof[a].total_cmp(&prof[b]))
        .unwrap();
    (best, second)
}

#[test]
fn finds_both_sounders_and_their_echoes_at_minus_10_db() {
    // the strongest path 10 dB under the noise per sample (as the C++ test signal)
    let (rx, ev) = run(62.0, 4096, 0.063, 0.0);
    check_sounders(&rx);
    // B at 7, 27, 47 s and A at 2, 32 s; whole seconds (locked)
    let has = |t: f64, r: f64| ev.iter().any(|e| (e.0 - t).abs() < 1e-6 && e.1 == r);
    assert!(
        has(7.0, 500.0) && has(27.0, 500.0) && has(47.0, 500.0),
        "{ev:?}"
    );
    assert!(has(2.0, 100.0) && has(32.0, 100.0), "{ev:?}");
    // echoes at 1.6 / 2.4 ms (A) and 1.8 / 2.9 ms (B): rows of 50 us
    let (a1, a2) = echo_rows(&rx, 100e3);
    assert_eq!(a1, 32);
    assert_eq!(a2, 48);
    let (b1, b2) = echo_rows(&rx, 500e3);
    assert_eq!(b1, 36);
    assert_eq!(b2, 58);
}

#[test]
fn carrier_offset_and_weaker_signal() {
    // 16 dB under the noise per sample, and a 1.5 kHz radio offset (a shift of the apparent sweep start by 3 ms
    // for 500 kHz/s and 15 ms for 100 kHz/s, absorbed by the whole-second lock)
    let (rx, _) = run(62.0, 4096, 0.032, 1500.0);
    check_sounders(&rx);
}

#[test]
fn noise_only_finds_nothing() {
    let (rx, ev) = run(25.0, 4096, 0.0, 0.0);
    assert!(ev.is_empty());
    assert!(rx.processor().sounders().is_empty());
}

#[test]
fn block_sizes_give_the_same_sweeps() {
    let a = run(13.0, 4096, 0.063, 0.0).1;
    let b = run(13.0, 37, 0.063, 0.0).1;
    let c = run(13.0, 1, 0.063, 0.0).1;
    assert!(!a.is_empty());
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = IonoRx::new(FS).stream_time();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(2);
    let v: Vec<Complex32> = (0..600_000)
        .map(|i| match i % 11 {
            0 => Complex32::new(f32::NAN, 1.0),
            1 => Complex32::new(f32::INFINITY, 0.0),
            _ => Complex32::new((r.gauss() * 1e6) as f32, 3e7),
        })
        .collect();
    rx.process(&v, &mut out);
    rx.set_tuning(f64::NAN, 0.0);
    rx.set_tuning(29.9e6, 0.0);
    rx.process(&v, &mut out);
    let _ = rx.status();
    assert!(rx.set_param("sounder", "999").is_err());
    rx.set_param("clear", "true").unwrap();
    rx.reset();
}
