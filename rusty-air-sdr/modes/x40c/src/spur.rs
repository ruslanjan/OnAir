// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Spur and image finder (port of `core/src/x40/x40_spur.cpp`) for the user's own SDR: the DC spike; for each strong
//! signal its mirror image at -f (IQ mismatch: the image rejection and the gain or phase mismatch that would cause it) and
//! its second and third harmonics folded into the span, each counted only if its level follows the signal (slope 1 against
//! 1, 2 or 3 times the signal's level, from 0.25 s snapshots); and steady spurs at multiples of fs / 16 that nothing else
//! explains. With a steady signal it says it cannot tell.

use crate::common::*;
use crate::intermod::{Carrier, carriers_gen};
use crate::tracks::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("spur_finder");
pub const RATE: f64 = 2_000_000.0;

const SNAP_SEC: f64 = 0.25;
const THR_DB: f64 = 8.0;
const TOL_BINS: f64 = 2.5;
const MIN_SNAPS: i64 = 16;
const EVERY: i64 = 8;

/// kind 0 image, 1 2nd harmonic, 2 3rd harmonic, 3 fixed spur
#[derive(Clone, Copy, Default)]
struct Find {
    kind: u8,
    hz: f64,
    from_hz: f64,
    below: f32,
    cls: i32,
    stable: u32,
    reported: i32,
    ratio: f64,
}

#[derive(Default)]
pub struct SpurDec {
    fs: f64,
    tr: PeakTracker,
    finds: Vec<Find>,
    signals: usize,
    dc_db: f32,
    dc_reported: bool,
    centre: f64,
}

fn cls_text(c: i32) -> &'static str {
    match c {
        1 => "follows the signal",
        0 => "does not follow: a signal of its own",
        2 => "unclear",
        _ => "signal steady, cannot tell",
    }
}

impl SpurDec {
    pub fn new() -> Self {
        Self::default()
    }

    fn f(&self, hz: f64) -> String {
        freq_str(self.centre, hz, 4, 1)
    }

    fn describe(&self, x: &Find) -> String {
        if x.kind == 3 {
            return format!(
                "fixed spur at {} ({:+.0} kHz, a multiple of fs / 16), {:.0} dB over the noise, steady: a converter spur, or a real signal that happens to be there",
                self.f(x.hz),
                x.hz / 1000.0,
                x.below
            );
        }
        let nm = match x.kind {
            0 => "image",
            1 => "2nd harmonic",
            _ => "3rd harmonic",
        };
        let mut s = format!(
            "{} of {} at {}, {:.0} dB below it: {}",
            nm,
            self.f(x.from_hz),
            self.f(x.hz),
            x.below,
            cls_text(x.cls)
        );
        if x.kind == 0 && x.cls != 0 {
            let e = 2.0 * x.ratio;
            s += &format!(
                "; image rejection {:.0} dB, the same as a gain mismatch of {:.2} dB or a phase mismatch of {:.1} degrees",
                x.below,
                8.686 * e,
                57.3 * e
            );
        }
        s
    }

    fn wrap(&self, mut hz: f64) -> f64 {
        let fs = self.fs;
        hz %= fs;
        if hz > fs / 2.0 {
            hz -= fs;
        } else if hz <= -fs / 2.0 {
            hz += fs;
        }
        hz
    }

    fn evaluate(&mut self, snap: i64, out: &mut Sink) {
        self.dc_db = self.tr.last_peak_db_at(0.0, 2.0) as f32;
        let t = self.tr.tracks();
        let mut idx: Vec<usize> = (0..t.len())
            .filter(|&i| {
                t[i].last_seen >= snap - 3
                    && t[i].count() as f64
                        >= (0.6 * (t[i].lv.len() as i64).min(snap) as f64).floor()
                    && t[i].mean() > 20.0
            })
            .collect();
        idx.sort_by(|&a, &b| t[b].mean().total_cmp(&t[a].mean()));
        idx.truncate(6);
        self.signals = idx.len();
        let bh = self.tr.bin_hz();
        let tol = TOL_BINS * bh;
        let mut found: Vec<Find> = Vec::new();
        let mut used = vec![false; t.len()];
        for &a in &idx {
            let ta = &t[a];
            for kind in 0..3u8 {
                let fp = if kind == 0 {
                    -ta.hz
                } else {
                    self.wrap((kind as f64 + 1.0) * ta.hz)
                };
                if (fp - ta.hz).abs() < 5.0 * bh || fp.abs() < 5.0 * bh {
                    continue;
                }
                for (q, tq) in t.iter().enumerate() {
                    if q == a
                        || (tq.hz - fp).abs() > tol
                        || tq.last_seen < snap - 3
                        || tq.count() < 6
                    {
                        continue;
                    }
                    if tq.mean() > ta.mean() - 3.0 {
                        continue;
                    }
                    let w = if kind == 0 { 1.0 } else { kind as f32 + 1.0 };
                    let fit = fit_levels(|k| w * ta.at(k), |k| tq.at(k), (snap - 200).max(0), snap);
                    let below = ta.mean() - tq.mean();
                    found.push(Find {
                        kind,
                        hz: tq.hz,
                        from_hz: ta.hz,
                        below,
                        ratio: 10f64.powf(-below as f64 / 20.0),
                        cls: judge(&fit),
                        stable: 0,
                        reported: -1,
                    });
                    used[q] = true;
                }
            }
        }
        // steady spurs at multiples of fs / 16 that nothing above explains
        let step = self.fs / 16.0;
        for (q, tq) in t.iter().enumerate() {
            if used[q]
                || tq.last_seen < snap - 3
                || (tq.count() as f64) < (0.8 * (tq.lv.len() as i64).min(snap) as f64).floor()
                || tq.lv.len() < 12
            {
                continue;
            }
            let k = (tq.hz / step).round();
            if k == 0.0 || (tq.hz - k * step).abs() > tol {
                continue;
            }
            found.push(Find {
                kind: 3,
                hz: tq.hz,
                below: tq.mean(),
                cls: 1,
                reported: -1,
                ..Find::default()
            });
        }
        // report once a verdict has held for two evaluations
        for i in 0..found.len() {
            let mut x = found[i];
            for o in &self.finds {
                if o.kind == x.kind
                    && (o.hz - x.hz).abs() < 30.0
                    && (o.from_hz - x.from_hz).abs() < 30.0
                {
                    x.stable = if o.cls == x.cls { o.stable + 1 } else { 0 };
                    x.reported = o.reported;
                }
            }
            if x.stable >= 1 && x.reported != x.cls {
                let kind = match x.kind {
                    0 => "Image",
                    3 => "Spur",
                    _ => "Harmonic",
                };
                out.row_at(kind, self.f(x.hz), self.describe(&x), x.below, x.hz);
                x.reported = x.cls;
            }
            found[i] = x;
        }
        if self.dc_db > 6.0 && !self.dc_reported {
            self.dc_reported = true;
            out.row(
                "DC",
                "0 Hz",
                format!("DC spike {:.0} dB over the noise", self.dc_db),
                self.dc_db,
            );
        }
        if self.dc_db <= 6.0 {
            self.dc_reported = false;
        }
        self.finds = found;
        if self.dc_db > 6.0 || self.finds.iter().any(|x| x.cls != 0) {
            out.good(0.0, 0.0);
        } else {
            out.energy();
        }
    }
}

impl Decoder for SpurDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        self.dc_db = -99.0;
        self.tr.configure(fs, SNAP_SEC, THR_DB)
    }
    fn reset(&mut self) {
        self.tr.reset();
        self.finds.clear();
        self.signals = 0;
        self.dc_db = -99.0;
        self.dc_reported = false;
    }
    fn set_center_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &v in x {
            if self.tr.feed(v) {
                let s = self.tr.snapshots();
                if s >= MIN_SNAPS && (s - MIN_SNAPS) % EVERY == 0 {
                    self.evaluate(s, out);
                }
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if self.tr.snapshots() < MIN_SNAPS {
            t.headline = "collecting spectra".into();
            return;
        }
        let n_img = self
            .finds
            .iter()
            .filter(|f| f.kind == 0 && f.cls != 0)
            .count();
        let n_har = self
            .finds
            .iter()
            .filter(|f| (f.kind == 1 || f.kind == 2) && f.cls != 0)
            .count();
        let n_sp = self.finds.iter().filter(|f| f.kind == 3).count();
        let dc = if self.dc_db > 6.0 {
            format!("{:.0} dB over the noise", self.dc_db)
        } else {
            "none".into()
        };
        t.headline = format!(
            "{} signals; DC spike {}; {} images, {} harmonics, {} fixed spurs",
            self.signals, dc, n_img, n_har, n_sp
        );
        t.fact(
            "DC spike",
            if self.dc_db > 6.0 {
                format!(
                    "{:.0} dB over the noise (the radio's own offset)",
                    self.dc_db
                )
            } else {
                "none seen".into()
            },
        );
        t.fact(
            "signals",
            format!("{} strong signals tracked", self.signals),
        );
        for (i, x) in self.finds.iter().take(8).enumerate() {
            t.fact(&format!("finding {}", i + 1), self.describe(x));
        }
        t.fact(
            "snapshots",
            format!("{} of {:.2} s", self.tr.snapshots(), SNAP_SEC),
        );
    }
}

pub fn receiver_at(fs: f64) -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, fs, Box::new(SpurDec::new())))
}

pub fn receiver() -> Box<dyn Receiver> {
    receiver_at(RATE)
}

/// A fading signal at `f` Hz (`db` over the noise of a bin), its image at -f `rej` dB under it and its 2nd harmonic
/// (folded) at 2 L - `h2` dB, both following it; a steady spur at 3 fs / 16 (20 dB) and a DC offset (25 dB).
pub fn spur_gen(
    fs: f64,
    f: f64,
    db: f64,
    fade: f64,
    rej: f64,
    h2: f64,
    seed: u64,
) -> Box<dyn Generator> {
    let mut r = Rng::new(seed);
    let bin_p = 1.5 / FFT as f64;
    let tau = std::f64::consts::TAU;
    let wrap = move |mut h: f64| {
        h %= fs;
        if h > fs / 2.0 {
            h -= fs;
        } else if h <= -fs / 2.0 {
            h += fs;
        }
        h
    };
    let f2 = wrap(2.0 * f);
    let (mut p1, mut p2, mut p3) = (0.0f64, 0.0f64, 0.0f64);
    let spur = (100.0 * bin_p).sqrt() as f32;
    let dc = (10f64.powf(2.5) * bin_p).sqrt() as f32;
    let mut n = 0u64;
    Box::new(FnGen {
        id: ID,
        f: move || {
            let t = n as f64 / fs;
            n += 1;
            let l = db + fade * (tau * t / 4.3).sin();
            let a = (10f64.powf(l / 10.0) * bin_p).sqrt();
            let ai = (10f64.powf((l - rej) / 10.0) * bin_p).sqrt();
            let ah = (10f64.powf((2.0 * l - h2) / 10.0) * bin_p).sqrt();
            p1 = wrap_pi(p1 + tau * f / fs);
            p2 = wrap_pi(p2 + tau * f2 / fs);
            p3 = wrap_pi(p3 + tau * 3.0 / 16.0);
            let mut v = r.cnoise(0.5f64.sqrt()) + C32::new(dc, 0.0);
            v += C32::new((a * p1.cos()) as f32, (a * p1.sin()) as f32);
            v += C32::new((ai * p1.cos()) as f32, -(ai * p1.sin()) as f32);
            v += C32::new((ah * p2.cos()) as f32, (ah * p2.sin()) as f32);
            v += C32::new(spur * p3.cos() as f32, spur * p3.sin() as f32);
            v * 0.01
        },
    })
}

pub fn generator() -> Box<dyn Generator> {
    spur_gen(RATE, 310_000.0, 55.0, 4.0, 30.0, 85.0, 1)
}

/// Steady carriers only (for the "cannot tell" case).
pub fn steady_gen(fs: f64, seed: u64) -> Box<dyn Generator> {
    carriers_gen(
        fs,
        vec![
            Carrier {
                hz: 30_000.0,
                db: 50.0,
                fade_db: 0.0,
                fade_sec: 1.0,
            },
            Carrier {
                hz: -30_000.0,
                db: 20.0,
                fade_db: 0.0,
                fade_sec: 1.0,
            },
        ],
        None,
        seed,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    const FS: f64 = 500_000.0;

    #[test]
    fn image_harmonic_spur_dc() {
        let mut rx = receiver_at(FS);
        rx.set_tuning(145e6, 0.0);
        let mut g = spur_gen(FS, 70_000.0, 55.0, 4.0, 30.0, 85.0, 1);
        let o = run_gen(rx.as_mut(), g.as_mut(), (FS * 14.0) as usize, 16384);
        let ev = events(&o);
        let last = |k: &str| {
            ev.iter()
                .rev()
                .find(|e| e.starts_with(k))
                .cloned()
                .unwrap_or_default()
        };
        let img = last("Image 144.9300");
        assert!(
            img.contains("image of 145.0700 MHz") && img.contains("follows the signal"),
            "{ev:?}"
        );
        assert!(img.contains("image rejection 30 dB"), "{img}");
        let h = last("Harmonic 145.1400");
        assert!(
            h.contains("2nd harmonic") && h.contains("follows the signal"),
            "{ev:?}"
        );
        assert!(
            last("Spur 145.093").contains("multiple of fs / 16"),
            "{ev:?}"
        );
        assert!(last("DC 0 Hz").contains("DC spike 2"), "{ev:?}");
    }

    #[test]
    fn steady_cannot_tell() {
        let mut g = steady_gen(FS, 2);
        let o = run_gen(
            receiver_at(FS).as_mut(),
            g.as_mut(),
            (FS * 8.0) as usize,
            16384,
        );
        let ev = events(&o);
        assert_eq!(ev.len(), 1, "{ev:?}");
        assert!(
            ev[0].starts_with("Image -30.0 kHz") && ev[0].contains("cannot tell"),
            "{ev:?}"
        );
    }

    #[test]
    fn blocks_and_robust() {
        let fs = 100_000.0;
        let mut g = steady_gen(fs, 3);
        let x = gen_samples(g.as_mut(), (fs * 8.0) as usize);
        let a = run(receiver_at(fs).as_mut(), &x, 1);
        let b = run(receiver_at(fs).as_mut(), &x, 37);
        let c = run(receiver_at(fs).as_mut(), &x, 4096);
        assert_eq!(a.text.len(), 1);
        assert_eq!(events(&a), events(&b));
        assert_eq!(events(&a), events(&c));
        robustness(receiver(), RATE);
    }
}
