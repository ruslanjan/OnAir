// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ILS marker beacons on 75 MHz (port of `core/src/x40/x40_marker.cpp`, ICAO Annex 10): the AM carrier keyed with a tone,
//! 400 Hz dashes (outer, 2 per second), 1300 Hz dot-dash (middle, 95 pairs per minute), 3000 Hz dots (inner, 6 per second).
//! The envelope is cut into 10 ms blocks with a Goertzel filter per tone; a passage ends after 1.5 s without keying; the
//! marker is named from its tone and its keying is checked against the standard.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("ils_marker");
pub const RATE: f64 = 48_000.0;

const WORK: f64 = 12_000.0;
const CUT: f64 = 5_000.0;
const BLOCK: usize = 120;
const TONES: [f64; 3] = [400.0, 1300.0, 3000.0];
const NAMES: [&str; 3] = ["Outer marker", "Middle marker", "Inner marker"];
const MIN_DEPTH: f64 = 0.30;
const DOMINANCE: f64 = 3.0;
const END_SEC: f64 = 1.5;

#[derive(Clone, Default)]
struct Res {
    ok: bool,
    fits: bool,
    name: String,
    keying: String,
    hz: f64,
    depth: f64,
    dur: f64,
}

#[derive(Default)]
pub struct MarkerDec {
    dec: Decimator,
    rate: f64,
    coef: [f64; 3],
    s1: [f64; 3],
    s2: [f64; 3],
    mean: f32,
    n: usize,
    blocks: u64,
    skip: usize,
    tone: i32,
    run: i32,
    keyed: bool,
    ons: Vec<i32>,
    offs: Vec<i32>,
    last: f64,
    t0: f64,
    depth_sum: f64,
    depth_n: i32,
    passages: i32,
    res: Res,
    have: bool,
}

impl MarkerDec {
    pub fn new() -> Self {
        MarkerDec::default()
    }

    fn block(&mut self, out: &mut Sink) {
        self.have = true;
        self.blocks += 1;
        let m = (self.mean as f64).max(1e-9);
        let mut dep = [0f64; 3];
        for k in 0..3 {
            let p = self.s1[k] * self.s1[k] + self.s2[k] * self.s2[k]
                - self.coef[k] * self.s1[k] * self.s2[k];
            dep[k] = 2.0 * p.max(0.0).sqrt() / BLOCK as f64 / m;
        }
        let mut best = 0;
        for k in 1..3 {
            if dep[k] > dep[best] {
                best = k;
            }
        }
        let mut key = dep[best] >= MIN_DEPTH;
        for k in 0..3 {
            if k != best && dep[k] * DOMINANCE > dep[best] {
                key = false;
            }
        }
        let t = self.blocks as f64 * BLOCK as f64 / self.rate;
        let best = best as i32;
        if key {
            if self.tone < 0 {
                self.tone = best;
                self.t0 = t;
                self.ons.clear();
                self.offs.clear();
                self.run = 0;
                self.keyed = false;
                self.depth_sum = 0.0;
                self.depth_n = 0;
            }
            if best != self.tone {
                self.end(t, out);
                self.tone = best;
                self.t0 = t;
                self.run = 0;
                self.keyed = false;
                self.depth_sum = 0.0;
                self.depth_n = 0;
            }
            if !self.keyed {
                if self.run > 0 && !self.ons.is_empty() && self.offs.len() < 4096 {
                    self.offs.push(self.run);
                }
                self.keyed = true;
                self.run = 0;
            }
            self.run += 1;
            self.depth_sum += dep[best as usize];
            self.depth_n += 1;
            self.last = t;
            out.energy();
        } else if self.tone >= 0 {
            if self.keyed {
                if self.ons.len() < 4096 {
                    self.ons.push(self.run);
                }
                self.keyed = false;
                self.run = 0;
            }
            self.run += 1;
            if t - self.last > END_SEC {
                self.end(self.last, out);
            }
        }
    }

    fn end(&mut self, t_end: f64, out: &mut Sink) {
        if self.tone < 0 {
            return;
        }
        if self.keyed {
            self.ons.push(self.run);
            self.keyed = false;
        }
        let tone = self.tone as usize;
        self.tone = -1;
        self.run = 0;
        if self.ons.len() < 3 {
            self.ons.clear();
            self.offs.clear();
            return;
        }
        let dur = t_end - self.t0 + 0.01;
        let blk = BLOCK as f64 / self.rate;
        let mut on = self.ons.clone();
        on.sort();
        let shortest = on[0] as f64;
        let longest = *on.last().unwrap_or(&1) as f64;
        let mixed = longest >= 1.8 * shortest;
        let thr = (shortest * longest).sqrt();
        let (mut dots, mut dashes) = (0i32, 0i32);
        for &v in &self.ons {
            if mixed && v as f64 >= thr {
                dashes += 1;
            } else {
                dots += 1;
            }
        }
        let rate = self.ons.len() as f64 / dur.max(0.5);
        let dash_len = longest * blk;
        let dot_len = shortest * blk;
        let mut r = Res {
            ok: true,
            hz: TONES[tone],
            name: NAMES[tone].to_owned(),
            depth: if self.depth_n > 0 {
                self.depth_sum / self.depth_n as f64
            } else {
                0.0
            },
            dur,
            ..Res::default()
        };
        let fits;
        if tone == 0 {
            fits = !mixed && (1.4..=2.8).contains(&rate) && dot_len >= 0.15;
            r.keying = format!("{rate:.1} dashes per second ({dot_len:.2} s long)");
        } else if tone == 2 {
            fits = !mixed && (4.5..=7.5).contains(&rate) && dot_len <= 0.14;
            r.keying = format!("{rate:.1} dots per second");
        } else {
            let pairs = dots.min(dashes) as f64 / (dur - 0.3).max(0.5);
            fits = mixed
                && (dots - dashes).abs() <= 1
                && pairs * 60.0 >= 75.0
                && pairs * 60.0 <= 115.0
                && dash_len < 0.6;
            r.keying = format!(
                "{:.0} dot-dash pairs per minute (dot {:.2} s, dash {:.2} s)",
                pairs * 60.0,
                dot_len,
                dash_len
            );
        }
        r.fits = fits;
        self.passages += 1;
        out.good(0.0, 0.0);
        out.row_with(
            if fits { "Marker" } else { "Tone only" },
            r.name.clone(),
            format!(
                "{:.0} Hz, {}, depth {:.0} %, {:.1} s{}",
                r.hz,
                r.keying,
                r.depth * 100.0,
                dur,
                if fits {
                    ""
                } else {
                    "; the keying does not fit the standard"
                }
            ),
            to_db((r.depth * r.depth) as f32),
            vec![
                ("tone_hz".into(), format!("{:.0}", r.hz)),
                ("fits".into(), fits.to_string()),
            ],
        );
        self.res = r;
        self.ons.clear();
        self.offs.clear();
    }
}

impl Decoder for MarkerDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
            return false;
        }
        self.rate = self.dec.out_rate();
        for k in 0..3 {
            self.coef[k] = 2.0 * (2.0 * PI * TONES[k] / self.rate).cos();
        }
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.n = 0;
        self.mean = 0.0;
        self.s1 = [0.0; 3];
        self.s2 = [0.0; 3];
        self.blocks = 0;
        self.skip = (0.3 * self.rate) as usize;
        self.tone = -1;
        self.run = 0;
        self.keyed = false;
        self.ons.clear();
        self.offs.clear();
        self.last = -1e9;
        self.t0 = 0.0;
        self.depth_sum = 0.0;
        self.depth_n = 0;
        self.passages = 0;
        self.res = Res::default();
        self.have = false;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            let e = a.norm();
            if self.skip > 0 {
                self.skip -= 1;
                self.mean = e;
                continue;
            }
            self.mean += 0.0005 * (e - self.mean);
            let v = (e - self.mean) as f64;
            for k in 0..3 {
                let s0 = v + self.coef[k] * self.s1[k] - self.s2[k];
                self.s2[k] = self.s1[k];
                self.s1[k] = s0;
            }
            self.n += 1;
            if self.n == BLOCK {
                self.block(out);
                self.n = 0;
                self.s1 = [0.0; 3];
                self.s2 = [0.0; 3];
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        if !self.res.ok {
            t.headline = if self.passages > 0 {
                format!("{} marker passage(s) so far", self.passages)
            } else {
                "no marker tone".into()
            };
            return;
        }
        let r = &self.res;
        t.headline = format!("{}: {:.0} Hz, {}", r.name, r.hz, r.keying);
        t.fact("marker", r.name.clone());
        t.fact(
            "tone",
            format!(
                "{:.0} Hz, depth {:.0} % of the carrier",
                r.hz,
                r.depth * 100.0
            ),
        );
        t.fact("keying", r.keying.clone());
        t.fact(
            "keying fits the standard",
            if r.fits { "yes" } else { "no" },
        );
        t.fact("last passage", format!("{:.1} s", r.dur));
        t.fact("passages", format!("{}", self.passages));
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::new(MarkerDec::new()),
    ))
}

/// Element pattern (on, off seconds) of the outer, middle and inner marker.
pub fn pattern(which: usize) -> Vec<(f64, f64)> {
    match which {
        0 => vec![(0.30, 0.20)],
        1 => vec![(0.10, 0.10), (0.30, 0.13)],
        _ => vec![(0.08, 0.0867)],
    }
}

/// An AM carrier keyed with a tone (elements repeating from `start` to `stop` seconds); carrier offset `lo` Hz.
pub fn keyed_am(
    elems: &[(f64, f64)],
    tone_hz: f64,
    depth: f64,
    lo: f64,
    start: f64,
    stop: f64,
    fs: f64,
    seconds: f64,
) -> Vec<C32> {
    let cycle: f64 = elems.iter().map(|e| e.0 + e.1).sum();
    let keyed = |t: f64| {
        if t < start || t >= stop || cycle <= 0.0 {
            return false;
        }
        let mut u = (t - start) % cycle;
        for e in elems {
            if u < e.0 {
                return true;
            }
            u -= e.0;
            if u < e.1 {
                return false;
            }
            u -= e.1;
        }
        false
    };
    let (mut ph, mut pt) = (0f64, 0f64);
    (0..(fs * seconds) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            pt = (pt + 2.0 * PI * tone_hz / fs) % (2.0 * PI);
            let env = if keyed(t) {
                1.0 + depth * pt.sin()
            } else {
                1.0
            };
            ph = (ph + 2.0 * PI * lo / fs).rem_euclid(2.0 * PI);
            C32::new((env * ph.cos()) as f32, (env * ph.sin()) as f32)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    // a middle marker passage of 6 s, then 3 s of carrier
    let x = keyed_am(&pattern(1), 1300.0, 0.95, 150.0, 0.5, 6.5, RATE, 9.0);
    Box::new(LoopGen::new(ID, x, 0.05, 4))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn passage(which: usize, lo: f64, noise: f64, block: usize) -> rusty_air_sdr_core::RxOutput {
        let mut x = keyed_am(&pattern(which), TONES[which], 0.95, lo, 0.5, 6.0, RATE, 8.5);
        add_noise(&mut x, noise, 11);
        run(receiver().as_mut(), &x, block)
    }

    #[test]
    fn three_markers() {
        // noise 0.05 per quadrature: carrier 23 dB over the noise of the 12 kHz channel at 48 kHz input
        for w in 0..3 {
            let o = passage(w, 200.0, 0.05, 4096);
            assert_eq!(o.decodes.len(), 1, "marker {w}: {:?}", o.decodes);
            let d = &o.decodes[0];
            assert!(
                d.summary.starts_with(&format!("Marker {}", NAMES[w])),
                "{}",
                d.summary
            );
        }
    }

    #[test]
    fn wrong_keying_is_tone_only() {
        // a 400 Hz tone with fast dots
        let mut x = keyed_am(&pattern(2), 400.0, 0.95, 0.0, 0.5, 6.0, RATE, 8.5);
        add_noise(&mut x, 0.02, 2);
        let o = run(receiver().as_mut(), &x, 4096);
        assert_eq!(o.decodes.len(), 1);
        assert!(
            o.decodes[0].summary.starts_with("Tone only"),
            "{}",
            o.decodes[0].summary
        );
    }

    #[test]
    fn blocks_and_noise() {
        let a = passage(1, 0.0, 0.03, 1);
        let b = passage(1, 0.0, 0.03, 37);
        let c = passage(1, 0.0, 0.03, 4096);
        assert_eq!(a.decodes.len(), 1);
        assert_eq!(a.decodes[0].summary, b.decodes[0].summary);
        assert_eq!(a.decodes[0].summary, c.decodes[0].summary);
        let mut n = vec![C32::default(); (RATE * 5.0) as usize];
        add_noise(&mut n, 0.5, 1);
        assert!(run(receiver().as_mut(), &n, 4096).decodes.is_empty());
        robustness(receiver(), RATE);
    }
}
