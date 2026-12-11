// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Kalman tracking of the bistatic range and range rate (port of
//! `Tracker` of `core/src/radar/passive.cpp`).

use super::Detection;

/// One track.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Track {
    pub id: u32,
    /// Bistatic range difference (m) and its rate (m/s).
    pub r: f64,
    pub rdot: f64,
    pub p00: f64,
    pub p01: f64,
    pub p11: f64,
    pub hits: u32,
    pub misses: u32,
    pub confirmed: bool,
    pub snr_db: f64,
    /// (time s, range m), at most [`MAX_HIST`].
    pub hist: Vec<(f64, f64)>,
}

/// The most history points kept per track.
pub const MAX_HIST: usize = 600;
/// The most tracks kept.
pub const MAX_TRACKS: usize = 200;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackerParams {
    /// m/s^2 process noise (aircraft manoeuvre).
    pub accel_sigma: f64,
    /// m measurement noise.
    pub range_sigma: f64,
    /// m/s.
    pub rate_sigma: f64,
    /// Chi-square 2 dof, 99.9 %.
    pub gate: f64,
    pub confirm_hits: u32,
    pub drop_misses: u32,
}

impl Default for TrackerParams {
    fn default() -> Self {
        TrackerParams {
            accel_sigma: 3.0,
            range_sigma: 700.0,
            rate_sigma: 6.0,
            gate: 13.8,
            confirm_hits: 3,
            drop_misses: 3,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Tracker {
    tp: TrackerParams,
    lambda: f64,
    t: f64,
    next_id: u32,
    tr: Vec<Track>,
}

impl Tracker {
    pub fn new(tp: TrackerParams, lambda: f64) -> Self {
        Tracker {
            tp,
            lambda,
            t: 0.0,
            next_id: 1,
            tr: Vec::new(),
        }
    }

    pub fn tracks(&self) -> &[Track] {
        &self.tr
    }

    pub fn clear(&mut self) {
        self.tr.clear();
        self.t = 0.0;
    }

    /// The innovation and its covariance of a detection for a track.
    fn innov(&self, k: &Track, m: &Detection) -> (f64, f64, f64, f64, f64) {
        let (rr, rv) = (self.tp.range_sigma.powi(2), self.tp.rate_sigma.powi(2));
        let y0 = m.range_m - k.r;
        let y1 = -self.lambda * m.doppler_hz - k.rdot;
        (y0, y1, k.p00 + rr, k.p01, k.p11 + rv)
    }

    /// `dt`: seconds since the previous update. The range rate of a
    /// detection is -lambda * Doppler.
    pub fn update(&mut self, dets: &[Detection], dt: f64) {
        self.t += dt;
        let q = self.tp.accel_sigma.powi(2);
        for k in &mut self.tr {
            k.r += k.rdot * dt;
            let p00 = k.p00 + 2.0 * dt * k.p01 + dt * dt * k.p11 + q * dt.powi(4) / 4.0;
            let p01 = k.p01 + dt * k.p11 + q * dt.powi(3) / 2.0;
            let p11 = k.p11 + q * dt * dt;
            (k.p00, k.p01, k.p11) = (p00, p01, p11);
        }
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (i, k) in self.tr.iter().enumerate() {
            for (j, m) in dets.iter().enumerate() {
                let (y0, y1, s00, s01, s11) = self.innov(k, m);
                let det = s00 * s11 - s01 * s01;
                if det <= 0.0 {
                    continue;
                }
                let d2 = (s11 * y0 * y0 - 2.0 * s01 * y0 * y1 + s00 * y1 * y1) / det;
                if d2 < self.tp.gate {
                    pairs.push((d2, i, j));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (mut t_used, mut m_used) = (vec![false; self.tr.len()], vec![false; dets.len()]);
        for (_, ti, mi) in pairs {
            if t_used[ti] || m_used[mi] {
                continue;
            }
            t_used[ti] = true;
            m_used[mi] = true;
            let m = &dets[mi];
            let (y0, y1, s00, s01, s11) = self.innov(&self.tr[ti], m);
            let det = s00 * s11 - s01 * s01;
            let (i00, i01, i11) = (s11 / det, -s01 / det, s00 / det);
            let (t, confirm) = (self.t, self.tp.confirm_hits);
            let k = &mut self.tr[ti];
            let k00 = k.p00 * i00 + k.p01 * i01;
            let k01 = k.p00 * i01 + k.p01 * i11;
            let k10 = k.p01 * i00 + k.p11 * i01;
            let k11 = k.p01 * i01 + k.p11 * i11;
            k.r += k00 * y0 + k01 * y1;
            k.rdot += k10 * y0 + k11 * y1;
            let p00 = (1.0 - k00) * k.p00 - k01 * k.p01;
            let p01 = (1.0 - k00) * k.p01 - k01 * k.p11;
            let p10 = -k10 * k.p00 + (1.0 - k11) * k.p01;
            let p11 = -k10 * k.p01 + (1.0 - k11) * k.p11;
            (k.p00, k.p01, k.p11) = (p00, 0.5 * (p01 + p10), p11);
            k.hits += 1;
            k.misses = 0;
            k.snr_db = m.snr_db;
            if k.hits >= confirm {
                k.confirmed = true;
            }
            if k.hist.len() >= MAX_HIST {
                k.hist.remove(0);
            }
            k.hist.push((t, k.r));
        }
        for (k, used) in self.tr.iter_mut().zip(&t_used) {
            if !used {
                k.misses += 1;
            }
        }
        let drop = self.tp.drop_misses;
        self.tr
            .retain(|k| k.misses <= if k.confirmed { drop } else { 0 });
        let (rr, rv) = (self.tp.range_sigma.powi(2), self.tp.rate_sigma.powi(2));
        for (m, _) in dets.iter().zip(&m_used).filter(|x| !*x.1) {
            if self.tr.len() >= MAX_TRACKS {
                break;
            }
            self.tr.push(Track {
                id: self.next_id,
                r: m.range_m,
                rdot: -self.lambda * m.doppler_hz,
                p00: rr,
                p11: rv,
                hits: 1,
                snr_db: m.snr_db,
                hist: vec![(self.t, m.range_m)],
                ..Track::default()
            });
            self.next_id += 1;
        }
    }
}
