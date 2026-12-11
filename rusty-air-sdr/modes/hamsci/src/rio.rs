// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Riometer: cosmic radio noise measured with interference rejected (the median over the bins of a 1024-point
//! spectrum rejects narrow carriers, the lowest quarter over the blocks of a second rejects bursts), one value per
//! minute, compared with a quiet-day curve per sidereal 5 minutes so that ionospheric absorption shows in dB.
//! Port of the riometer part of core/src/hamsci/hamsci_sci.cpp.

use crate::util::{Cd, Rng, fft};
use rusty_air_sdr_core::Complex32;

const K_N: usize = 1024;

#[derive(Clone, Debug, Default)]
pub struct RioState {
    pub time_sec: f64,
    pub lst_hours: f64,
    pub power_db: f32,
    pub qdc_db: f32,
    pub absorption_db: f32,
    pub have_qdc: bool,
    /// Sidereal bins with a value, of 288.
    pub qdc_fill: usize,
    pub interfered_frac: f64,
    pub event: bool,
    pub abs_history: Vec<f32>,
    pub power_history: Vec<f32>,
}

pub struct Riometer {
    rate: f64,
    pub lon_deg: f64,
    pub start_unix: f64,
    pub thr_db: f64,
    sample_n: u64,
    secs: Vec<f64>,
    minute_end: f64,
    qdc: Vec<f32>,
    rejects: usize,
    sec_count: u64,
    pend: Vec<Cd>,
    floor_secs: Vec<f32>,
    st: RioState,
    w: Vec<f64>,
    a: Vec<Cd>,
}

/// Local sidereal time, hours.
pub fn sidereal_hours(unix: f64, lon_deg: f64) -> f64 {
    let jd = unix / 86400.0 + 2_440_587.5;
    let d = jd - 2_451_545.0;
    let gmst = 18.697_374_558 + 24.065_709_824_419_08 * d;
    (gmst + lon_deg / 15.0).rem_euclid(24.0)
}

impl Riometer {
    pub fn new() -> Self {
        Riometer {
            rate: 0.0,
            lon_deg: 20.0,
            start_unix: 0.0,
            thr_db: 0.3,
            sample_n: 0,
            secs: Vec::new(),
            minute_end: 60.0,
            qdc: vec![0.0; 288],
            rejects: 0,
            sec_count: 0,
            pend: Vec::new(),
            floor_secs: Vec::new(),
            st: RioState {
                power_db: -200.0,
                qdc_db: -200.0,
                ..RioState::default()
            },
            w: crate::util::hann(K_N),
            a: vec![Cd::new(0.0, 0.0); K_N],
        }
    }

    pub fn configure(&mut self, rate: f64) {
        self.rate = rate;
        self.reset();
    }

    /// Keeps the quiet-day curve.
    pub fn reset(&mut self) {
        let fill = self.qdc.iter().filter(|&&v| v > 0.0).count();
        self.st = RioState {
            power_db: -200.0,
            qdc_db: -200.0,
            qdc_fill: fill,
            have_qdc: fill >= 36,
            ..RioState::default()
        };
        self.sample_n = 0;
        self.sec_count = 0;
        self.pend.clear();
        self.secs.clear();
        self.minute_end = 60.0;
        self.floor_secs.clear();
        self.rejects = 0;
    }

    pub fn state(&self) -> &RioState {
        &self.st
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if self.rate <= 0.0 {
            return;
        }
        let per_block = K_N.max((self.rate * 0.02).round() as usize);
        for &v in x {
            self.pend.push(Cd::new(f64::from(v.re), f64::from(v.im)));
            if self.pend.len() < per_block {
                continue;
            }
            let mut p = vec![0f64; K_N];
            let mut cnt = 0;
            let mut s = 0;
            while s + K_N <= self.pend.len() {
                for k in 0..K_N {
                    self.a[k] = self.pend[s + k] * self.w[k];
                }
                fft(&mut self.a);
                for k in 0..K_N {
                    p[k] += self.a[k].norm_sqr();
                }
                s += K_N;
                cnt += 1;
            }
            let med = crate::util::median(&p) / 0.693 / (cnt.max(1) as f64 * K_N as f64 * 0.375);
            self.pend.clear();
            self.sample_n += per_block as u64;
            let sec = (self.sample_n as f64 / self.rate) as u64;
            if sec > self.sec_count && !self.floor_secs.is_empty() {
                let mut f = std::mem::take(&mut self.floor_secs);
                f.sort_by(|a, b| a.total_cmp(b));
                let low = f64::from(f[f.len() / 4]);
                self.secs.push(low);
                if f64::from(f[f.len() / 2]) > 1.35 * low {
                    self.rejects += 1;
                }
                self.sec_count = sec;
            }
            self.floor_secs.push(med as f32);
        }
        while self.secs.len() >= 60 {
            let mut m: Vec<f64> = self.secs.drain(..60).collect();
            m.sort_by(|a, b| a.total_cmp(b));
            let bad = self.rejects > 20;
            self.rejects = 0;
            let t = self.start_unix + self.minute_end;
            self.push_minute(m[20], t, bad);
            self.minute_end += 60.0;
        }
    }

    /// One minute of the quiet-sky power estimate (linear).
    pub fn push_minute(&mut self, power: f64, unix: f64, interfered: bool) {
        let st = &mut self.st;
        st.time_sec = unix - self.start_unix;
        let lst = sidereal_hours(unix, self.lon_deg);
        st.lst_hours = lst;
        let bin = ((lst / 24.0 * 288.0) as usize).min(287);
        st.interfered_frac = st.interfered_frac * 0.98 + if interfered { 0.02 } else { 0.0 };
        let p = power as f32;
        st.power_db = (10.0 * power.max(1e-30).log10()) as f32;
        let q = &mut self.qdc[bin];
        if !interfered && p.is_finite() && p > 0.0 {
            if *q <= 0.0 {
                *q = p;
            } else if p > *q && p < *q * 1.15 {
                *q = 0.8 * *q + 0.2 * p;
            } else if p <= *q {
                *q = *q * 0.999 + p * 0.001;
            }
        }
        let q = *q;
        st.qdc_fill = self.qdc.iter().filter(|&&v| v > 0.0).count();
        st.have_qdc = st.qdc_fill >= 36 && q > 0.0;
        st.qdc_db = if q > 0.0 { 10.0 * q.log10() } else { -200.0 };
        if st.have_qdc {
            st.absorption_db = (10.0 * (f64::from(q) / power.max(1e-30)).log10()).max(-2.0) as f32;
            st.event = f64::from(st.absorption_db) >= self.thr_db;
        } else {
            st.absorption_db = 0.0;
            st.event = false;
        }
        st.abs_history.push(st.absorption_db);
        st.power_history.push(st.power_db);
        if st.abs_history.len() > 1440 {
            st.abs_history.remove(0);
            st.power_history.remove(0);
        }
    }

    pub fn export_qdc(&self) -> String {
        let mut s = String::from("qdc1");
        for v in &self.qdc {
            s.push_str(&format!(" {v:.6e}"));
        }
        s
    }

    pub fn import_qdc(&mut self, s: &str) -> bool {
        let mut it = s.split_whitespace();
        if it.next() != Some("qdc1") {
            return false;
        }
        let v: Vec<f32> = it.filter_map(|t| t.parse().ok()).collect();
        if v.len() != 288 || v.iter().any(|x| !(x.is_finite() && *x >= 0.0)) {
            return false;
        }
        self.qdc = v;
        self.st.qdc_fill = self.qdc.iter().filter(|&&v| v > 0.0).count();
        self.st.have_qdc = self.st.qdc_fill >= 36;
        true
    }
}

impl Default for Riometer {
    fn default() -> Self {
        Self::new()
    }
}

/// The C++ generator's riometer signal: complex noise of amplitude 0.1, 0.5 dB down in every second five minutes,
/// and 3 % of the 20 ms blocks a burst 9.5 dB up.
pub struct RioSignal {
    rate: f64,
    n: u64,
    rng: Rng,
    burst: bool,
}

impl RioSignal {
    pub fn new(rate: f64, seed: u32) -> Self {
        RioSignal {
            rate,
            n: 0,
            rng: Rng::new(seed),
            burst: false,
        }
    }
    pub fn fill(&mut self, out: &mut [Complex32]) {
        let blk = ((self.rate * 0.02) as u64).max(1);
        for o in out.iter_mut() {
            if self.n.is_multiple_of(blk) {
                self.burst = self.rng.uni() < 0.03;
            }
            let t = self.n as f64 / self.rate;
            let mut a = 0.1;
            if t.rem_euclid(600.0) > 300.0 {
                a *= 10f64.powf(-0.5 / 20.0);
            }
            if self.burst {
                a *= 3.0;
            }
            *o = Complex32::new((a * self.rng.gauss()) as f32, (a * self.rng.gauss()) as f32);
            self.n += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quiet_day_curve_and_event() {
        let mut r = Riometer::new();
        let mut g = Rng::new(5);
        let t0 = 1.7e9;
        r.start_unix = t0;
        // three sidereal days of quiet sky (a sidereal day is 1436 min), then 1 dB of absorption for 30 minutes
        let mut events = 0;
        for m in 0..(3 * 1436 + 60) {
            let t = t0 + 60.0 * (m + 1) as f64;
            let lst = sidereal_hours(t, 20.0);
            let mut p = 1.0 + 0.3 * (2.0 * crate::util::PI * (lst - 17.7) / 24.0).cos();
            p *= 1.0 + 0.004 * g.gauss();
            let ev = (3 * 1436 + 20..3 * 1436 + 50).contains(&m);
            if ev {
                p *= 10f64.powf(-0.1);
            }
            r.push_minute(p, t, false);
            if ev && m > 3 * 1436 + 22 {
                assert!(
                    r.state().event && (r.state().absorption_db - 1.0).abs() < 0.2,
                    "{:?}",
                    r.state().absorption_db
                );
                events += 1;
            } else if m > 1436 + 10 && !ev {
                assert!(
                    r.state().absorption_db.abs() < 0.2,
                    "minute {m}: {}",
                    r.state().absorption_db
                );
            }
        }
        assert!(events > 20);
        assert_eq!(r.state().qdc_fill, 288);
        let s = r.export_qdc();
        let mut r2 = Riometer::new();
        assert!(r2.import_qdc(&s) && r2.state().have_qdc);
        assert!(!r2.import_qdc("qdc1 1 2"));
    }

    #[test]
    fn power_from_samples_rejects_bursts() {
        let rate = 48_000.0;
        let mut r = Riometer::new();
        r.configure(rate);
        let mut g = RioSignal::new(rate, 1);
        let mut buf = vec![Complex32::default(); 4800];
        for _ in 0..(10 * 130) {
            g.fill(&mut buf);
            r.feed(&buf);
        }
        let h = &r.state().power_history;
        assert_eq!(h.len(), 2);
        // noise power per sample 2 x 0.01 = -17 dB; the bursts (3 % of the blocks) do not lift it
        for &p in h {
            assert!((p + 17.0).abs() < 0.5, "{h:?}");
        }
    }
}
