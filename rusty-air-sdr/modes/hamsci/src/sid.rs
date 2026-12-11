// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! SuperSID: the levels of the VLF navy transmitters, one value per 5 s, and a mark when a station jumps within ten
//! minutes (the signature of a solar flare in the lower ionosphere). Port of the SuperSID part of
//! core/src/hamsci/hamsci_sci.cpp. The station list is the C++ one, from public SuperSID lists: check before relying
//! on one.

use crate::util::{Cd, PI, Rng, fft, next_pow2};

pub struct Station {
    pub call: &'static str,
    pub khz: f64,
    pub site: &'static str,
    pub lat: f64,
    pub lon: f64,
}

pub const STATIONS: [Station; 11] = [
    Station {
        call: "NAA",
        khz: 24.0,
        site: "Cutler, Maine, USA",
        lat: 44.65,
        lon: -67.28,
    },
    Station {
        call: "NLK",
        khz: 24.8,
        site: "Jim Creek, Washington, USA",
        lat: 48.20,
        lon: -121.92,
    },
    Station {
        call: "NPM",
        khz: 21.4,
        site: "Lualualei, Hawaii, USA",
        lat: 21.42,
        lon: -158.15,
    },
    Station {
        call: "NWC",
        khz: 19.8,
        site: "Exmouth, Australia",
        lat: -21.82,
        lon: 114.17,
    },
    Station {
        call: "DHO38",
        khz: 23.4,
        site: "Rhauderfehn, Germany",
        lat: 53.08,
        lon: 7.62,
    },
    Station {
        call: "GQD",
        khz: 22.1,
        site: "Anthorn, United Kingdom",
        lat: 54.91,
        lon: -3.28,
    },
    Station {
        call: "GBZ",
        khz: 19.58,
        site: "Anthorn, United Kingdom",
        lat: 54.91,
        lon: -3.28,
    },
    Station {
        call: "HWU",
        khz: 20.9,
        site: "Rosnay, France",
        lat: 46.71,
        lon: 1.24,
    },
    Station {
        call: "ICV",
        khz: 20.27,
        site: "Tavolara, Italy",
        lat: 40.92,
        lon: 9.73,
    },
    Station {
        call: "JXN",
        khz: 16.4,
        site: "Novik, Norway",
        lat: 66.97,
        lon: 13.87,
    },
    Station {
        call: "TBB",
        khz: 26.7,
        site: "Bafa, Turkey",
        lat: 37.41,
        lon: 27.32,
    },
];

#[derive(Clone, Debug)]
pub struct StationState {
    pub in_span: bool,
    /// dB over the local noise, last average.
    pub level_db: f32,
    /// dBFS in the carrier bins.
    pub abs_db: f32,
    /// Median of the last 60 min.
    pub baseline_db: f32,
    pub rise_db: f32,
    pub present: bool,
    pub event: bool,
    pub event_peak_db: f64,
    /// One value per minute, newest last, 24 h at most.
    pub history: Vec<f32>,
}

impl Default for StationState {
    fn default() -> Self {
        StationState {
            in_span: false,
            level_db: -200.0,
            abs_db: -200.0,
            baseline_db: -200.0,
            rise_db: 0.0,
            present: false,
            event: false,
            event_peak_db: 0.0,
            history: Vec::new(),
        }
    }
}

/// A sudden change found (a possible SID).
#[derive(Clone, Debug)]
pub struct SidEvent {
    pub time_sec: f64,
    pub station: usize,
    pub rise_db: f64,
}

pub struct SidMonitor {
    rate: f64,
    dial: f64,
    pub rise_db: f64,
    avg_sec: f64,
    nfft: usize,
    win: Vec<Cd>,
    w: Vec<f64>,
    acc: Vec<f64>,
    acc_n: usize,
    next_avg: f64,
    since_min: f64,
    recent: Vec<Vec<f32>>,
    minute_acc: Vec<Vec<f32>>,
    pub time_sec: f64,
    pub stations: Vec<StationState>,
    pub events_total: usize,
    events: Vec<SidEvent>,
    bins: Vec<(i64, i64, i64, i64)>,
    a: Vec<Cd>,
}

impl SidMonitor {
    pub fn new() -> Self {
        let mut m = SidMonitor {
            rate: 0.0,
            dial: 0.0,
            rise_db: 1.5,
            avg_sec: 5.0,
            nfft: 0,
            win: Vec::new(),
            w: Vec::new(),
            acc: Vec::new(),
            acc_n: 0,
            next_avg: 5.0,
            since_min: 0.0,
            recent: Vec::new(),
            minute_acc: Vec::new(),
            time_sec: 0.0,
            stations: Vec::new(),
            events_total: 0,
            events: Vec::new(),
            bins: Vec::new(),
            a: Vec::new(),
        };
        m.reset();
        m
    }

    pub fn reset(&mut self) {
        let n = STATIONS.len();
        self.stations = vec![StationState::default(); n];
        self.recent = vec![Vec::new(); n];
        self.minute_acc = vec![Vec::new(); n];
        self.time_sec = 0.0;
        self.events_total = 0;
        self.events.clear();
        self.since_min = 0.0;
        if self.rate > 0.0 {
            self.configure(self.rate, self.dial);
        }
    }

    /// Complex input at `rate` around the dial frequency `dial_hz`.
    pub fn configure(&mut self, rate: f64, dial_hz: f64) {
        self.rate = rate;
        self.dial = dial_hz;
        self.nfft = if rate > 0.0 && rate <= 300_000.0 {
            next_pow2((rate / 3.0) as usize)
        } else {
            0
        };
        self.w = crate::util::hann(self.nfft);
        self.win.clear();
        self.acc = vec![0.0; self.nfft.max(1)];
        self.acc_n = 0;
        self.next_avg = self.time_sec + self.avg_sec;
        let bin_hz = if self.nfft > 0 {
            rate / self.nfft as f64
        } else {
            1.0
        };
        self.bins = vec![(0, 0, 0, 0); STATIONS.len()];
        for (i, s) in STATIONS.iter().enumerate() {
            let off = s.khz * 1000.0 - dial_hz;
            let inside = self.nfft > 0 && off.abs() < rate / 2.0 * 0.85;
            self.stations[i].in_span = inside;
            if !inside {
                continue;
            }
            let c = (off / bin_hz).round() as i64;
            let h = 1i64.max((60.0 / bin_hz).round() as i64);
            self.bins[i] = (
                c - h,
                c + h,
                c + (150.0 / bin_hz).round() as i64,
                c + (400.0 / bin_hz).round() as i64,
            );
        }
    }

    pub fn take_events(&mut self) -> Vec<SidEvent> {
        std::mem::take(&mut self.events)
    }

    pub fn feed(&mut self, x: &[rusty_air_sdr_core::Complex32]) {
        if self.nfft == 0 {
            return;
        }
        for &v in x {
            self.win.push(Cd::new(f64::from(v.re), f64::from(v.im)));
            if self.win.len() == self.nfft {
                self.a.clear();
                self.a
                    .extend(self.win.iter().zip(&self.w).map(|(z, w)| z * w));
                fft(&mut self.a);
                for (acc, z) in self.acc.iter_mut().zip(&self.a) {
                    *acc += z.norm_sqr();
                }
                self.acc_n += 1;
                self.win.clear();
                self.time_sec += self.nfft as f64 / self.rate;
                if self.time_sec >= self.next_avg {
                    self.finish_average();
                    self.next_avg += self.avg_sec;
                }
            }
        }
    }

    fn finish_average(&mut self) {
        if self.acc_n == 0 {
            return;
        }
        let nf = self.nfft as i64;
        let norm = 1.0 / (self.acc_n as f64 * (nf * nf) as f64 * 0.375);
        let bin = |k: i64| self.acc[k.rem_euclid(nf) as usize];
        let mut lv = vec![-200f32; STATIONS.len()];
        let mut absv = vec![-200f32; STATIONS.len()];
        for i in 0..STATIONS.len() {
            if !self.stations[i].in_span {
                continue;
            }
            let (lo, hi, nlo, nhi) = self.bins[i];
            let sig: f64 = (lo..=hi).map(bin).sum();
            let ns = (hi - lo + 1) as f64;
            let c = (lo + hi) / 2;
            let a: Vec<f64> = (c - (nhi - c)..=c - (nlo - c)).map(bin).collect();
            let b: Vec<f64> = (nlo..=nhi).map(bin).collect();
            let mean = |v: &[f64]| {
                if v.is_empty() {
                    1e30
                } else {
                    v.iter().sum::<f64>() / v.len() as f64
                }
            };
            let nz = mean(&a).min(mean(&b));
            if !(nz > 0.0 && nz < 1e29) {
                continue;
            }
            lv[i] = (10.0 * (sig / ns / nz).max(1e-12).log10()) as f32;
            absv[i] = (10.0 * (sig * norm).max(1e-30).log10()) as f32;
        }
        for (s, a) in self.stations.iter_mut().zip(absv) {
            s.abs_db = a;
        }
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.acc_n = 0;
        let dt = self.avg_sec;
        self.push_levels(&lv, dt);
    }

    /// Feeds one level per station directly (dB over the noise, -200 = none), dt seconds long. Used by the
    /// receiver and the tests.
    pub fn push_levels(&mut self, lv: &[f32], dt: f64) {
        if self.nfft == 0 {
            self.time_sec += dt;
        }
        self.since_min += dt;
        for i in 0..lv.len().min(self.stations.len()) {
            if lv[i] <= -199.0 || !lv[i].is_finite() {
                self.stations[i].present = false;
                continue;
            }
            let s = &mut self.stations[i];
            s.in_span = true;
            s.level_db = lv[i];
            s.present = lv[i] >= 6.0;
            let r = &mut self.recent[i];
            r.push(lv[i]);
            let max = (3600.0 / dt.max(0.5)) as usize + 1;
            if r.len() > max {
                r.remove(0);
            }
            self.minute_acc[i].push(lv[i]);
            self.evaluate(i, dt);
        }
        if self.since_min >= 60.0 {
            self.since_min = 0.0;
            for i in 0..self.stations.len() {
                let m = std::mem::take(&mut self.minute_acc[i]);
                if m.is_empty() {
                    continue;
                }
                let h = &mut self.stations[i].history;
                h.push(m.iter().sum::<f32>() / m.len() as f32);
                if h.len() > 1440 {
                    h.remove(0);
                }
            }
        }
    }

    fn evaluate(&mut self, i: usize, dt: f64) {
        let r = &self.recent[i];
        let per2 = ((120.0 / dt) as usize).max(1);
        let back10 = (600.0 / dt) as usize;
        if r.len() < (15.0 * 60.0 / dt) as usize || r.len() < back10 + per2 {
            return;
        }
        let mean = |a: usize, b: usize| {
            r[a..b].iter().map(|&v| f64::from(v)).sum::<f64>() / (b - a) as f64
        };
        let n = r.len();
        let now = mean(n - per2, n);
        let before = mean(n - back10 - per2, n - back10);
        let base = crate::util::median_f32(r);
        let s = &mut self.stations[i];
        s.baseline_db = base;
        s.rise_db = (now - f64::from(base)) as f32;
        if base < 6.0 {
            s.event = false;
            return;
        }
        let fast = now - before;
        if !s.event && fast.abs() >= self.rise_db && s.present {
            s.event = true;
            s.event_peak_db = fast;
            self.events_total += 1;
            self.events.push(SidEvent {
                time_sec: self.time_sec,
                station: i,
                rise_db: fast,
            });
        } else if s.event {
            if (now - f64::from(base)).abs() < 0.5 * self.rise_db {
                s.event = false;
            } else if fast.abs() > s.event_peak_db.abs() {
                s.event_peak_db = fast;
            }
        }
    }
}

impl Default for SidMonitor {
    fn default() -> Self {
        Self::new()
    }
}

/// The C++ test signal: stations around a dial at 22 kHz (NAA +2 kHz, NLK +2.8 kHz, NPM -0.6 kHz, DHO38 +1.4 kHz),
/// complex noise of power 1, carriers given as amplitude x 0.05. Streams forever; `flare_at` steps NAA up 3 dB.
pub struct SidSignal {
    rate: f64,
    n: u64,
    rng: Rng,
    pub flare_at: Option<f64>,
}

impl SidSignal {
    pub fn new(rate: f64, seed: u32) -> Self {
        SidSignal {
            rate,
            n: 0,
            rng: Rng::new(seed),
            flare_at: None,
        }
    }
    pub fn fill(&mut self, out: &mut [rusty_air_sdr_core::Complex32], dial_hz: f64) {
        const CS: [(f64, f64); 4] = [
            (24_000.0, 10.0),
            (24_800.0, 6.3),
            (21_400.0, 4.0),
            (23_400.0, 3.2),
        ];
        for o in out.iter_mut() {
            let t = self.n as f64 / self.rate;
            let mut v = Cd::new(
                self.rng.gauss() / 2f64.sqrt(),
                self.rng.gauss() / 2f64.sqrt(),
            );
            for (c, &(f, amp)) in CS.iter().enumerate() {
                let mut a = amp * 0.05;
                if c == 0 && self.flare_at.is_some_and(|f| t >= f) {
                    a *= 1.41;
                }
                let ph = 2.0 * PI * ((f - dial_hz) * t).fract();
                v += Cd::new(a * ph.cos(), a * ph.sin());
            }
            *o = rusty_air_sdr_core::Complex32::new(v.re as f32, v.im as f32);
            self.n += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stations_heard() {
        let mut m = SidMonitor::new();
        m.configure(48_000.0, 22_000.0);
        let mut g = SidSignal::new(48_000.0, 1);
        let mut buf = vec![rusty_air_sdr_core::Complex32::default(); 4800];
        for _ in 0..120 {
            g.fill(&mut buf, 22_000.0);
            m.feed(&buf);
        }
        // NAA 24.0 / NLK 24.8 / NPM 21.4 / DHO38 23.4 present; the others in span but absent
        for (i, want) in [
            (0, true),
            (1, true),
            (2, true),
            (4, true),
            (5, false),
            (7, false),
        ] {
            assert_eq!(
                m.stations[i].present, want,
                "{} level {}",
                STATIONS[i].call, m.stations[i].level_db
            );
        }
        assert!(m.stations[0].level_db > m.stations[1].level_db);
    }

    #[test]
    fn flare_detected_once() {
        let mut m = SidMonitor::new();
        let mut r = Rng::new(3);
        let mut flares = 0;
        for k in 0..(60 * 12) {
            // 60 min of 5 s levels: NAA steps up 3 dB at 40 min
            let t = k as f64 * 5.0;
            let naa = 20.0 + if t >= 2400.0 { 3.0 } else { 0.0 } + 0.1 * r.gauss();
            let mut lv = vec![-200f32; 11];
            lv[0] = naa as f32;
            lv[1] = (15.0 + 0.1 * r.gauss()) as f32;
            m.push_levels(&lv, 5.0);
            for e in m.take_events() {
                assert_eq!(e.station, 0);
                assert!((e.time_sec - 2400.0).abs() < 300.0, "{e:?}");
                flares += 1;
            }
        }
        assert_eq!(flares, 1);
        assert!(m.stations[0].history.len() >= 59);
    }
}
