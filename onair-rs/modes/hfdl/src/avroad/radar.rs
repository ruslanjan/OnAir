// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pulse radar detection (marine and weather). One antenna sees the beam go past once per rotation: the crossings give the
//! rotation period and, with their width, the beamwidth. The pulses give the repetition frequency (single or dual) and the
//! width. The true bearing of the radar cannot be measured with one antenna (it needs direction finding with two coherent
//! channels). Weather radar: the peak of each sweep is kept, and a sweep whose peak steps up starts a new volume.

use super::{Dec, Facts, Sink};
use crate::util::{Noise, db};
use onair_core::{Complex32, TableOut};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

const ON: f32 = 20.0; // above the noise, in power
const OFF: f32 = 5.0;

/// One sweep of a weather radar.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sweep {
    pub time_sec: f64,
    pub peak_db: f32,
    pub new_volume: bool,
}

/// The peak level of each sweep, for the sweep-peak chart.
#[derive(Default, Clone)]
pub struct SweepSeries {
    s: VecDeque<Sweep>,
    have: bool,
    last: f32,
}

impl SweepSeries {
    pub const KEEP: usize = 200;
    pub const NEW_VOLUME_DB: f32 = 2.5;
    /// Adds one sweep; true when it starts a new volume.
    pub fn push(&mut self, t: f64, peak: f32) -> bool {
        let nv = self.have && peak - self.last > Self::NEW_VOLUME_DB;
        self.have = true;
        self.last = peak;
        self.s.push_back(Sweep {
            time_sec: t,
            peak_db: peak,
            new_volume: nv,
        });
        if self.s.len() > Self::KEEP {
            self.s.pop_front();
        }
        nv
    }
    pub fn clear(&mut self) {
        *self = SweepSeries::default();
    }
    pub fn sweeps(&self) -> &VecDeque<Sweep> {
        &self.s
    }
}

#[derive(Clone, Copy)]
struct Cross {
    t: f64,
    peak_db: f32,
    width_sec: f32,
}

fn median(mut v: Vec<f32>) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let k = v.len() / 2;
    v.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    v[k]
}

pub struct Radar {
    weather: bool,
    fs: f64,
    bucket: i64,
    n: i64,
    noise: f32,
    in_pulse: bool,
    p_start: i64,
    p_peak: f32,
    last_start: i64,
    bucket_at: i64,
    bucket_peak: f32,
    buckets: VecDeque<(f64, f32)>,
    in_cross: bool,
    ct: f64,
    cw: f64,
    cp: f32,
    c_from: f64,
    ct2: f64,
    gap: i32,
    crossings: VecDeque<Cross>,
    pris: VecDeque<f32>,
    widths: VecDeque<f32>,
    prf_text: String,
    prf_now: f32,
    width_now: f32,
    beam_deg: f32,
    last_rotation: f32,
    last_row: f64,
    volumes: i32,
    vol_sweeps: i32,
    sweep_n: i32,
    last_volume_sec: f32,
    volume_start: f64,
    series: SweepSeries,
    pulses: u64,
}

impl Radar {
    pub fn new(weather: bool, fs: f64) -> Radar {
        Radar {
            weather,
            fs,
            bucket: ((fs * 0.002) as i64).max(1),
            n: 0,
            noise: 0.0,
            in_pulse: false,
            p_start: 0,
            p_peak: 0.0,
            last_start: -1,
            bucket_at: 0,
            bucket_peak: 0.0,
            buckets: VecDeque::new(),
            in_cross: false,
            ct: 0.0,
            cw: 0.0,
            cp: 0.0,
            c_from: 0.0,
            ct2: 0.0,
            gap: 0,
            crossings: VecDeque::new(),
            pris: VecDeque::new(),
            widths: VecDeque::new(),
            prf_text: String::new(),
            prf_now: 0.0,
            width_now: 0.0,
            beam_deg: 0.0,
            last_rotation: 0.0,
            last_row: -1e9,
            volumes: 0,
            vol_sweeps: 0,
            sweep_n: 0,
            last_volume_sec: 0.0,
            volume_start: 0.0,
            series: SweepSeries::default(),
            pulses: 0,
        }
    }
    /// The sweep series (weather).
    pub fn sweeps(&self) -> &VecDeque<Sweep> {
        self.series.sweeps()
    }

    fn pulse(&mut self, start: i64, len: i64, peak: f32, s: &mut Sink) {
        self.pulses += 1;
        if self.last_start >= 0 {
            let pri = (start - self.last_start) as f64 / self.fs;
            if pri > 50e-6 && pri < 20e-3 {
                self.pris.push_back(pri as f32);
                if self.pris.len() > 400 {
                    self.pris.pop_front();
                }
            }
        }
        self.last_start = start;
        self.widths.push_back((len as f64 / self.fs * 1e6) as f32);
        if self.widths.len() > 200 {
            self.widths.pop_front();
        }
        self.bucket_peak = self.bucket_peak.max(peak);
        s.energy();
    }
    fn close_bucket(&mut self, s: &mut Sink) {
        let lv = db((self.bucket_peak / self.noise.max(1e-12)) as f64);
        let t = self.bucket_at as f64 / self.fs;
        self.bucket_at = self.n;
        self.bucket_peak = 0.0;
        self.buckets.push_back((t, lv));
        if self.buckets.len() > 8000 {
            self.buckets.pop_front(); // 16 s
        }
        let from = self.buckets.len().saturating_sub(3500);
        let mx = self
            .buckets
            .range(from..)
            .map(|b| b.1)
            .fold(0.0f32, f32::max);
        if mx < 13.0 {
            if self.in_cross {
                self.close_cross(s);
            }
            return;
        }
        let thr = mx - 6.0;
        if lv >= thr {
            if !self.in_cross {
                self.in_cross = true;
                self.ct = 0.0;
                self.cw = 0.0;
                self.cp = 0.0;
                self.c_from = t;
                self.ct2 = t;
                self.gap = 0;
            }
            let w = 10f64.powf(lv as f64 / 10.0);
            self.ct += w * t;
            self.cw += w;
            self.cp = self.cp.max(lv);
            self.ct2 = t;
            self.gap = 0;
        } else if self.in_cross {
            self.gap += 1;
            if self.gap > 6 {
                self.close_cross(s);
            }
        }
    }
    fn close_cross(&mut self, s: &mut Sink) {
        self.in_cross = false;
        if self.cw <= 0.0 {
            return;
        }
        self.crossings.push_back(Cross {
            t: self.ct / self.cw,
            peak_db: self.cp,
            width_sec: (self.ct2 - self.c_from + 0.002) as f32,
        });
        if self.crossings.len() > 80 {
            self.crossings.pop_front();
        }
        self.update(s);
    }
    fn update(&mut self, s: &mut Sink) {
        let mut bins: BTreeMap<i64, i32> = BTreeMap::new();
        for &p in &self.pris {
            *bins.entry((p as f64 * 2e5).round() as i64).or_insert(0) += 1; // 5 us bins
        }
        let mut v: Vec<(i64, i32)> = bins.into_iter().collect();
        v.sort_by_key(|a| std::cmp::Reverse(a.1));
        self.prf_text.clear();
        if let Some(&(b0, c0)) = v.first() {
            self.prf_now = (1.0 / (b0.max(1) as f64 / 2e5)) as f32;
            self.prf_text = format!("{:.0} Hz", self.prf_now);
            if v.len() > 1 && v[1].1 * 3 > c0 && (b0 - v[1].0).abs() > 3 {
                let f2 = (1.0 / (v[1].0.max(1) as f64 / 2e5)) as f32;
                let (lo, hi) = (self.prf_now.min(f2), self.prf_now.max(f2));
                self.prf_text = format!("dual {hi:.0} / {lo:.0} Hz, ratio {:.2}", hi / lo);
            }
        }
        self.width_now = median(self.widths.iter().copied().collect());
        if self.crossings.len() < 3 {
            return;
        }
        let d: Vec<f32> = self
            .crossings
            .iter()
            .zip(self.crossings.iter().skip(1))
            .map(|(a, b)| (b.t - a.t) as f32)
            .collect();
        let m = median(d.clone());
        if !(0.5..=60.0).contains(&m) {
            return;
        }
        let good = d.iter().filter(|&&q| (q - m).abs() < 0.2 * m).count();
        if good * 2 < d.len() {
            return;
        }
        let prev = self.last_rotation;
        self.last_rotation = m;
        let c = *self.crossings.back().expect("three crossings");
        self.beam_deg = c.width_sec * 360.0 / m;
        s.good(c.peak_db, 0.0);
        if self.weather {
            self.sweep_n += 1;
            let nv = self.series.push(c.t, c.peak_db);
            if nv {
                self.volumes += 1;
                self.last_volume_sec = (c.t - self.volume_start) as f32;
                self.volume_start = c.t;
                self.vol_sweeps = 0;
                self.sweep_n = 1;
            }
            self.vol_sweeps += 1;
            s.row(
                "Sweep",
                &self.sweep_n.to_string(),
                &format!(
                    "period {m:.2} s, {}, pulse {:.2} us, peak {:.1} dB{}",
                    self.prf_text,
                    self.width_now,
                    c.peak_db,
                    if nv { ", new volume" } else { "" }
                ),
                c.peak_db,
                None,
            );
        } else if prev <= 0.0 || (prev - m).abs() > 0.05 * m || c.t - self.last_row > 30.0 {
            self.last_row = c.t;
            s.row(
                "Radar",
                &format!("{:.0} Hz", self.prf_now),
                &format!(
                    "{:.1} rpm, {}, pulse {:.2} us, beamwidth {:.1} deg",
                    60.0 / m,
                    self.prf_text,
                    self.width_now,
                    self.beam_deg
                ),
                c.peak_db,
                None,
            );
        }
    }
}

impl Dec for Radar {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        let max_len = (self.fs * 200e-6) as i64;
        let a = (1.0 / (self.fs * 0.2)) as f32;
        for v in x {
            let p = v.norm_sqr();
            if self.n < 2000 {
                self.noise += p;
                if self.n == 1999 {
                    self.noise /= 2000.0;
                }
                self.n += 1;
                continue;
            }
            if !self.in_pulse && p > self.noise * ON {
                self.in_pulse = true;
                self.p_start = self.n;
                self.p_peak = p;
            } else if self.in_pulse {
                self.p_peak = self.p_peak.max(p);
                if p < self.noise * OFF || self.n - self.p_start > max_len {
                    self.in_pulse = false;
                    let (st, pk) = (self.p_start, self.p_peak);
                    self.pulse(st, self.n - st, pk, s);
                }
            }
            if !self.in_pulse && p < self.noise * 4.0 {
                self.noise += (p - self.noise) * a;
            }
            self.n += 1;
            if self.n - self.bucket_at >= self.bucket {
                self.close_bucket(s);
            }
        }
    }
    fn reset(&mut self) {
        *self = Radar::new(self.weather, self.fs);
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.last_rotation > 0.0 {
            format!(
                "rotation {:.2} s ({:.1} rpm), PRF {:.0} Hz",
                self.last_rotation,
                60.0 / self.last_rotation,
                self.prf_now
            )
        } else if self.pulses > 0 {
            format!(
                "{} pulses, PRF {:.0} Hz, waiting for the beam to pass again",
                self.pulses, self.prf_now
            )
        } else if self.weather {
            "listening for weather radar pulses".into()
        } else {
            "listening for marine radar pulses".into()
        };
        t.fact("pulse width", format!("{:.2} us", self.width_now));
        t.fact(
            "PRF",
            if self.prf_text.is_empty() {
                "-".to_owned()
            } else {
                self.prf_text.clone()
            },
        );
        t.fact(
            "beamwidth",
            if self.beam_deg > 0.0 {
                format!(
                    "{:.1} deg (from the crossing width and the rotation)",
                    self.beam_deg
                )
            } else {
                "-".into()
            },
        );
        t.fact("crossings", self.crossings.len().to_string());
        if self.weather {
            t.fact(
                "scan pattern",
                format!(
                    "{} sweeps in this volume, {} volumes, last volume {:.0} s",
                    self.vol_sweeps, self.volumes, self.last_volume_sec
                ),
            );
        }
        t.fact(
            "bearing",
            "needs direction finding (two coherent channels); one antenna only gives the rotation",
        );
    }
    fn tables(&self, out: &mut Vec<TableOut>) {
        if !self.weather {
            return;
        }
        out.push(TableOut {
            key: "sweeps".into(),
            title: "Sweep peaks".into(),
            columns: vec!["time s".into(), "peak dB".into(), "new volume".into()],
            rows: self
                .series
                .sweeps()
                .iter()
                .map(|w| {
                    vec![
                        format!("{:.1}", w.time_sec),
                        format!("{:.1}", w.peak_db),
                        if w.new_volume {
                            "yes".into()
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
    }
}

// ---------------------------------------------------------------- test signal

/// A rotating beam: Gaussian main lobe plus a flat sidelobe level.
#[derive(Clone, Copy)]
pub struct Beam {
    pub rpm: f64,
    pub beam_deg: f64,
    pub width_us: f64,
    pub peak_db: f32,
    pub side_db: f32,
}

/// A streaming radar scene: noise of unit power, pulses at `pri(k)`, the beam from `beam(t)`.
pub struct RadarScene {
    fs: f64,
    t_next: f64,
    k: u64,
    az: f64,
    last_t: f64,
    n: u64,
    pulse_left: usize,
    pulse_val: Complex32,
    noise: Noise,
    beam: fn(f64) -> Beam,
    pri: fn(u64) -> f64,
}

impl RadarScene {
    pub fn new(fs: f64, beam: fn(f64) -> Beam, pri: fn(u64) -> f64, seed: u64) -> RadarScene {
        RadarScene {
            fs,
            t_next: 0.1,
            k: 0,
            az: 0.0,
            last_t: 0.0,
            n: 0,
            pulse_left: 0,
            pulse_val: Complex32::default(),
            noise: Noise::new(seed),
            beam,
            pri,
        }
    }
    pub fn fill(&mut self, out: &mut [Complex32]) {
        let s = (0.5f64).sqrt();
        for o in out.iter_mut() {
            let t = self.n as f64 / self.fs;
            if t >= self.t_next {
                let b = (self.beam)(self.t_next);
                self.az += (self.t_next - self.last_t) * 360.0 * b.rpm / 60.0;
                self.last_t = self.t_next;
                let da = (self.az + 180.0).rem_euclid(360.0) - 180.0;
                let g = (-12.0 * da * da / (b.beam_deg * b.beam_deg)).max(b.side_db as f64);
                let a = 10f64.powf((b.peak_db as f64 + g) / 20.0) as f32;
                let ph = 2.0 * PI * self.noise.uniform();
                self.pulse_val = Complex32::from_polar(a, ph as f32);
                self.pulse_left = ((b.width_us * 1e-6 * self.fs) as usize).max(1);
                self.t_next += (self.pri)(self.k);
                self.k += 1;
            }
            *o = Complex32::new(
                (s * self.noise.gauss()) as f32,
                (s * self.noise.gauss()) as f32,
            );
            if self.pulse_left > 0 {
                *o += self.pulse_val;
                self.pulse_left -= 1;
            }
            self.n += 1;
        }
    }
}

/// The generator of the radar modes.
pub struct RadarGen {
    id: onair_core::ModeId,
    scene: RadarScene,
}

impl RadarGen {
    pub fn new(id: onair_core::ModeId, weather: bool, fs: f64) -> RadarGen {
        let scene = if weather {
            RadarScene::new(
                fs,
                weather_beam,
                |i| {
                    if i % 2 == 1 {
                        1.0 / 900.0
                    } else {
                        1.0 / 1200.0
                    }
                },
                4,
            )
        } else {
            RadarScene::new(fs, marine_beam, |_| 1.0 / 1000.0, 1)
        };
        RadarGen { id, scene }
    }
}

pub fn marine_beam(_t: f64) -> Beam {
    Beam {
        rpm: 24.0,
        beam_deg: 2.0,
        width_us: 0.8,
        peak_db: 30.0,
        side_db: -28.0,
    }
}
/// Volume scan: four sweeps then repeat, the level steps down with the elevation.
pub fn weather_beam(t: f64) -> Beam {
    const STEPS: [f32; 4] = [38.0, 34.0, 30.0, 26.0];
    let r = (t / 6.0) as usize % 8;
    Beam {
        rpm: 10.0,
        beam_deg: 1.0,
        width_us: 2.0,
        peak_db: STEPS[r % 4],
        side_db: -40.0,
    }
}

impl onair_core::Generator for RadarGen {
    fn mode(&self) -> onair_core::ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.scene.fill(out);
    }
}
