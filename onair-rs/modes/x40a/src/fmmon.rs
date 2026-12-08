// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FM broadcast modulation monitor (port of `core/src/x40/x40_fmmon.cpp`): peak and RMS deviation, carrier offset, the 19 kHz
//! pilot, the 57 kHz RDS injection, SCA subcarriers (67 / 92 kHz), the audio (L+R) level and the MPX power against a sine of
//! 19 kHz deviation (plain mean square over each second, not the BS.412 weighting). Over-deviation (above 80 kHz) and changes
//! of pilot, RDS and SCA are logged. A reading of what arrives, not a type-approval instrument.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("fmmon");
pub const RATE: f64 = 250_000.0;

const WORK: f64 = 250_000.0;
const CUT: f64 = 100_000.0;
const REPORT_SEC: f64 = 1.0;
const OVER_KHZ: f32 = 80.0;

#[derive(Default)]
pub struct FmMonitor {
    dec: Decimator,
    wl: RealWelch,
    rate: f64,
    n: usize,
    prev: C32,
    mpx: Vec<f32>,
    t: f64,
    sum_sq: f64,
    sum: f64,
    sec_n: usize,
    peak: f32,
    run_mean: f32,
    top3: [f32; 3],
    block_n: usize,
    lvl_acc: f64,
    lvl_n: usize,
    have: bool,
    first: bool,
    pilot_on: bool,
    rds_on: bool,
    sca67: bool,
    sca92: bool,
    c_pilot: i32,
    c_rds: i32,
    c67: i32,
    c92: i32,
    peak_khz: f32,
    rms_khz: f32,
    off_khz: f32,
    pilot_khz: f32,
    rds_khz: f32,
    audio_khz: f32,
    mpx_db: f32,
    lmr_khz: f32,
    sca67_db: f32,
    sca92_db: f32,
    n_over: i32,
    level_db: f32,
}

fn settle(cnt: &mut i32, now: bool, cur: &mut bool) -> bool {
    if now == *cur {
        *cnt = 0;
        return false;
    }
    *cnt += 1;
    if *cnt >= 2 {
        *cur = now;
        *cnt = 0;
        return true;
    }
    false
}

impl FmMonitor {
    pub fn new() -> Self {
        FmMonitor::default()
    }

    fn report(&mut self, out: &mut Sink) {
        let n_total = self.mpx.len();
        let sec_n = self.sec_n.max(1) as f64;
        let mean = self.sum / sec_n;
        for v in self.mpx.iter_mut() {
            *v -= mean as f32;
        }
        self.wl.clear();
        let n = self.n;
        let mut o = 0;
        while o + n <= n_total {
            let seg: Vec<f32> = self.mpx[o..o + n].to_vec();
            self.wl.add(&seg);
            o += n / 2;
        }
        let wl = &self.wl;
        let a = |f0: f64, f1: f64| (2.0 * wl.band(f0, f1)).sqrt();
        let bw = 3.0 * wl.bin_hz();
        let var = (self.sum_sq / sec_n - mean * mean).max(0.0);
        self.off_khz = (mean / 1000.0) as f32;
        self.rms_khz = (var.sqrt() / 1000.0) as f32;
        self.mpx_db = (10.0 * (var / (19000.0 * 19000.0 / 2.0)).max(1e-12).log10()) as f32;
        self.peak_khz = self.peak / 1000.0;
        self.pilot_khz = (a(19000.0 - bw, 19000.0 + bw) / 1000.0) as f32;
        self.audio_khz = (a(30.0, 15000.0) / 1000.0) as f32;
        self.lmr_khz = (a(23000.0, 53000.0) / 1000.0) as f32;
        self.rds_khz = (a(57000.0 - 2400.0, 57000.0 + 2400.0) / 1000.0) as f32;
        let mut fl = Vec::new();
        let top = 100_000f64.min(self.rate / 2.0 - 2000.0);
        let mut f = 60000.0;
        while f + 2000.0 <= top {
            fl.push(wl.band(f, f + 2000.0));
            f += 2000.0;
        }
        let mut floor_p = 1e-9;
        if !fl.is_empty() {
            fl.sort_by(|a, b| a.total_cmp(b));
            floor_p = fl[fl.len() / 2].max(1e-9);
        }
        let db = |f0: f64, f1: f64| {
            10.0 * (wl.band(f0, f1).max(1e-12) / (floor_p * (f1 - f0) / 2000.0)).log10()
        };
        self.sca67_db = db(63000.0, 71000.0) as f32;
        self.sca92_db = if self.rate / 2.0 > 97000.0 {
            db(87000.0, 97000.0) as f32
        } else {
            -99.0
        };
        let side = 0.5
            * (a(19000.0 - 4.0 * bw, 19000.0 - 2.0 * bw)
                + a(19000.0 + 2.0 * bw, 19000.0 + 4.0 * bw));
        let pilot_now = self.pilot_khz > 2.0 && self.pilot_khz > 3.0 * (side / 1000.0) as f32;
        let rds_now =
            self.rds_khz > 0.3 && self.rds_khz > 3.0 * (a(60000.0, 62500.0) / 1000.0) as f32;
        let s67 = self.sca67_db > 10.0 && a(63000.0, 71000.0) > 300.0;
        let s92 = self.sca92_db > 10.0 && a(87000.0, 97000.0) > 300.0;
        self.level_db = if self.lvl_n > 0 {
            to_db((self.lvl_acc / self.lvl_n as f64) as f32)
        } else {
            -120.0
        };
        self.lvl_acc = 0.0;
        self.lvl_n = 0;
        let lv = self.level_db;
        if self.first {
            self.pilot_on = pilot_now;
            self.rds_on = rds_now;
            self.sca67 = s67;
            self.sca92 = s92;
            self.first = false;
            out.row(
                "Pilot",
                if self.pilot_on { "present" } else { "absent" },
                format!("19 kHz pilot {:.2} kHz", self.pilot_khz),
                lv,
            );
            if self.pilot_on {
                out.good(0.0, self.off_khz as f64 * 1000.0);
            }
        } else {
            if settle(&mut self.c_pilot, pilot_now, &mut self.pilot_on) {
                out.row(
                    "Pilot",
                    if self.pilot_on { "present" } else { "lost" },
                    format!("19 kHz pilot {:.2} kHz", self.pilot_khz),
                    lv,
                );
            }
            if settle(&mut self.c_rds, rds_now, &mut self.rds_on) {
                out.row(
                    "RDS",
                    if self.rds_on { "present" } else { "lost" },
                    format!("57 kHz injection {:.2} kHz", self.rds_khz),
                    lv,
                );
            }
            if settle(&mut self.c67, s67, &mut self.sca67) {
                out.row(
                    "SCA",
                    if self.sca67 {
                        "67 kHz on"
                    } else {
                        "67 kHz off"
                    },
                    format!("{:.0} dB over the floor", self.sca67_db),
                    lv,
                );
            }
            if settle(&mut self.c92, s92, &mut self.sca92) {
                out.row(
                    "SCA",
                    if self.sca92 {
                        "92 kHz on"
                    } else {
                        "92 kHz off"
                    },
                    format!("{:.0} dB over the floor", self.sca92_db),
                    lv,
                );
            }
        }
        if self.peak_khz > OVER_KHZ {
            self.n_over += 1;
            out.row(
                "Over-deviation",
                format!("{:.1} kHz", self.peak_khz),
                format!(
                    "peak deviation {:.1} kHz over {:.0} kHz, MPX power {:.1} dBr",
                    self.peak_khz, OVER_KHZ, self.mpx_db
                ),
                lv,
            );
        }
        self.have = true;
        self.mpx.clear();
        self.peak = 0.0;
        self.sec_n = 0;
        self.sum_sq = 0.0;
        self.sum = 0.0;
    }
}

impl Decoder for FmMonitor {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.n = 1;
        while (self.n * 2) as f64 <= self.rate / 30.0 {
            self.n *= 2;
        }
        self.wl.configure(self.rate, self.n);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.prev = C32::new(1.0, 0.0);
        self.mpx.clear();
        self.peak = 0.0;
        self.sec_n = 0;
        self.t = 0.0;
        self.sum_sq = 0.0;
        self.sum = 0.0;
        self.block_n = 0;
        self.run_mean = 0.0;
        self.top3 = [0.0; 3];
        self.have = false;
        self.pilot_on = false;
        self.rds_on = false;
        self.sca67 = false;
        self.sca92 = false;
        self.first = true;
        self.c_pilot = 0;
        self.c_rds = 0;
        self.c67 = 0;
        self.c92 = 0;
        self.n_over = 0;
        self.sca67_db = -99.0;
        self.sca92_db = -99.0;
        self.level_db = -120.0;
        self.lvl_acc = 0.0;
        self.lvl_n = 0;
        self.wl.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            let d = a * self.prev.conj();
            self.prev = a;
            let f = (d.im.atan2(d.re) as f64 * self.rate / (2.0 * PI)) as f32;
            self.t += 1.0 / self.rate;
            if self.t < 0.1 {
                continue;
            }
            self.mpx.push(f);
            self.sum_sq += (f as f64) * (f as f64);
            self.sum += f as f64;
            self.sec_n += 1;
            let dv = (f - self.run_mean).abs();
            self.run_mean += 2e-5 * (f - self.run_mean);
            let t3 = &mut self.top3;
            if dv > t3[0] {
                t3[2] = t3[1];
                t3[1] = t3[0];
                t3[0] = dv;
            } else if dv > t3[1] {
                t3[2] = t3[1];
                t3[1] = dv;
            } else if dv > t3[2] {
                t3[2] = dv;
            }
            self.block_n += 1;
            if self.block_n >= (0.005 * self.rate) as usize {
                self.peak = self.peak.max(self.top3[2]);
                self.top3 = [0.0; 3];
                self.block_n = 0;
            }
            self.lvl_acc += a.norm_sqr() as f64;
            self.lvl_n += 1;
            if self.sec_n >= (REPORT_SEC * self.rate) as usize {
                self.report(out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = format!(
            "{}{} peak {:.1} kHz, pilot {:.1} kHz, RDS {:.1} kHz",
            if self.pilot_on { "stereo" } else { "mono" },
            if self.pilot_on { "" } else { " (no pilot)" },
            self.peak_khz,
            self.pilot_khz,
            self.rds_khz
        );
        t.fact(
            "peak deviation",
            format!("{:.1} kHz (limit 75 kHz)", self.peak_khz),
        );
        t.fact("RMS deviation", format!("{:.1} kHz", self.rms_khz));
        t.fact(
            "MPX power",
            format!("{:.1} dBr (0 dBr: a 19 kHz deviation sine)", self.mpx_db),
        );
        t.fact("carrier offset", format!("{:+.2} kHz", self.off_khz));
        t.fact(
            "audio (L+R)",
            format!("{:.1} kHz peak deviation", self.audio_khz),
        );
        let pk = self.pilot_khz;
        t.fact(
            "pilot 19 kHz",
            format!(
                "{:.2} kHz ({:.1} % of 75 kHz): {}",
                pk,
                100.0 * pk / 75.0,
                if self.pilot_on {
                    if (5.5..=8.2).contains(&pk) {
                        "in the usual range"
                    } else {
                        "outside 8 - 10 %"
                    }
                } else {
                    "absent"
                }
            ),
        );
        t.fact(
            "stereo (L-R) band",
            format!("{:.1} kHz peak equivalent", self.lmr_khz),
        );
        t.fact(
            "RDS 57 kHz",
            format!(
                "{:.2} kHz injection: {}",
                self.rds_khz,
                if self.rds_on { "present" } else { "absent" }
            ),
        );
        let s = |on: bool, db: f32| {
            if on {
                format!("{db:.0} dB over the floor")
            } else {
                "absent".to_owned()
            }
        };
        t.fact(
            "SCA 67 / 92 kHz",
            format!(
                "{} / {}",
                s(self.sca67, self.sca67_db),
                s(self.sca92, self.sca92_db)
            ),
        );
        t.fact(
            "over-deviation",
            format!("{} seconds above {:.0} kHz", self.n_over, OVER_KHZ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(FmMonitor::new()),
    ))
}

/// An FM broadcast multiplex (deviations in Hz).
#[derive(Clone)]
pub struct FmStation {
    pub audio_dev: f64,
    pub audio2_dev: f64,
    pub pilot: f64,
    pub lmr: f64,
    pub rds: f64,
    pub sca67: f64,
    pub sca92: f64,
    pub offset_hz: f64,
    pub drift: f64,
    pub scale: f64,
    pub pilot_from: f64,
    pub pilot_to: f64,
    pub rds_from: f64,
    pub rds_to: f64,
    pub sca_from: f64,
}

impl Default for FmStation {
    fn default() -> Self {
        FmStation {
            audio_dev: 30000.0,
            audio2_dev: 12000.0,
            pilot: 7500.0,
            lmr: 15000.0,
            rds: 2000.0,
            sca67: 0.0,
            sca92: 0.0,
            offset_hz: 0.0,
            drift: 0.0,
            scale: 1.0,
            pilot_from: 0.0,
            pilot_to: 1e9,
            rds_from: 0.0,
            rds_to: 1e9,
            sca_from: 0.0,
        }
    }
}

/// State of the FM station generator.
pub struct FmStationGen {
    pub f: FmStation,
    pub fs: f64,
    i: u64,
    ph: f64,
    rds_sign: f64,
    next_flip: f64,
    rng: Rng,
}

impl FmStationGen {
    pub fn new(f: FmStation, fs: f64, seed: u64) -> Self {
        FmStationGen {
            f,
            fs,
            i: 0,
            ph: 0.0,
            rds_sign: 1.0,
            next_flip: 0.0,
            rng: Rng::new(seed),
        }
    }
    /// The multiplex (Hz of deviation) at the next sample, without the offset.
    pub fn mpx(&mut self) -> (f64, f64) {
        let f = &self.f;
        let t = self.i as f64 / self.fs;
        self.i += 1;
        let tp = 2.0 * PI * t;
        let mut m = f.audio_dev * (tp * 1000.0).sin() + f.audio2_dev * (tp * 3300.0 + 1.0).sin();
        if t >= f.pilot_from && t < f.pilot_to {
            m += f.pilot * (tp * 19000.0).sin();
            m += f.lmr * (tp * 2000.0).sin() * (tp * 38000.0).sin();
        }
        if t >= f.rds_from && t < f.rds_to {
            if t >= self.next_flip {
                self.rds_sign = if self.rng.bit() == 1 { 1.0 } else { -1.0 };
                self.next_flip = t + 1.0 / 1187.5;
            }
            m += f.rds * self.rds_sign * (tp * 57000.0).sin();
        }
        if f.sca67 > 0.0 && t >= f.sca_from {
            m += f.sca67 * (tp * 67000.0 + 0.4 * (tp * 600.0).sin()).sin();
        }
        if f.sca92 > 0.0 && t >= f.sca_from {
            m += f.sca92 * (tp * 92000.0 + 0.4 * (tp * 450.0).sin()).sin();
        }
        (m * f.scale, t)
    }
    pub fn sample(&mut self) -> C32 {
        let (m, t) = self.mpx();
        self.ph += 2.0 * PI * (m + self.f.offset_hz + self.f.drift * t) / self.fs;
        self.ph = self.ph.rem_euclid(2.0 * PI);
        C32::new(self.ph.cos() as f32, self.ph.sin() as f32)
    }
    pub fn take(&mut self, seconds: f64) -> Vec<C32> {
        (0..(seconds * self.fs) as usize)
            .map(|_| self.sample())
            .collect()
    }
}

pub fn generator() -> Box<dyn Generator> {
    let st = FmStation {
        sca67: 4000.0,
        ..FmStation::default()
    };
    let mut g = FmStationGen::new(st, RATE, 1);
    let mut r = Rng::new(9);
    Box::new(FnGen {
        id: ID,
        f: move || g.sample() + r.cnoise(0.02),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn rows(o: &onair_core::RxOutput, k: &str) -> usize {
        o.text
            .iter()
            .filter(|t| t.text.contains(&format!(" {k} ")))
            .count()
    }

    #[test]
    fn stereo_station_readings() {
        let st = FmStation {
            sca67: 4000.0,
            sca92: 3000.0,
            offset_hz: 2500.0,
            ..FmStation::default()
        };
        let mut g = FmStationGen::new(st, RATE, 1);
        let mut x = g.take(4.0);
        // 40 dB CNR in 200 kHz
        add_noise(&mut x, (1e-4f64 * RATE / 200e3 / 2.0).sqrt(), 5);
        let o = run(receiver().as_mut(), &x, 4096);
        let pil = fact_num(&o, "pilot 19 kHz");
        assert!((pil - 7.5).abs() < 0.4, "pilot {pil}");
        let rds = fact_num(&o, "RDS 57 kHz");
        assert!((rds - 2.0).abs() < 0.35, "rds {rds}");
        let lmr = fact_num(&o, "stereo (L-R) band");
        assert!((lmr - 15.0 / 2f64.sqrt()).abs() < 0.9, "lmr {lmr}");
        let off = fact_num(&o, "carrier offset");
        assert!((off - 2.5).abs() < 0.5, "offset {off}");
        assert!(fact(&o, "RDS 57 kHz").contains("present"));
        assert!(
            !fact(&o, "SCA 67 / 92 kHz").contains("absent"),
            "{}",
            fact(&o, "SCA 67 / 92 kHz")
        );
        assert!(status_text(&o).starts_with("stereo"), "{}", status_text(&o));
        let pk = fact_num(&o, "peak deviation");
        assert!(pk > 50.0 && pk < 75.0, "peak {pk}");
        assert_eq!(rows(&o, "Over-deviation"), 0);
    }

    #[test]
    fn mono_and_overdeviation_and_changes() {
        let st = FmStation {
            pilot_to: 0.0,
            rds_to: 0.0,
            ..FmStation::default()
        };
        let o = run(
            receiver().as_mut(),
            &FmStationGen::new(st, RATE, 2).take(3.5),
            4096,
        );
        assert!(status_text(&o).starts_with("mono"), "{}", status_text(&o));
        assert_eq!(fact(&o, "SCA 67 / 92 kHz"), "absent / absent");
        let st = FmStation {
            scale: 1.6,
            ..FmStation::default()
        };
        let o = run(
            receiver().as_mut(),
            &FmStationGen::new(st, RATE, 3).take(4.0),
            4096,
        );
        assert!(rows(&o, "Over-deviation") >= 3);
        let st = FmStation {
            pilot_to: 4.0,
            rds_to: 4.0,
            sca67: 4000.0,
            sca_from: 2.0,
            ..FmStation::default()
        };
        let o = run(
            receiver().as_mut(),
            &FmStationGen::new(st, RATE, 4).take(7.5),
            4096,
        );
        assert_eq!(rows(&o, "Pilot"), 2, "{:?}", o.text);
        assert_eq!(rows(&o, "RDS"), 1);
        assert_eq!(rows(&o, "SCA"), 1);
    }

    #[test]
    fn block_sizes_agree_and_robust() {
        let st = FmStation::default();
        let x = FmStationGen::new(st, RATE, 1).take(1.5);
        let a = run(receiver().as_mut(), &x, 4096);
        let b = run(receiver().as_mut(), &x, 37);
        assert_eq!(fact(&a, "pilot 19 kHz"), fact(&b, "pilot 19 kHz"));
        robustness(receiver(), RATE);
        // noise alone: no good reading
        let mut n = vec![C32::default(); (RATE * 3.0) as usize];
        add_noise(&mut n, 0.5, 3);
        let mut rx = receiver();
        run(rx.as_mut(), &n, 4096);
        assert!(!rx.status().locked);
    }
}
