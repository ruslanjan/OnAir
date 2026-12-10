// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! AM broadcast modulation monitor (port of `core/src/x40/x40_ammon.cpp`): once a second the carrier offset, carrier level,
//! modulation depth (RMS as a sine, positive and negative peaks, asymmetry), mains hum, the 99 % audio bandwidth and the share
//! of time the negative peaks reach zero carrier. Over-modulation and loss / return of the carrier are logged.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("ammon");
pub const RATE: f64 = 48_000.0;

const WORK: f64 = 48_000.0;
const CUT: f64 = 12_000.0;
const REPORT_SEC: f64 = 1.0;

#[derive(Default)]
pub struct AmMonitor {
    dec: Decimator,
    gate: CarrierGate,
    wl: RealWelch,
    rate: f64,
    n: usize,
    env: Vec<f32>,
    t: f64,
    acc: C32,
    prev: C32,
    first: bool,
    have: bool,
    carrier_on: bool,
    c_cnt: i32,
    ref_db: f32,
    carrier_db: f32,
    depth_rms: f32,
    depth_pos: f32,
    depth_neg: f32,
    hum_db: f32,
    hum_hz: f64,
    off_hz: f32,
    bw: f32,
    over_frac: f32,
    asym: f32,
    n_over: i32,
}

impl AmMonitor {
    pub fn new() -> Self {
        AmMonitor::default()
    }

    fn report(&mut self, out: &mut Sink) {
        let n = self.env.len();
        let mean = self.env.iter().map(|v| *v as f64).sum::<f64>() / n as f64;
        let lvl = to_db((mean * mean) as f32);
        self.carrier_db = lvl;
        let on = mean > 1e-6 && self.gate.present();
        let a: Vec<f32> = self.env.iter().map(|v| (*v as f64 - mean) as f32).collect();
        let ms: f64 = a.iter().map(|v| (*v as f64) * (*v as f64)).sum();
        let rms = (ms / n as f64).sqrt();
        self.depth_rms = if on {
            (2f64.sqrt() * rms / mean) as f32
        } else {
            0.0
        };
        let b = ((0.02 * self.rate) as usize).max(8);
        let (mut pk, mut tr) = (0f32, 0f32);
        let mut low_n = 0f64;
        let mut o = 0;
        while o + b <= n {
            let mut u = [-1e30f32; 3];
            let mut l = [1e30f32; 3];
            for &v in &self.env[o..o + b] {
                if v > u[0] {
                    u[2] = u[1];
                    u[1] = u[0];
                    u[0] = v;
                } else if v > u[1] {
                    u[2] = u[1];
                    u[1] = v;
                } else if v > u[2] {
                    u[2] = v;
                }
                if v < l[0] {
                    l[2] = l[1];
                    l[1] = l[0];
                    l[0] = v;
                } else if v < l[1] {
                    l[2] = l[1];
                    l[1] = v;
                } else if v < l[2] {
                    l[2] = v;
                }
            }
            pk = pk.max(u[2]);
            tr = if o == 0 { l[2] } else { tr.min(l[2]) };
            if (l[2] as f64) < 0.03 * mean {
                low_n += b as f64;
            }
            o += b;
        }
        self.depth_pos = if on {
            ((pk as f64 - mean) / mean) as f32
        } else {
            0.0
        };
        self.depth_neg = if on {
            ((mean - tr as f64) / mean).min(1.0) as f32
        } else {
            0.0
        };
        self.asym = if self.depth_pos + self.depth_neg > 0.0 {
            (self.depth_pos - self.depth_neg) / (self.depth_pos + self.depth_neg)
        } else {
            0.0
        };
        self.over_frac = (low_n / n as f64) as f32;
        self.off_hz = (self.acc.im.atan2(self.acc.re) as f64 * self.rate / (2.0 * PI)) as f32;
        self.acc = C32::new(0.0, 0.0);
        self.wl.clear();
        let nn = self.n;
        let mut o = 0;
        while o + nn <= n {
            self.wl.add(&a[o..o + nn]);
            o += nn / 2;
        }
        let wl = &self.wl;
        let car2 = mean * mean / 2.0;
        let tot = wl.band(30.0, CUT.min(self.rate / 2.0 - 100.0));
        let (mut h, mut hz) = (0f64, 0f64);
        for f in [50.0, 100.0, 60.0, 120.0] {
            let p = wl.band(f - 3.0 * wl.bin_hz(), f + 3.0 * wl.bin_hz());
            if p > h {
                h = p;
                hz = f;
            }
        }
        let around = (0.5
            * (wl.band(20f64.max(hz - 40.0), hz - 15.0) + wl.band(hz + 15.0, hz + 40.0))
            * (6.0 * wl.bin_hz())
            / 25.0)
            .max(1e-18);
        if hz > 0.0 && h > 8.0 * around && h > 1e-8 * car2 {
            self.hum_db = (10.0 * (h / car2).log10()) as f32;
            self.hum_hz = hz;
        } else {
            self.hum_db = -99.0;
        }
        self.bw = 0.0;
        if tot > 0.0 {
            let kmax = (wl.bins() - 1).min((CUT / wl.bin_hz()) as usize);
            let mut cum = 0.0;
            for k in (30.0 / wl.bin_hz()) as usize..=kmax {
                cum += wl.band(k as f64 * wl.bin_hz(), k as f64 * wl.bin_hz());
                if cum >= 0.99 * tot {
                    self.bw = (k as f64 * wl.bin_hz()) as f32;
                    break;
                }
            }
        }
        let cdb = self.carrier_db;
        if self.first {
            self.first = false;
            self.ref_db = lvl;
            self.carrier_on = on;
            if on {
                out.row(
                    "Carrier",
                    "present",
                    format!("{:+.1} Hz, level {:.1} dB", self.off_hz, lvl),
                    cdb,
                );
            }
        } else {
            let want = on
                && if self.carrier_on {
                    !(lvl < self.ref_db - 12.0)
                } else {
                    lvl > self.ref_db - 6.0
                };
            if want != self.carrier_on {
                self.c_cnt += 1;
                if self.c_cnt >= 2 {
                    self.carrier_on = want;
                    self.c_cnt = 0;
                    out.row(
                        "Carrier",
                        if want { "returned" } else { "lost" },
                        format!("level {lvl:.1} dB"),
                        cdb,
                    );
                }
            } else {
                self.c_cnt = 0;
            }
            if self.carrier_on {
                self.ref_db = lvl.max(self.ref_db - 0.05);
            }
        }
        if self.over_frac > 0.005 {
            self.n_over += 1;
            out.row(
                "Over-modulation",
                format!("{:.1} %", self.over_frac * 100.0),
                format!(
                    "negative peaks reach zero carrier for {:.1} % of the second, positive peak +{:.0} %",
                    self.over_frac * 100.0,
                    self.depth_pos * 100.0
                ),
                cdb,
            );
        }
        if self.carrier_on {
            out.good(0.0, self.off_hz as f64);
        }
        self.have = true;
        self.env.clear();
    }
}

impl Decoder for AmMonitor {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.n = 1;
        while (self.n * 2) as f64 <= self.rate / 5.0 {
            self.n *= 2;
        }
        self.wl.configure(self.rate, self.n);
        self.gate.configure(self.rate, 0.012);
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.gate.reset();
        self.env.clear();
        self.t = 0.0;
        self.acc = C32::new(0.0, 0.0);
        self.prev = C32::new(1.0, 0.0);
        self.first = true;
        self.have = false;
        self.carrier_on = false;
        self.c_cnt = 0;
        self.ref_db = -200.0;
        self.carrier_db = -99.0;
        self.hum_db = -99.0;
        self.n_over = 0;
        self.wl.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.t += 1.0 / self.rate;
            if self.t < 0.1 {
                self.prev = a;
                continue;
            }
            self.env.push(a.norm());
            self.gate.push(a);
            self.acc += a * self.prev.conj();
            self.prev = a;
            if self.env.len() >= (REPORT_SEC * self.rate) as usize {
                self.report(out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = if self.carrier_on {
            format!(
                "carrier {:+.1} Hz off, modulation {:.0} % (+{:.0} / -{:.0} %), audio to {:.1} kHz",
                self.off_hz,
                self.depth_rms * 100.0,
                self.depth_pos * 100.0,
                self.depth_neg * 100.0,
                self.bw / 1000.0
            )
        } else {
            "no carrier".into()
        };
        t.fact(
            "carrier offset",
            format!("{:+.2} Hz (a tuning or station error)", self.off_hz),
        );
        t.fact(
            "carrier level",
            format!("{:.1} dB (relative)", self.carrier_db),
        );
        t.fact(
            "modulation (RMS, as a sine)",
            format!("{:.0} %", self.depth_rms * 100.0),
        );
        t.fact(
            "positive / negative peaks",
            format!(
                "+{:.0} % / -{:.0} %",
                self.depth_pos * 100.0,
                self.depth_neg * 100.0
            ),
        );
        t.fact(
            "asymmetry",
            format!(
                "{:+.0} % (positive peaks over negative, against the mean level of the carrier)",
                self.asym * 100.0
            ),
        );
        t.fact(
            "mains hum",
            if self.hum_db > -90.0 {
                format!(
                    "{:.0} dB below the carrier at {:.0} Hz",
                    -self.hum_db, self.hum_hz
                )
            } else {
                "none seen".into()
            },
        );
        t.fact(
            "audio bandwidth",
            format!("99 % of the audio power below {:.1} kHz", self.bw / 1000.0),
        );
        t.fact(
            "over-modulation",
            format!(
                "negative peaks at zero carrier for {:.1} % of the last second; {} seconds in all",
                self.over_frac * 100.0,
                self.n_over
            ),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(AmMonitor::new()),
    ))
}

/// An AM broadcast station.
#[derive(Clone)]
pub struct AmStation {
    pub d1: f64,
    pub d2: f64,
    pub asym: f64,
    pub hum: f64,
    pub hum_hz: f64,
    pub offset_hz: f64,
    pub cut_from: f64,
    pub cut_to: f64,
}

impl Default for AmStation {
    fn default() -> Self {
        AmStation {
            d1: 0.5,
            d2: 0.2,
            asym: 0.0,
            hum: 0.0,
            hum_hz: 100.0,
            offset_hz: 0.0,
            cut_from: 1e9,
            cut_to: 1e9,
        }
    }
}

pub fn am_station(a: &AmStation, fs: f64, seconds: f64) -> Vec<C32> {
    let mut ph = 0f64;
    (0..(fs * seconds) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let mut m =
                a.d1 * (2.0 * PI * 1000.0 * t).sin() + a.d2 * (2.0 * PI * 3300.0 * t + 1.0).sin();
            m += a.asym * m.max(0.0);
            m += a.hum * (2.0 * PI * a.hum_hz * t).sin();
            let mut env = (1.0 + m).max(0.0);
            if t >= a.cut_from && t < a.cut_to {
                env = 0.0;
            }
            ph = (ph + 2.0 * PI * a.offset_hz / fs).rem_euclid(2.0 * PI);
            C32::new((env * ph.cos()) as f32, (env * ph.sin()) as f32)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    let a = AmStation {
        offset_hz: 25.0,
        hum: 0.02,
        ..AmStation::default()
    };
    Box::new(LoopGen::new(ID, am_station(&a, RATE, 1.0), 0.01, 3))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn rows(o: &rusty_air_sdr_core::RxOutput, k: &str) -> usize {
        o.text
            .iter()
            .filter(|t| t.text.contains(&format!(" {k} ")))
            .count()
    }

    #[test]
    fn readings_with_noise_and_offset() {
        let a = AmStation {
            offset_hz: 120.0,
            ..AmStation::default()
        };
        let mut x = am_station(&a, RATE, 4.0);
        // CNR 40 dB in 12 kHz
        add_noise(&mut x, (1e-4 * RATE / 12e3 / 2.0f64).sqrt(), 8);
        let o = run(receiver().as_mut(), &x, 4096);
        let m = fact_num(&o, "modulation (RMS, as a sine)");
        assert!((m - 53.9).abs() < 4.0, "depth {m}");
        let off = fact_num(&o, "carrier offset");
        assert!((off - 120.0).abs() < 2.0, "offset {off}");
        assert_eq!(fact(&o, "mains hum"), "none seen");
        assert_eq!(rows(&o, "Over-modulation"), 0);
        let pn = fact(&o, "positive / negative peaks");
        let p: f64 = pn[1..].split(' ').next().unwrap().parse().unwrap();
        assert!((p - 69.0).abs() < 6.0, "{pn}");
    }

    #[test]
    fn hum_overmod_and_carrier_loss() {
        let a = AmStation {
            hum: 0.03,
            ..AmStation::default()
        };
        let o = run(receiver().as_mut(), &am_station(&a, RATE, 3.0), 4096);
        let h = fact(&o, "mains hum");
        assert!(h.contains("at 100 Hz"), "{h}");
        let db: f64 = h.split(' ').next().unwrap().parse().unwrap();
        assert!((db - 30.5).abs() < 2.0, "{h}");
        let a = AmStation {
            d1: 1.0,
            d2: 0.4,
            ..AmStation::default()
        };
        let o = run(receiver().as_mut(), &am_station(&a, RATE, 4.0), 4096);
        assert!(rows(&o, "Over-modulation") >= 3);
        let a = AmStation {
            cut_from: 4.0,
            cut_to: 9.0,
            ..AmStation::default()
        };
        let mut x = am_station(&a, RATE, 13.0);
        add_noise(&mut x, (1e-6 * RATE / 12e3 / 2.0f64).sqrt(), 3);
        let o = run(receiver().as_mut(), &x, 4096);
        assert_eq!(rows(&o, "Carrier"), 3, "{:?}", o.text);
    }

    #[test]
    fn blocks_noise_robust() {
        let x = am_station(&AmStation::default(), RATE, 2.0);
        let a = run(receiver().as_mut(), &x, 4096);
        let b = run(receiver().as_mut(), &x, 1);
        assert_eq!(
            fact(&a, "modulation (RMS, as a sine)"),
            fact(&b, "modulation (RMS, as a sine)")
        );
        let mut n = vec![C32::default(); (RATE * 4.0) as usize];
        add_noise(&mut n, 0.3, 1);
        let mut rx = receiver();
        run(rx.as_mut(), &n, 4096);
        assert!(!rx.status().locked);
        robustness(receiver(), RATE);
    }
}
