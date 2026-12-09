// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Qo100Receiver {
    pub(super) fn publish(&mut self) {
        let c = self.corr();
        self.wb_ok = (self.rc + 0.45 * self.rate).min(WB_HI_HZ)
            - (self.rc - 0.45 * self.rate).max(WB_LO_HZ)
            >= 2e6;
        let recent: Vec<(f64, f64)> = match self.hist.last() {
            Some(&(t1, _)) => self
                .hist
                .iter()
                .copied()
                .filter(|&(t, _)| t >= t1 - 30.0)
                .collect(),
            None => Vec::new(),
        };
        self.drift = if recent.len() >= 8 && recent[recent.len() - 1].0 - recent[0].0 > 10.0 {
            let (t, v): (Vec<f64>, Vec<f64>) = recent.into_iter().unzip();
            slope_per_min(&t, &v)
        } else {
            None
        };
        let nom = [LOW_BEACON_HZ, PSK_BEACON_HZ, HIGH_BEACON_HZ];
        for i in 0..3 {
            self.beacons[i].nominal = nom[i];
        }
        if self.corr_valid {
            for i in [0, 2] {
                let k = i / 2;
                self.beacons[i].found =
                    self.state == 2 && self.last_pk[k].ok && self.last_pk[k].snr_db >= FINE_SNR_DB;
                self.beacons[i].rf = NB_CENTRE_HZ + self.fine_centre(k) + self.last_pk[k].hz;
                self.beacons[i].snr_db = self.last_pk[k].snr_db;
            }
        }
        // narrowband spectrum
        if self.nb_acc_n > 0 {
            let n = self.nb_acc_n as f64;
            if self.nb_avg.len() != self.nb_acc.len() {
                self.nb_avg = self.nb_acc.iter().map(|v| v / n).collect();
            } else {
                for (a, v) in self.nb_avg.iter_mut().zip(&self.nb_acc) {
                    *a = 0.5 * *a + 0.5 * v / n;
                }
            }
            self.nb_acc.iter_mut().for_each(|v| *v = 0.0);
            self.nb_acc_n = 0;
        }
        self.signals.clear();
        if self.nb_ok && !self.nb_avg.is_empty() {
            let n = self.nb_avg.len() as i64;
            let bin = self.nb_rate / n as f64;
            let f0 = NB_CENTRE_HZ - (n / 2) as f64 * bin;
            let lim = self.nb_use.min(0.5 * self.nb_rate);
            let ka = (((NB_LO_HZ - 50e3 - c).max(NB_CENTRE_HZ - lim) - f0) / bin).ceil() as i64;
            let kb = (((NB_HI_HZ + 50e3 - c).min(NB_CENTRE_HZ + lim) - f0) / bin).floor() as i64;
            let ka = ka.clamp(0, n - 1);
            let kb = kb.clamp(ka, n - 1);
            let nb: Vec<f32> = (ka..=kb)
                .map(|k| (10.0 * (self.nb_avg[k as usize] + 1e-20).log10()) as f32)
                .collect();
            let nb_f0 = f0 + ka as f64 * bin + c;
            let mut s = nb.clone();
            let mid = s.len() / 2;
            let floor = *s.select_nth_unstable_by(mid, f32::total_cmp).1;
            self.nb_floor_db = floor;
            self.signals = find_signals(&nb, nb_f0, bin, floor);
            if self.corr_valid {
                let k0 = ((PSK_BEACON_HZ - nb_f0) / bin).round() as i64;
                let w = (500.0 / bin) as i64 + 1;
                let (mut m, mut km) = (-200f32, -1i64);
                for k in (k0 - w).max(0)..=(k0 + w).min(nb.len() as i64 - 1) {
                    if nb[k as usize] > m {
                        m = nb[k as usize];
                        km = k;
                    }
                }
                self.beacons[1].snr_db = (m - floor) as f64;
                self.beacons[1].found = km >= 0 && m - floor >= 8.0;
                if km >= 0 {
                    self.beacons[1].rf = nb_f0 + km as f64 * bin - c;
                }
            }
        }
        // wideband spectrum and its DATV carriers
        if self.wb_acc_n > 0 {
            let n = self.wb_acc_n as f64;
            if self.wb_avg.len() != self.wb_acc.len() {
                self.wb_avg = self.wb_acc.iter().map(|v| v / n).collect();
            } else {
                for (a, v) in self.wb_avg.iter_mut().zip(&self.wb_acc) {
                    *a = 0.7 * *a + 0.3 * v / n;
                }
            }
            self.wb_acc.iter_mut().for_each(|v| *v = 0.0);
            self.wb_acc_n = 0;
        }
        self.datv.clear();
        if !self.wb_avg.is_empty() && self.wb_ok {
            let n = self.wb_avg.len();
            let wb: Vec<f32> = self
                .wb_avg
                .iter()
                .map(|v| (10.0 * (v + 1e-20).log10()) as f32)
                .collect();
            let bin = self.rate / n as f64;
            let f0 = self.rc - (n / 2) as f64 * bin + c;
            self.datv = find_datv(&wb, f0, bin)
                .into_iter()
                .filter(|d| {
                    d.rf >= WB_LO_HZ - 500e3
                        && d.rf <= DOWN_HI_HZ
                        && d.bw3 >= 60e3
                        && !((d.rf - self.rc - c).abs() < 2.0 * bin && d.bw3 < 10.0 * bin)
                })
                .map(|mut d| {
                    d.iff = if_of(d.rf - c, self.lo);
                    d.beacon = (d.rf - DATV_BEACON_HZ).abs() < 150e3
                        && (d.sym - DATV_BEACON_SYM).abs() < 0.25e6;
                    d
                })
                .take(24)
                .collect();
        }
        if self.aud_n > 0 {
            self.audio_db = (10.0 * (self.aud_pow / self.aud_n as f64 + 1e-20).log10()) as f32;
            self.aud_pow = 0.0;
            self.aud_n = 0;
        }
        self.power_db = if self.n_power > 0 {
            10.0 * (self.power / self.n_power as f64).max(1e-20).log10()
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
    }

    pub(super) fn tables(&self, out: &mut RxOutput) {
        let mhz = |f: f64| format!("{:.6}", f / 1e6);
        let names = ["lower CW", "PSK (middle)", "upper CW"];
        out.tables.push(TableOut {
            key: "beacons".into(),
            title: "Beacons".into(),
            columns: ["beacon", "nominal MHz", "found", "apparent MHz", "SNR dB"]
                .map(String::from)
                .to_vec(),
            rows: (0..3)
                .map(|i| {
                    let b = &self.beacons[i];
                    vec![
                        names[i].into(),
                        mhz(b.nominal),
                        if b.found { "yes" } else { "no" }.into(),
                        if b.rf != 0.0 {
                            mhz(b.rf)
                        } else {
                            String::new()
                        },
                        format!("{:.1}", b.snr_db),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "signals".into(),
            title: "Narrowband signals".into(),
            columns: [
                "MHz", "width Hz", "level dB", "SNR dB", "what", "segment", "plan",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .signals
                .iter()
                .map(|s| {
                    let what = match s.beacon {
                        Some(0) => "lower CW beacon".into(),
                        Some(1) => "PSK beacon".into(),
                        Some(_) => "upper CW beacon".into(),
                        None if s.width < 200.0 => "carrier".into(),
                        None => click_tune(s.rf + 0.5 * s.width, s.width).1.to_string(),
                    };
                    vec![
                        mhz(s.rf),
                        format!("{:.0}", s.width),
                        format!("{:.1}", s.level_db),
                        format!("{:.1}", s.snr_db),
                        what,
                        segment_at(s.rf).map_or("", |g| g.name).into(),
                        plan_problem(s.rf, s.width),
                    ]
                })
                .collect(),
        });
        if self.wb_ok {
            out.tables.push(TableOut {
                key: "datv".into(),
                title: "DATV carriers".into(),
                columns: [
                    "MHz",
                    "IF MHz",
                    "-3 dB kHz",
                    "ksym/s",
                    "Es/N0 dB",
                    "quality",
                    "note",
                ]
                .map(String::from)
                .to_vec(),
                rows: self
                    .datv
                    .iter()
                    .map(|d| {
                        vec![
                            format!("{:.3}", d.rf / 1e6),
                            format!("{:.3}", d.iff / 1e6),
                            format!("{:.0}", d.bw3 / 1e3),
                            format!("{:.0}", d.sym / 1e3),
                            format!("{:.1}", d.snr_db),
                            datv_quality(d.snr_db as f64, false, false).into(),
                            if d.beacon {
                                "DATV beacon".into()
                            } else if d.looks_dvbs {
                                "DVB-S/S2".into()
                            } else {
                                String::new()
                            },
                        ]
                    })
                    .collect(),
            });
        }
    }

    /// One plain sentence on how reception is doing.
    pub fn plain_status(&self) -> String {
        if self.state == 0 {
            return "The narrowband transponder is outside the radio's band: tune to the whole downlink or the narrowband centre."
                .into();
        }
        if self.state == 1 && self.set.seed != 0.0 && !self.corr_valid {
            return format!(
                "Looking for the beacons. Meanwhile the {:.1} kHz LNB error remembered from last time is applied.",
                self.set.seed.abs() / 1e3
            );
        }
        if self.state == 1 {
            return "Looking for the two CW beacons. Check the dish points at QO-100 and the LO setting matches your LNB.".into();
        }
        let k = self.lnb_err.abs() / 1e3;
        let dir = if self.lnb_err < 0.0 { "low" } else { "high" };
        let held = if self.state == 3 {
            " Beacons lost for now: using the last correction."
        } else {
            ""
        };
        if !self.set.auto_corr {
            format!("Beacons found. The LNB is {k:.1} kHz {dir}; correction is off.{held}")
        } else if k < 0.05 {
            format!("Locked on the beacons. Your LNB is spot on.{held}")
        } else {
            format!(
                "Locked on the beacons. Your LNB runs {k:.1} kHz {dir}; every frequency is corrected for it.{held}"
            )
        }
    }
}

/// Runs of bins 6 dB over the floor (gaps under 600 Hz bridged): one signal each, its top found by a parabola.
pub(super) fn find_signals(nb: &[f32], f0: f64, bin: f64, floor: f32) -> Vec<Signal> {
    let n = nb.len();
    let thr = floor + 6.0;
    let gap = ((600.0 / bin) as usize).max(1);
    let mut out = Vec::new();
    let mut k = 0;
    while k < n && out.len() < 40 {
        if nb[k] < thr {
            k += 1;
            continue;
        }
        let (a, mut b, mut quiet) = (k, k, 0);
        for j in k + 1..n {
            if nb[j] >= thr {
                b = j;
                quiet = 0;
            } else {
                quiet += 1;
                if quiet > gap {
                    break;
                }
            }
        }
        let mut top = a;
        for j in a..=b {
            if nb[j] > nb[top] {
                top = j;
            }
        }
        let mut d = 0.0;
        if top > 0 && top < n - 1 {
            let (l, m, r) = (nb[top - 1] as f64, nb[top] as f64, nb[top + 1] as f64);
            let den = l - 2.0 * m + r;
            if den < 0.0 {
                d = (0.5 * (l - r) / den).clamp(-0.5, 0.5);
            }
        }
        let level = nb[top];
        let (mut wa, mut wb) = (top, top);
        while wa > a && nb[wa - 1] >= level - 6.0 {
            wa -= 1;
        }
        while wb < b && nb[wb + 1] >= level - 6.0 {
            wb += 1;
        }
        let rf = f0 + (top as f64 + d) * bin;
        let nom = [LOW_BEACON_HZ, PSK_BEACON_HZ, HIGH_BEACON_HZ];
        out.push(Signal {
            rf,
            width: (wb - wa + 1) as f64 * bin,
            level_db: level,
            snr_db: level - floor,
            beacon: (0..3).find(|&i| (rf - nom[i]).abs() < 1000.0),
        });
        k = b + 1;
    }
    out
}

/// Wide carriers of the whole-band spectrum (bin k at f0 + k * bin): smoothed runs 4 dB over the median floor; each one's plateau,
/// -3 dB width (taken as the symbol rate: a root-raised-cosine carrier is that wide at -3 dB), Es/N0 (the plateau over the floor)
/// and whether its top is flat (DVB-S / S2). (The C++ used specx::detect; this is a smaller measure of the same things.)
pub(super) fn find_datv(wb: &[f32], f0: f64, bin: f64) -> Vec<Datv> {
    let n = wb.len();
    if n < 64 {
        return Vec::new();
    }
    let h = 3usize;
    let sm: Vec<f32> = (0..n)
        .map(|k| {
            let (a, b) = (k.saturating_sub(h), (k + h).min(n - 1));
            wb[a..=b].iter().sum::<f32>() / (b - a + 1) as f32
        })
        .collect();
    let mut s = sm.clone();
    let floor = *s.select_nth_unstable_by(n / 2, f32::total_cmp).1;
    let thr = floor + 4.0;
    let mut out = Vec::new();
    let mut k = 0;
    while k < n {
        if sm[k] < thr {
            k += 1;
            continue;
        }
        let a = k;
        while k < n && sm[k] >= thr {
            k += 1;
        }
        let b = k - 1;
        if b - a < 4 {
            continue;
        }
        let mut v: Vec<f32> = sm[a..=b].to_vec();
        v.sort_by(|x, y| y.total_cmp(x));
        let plateau = v[v.len() / 4];
        let lvl = plateau - 3.0;
        let mut lo = a;
        while lo <= b && sm[lo] < lvl {
            lo += 1;
        }
        let mut hi = b;
        while hi > lo && sm[hi] < lvl {
            hi -= 1;
        }
        // the -3 dB edges by linear interpolation
        let edge = |i: usize, j: usize| -> f64 {
            let (y0, y1) = (sm[i] as f64, sm[j] as f64);
            if (y1 - y0).abs() < 1e-6 {
                0.0
            } else {
                ((lvl as f64 - y0) / (y1 - y0)).clamp(0.0, 1.0)
            }
        };
        let flo = if lo > 0 {
            lo as f64 - 1.0 + edge(lo - 1, lo)
        } else {
            lo as f64
        };
        let fhi = if hi + 1 < n {
            hi as f64 + edge(hi, hi + 1)
        } else {
            hi as f64
        };
        let bw3 = (fhi - flo) * bin;
        let inner = &wb[lo + (hi - lo) / 5..=hi - (hi - lo) / 5];
        let mean = inner.iter().sum::<f32>() / inner.len() as f32;
        let sd = (inner.iter().map(|x| (x - mean) * (x - mean)).sum::<f32>() / inner.len() as f32)
            .sqrt();
        let lin = 10f32.powf((plateau - floor) / 10.0) - 1.0;
        out.push(Datv {
            rf: f0 + 0.5 * (flo + fhi) * bin,
            iff: 0.0,
            bw3,
            sym: bw3,
            snr_db: 10.0 * lin.max(1e-3).log10(),
            looks_dvbs: (hi - lo) >= 8 && sd < 1.5,
            beacon: false,
        });
    }
    out
}
