// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The long-term average speech spectrum template (dB, telephone-band speech).
pub(super) fn ltass(f: f64) -> f64 {
    if f < 300.0 {
        return -3.0 - 22.0 * (300.0 - f) / 150.0;
    }
    if f < 500.0 {
        return -3.0 * (500.0 - f) / 200.0;
    }
    let mut v = -7.0 * (f / 500.0).log2();
    if f > 3000.0 {
        v -= 20.0 * (f - 3000.0) / 200.0;
    }
    v
}

pub(super) fn pearson(a: &[f64], b: &[f64]) -> f64 {
    let n = a.len() as f64;
    let ma = a.iter().sum::<f64>() / n;
    let mb = b.iter().sum::<f64>() / n;
    let (mut sab, mut saa, mut sbb) = (0.0, 0.0, 0.0);
    for (x, y) in a.iter().zip(b) {
        sab += (x - ma) * (y - mb);
        saa += (x - ma) * (x - ma);
        sbb += (y - mb) * (y - mb);
    }
    if saa > 0.0 && sbb > 0.0 {
        sab / (saa * sbb).sqrt()
    } else {
        0.0
    }
}

impl InvertReceiver {
    pub fn new(mode: ModeId) -> Self {
        InvertReceiver {
            mode,
            win: (0..FRAME)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / FRAME as f64).cos()) as f32)
                .collect(),
            cs: (0..FRAME)
                .map(|i| (2.0 * PI * i as f64 / FRAME as f64).cos() as f32)
                .collect(),
            sn: (0..FRAME)
                .map(|i| (2.0 * PI * i as f64 / FRAME as f64).sin() as f32)
                .collect(),
            frame: [0.0; FRAME],
            fill: 0,
            dead: 0,
            p: [0.0; BINS],
            nspec: [0.0; BINS],
            aw: 0.0,
            n_init: false,
            floor: 1e9,
            active: 0,
            since_eval: 0,
            inverted: false,
            fc: 0.0,
            pend_fc: 0.0,
            confirm: 0,
            forced: 0.0,
            prev: Complex32::new(1.0, 0.0),
            dc: 0.0,
            ph: 0.0,
            snr: 0.0,
            corr_c: 0.0,
            corr_i: 0.0,
            judged: 0,
            speech: false,
            db: Vec::new(),
            lpf: Fir::new(3400.0, 161, RATE),
            lpf_cut: 3400.0,
            state: 0,
            last_mode: 0,
            found: 0,
            up: Up4::default(),
        }
    }

    /// The carrier for descrambling (Hz), 0 automatic.
    pub fn set_forced(&mut self, fc: f64) {
        self.forced = if fc.is_finite() {
            fc.clamp(0.0, 4800.0)
        } else {
            0.0
        };
    }

    /// The carrier found (Hz), 0 while no inverted speech is found.
    pub fn carrier_hz(&self) -> f64 {
        if self.inverted { self.fc } else { 0.0 }
    }

    pub(super) fn analyse(&mut self, out: &mut RxOutput) {
        let e: f64 = self.frame.iter().map(|&v| (v as f64) * (v as f64)).sum();
        // Not in the C++: a dead frame (no input, a steady carrier) does not lower the floor. Taken as the floor, it made FM noise
        // after it look like voiced frames, whose rising spectrum fits inverted speech. It still counts as a quiet frame.
        let dead = std::mem::take(&mut self.dead) > FRAME / 10 || e < 1e-6;
        if !dead {
            self.floor = e.min(self.floor * 1.003 + 1e-9);
        }
        let act = !dead && e > 1.5 * self.floor && e > 0.02;
        let quiet = dead || e < 1.2 * self.floor;
        if act || quiet {
            let mut pw = [0.0f64; BINS];
            for (k, pk) in pw.iter_mut().enumerate() {
                let (mut re, mut im) = (0.0f64, 0.0f64);
                for i in 0..FRAME {
                    let j = (k * i) % FRAME;
                    let v = (self.frame[i] * self.win[i]) as f64;
                    re += v * self.cs[j] as f64;
                    im -= v * self.sn[j] as f64;
                }
                *pk = re * re + im * im;
            }
            if act {
                for k in 0..BINS {
                    self.p[k] = self.p[k] * 0.997 + pw[k];
                }
                self.aw = self.aw * 0.997 + 1.0;
                self.active += 1;
                self.snr = 0.9 * self.snr + 0.1 * 10.0 * (e / self.floor.max(1e-9)).log10();
            } else {
                for k in 0..BINS {
                    self.nspec[k] = if self.n_init {
                        0.97 * self.nspec[k] + 0.03 * pw[k]
                    } else {
                        pw[k]
                    };
                }
                self.n_init = true;
            }
        }
        self.since_eval += 1;
        if self.since_eval >= 25 {
            self.since_eval = 0;
            self.evaluate(out);
        }
    }

    pub(super) fn db_at(&self, f: f64) -> f64 {
        let f = f.abs().min((BINS - 1) as f64 * BIN_HZ - 1.0);
        let u = f / BIN_HZ;
        let i = u as usize;
        let fr = u - i as f64;
        (1.0 - fr) * self.db[i] + fr * self.db[i + 1]
    }

    pub(super) fn fit(&self, fc: f64, f0: f64, f1: f64) -> f64 {
        let (mut q, mut t) = (Vec::new(), Vec::new());
        let mut f = f0;
        while f <= f1 && (fc <= 0.0 || f <= fc) {
            q.push(self.db_at(if fc > 0.0 { fc - f } else { f }));
            t.push(ltass(f));
            f += 50.0;
        }
        if q.len() < 20 { -2.0 } else { pearson(&q, &t) }
    }

    pub(super) fn evaluate(&mut self, out: &mut RxOutput) {
        if self.active < 60 || !self.n_init || self.snr < 1.0 {
            self.speech = false;
            return;
        }
        let mut pn = [0.0f64; BINS];
        let mut tot = 0.0;
        for k in 0..BINS {
            pn[k] = (self.p[k] - self.aw * self.nspec[k]).max(0.003 * self.p[k]);
            tot += pn[k];
        }
        if !(tot > 0.0) || !tot.is_finite() {
            return;
        }
        self.db = pn
            .iter()
            .map(|v| 10.0 * (v / tot + 1e-12).log10())
            .collect();
        let cc = self.fit(0.0, 450.0, 2700.0);
        let (mut best, mut best_fc) = (-2.0f64, 0.0f64);
        let mut fc = 2700.0;
        while fc <= 3700.0 {
            let c = self.fit(fc, 450.0, 2700.0);
            if c > best {
                best = c;
                best_fc = fc;
            }
            fc += 25.0;
        }
        let clear = cc >= 0.45 && cc > best + 0.1;
        let inv = best >= 0.45 && best > cc + 0.1;
        if inv {
            let (mut eb, mut ef) = (-2.0f64, best_fc);
            let mut fc = 2700.0;
            while fc <= 3700.0 {
                let c = self.fit(fc, 150.0, 3450.0);
                if c > eb {
                    eb = c;
                    ef = fc;
                }
                fc += 25.0;
            }
            best_fc = ef;
            let mut mid: Vec<f64> = self.db[10..=40].to_vec();
            mid.sort_by(|a, b| a.total_cmp(b));
            let rf = mid[mid.len() / 2];
            let top = (11..=BINS - 2)
                .rev()
                .find(|&k| self.db[k] > rf - 12.0 && self.db[k + 1] > rf - 30.0)
                .unwrap_or(0);
            let edge_fc = (top + 1) as f64 * BIN_HZ + 300.0;
            if top > 0 && (edge_fc - ef).abs() < 450.0 {
                best_fc = 0.5 * (edge_fc + ef);
            }
        }
        self.corr_c = cc;
        self.corr_i = best;
        self.judged += 1;
        self.speech = clear || inv;
        if inv {
            if self.inverted && (best_fc - self.fc).abs() <= 100.0 {
                self.fc = 0.8 * self.fc + 0.2 * best_fc;
                self.confirm += 1;
            } else if (best_fc - self.pend_fc).abs() <= 100.0 {
                self.confirm += 1;
                if self.confirm >= 2 {
                    self.inverted = true;
                    self.fc = best_fc;
                }
            } else {
                self.confirm = 1;
            }
            self.pend_fc = best_fc;
            self.state = if self.inverted { 2 } else { 1 };
            if self.inverted && self.last_mode != 2 {
                self.last_mode = 2;
                self.found += 1;
                out.decodes.push(
                    Decode::new(
                        self.mode,
                        format!(
                            "Inverted speech, carrier about {:.0} Hz: descrambled",
                            self.fc
                        ),
                    )
                    .field("scrambling", "full-band inversion (f to fc - f)")
                    .field("carrier_hz", format!("{:.0}", self.fc))
                    .field("fit_as_heard", format!("{:.2}", self.corr_c))
                    .field("fit_inverted", format!("{:.2}", self.corr_i)),
                );
            }
        } else if clear {
            self.confirm = 0;
            self.inverted = false;
            self.state = 1;
            self.last_mode = 1;
        } else {
            self.state = 1;
        }
    }
}
