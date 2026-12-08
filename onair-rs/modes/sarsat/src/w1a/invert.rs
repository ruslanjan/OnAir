// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice inversion scrambler (port of `core/src/w1a/w1a_voice.cpp`): detector, descrambler and the speech-like test signal.
//!
//! Full-band frequency inversion maps an audio frequency f to fc - f. The detector measures the long-term spectrum of the voiced
//! frames of the narrow-FM audio and fits it to the long-term average speech spectrum, as heard and flipped about every candidate
//! fc. Where the flipped spectrum fits, the audio is inverted again (a mixer at fc and a low-pass) and played; with a forced
//! carrier (the `carrier_hz` setting) that one is used. One decode each time inverted speech is found (or the carrier changes).
//! Split-band inversion and rolling-code scramblers are not covered.

use super::{Fir, RATE, Up4};
use crate::util::Rng;
use onair_core::{
    AudioBlock, Complex32, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use std::f64::consts::PI;

const FRAME: usize = 240;
const BINS: usize = 97;
const BIN_HZ: f64 = 50.0;

/// The long-term average speech spectrum template (dB, telephone-band speech).
fn ltass(f: f64) -> f64 {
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

fn pearson(a: &[f64], b: &[f64]) -> f64 {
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

pub struct InvertReceiver {
    mode: ModeId,
    win: Vec<f32>,
    cs: Vec<f32>,
    sn: Vec<f32>,
    frame: [f32; FRAME],
    fill: usize,
    /// Samples of the frame with no change of phase at all (no input, a steady carrier, a stuck converter).
    dead: usize,
    p: [f64; BINS],
    nspec: [f64; BINS],
    aw: f64,
    n_init: bool,
    floor: f64,
    active: u64,
    since_eval: u32,
    inverted: bool,
    fc: f64,
    pend_fc: f64,
    confirm: u32,
    forced: f64,
    prev: Complex32,
    dc: f32,
    ph: f64,
    snr: f64,
    corr_c: f64,
    corr_i: f64,
    judged: u64,
    speech: bool,
    db: Vec<f64>,
    lpf: Fir,
    lpf_cut: f64,
    state: u8,
    last_mode: u8,
    found: u64,
    up: Up4,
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

    fn analyse(&mut self, out: &mut RxOutput) {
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

    fn db_at(&self, f: f64) -> f64 {
        let f = f.abs().min((BINS - 1) as f64 * BIN_HZ - 1.0);
        let u = f / BIN_HZ;
        let i = u as usize;
        let fr = u - i as f64;
        (1.0 - fr) * self.db[i] + fr * self.db[i + 1]
    }

    fn fit(&self, fc: f64, f0: f64, f1: f64) -> f64 {
        let (mut q, mut t) = (Vec::new(), Vec::new());
        let mut f = f0;
        while f <= f1 && (fc <= 0.0 || f <= fc) {
            q.push(self.db_at(if fc > 0.0 { fc - f } else { f }));
            t.push(ltass(f));
            f += 50.0;
        }
        if q.len() < 20 { -2.0 } else { pearson(&q, &t) }
    }

    fn evaluate(&mut self, out: &mut RxOutput) {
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

impl Receiver for InvertReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut a = Vec::with_capacity(iq.len());
        for &x in iq {
            let z = if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                Complex32::default()
            };
            let mut d = (z * self.prev.conj()).arg() * (RATE / (2.0 * PI * 2500.0)) as f32;
            self.prev = z;
            if !d.is_finite() {
                d = 0.0;
            }
            if d.abs() < 1e-6 {
                self.dead += 1;
            }
            self.dc += 0.002 * (d - self.dc);
            let d = (d - self.dc).clamp(-2.0, 2.0);
            self.frame[self.fill] = d;
            self.fill += 1;
            if self.fill == FRAME {
                self.analyse(out);
                self.fill = 0;
            }
            let fc_use = if self.forced > 0.0 {
                self.forced
            } else if self.inverted {
                self.fc
            } else {
                0.0
            };
            let want = if fc_use > 0.0 {
                fc_use.min(3400.0)
            } else {
                3400.0
            };
            if (want - self.lpf_cut).abs() > 1.0 {
                self.lpf_cut = want;
                self.lpf = Fir::new(want, 161, RATE);
            }
            if fc_use > 0.0 {
                self.ph += 2.0 * PI * fc_use / RATE;
                if self.ph > 2.0 * PI {
                    self.ph -= 2.0 * PI;
                }
                a.push(self.lpf.process(d * 2.0 * self.ph.cos() as f32) * 0.5);
            } else {
                a.push(self.lpf.process(d) * 0.5);
            }
        }
        if !a.is_empty() {
            let mut s = Vec::with_capacity(a.len() * 4);
            self.up.push(&a, &mut s);
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: s,
            });
        }
    }
    fn status(&self) -> RxStatus {
        let text = if self.forced > 0.0 {
            format!(
                "Inversion: descrambling with the carrier you set, {:.0} Hz",
                self.forced
            )
        } else if self.inverted {
            format!(
                "Inversion: inverted speech, carrier {:.0} Hz, descrambled",
                self.fc
            )
        } else if self.speech {
            "Inversion: speech, not inverted".to_string()
        } else if self.active > 0 {
            "Inversion: voice activity, no speech spectrum yet".to_string()
        } else {
            "Inversion: searching".to_string()
        };
        RxStatus {
            locked: self.state == 2,
            level_db: -200.0,
            snr_db: Some(self.snr as f32),
            text,
            decodes: self.found,
        }
    }
    fn reset(&mut self) {
        let (mode, forced) = (self.mode, self.forced);
        *self = InvertReceiver::new(mode);
        self.forced = forced;
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::float(
            "carrier_hz",
            "Inversion carrier (Hz, 0 automatic)",
            self.forced,
            0.0,
            4800.0,
        )]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "carrier_hz" {
            return Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            )));
        }
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| onair_core::Error::Format(format!("\"{value}\": not a number")))?;
        self.set_forced(v);
        Ok(())
    }
}

/// Test generator options.
#[derive(Clone, Debug)]
pub struct InvertOptions {
    pub seed: u64,
    pub seconds: f64,
    /// 0: clear speech.
    pub invert_hz: f64,
    pub deviation_hz: f64,
}

impl Default for InvertOptions {
    fn default() -> Self {
        InvertOptions {
            seed: 1,
            seconds: 12.0,
            invert_hz: 3000.0,
            deviation_hz: 2500.0,
        }
    }
}

/// 12 kHz speech-like audio, 300 - 3000 Hz, peak 0.5 (simulated speech: voiced syllables on five vowels, pauses, fricatives).
pub fn gen_speech_like(o: &InvertOptions) -> Vec<f32> {
    let n = (o.seconds * RATE) as usize;
    let mut x = vec![0f32; n];
    let mut rng = Rng::new(o.seed.wrapping_mul(2_654_435_761).wrapping_add(1));
    const V: [[f64; 3]; 5] = [
        [730.0, 1090.0, 2440.0],
        [270.0, 2290.0, 3010.0],
        [300.0, 870.0, 2240.0],
        [530.0, 1840.0, 2480.0],
        [570.0, 840.0, 2410.0],
    ];
    let bw = [90.0, 110.0, 160.0];
    let wt = [1.0, 0.55, 0.3];
    let mut pos = 0usize;
    let (mut phi, mut hp) = (0.0f64, 0.0f64);
    let f0base = rng.range(105.0, 190.0);
    while pos < n {
        let pause = rng.uniform() < 0.15;
        let len = (rng.range(0.14, 0.26) * RATE) as usize;
        if pause {
            pos += (rng.range(0.2, 0.45) * RATE) as usize;
            continue;
        }
        let v = (rng.range(0.0, 5.0) as usize) % 5;
        let f0a = f0base * rng.range(0.9, 1.15);
        let f0b = f0a * rng.range(0.85, 1.12);
        let amp = rng.range(0.6, 1.0);
        for i in 0..len.min(n - pos) {
            let u = i as f64 / len as f64;
            let f0 = f0a + (f0b - f0a) * u;
            let env = (PI * u).sin();
            phi += 2.0 * PI * f0 / RATE;
            if phi > 2.0 * PI {
                phi -= 2.0 * PI;
            }
            let mut s = 0.0;
            let mut k = 1;
            while k as f64 * f0 < 3200.0 {
                let f = k as f64 * f0;
                let mut g = 0.04;
                for j in 0..3 {
                    let dd = (f - V[v][j]) / bw[j];
                    g += wt[j] / (1.0 + dd * dd);
                }
                s += g / k as f64 * (k as f64 * phi).cos();
                k += 1;
            }
            x[pos + i] += (amp * env * s * 0.15) as f32;
        }
        pos += len;
        if rng.uniform() < 0.35 {
            let fl = (rng.range(0.05, 0.1) * RATE) as usize;
            for i in 0..fl.min(n.saturating_sub(pos)) {
                let nz = rng.gauss();
                let d = nz - hp;
                hp = nz;
                x[pos + i] += (0.12 * (PI * i as f64 / fl as f64).sin() * d * 0.5) as f32;
            }
            pos += fl;
        }
    }
    let mut hi = Fir::new(3000.0, 255, RATE);
    let mut lo = Fir::new(300.0, 255, RATE);
    let dly = hi.delay();
    let mut y = vec![0f32; n];
    for i in 0..n + dly {
        let s = if i < n { x[i] } else { 0.0 };
        let (a, b) = (hi.process(s), lo.process(s));
        if i >= dly {
            y[i - dly] = a - b;
        }
    }
    let pk = y.iter().fold(1e-6f32, |m, v| m.max(v.abs()));
    for v in &mut y {
        *v = *v / pk * 0.5;
    }
    y
}

/// f -> fc - f (the scrambler; the same operation descrambles).
pub fn invert_audio(x: &[f32], fc: f64) -> Vec<f32> {
    let mut lp = Fir::new(fc.min(3400.0), 161, RATE);
    let dly = lp.delay();
    let mut y = vec![0f32; x.len()];
    let mut ph = 0.0f64;
    for i in 0..x.len() + dly {
        let s = if i < x.len() {
            x[i] * 2.0 * ph.cos() as f32
        } else {
            0.0
        };
        ph += 2.0 * PI * fc / RATE;
        if ph > 2.0 * PI {
            ph -= 2.0 * PI;
        }
        let o = lp.process(s);
        if i >= dly {
            y[i - dly] = o;
        }
    }
    y
}

/// Inverted speech-like audio on a narrow-FM carrier at 0 Hz.
pub fn gen_invert(o: &InvertOptions) -> Vec<Complex32> {
    let mut a = gen_speech_like(o);
    if o.invert_hz > 0.0 {
        a = invert_audio(&a, o.invert_hz);
    }
    let mut ph = 0.0f64;
    a.iter()
        .map(|&v| {
            ph += 2.0 * PI * o.deviation_hz * v as f64 * 2.0 / RATE;
            if ph > PI {
                ph -= 2.0 * PI;
            } else if ph < -PI {
                ph += 2.0 * PI;
            }
            Complex32::new(0.5 * ph.cos() as f32, 0.5 * ph.sin() as f32)
        })
        .collect()
}
