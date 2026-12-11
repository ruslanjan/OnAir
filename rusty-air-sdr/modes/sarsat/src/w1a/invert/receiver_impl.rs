// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
            return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            )));
        }
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| rusty_air_sdr_core::Error::Format(format!("\"{value}\": not a number")))?;
        self.set_forced(v);
        Ok(())
    }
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
