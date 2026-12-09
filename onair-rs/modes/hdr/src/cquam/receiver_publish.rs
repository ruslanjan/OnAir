// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl CquamReceiver {
    pub(super) fn publish(&mut self, out: &mut RxOutput) {
        let mut t = CquamTelemetry {
            state: if !self.locked {
                0
            } else if self.stereo_now {
                2
            } else {
                1
            },
            cfo_hz: self.omega * FS / (2.0 * PI),
            snr_db: self.snr_db as f32,
            level_db: self.lvl_dbfs as f32,
            blocks_ok: self.ok_blocks,
            blocks_bad: self.bad_blocks,
            stereo: self.stereo_now && self.stereo_mode != 1,
            pilot_seen: self.pilot_seen,
            pilot_db: self.pilot_ratio_db as f32,
            pilot_pct: (self.pilot_amp * 100.0) as f32,
            lock_quality: self.cos_phi as f32,
            mod_pct: self.mod_out * 100.0,
            noise_db: self.noise_db as f32,
            q_spec_db: self.q_spec.to_vec(),
            ..Default::default()
        };
        if self.lr_n > 0 {
            self.left_db = (10.0 * (self.l_pow / self.lr_n as f64 + 1e-20).log10()) as f32;
            self.right_db = (10.0 * (self.r_pow / self.lr_n as f64 + 1e-20).log10()) as f32;
        }
        self.l_pow = 0.0;
        self.r_pow = 0.0;
        self.lr_n = 0;
        t.left_db = self.left_db;
        t.right_db = self.right_db;
        let width = if self.m_pow > 1e-9 && self.q_pow > 0.0 {
            10.0 * (self.q_pow / self.m_pow).log10()
        } else {
            -200.0
        };
        self.q_pow = 0.0;
        self.m_pow = 0.0;
        t.width_db = if self.stereo_now {
            width as f32
        } else {
            -200.0
        };
        if t.state != self.last_state {
            // one decode per change of the station's state
            let what = match t.state {
                0 => "carrier lost",
                1 => "AM carrier locked (mono)",
                _ => "C-QUAM stereo: 25 Hz pilot found",
            };
            if t.state != 0 || self.last_state != 0 {
                self.decodes += 1;
                out.decodes.push(
                    Decode::new(ID, what)
                        .field("carrier offset Hz", format!("{:+.1}", t.cfo_hz))
                        .field("C/N dB", format!("{:.1}", t.snr_db))
                        .field("pilot %", format!("{:.1}", t.pilot_pct)),
                );
            }
            self.last_state = t.state;
        }
        out.tables.push(TableOut {
            key: "cquam".into(),
            title: "AM stereo".into(),
            columns: vec!["Item".into(), "Value".into()],
            rows: vec![
                vec!["State".into(), summary(&t)],
                vec!["Carrier level".into(), format!("{:.1} dBFS", t.level_db)],
                vec!["Noise".into(), format!("{:.1} dBFS", t.noise_db)],
                vec![
                    "Pilot".into(),
                    format!(
                        "{:.1} dB over its neighbours, {:.1} %",
                        t.pilot_db, t.pilot_pct
                    ),
                ],
                vec![
                    "Pilot checks".into(),
                    format!("{} found, {} missed", t.blocks_ok, t.blocks_bad),
                ],
                vec!["Lock quality".into(), format!("{:.3}", t.lock_quality)],
                vec![
                    "Left / right".into(),
                    format!("{:.1} / {:.1} dBFS", t.left_db, t.right_db),
                ],
                vec!["Width (L-R / L+R)".into(), format!("{:.1} dB", t.width_db)],
                vec!["Modulation peak".into(), format!("{:.0} %", t.mod_pct)],
            ],
        });
        self.tel = t;
    }
}

impl Receiver for CquamReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.pcm.clear();
        for &v in iq {
            let v = clean(v);
            let v = Complex32::new(v.re.clamp(-2.0, 2.0), v.im.clamp(-2.0, 2.0));
            self.noise_feed(v);
            self.proc(v, out);
        }
        let pcm = std::mem::take(&mut self.pcm);
        push_audio(out, FS as u32, 2, &pcm);
        self.pcm = pcm;
        self.pcm.clear();
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.tel.state > 0,
            level_db: self.tel.level_db,
            snr_db: (self.tel.state > 0).then_some(self.tel.snr_db),
            text: summary(&self.tel),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.clear_state();
    }

    fn params(&self) -> Vec<Param> {
        let m = ["auto", "mono", "stereo"][self.stereo_mode.clamp(0, 2) as usize];
        vec![
            Param::choice("stereo", "Stereo", m, &["auto", "mono", "stereo"]),
            Param::float("width", "Audio bandwidth (Hz)", self.width, 3000.0, 10000.0),
            Param::bool("squelch", "Squelch", self.sq_on),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        match key {
            "stereo" => {
                self.stereo_mode = match value {
                    "mono" => 1,
                    "stereo" => 2,
                    _ => 0,
                }
            }
            "width" => {
                self.width = value.trim().parse().unwrap_or(5000.0);
                if (self.width.clamp(3000.0, 10000.0) - self.fir_width).abs() > 0.5 {
                    self.design_fir();
                }
            }
            _ => self.sq_on = value == "true",
        }
        Ok(())
    }
}

/// The AM stereo test signal: one station with left and right tones (440 and 660 Hz, 0.35 each), the 25 Hz pilot at 5 %, over noise.
pub struct CquamGen {
    /// 0 C-QUAM stereo, 1 plain AM (mono, no pilot), 2 noise only.
    pub kind: i32,
    pub left_off: bool,
    pub(super) car_hz: f64,
    pub(super) fade_depth: f64,
    pub(super) fade_hz: f64,
    pub(super) tone_l: f64,
    pub(super) sigma: f32,
    pub(super) t: f64,
    pub(super) ph: f64,
    pub(super) noise: Noise,
}

impl Default for CquamGen {
    fn default() -> Self {
        Self::new()
    }
}

impl CquamGen {
    pub fn new() -> Self {
        Self::with(0, false, 0.0, 30.0, 0.0)
    }

    /// `snr_db`: the carrier over the noise in 10 kHz; `cfo_hz` the carrier offset; `fade_depth` 0 .. 0.95.
    pub fn with(kind: i32, left_off: bool, cfo_hz: f64, snr_db: f64, fade_depth: f64) -> Self {
        let a = SYNTH_AMP;
        let n10 = if snr_db >= 99.0 {
            0.0
        } else {
            a * a / 10f64.powf(snr_db / 10.0)
        };
        CquamGen {
            kind: kind.clamp(0, 2),
            left_off,
            car_hz: cfo_hz,
            fade_depth: fade_depth.clamp(0.0, 0.95),
            fade_hz: 0.5,
            tone_l: 440.0,
            sigma: (n10 * RATE / 10000.0 / 2.0).sqrt() as f32,
            t: 0.0,
            ph: 0.0,
            noise: Noise::new(11),
        }
    }
}

impl Generator for CquamGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let dt = 1.0 / RATE;
        let a = SYNTH_AMP;
        let step = 2.0 * PI * self.car_hz * dt;
        for o in out.iter_mut() {
            let (mut zr, mut zi) = (0.0, 0.0);
            if self.kind != 2 {
                let t = self.t;
                let l = if self.left_off {
                    0.0
                } else {
                    0.35 * (2.0 * PI * self.tone_l * t).sin()
                };
                let r = 0.35 * (2.0 * PI * self.tone_l * 1.5 * t + 0.7).sin();
                let m = l + r;
                let q = if self.kind == 0 {
                    (l - r) + PILOT_DEPTH * (2.0 * PI * 25.0 * t).sin()
                } else {
                    0.0
                };
                let fade = if self.fade_depth > 0.0 {
                    1.0 - self.fade_depth * (0.5 - 0.5 * (2.0 * PI * self.fade_hz * t).cos())
                } else {
                    1.0
                };
                zr = (1.0 + m) * a * fade;
                zi = q * a * fade;
            }
            let (c, s) = (self.ph.cos(), self.ph.sin());
            *o = Complex32::new((zr * c - zi * s) as f32, (zr * s + zi * c) as f32);
            self.ph += step;
            if self.ph > PI {
                self.ph -= 2.0 * PI;
            } else if self.ph < -PI {
                self.ph += 2.0 * PI;
            }
            self.t += dt;
            if self.t >= 1000.0 {
                self.t -= 1000.0;
            }
        }
        let sigma = self.sigma;
        self.noise.add(out, sigma);
    }
}
