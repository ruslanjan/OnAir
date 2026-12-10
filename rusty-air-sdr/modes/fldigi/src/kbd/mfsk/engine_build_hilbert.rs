// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl MfskEngine {
    pub(super) fn build_hilbert(&mut self) {
        let d = (HILBERT / 2) as i64;
        self.hil = (0..HILBERT as i64)
            .map(|k| {
                let m = k - d;
                if m % 2 == 0 {
                    0.0
                } else {
                    2.0 / (PI * m as f64) * (0.54 + 0.46 * (PI * m as f64 / (d + 1) as f64).cos())
                }
            })
            .collect();
        self.hbuf = vec![0.0; HILBERT];
        self.bp_buf = vec![0.0; BP];
        self.design_bp(self.centre);
    }

    pub(super) fn design_bp(&mut self, centre: f64) {
        let bw = self.bw();
        let m = (0.5 * bw).max(60.0);
        let fs = self.p.fs as f64;
        let fl = (centre - bw / 2.0 - m).max(30.0);
        let fh = (centre + bw / 2.0 + m).min(fs / 2.0 - 30.0);
        let d = (BP / 2) as i64;
        self.bp_taps = (0..BP)
            .map(|n| {
                let k = n as i64 - d;
                let w = 0.54 - 0.46 * (2.0 * PI * n as f64 / (BP - 1) as f64).cos();
                let h = if k == 0 {
                    2.0 * (fh - fl) / fs
                } else {
                    ((2.0 * PI * fh * k as f64 / fs).sin() - (2.0 * PI * fl * k as f64 / fs).sin())
                        / (PI * k as f64)
                };
                (h * w) as f32
            })
            .collect();
    }

    pub(super) fn analytic(&mut self, v0: f32) {
        self.bp_buf[self.bp_pos] = v0;
        let mut v = 0.0f32;
        for k in 0..BP {
            v += self.bp_taps[k] * self.bp_buf[(self.bp_pos + BP - k) % BP];
        }
        self.bp_pos = (self.bp_pos + 1) % BP;
        self.pzr = self.zr;
        self.pzi = self.zi;
        self.hbuf[self.hpos] = v;
        let mut im = 0.0;
        for k in 0..HILBERT {
            im += self.hil[k] * self.hbuf[(self.hpos + HILBERT - k) % HILBERT] as f64;
        }
        let d = HILBERT / 2;
        self.zr = self.hbuf[(self.hpos + HILBERT - d) % HILBERT] as f64;
        self.zi = im;
        self.hpos = (self.hpos + 1) % HILBERT;
    }
}

impl Engine for MfskEngine {
    fn feed(&mut self, x: &[f32]) {
        let mut tmp = std::mem::take(&mut self.tmp);
        let clean = |v: f32| {
            if v.is_finite() {
                v.clamp(-1e3, 1e3)
            } else {
                0.0
            }
        };
        if let Some(r) = self.rs.as_mut() {
            tmp.clear();
            let c: Vec<f32> = x.iter().map(|&v| clean(v)).collect();
            r.process(&c, &mut tmp);
            for &v in &tmp {
                self.sample(v);
            }
        } else {
            for &v in x {
                self.sample(clean(v));
            }
        }
        self.tmp = tmp;
    }
    fn reset(&mut self) {
        self.pic_state = PIC_NONE;
        self.st.busy = false;
        self.build();
    }
    fn set_centre(&mut self, hz: f64) {
        self.centre = hz;
        self.pic_state = PIC_NONE;
        self.st.busy = false;
        self.build();
    }
    fn bandwidth(&self) -> f64 {
        self.bw()
    }
    fn st(&mut self) -> &mut EngineOut {
        &mut self.st
    }
    fn st_ref(&self) -> &EngineOut {
        &self.st
    }
}
