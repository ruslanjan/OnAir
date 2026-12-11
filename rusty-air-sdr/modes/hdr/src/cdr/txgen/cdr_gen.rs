// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Generator for CdrGen {
    fn mode(&self) -> ModeId {
        super::super::ID
    }

    fn generate(&mut self, out: &mut [C]) {
        let w = 2.0 * PI * self.cfg.cfo_hz / FS;
        let mut done = 0;
        while done < out.len() {
            if self.qpos >= self.q.len() {
                self.q.clear();
                self.qpos = 0;
                self.tx.next_subframe(&mut self.q);
                for v in self.q.iter_mut() {
                    *v *= self.dig_amp;
                }
            }
            let k = (out.len() - done).min(self.q.len() - self.qpos);
            for i in 0..k {
                let mut v = self.q[self.qpos + i];
                if self.host {
                    let m = 0.6 * self.tone1.sin() + 0.4 * self.tone2.sin();
                    self.tone1 = (self.tone1 + 2.0 * PI * 1000.0 / FS) % (2.0 * PI);
                    self.tone2 = (self.tone2 + 2.0 * PI * 2300.0 / FS) % (2.0 * PI);
                    self.fm += 2.0 * PI * self.host_dev * m / FS;
                    if self.fm > PI {
                        self.fm -= 2.0 * PI;
                    } else if self.fm < -PI {
                        self.fm += 2.0 * PI;
                    }
                    let a = self.dig_amp * 10f32.sqrt();
                    v += C::new(a * self.fm.cos() as f32, a * self.fm.sin() as f32);
                }
                if w != 0.0 {
                    v *= C::new(self.ph.cos() as f32, self.ph.sin() as f32);
                    self.ph += w;
                    if self.ph > PI {
                        self.ph -= 2.0 * PI;
                    } else if self.ph < -PI {
                        self.ph += 2.0 * PI;
                    }
                }
                out[done + i] = v;
            }
            self.noise.add(&mut out[done..done + k], self.sigma);
            self.qpos += k;
            done += k;
        }
    }
}
