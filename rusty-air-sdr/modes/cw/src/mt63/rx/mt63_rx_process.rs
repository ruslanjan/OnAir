// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Mt63Rx {
    /// 8 kHz samples (the caller cuts the stream into fixed pieces).
    pub fn process(&mut self, x: &[Complex32]) {
        for &v in x {
            self.ring[(self.n8 as usize) & (RING - 1)] = v;
            self.fft_in.push(v);
            if self.fft_in.len() >= N {
                self.spectrum_frame();
                self.fft_in.drain(..HOP);
            }
            self.n8 += 1;
            if !self.locked {
                continue;
            }
            let m = v * Complex32::from_polar(1.0, -self.theta as f32);
            self.theta += 2.0 * PI * self.fc_mix / FS;
            if self.theta > 2.0 * PI {
                self.theta -= 2.0 * PI;
            }
            if let Some(o) = self.dec8.push(m) {
                self.yr.push(o);
            }
        }
        while self.locked
            && self.next_start + (FFT as i64) + EL < self.yr_base + self.yr.len() as i64
        {
            self.symbol();
        }
        if self.locked && self.yr.len() > 16384 {
            let keep = self.next_start - 2 * SYM_SEP as i64 - EL - 4 - self.yr_base;
            if keep > 0 {
                self.yr.drain(..keep as usize);
                self.yr_base += keep;
            }
        }
        if !self.locked {
            if self.cooldown > 0.0 {
                self.cooldown -= x.len() as f64 / FS;
            } else if self.since_search >= 8 && self.n8 > (RING / 2) as i64 {
                self.since_search = 0;
                let c = self.search();
                if c.bw != 0 && c.contrast > 2.0 {
                    self.try_sync(c);
                }
            }
        }
    }
}
