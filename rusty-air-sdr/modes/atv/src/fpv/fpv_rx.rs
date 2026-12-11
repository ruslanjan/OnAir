// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for FpvRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut scratch = std::mem::take(&mut self.scratch);
        let x: &[Complex32] = if sanitize(iq, &mut scratch) {
            &scratch
        } else {
            iq
        };
        let lv = power_db(x);
        self.level_db += 0.1 * (lv - self.level_db);
        self.t += x.len() as f64 / self.fs;
        self.spectrum(x, out);
        // discriminator: sync tip -1, white +1 (sync low)
        self.disc.clear();
        self.disc_c.clear();
        let k = (self.fs / (2.0 * PI) / self.dev_hz) as f32;
        for &z in x {
            let p = z * self.prev.conj();
            self.prev = z;
            let mut ph = if p.norm_sqr() > 0.0 {
                p.im.atan2(p.re)
            } else {
                0.0
            };
            // white is near the Nyquist frequency (+-8 MHz at 20 Msps): take the
            // turn nearest to the frequency of the samples before (no clicks)
            let r = self.ref_ph;
            ph += std::f32::consts::TAU * ((r - ph) / std::f32::consts::TAU).round();
            // no further than the deviation allows (a slip does not stay)
            let lim = 1.3 * std::f32::consts::PI;
            if ph > lim {
                ph -= std::f32::consts::TAU;
            } else if ph < -lim {
                ph += std::f32::consts::TAU;
            }
            self.ref_ph = 0.7 * ph + 0.3 * r;
            let d = ph * k;
            self.disc.push(d);
            self.disc_c.push(Complex32::new(d, 0.0));
        }
        self.scratch = scratch;
        // video: low-pass, 10 Msps
        let n = self.lp.len();
        self.v10.clear();
        for &d in &self.disc {
            self.hist[self.hpos] = d;
            self.hist[self.hpos + n] = d;
            self.hpos = (self.hpos + 1) % n;
            self.phase2 ^= 1;
            if self.phase2 == 0 {
                let w = &self.hist[self.hpos..self.hpos + n];
                let acc: f32 = self.lp.iter().zip(w).map(|(h, v)| h * v).sum();
                self.v10.push(acc);
            }
        }
        let v10 = std::mem::take(&mut self.v10);
        self.video.process(&v10);
        self.v10 = v10;
        // sound: the stronger subcarrier
        self.a.clear();
        self.b.clear();
        let disc_c = std::mem::take(&mut self.disc_c);
        self.snd[0].process(&disc_c, &mut self.a);
        self.snd[1].process(&disc_c, &mut self.b);
        self.disc_c = disc_c;
        let (l0, l1) = (self.snd[0].level_db, self.snd[1].level_db);
        let pick = if l1 >= l0 { 1 } else { 0 };
        self.sound_on = (l0 - l1).abs() > 10.0;
        self.sub_hz = if self.sound_on {
            [6.0e6, 6.5e6][pick]
        } else {
            0.0
        };
        if self.sound_on {
            let s = if pick == 0 { &self.a } else { &self.b };
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: s.iter().map(|v| v.clamp(-1.0, 1.0)).collect(),
            });
        }
        // pictures, about 8 a second
        let ev = self.video.take_events();
        let info = self.video.info();
        for (rgba, w, h) in ev.frames {
            self.frame_n += 1;
            if self.frame_n.is_multiple_of(3) {
                let title = format!("FPV {} {:.0} MHz", info.colour, self.centre / 1e6);
                out.images
                    .push(picture("video", &title, w, h, &rgba, 960, 4.0 / 3.0));
            }
        }
    }

    fn status(&self) -> RxStatus {
        let i = self.video.info();
        let mut text = if i.line_locked {
            format!(
                "{} {}",
                i.colour,
                if i.colour_on { "colour" } else { "no colour" }
            )
        } else {
            "no picture".to_owned()
        };
        if self.sound_on {
            text.push_str(&format!(", sound {:.1} MHz", self.sub_hz / 1e6));
        }
        let near = names_near(self.centre, 2e6);
        if !near.is_empty() {
            text.push_str(&format!(", {near}"));
        }
        RxStatus {
            locked: i.line_locked && i.field_locked,
            level_db: self.level_db,
            snr_db: i.line_locked.then_some(i.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.video.reset();
        for s in &mut self.snd {
            s.reset();
        }
        self.prev = Complex32::new(1.0, 0.0);
        self.present.clear();
        self.acc.iter_mut().for_each(|a| *a = 0.0);
        self.acc_n = 0;
        self.fft_buf.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "deviation",
                "Deviation (MHz, sync to white / 2)",
                self.dev_hz / 1e6,
                2.0,
                15.0,
            ),
            Param::float(
                "saturation",
                "Saturation",
                self.video.saturation as f64,
                0.0,
                3.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let v: f64 = value.trim().parse().unwrap_or(0.0);
        match key {
            "deviation" => self.dev_hz = v * 1e6,
            _ => self.video.saturation = v as f32,
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        if c.is_finite() && c > 0.0 {
            self.centre = c;
        }
    }
}
