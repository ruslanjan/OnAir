// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// * Scanner: averaged spectra (about 60 Hz bins); the 2 s carrier that opens every message is a line over the noise.
// * Slot (up to 6): one message, mixed to 0 Hz and CIC-decimated to 9.6 kHz. The carrier frequency from the carrier (lag
//   products on a 16-sample average), a root raised cosine matched filter, the preamble and marker found by correlation in six
//   pieces (phase, frequency, level, timing), then offset QPSK with a carrier loop and a Gardner timing loop, soft Viterbi, the
//   Reed-Solomon frames and the CRC. A message is output only with every frame decoded and the CRC good.

use super::*;

impl HrdcpReceiver {
    pub(super) fn step_slot(&mut self, si: usize, r: &[i8], out: &mut RxOutput) {
        let s = &mut self.slots[si];
        if s.state == 2 {
            return;
        }
        if !s.have_f {
            if (s.z.len() as f64) < 0.46 * s.rs {
                return;
            }
            Self::estimate_carrier(s);
        }
        Self::filter_to(s);
        if s.state == 0 {
            let have = s.z.len() as f64 / s.rs;
            if (s.tries == 0 && have >= 2.6) || (s.tries == 1 && have >= 4.5) {
                s.tries += 1;
                if !Self::find_marker(s, r) && s.tries >= 2 {
                    self.fail(si, false);
                    return;
                }
            }
        }
        let s = &mut self.slots[si];
        if s.state == 1 {
            match Self::demod(s) {
                Ok(Some(d)) => self.finish(si, &d, out),
                Ok(None) => {}
                Err(()) => self.fail(si, true),
            }
        }
    }

    pub(super) fn process_slots(&mut self, x: &[Complex32], r: &[i8], out: &mut RxOutput) {
        for si in 0..self.slots.len() {
            let s = &mut self.slots[si];
            if s.state == 2 {
                continue;
            }
            for &v in x {
                let y = v * s.ph;
                s.ph *= s.rot;
                s.renorm += 1;
                if s.renorm >= 2048 {
                    s.renorm = 0;
                    s.ph /= s.ph.norm();
                    s.dph /= s.dph.norm();
                }
                if let Some(mut zz) = s.cic.push(y) {
                    if s.have_f {
                        zz *= s.dph;
                        s.dph *= s.drot;
                    }
                    s.z.push(zz);
                }
            }
            self.step_slot(si, r, out);
        }
        self.slots.retain(|s| s.state != 2);
    }

    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "hrdcp_platforms".into(),
            title: "Meteosat HRDCP platforms".into(),
            columns: [
                "Address",
                "Messages",
                "Channel",
                "Sequence",
                "SNR dB",
                "Last message",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .plats
                .iter()
                .map(|p| {
                    vec![
                        proto::address_hex(p.address),
                        p.count.to_string(),
                        if p.channel > 0 {
                            p.channel.to_string()
                        } else {
                            "-".into()
                        },
                        p.sequence.to_string(),
                        format!("{:.1}", p.snr_db),
                        p.last.clone(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for HrdcpReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.lock_hold
            .count(self.ok_n, iq.len() as f64 / self.rate.max(1.0));
        let r = hp::ref_symbols();
        for chunk in iq.chunks(65536) {
            let x: Vec<Complex32> = chunk
                .iter()
                .map(|v| {
                    if v.re.is_finite() && v.im.is_finite() {
                        *v
                    } else {
                        Complex32::default()
                    }
                })
                .collect();
            for (i, &v) in x.iter().enumerate() {
                self.fr[self.fill] = v * self.win[self.fill];
                self.fill += 1;
                if self.fill == self.n {
                    self.fill = 0;
                    let mut t = self.fr.clone();
                    self.fft.forward(&mut t);
                    for (a, v) in self.acc.iter_mut().zip(&t) {
                        *a += v.norm_sqr() as f64;
                    }
                    self.frames += 1;
                    if self.frames >= self.m {
                        self.frames = 0;
                        self.time_sec = (self.n_in + i as u64 + 1) as f64 / self.rate;
                        self.spectrum_done();
                    }
                }
            }
            self.n_in += x.len() as u64;
            self.time_sec = self.n_in as f64 / self.rate;
            self.process_slots(&x, &r, out);
        }
        if self.dirty {
            self.dirty = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let best = self
            .slots
            .iter()
            .map(|s| s.snr)
            .fold(None, |a: Option<f32>, v| Some(a.map_or(v, |a| a.max(v))));
        let text = if self.ok_n == 0 && self.slots.is_empty() {
            "Meteosat HRDCP: no platform heard".to_string()
        } else {
            let rx = self.slots.iter().filter(|s| s.state == 1).count();
            format!(
                "Meteosat HRDCP: {} messages from {} platforms, {} receiving{}",
                self.ok_n,
                self.plats.len(),
                rx,
                if self.last_text.is_empty() {
                    String::new()
                } else {
                    format!("; last {}", self.last_text)
                }
            )
        };
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: self.noise_db,
            snr_db: best,
            text,
            decodes: self.ok_n,
        }
    }

    fn reset(&mut self) {
        self.slots.clear();
        self.cands.clear();
        self.ignore.clear();
        self.fill = 0;
        self.frames = 0;
        self.acc.fill(0.0);
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::float(
            "threshold_db",
            "Carrier threshold (dB)",
            self.thr_db,
            6.0,
            25.0,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "threshold_db" {
            return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            )));
        }
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| rusty_air_sdr_core::Error::Format(format!("\"{value}\": not a number")))?;
        if !v.is_finite() {
            return Err(rusty_air_sdr_core::Error::Format(format!(
                "\"{value}\": not a number"
            )));
        }
        self.thr_db = v.clamp(6.0, 25.0);
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.centre = center + offset;
    }
}
