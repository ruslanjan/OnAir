// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for SondeRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for part in iq.chunks(8192) {
            self.work.clear();
            self.work.extend(part.iter().map(|&x| clean(x)));
            let work = std::mem::take(&mut self.work);
            self.feed_search(&work);
            let t0 = self.t();
            let mut fixes = std::mem::take(&mut self.fixes);
            fixes.clear();
            self.ch.process(&work, t0, &mut fixes);
            self.n += work.len() as u64;
            for (k, f, a) in fixes.drain(..) {
                self.handle_fix(k, f, a, out);
            }
            self.fixes = fixes;
            self.work = work;
        }
    }

    fn status(&self) -> RxStatus {
        let t = self.t();
        let locked = t - self.last_decode_t < 5.0;
        let text = if locked {
            self.last_text.clone()
        } else if self.ch.present {
            format!("carrier at {:+.1} kHz, searching", self.ch.freq / 1000.0)
        } else {
            "no sonde".into()
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: (self.noise_var > 0.0).then_some(self.snr_db),
            text,
            decodes: self.frames_ok,
        }
    }

    fn reset(&mut self) {
        let keep = std::mem::take(&mut self.sondes);
        let (center, lband, only, tones) = (self.center, self.lband, self.only, self.tones);
        *self = SondeRx::new();
        self.sondes = keep;
        self.center = center;
        self.lband = lband;
        self.only = only;
        self.tones = tones;
        self.new_channel(0.0);
    }

    fn params(&self) -> Vec<Param> {
        let mut types = vec!["auto"];
        types.extend(Kind::ALL.iter().map(|k| k.name()));
        vec![
            Param::choice(
                "type",
                "Sonde type",
                self.only.map_or("auto", |k| k.name()),
                &types,
            ),
            Param::bool(
                "tones",
                "Symbols from tone energies (RS41, RS92, DFM, M10, M20)",
                self.tones,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "type" => {
                if value == "auto" {
                    self.only = None;
                } else {
                    self.only = Some(
                        Kind::from_name(value)
                            .ok_or_else(|| Error::Format(format!("unknown type {value}")))?,
                    );
                }
            }
            "tones" => {
                self.tones = match value {
                    "true" => true,
                    "false" => false,
                    _ => return Err(Error::Format(format!("\"{value}\": not true or false"))),
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        let f = self.ch.freq;
        self.new_channel(f);
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        self.center = if c.is_finite() { c } else { 0.0 };
        let lband = self.center > 1.0e9;
        if lband != self.lband {
            self.lband = lband;
            self.new_channel(0.0);
        }
    }
}
