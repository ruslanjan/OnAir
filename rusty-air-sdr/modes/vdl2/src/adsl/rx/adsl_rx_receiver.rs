// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for AdslRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.rebuild {
            self.setup();
        }
        for chunk in iq.chunks(32768) {
            let mut found = Vec::new();
            let mut bad = 0;
            for c in self.ch.iter_mut().filter(|c| c.on) {
                Self::process_chan(c, chunk, &mut found, &mut bad);
            }
            self.bad += bad;
            found.sort_by(|a, b| {
                a.t.total_cmp(&b.t)
                    .then((a.band as u8).cmp(&(b.band as u8)))
            });
            for f in found {
                self.on_packet(f, out);
            }
            self.samples += chunk.len() as u64;
            if self.samples >= self.next_table {
                self.next_table = self.samples + RATE as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let on: Vec<&str> = self
            .ch
            .iter()
            .filter(|c| c.on)
            .map(|c| c.band.name())
            .collect();
        let nf = self
            .ch
            .iter()
            .filter(|c| c.on && c.nf > 0.0)
            .map(|c| c.nf)
            .fold(0.0, f64::max);
        RxStatus {
            locked: self.now() - self.last_good < 30.0,
            level_db: if nf > 0.0 {
                (10.0 * nf.log10()) as f32
            } else {
                -120.0
            },
            snr_db: (self.decodes > 0).then_some(self.last_snr),
            text: format!(
                "{} aircraft; packets M0 {} M1 {} LDR {} HDR {}, {} bad; channels: {}",
                self.aircraft.len(),
                self.counts[0],
                self.counts[1],
                self.counts[2],
                self.counts[3],
                self.bad,
                if on.is_empty() {
                    "none in the capture".to_string()
                } else {
                    on.join(", ")
                }
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.rebuild = true;
        self.samples = 0;
        self.next_table = 0;
        self.aircraft.clear();
        self.last_good = -1e9;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::float(
            "expiry",
            "Forget aircraft after (s)",
            self.expiry,
            5.0,
            3600.0,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "expiry" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .ok()
                    .filter(|v: &f64| v.is_finite())
                    .ok_or_else(|| {
                        rusty_air_sdr_core::Error::Format(format!("\"{value}\" is not a number"))
                    })?;
                self.expiry = v.clamp(5.0, 3600.0);
                Ok(())
            }
            _ => Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }

    fn set_tuning(&mut self, center: rusty_air_sdr_core::Hz, offset: rusty_air_sdr_core::Hz) {
        if center.is_finite()
            && offset.is_finite()
            && (center != self.center || offset != self.offset)
        {
            self.center = center;
            self.offset = offset;
            self.rebuild = true;
        }
    }
}
