// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for HfdlRx {
    fn mode(&self) -> ModeId {
        crate::HFDL
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.setup();
        self.buf.clear();
        self.buf.extend(iq.iter().map(|&v| clean(v)));
        let e: f64 = self
            .buf
            .iter()
            .step_by(16)
            .map(|v| v.norm_sqr() as f64)
            .sum();
        self.level = db(e / self.buf.len().div_ceil(16) as f64);
        let x = if let Some(r) = &mut self.rs {
            r.process(&self.buf, &mut self.tmp);
            std::mem::take(&mut self.tmp)
        } else {
            std::mem::take(&mut self.buf)
        };
        let mut bursts = std::mem::take(&mut self.bursts);
        let t0 = self.chans_t0;
        let mut found: Vec<(f64, Burst)> = Vec::new();
        for c in self.chans.iter_mut() {
            bursts.clear();
            c.feed(&x, t0, &mut bursts);
            let dial = c.dial;
            found.extend(bursts.drain(..).map(|b| (dial, b)));
        }
        self.bursts = bursts;
        self.n_in += x.len() as u64;
        if self.rs.is_some() {
            self.tmp = x;
        } else {
            self.buf = x;
        }
        // in time order, whatever the channel
        found.sort_by(|a, b| a.1.t_start.total_cmp(&b.1.t_start));
        for (dial, b) in found {
            self.handle(dial, b, out);
        }
        let now = self.now();
        if now >= self.next_report {
            self.next_report = now + REPORT_SEC;
            let e = self.expiry;
            self.aircraft.retain(|a| now - a.last <= e);
            self.report(now, out);
        }
    }
    fn status(&self) -> RxStatus {
        let now = self.now();
        let locked = now - self.last_good < 120.0;
        RxStatus {
            locked,
            level_db: self.level,
            snr_db: locked.then_some(self.snr),
            text: format!(
                "{} channels, {} ground stations, {} aircraft, {} with position, {} good / {} bad bursts",
                self.chans.len(),
                self.stations.values().filter(|s| s.squitters > 0).count(),
                self.aircraft.len(),
                self.aircraft.iter().filter(|a| a.pos.is_some()).count(),
                self.good,
                self.bad
            ),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.rebuild = true;
        if let Some(r) = &mut self.rs {
            r.reset();
        }
        self.last_good = -1e9;
        self.last_burst = -1e9;
    }
    fn params(&self) -> Vec<Param> {
        let ch: Vec<String> = self
            .want
            .iter()
            .map(|f| format!("{:.0}", f / 1e3))
            .collect();
        vec![
            Param::text(
                "channels",
                "Channels (kHz, empty: every station channel in band)",
                &ch.join(" "),
            ),
            Param::float(
                "expiry_s",
                "Aircraft leave the table after (s)",
                self.expiry,
                60.0,
                7.0 * 86400.0,
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> rusty_air_sdr_core::Result<()> {
        match key {
            "channels" => {
                let mut v = Vec::new();
                for t in value.split([' ', ',', ';']).filter(|t| !t.is_empty()) {
                    match t.parse::<f64>() {
                        Ok(k) if k.is_finite() && (1000.0..=30000.0).contains(&k) => {
                            v.push(k * 1e3)
                        }
                        _ => {
                            return Err(rusty_air_sdr_core::Error::Format(format!(
                                "\"{t}\": not a frequency in kHz (1000 to 30000)"
                            )));
                        }
                    }
                }
                self.set_channels(&v);
                Ok(())
            }
            "expiry_s" => {
                self.params()[1].kind.check(value)?;
                self.expiry = value.trim().parse().unwrap_or(self.expiry);
                Ok(())
            }
            _ => Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }
    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        if f.is_finite() && f > 0.0 && (f - self.center).abs() > 0.5 {
            self.center = f;
            self.rebuild = true;
        }
    }
}
