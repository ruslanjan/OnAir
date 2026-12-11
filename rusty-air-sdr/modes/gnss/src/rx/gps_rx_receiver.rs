// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for GpsRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        crate::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            let room = N - (self.n % N as u64) as usize;
            let len = room.min(iq.len() - i);
            self.buf.clear();
            self.buf.extend(iq[i..i + len].iter().map(|s| {
                if s.re.is_finite() && s.im.is_finite() && s.re.abs() < 1e6 && s.im.abs() < 1e6 {
                    *s
                } else {
                    Complex32::new(0.0, 0.0)
                }
            }));
            let buf = std::mem::take(&mut self.buf);
            self.chunk(&buf, out);
            self.buf = buf;
            i += len;
        }
    }

    fn status(&self) -> RxStatus {
        let tracked = self
            .channels
            .iter()
            .filter(|c| c.stage() >= Stage::Tracking)
            .count();
        let cn0: Vec<f64> = self
            .channels
            .iter()
            .map(|c| c.cn0)
            .filter(|v| v.is_finite())
            .collect();
        let text = match &self.fix {
            Some(f) => format!(
                "{tracked} tracked, {} in fix: {:.5} {:.5} {:.0} m, PDOP {:.1}",
                f.used, f.lat, f.lon, f.height, f.pdop
            ),
            None => format!(
                "{tracked} tracked, {} with ephemeris, no fix",
                self.channels
                    .iter()
                    .filter(|c| self.eph[usize::from(c.prn)].is_some())
                    .count()
            ),
        };
        RxStatus {
            locked: self.fix.is_some(),
            level_db: if self.noise_var > 0.0 {
                (10.0 * self.noise_var.log10()) as f32
            } else {
                -120.0
            },
            snr_db: (!cn0.is_empty())
                .then(|| (cn0.iter().fold(f64::MIN, |a, &b| a.max(b)) - 63.1) as f32),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let (mask, every, week, range) =
            (self.mask, self.fix_every, self.week_ref, self.acq.range_hz);
        *self = GpsRx::new();
        self.mask = mask;
        self.fix_every = every;
        self.week_ref = week;
        self.acq.range_hz = range;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float("mask", "Elevation mask (deg)", self.mask, 0.0, 45.0),
            Param::int(
                "fix_every",
                "Fix decode every (s)",
                self.fix_every as i64,
                1,
                3600,
            ),
            Param::float(
                "search_hz",
                "Doppler search half width (Hz)",
                self.acq.range_hz,
                1000.0,
                20_000.0,
            ),
            Param::int(
                "week",
                "A GPS week near today (for the 10 bit week)",
                i64::from(self.week_ref),
                2000,
                9999,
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
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| Error::Format(value.into()))?;
        match key {
            "mask" => self.mask = v,
            "fix_every" => self.fix_every = v as u64,
            "search_hz" => self.acq.range_hz = v,
            "week" => self.week_ref = v as u32,
            _ => {}
        }
        Ok(())
    }
}
