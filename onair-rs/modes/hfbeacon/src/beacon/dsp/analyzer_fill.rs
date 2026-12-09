// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Analyzer {
    pub fn fill(&self) -> HfbTelemetry {
        let mut t = HfbTelemetry {
            configured: self.configured,
            now_utc: if self.fi > 0 {
                self.t_of(self.fi - 1)
            } else {
                self.t_start
            },
            span_lo_hz: self.center - 0.4 * self.rate,
            span_hi_hz: self.center + 0.4 * self.rate,
            channels: self.meas.len(),
            power_db: self.power_db,
            ..HfbTelemetry::default()
        };
        let now = t.now_utc;
        let mut in_span = vec![false; self.list.len()];
        for m in &self.meas {
            for &bi in &m.bs {
                in_span[bi] = true;
            }
        }
        t.bands = BAND_NAMES
            .iter()
            .map(|n| HfbBand {
                name: n,
                best_km: f64::NAN,
                ..HfbBand::default()
            })
            .collect();
        for (i, b) in self.list.iter().enumerate() {
            let s = &self.stat[i];
            let hold = match b.kind {
                Kind::Ncdxf => 200.0,
                Kind::Letter => 60.0,
                Kind::Dashes => 90.0,
                Kind::Carrier => 20.0,
            };
            let heard = s.last_heard > 0.0 && now - s.last_heard < hold && s.conf > 0;
            let mut o = HfbState {
                in_span: in_span[i],
                heard,
                last_heard: s.last_heard,
                conf: if heard {
                    s.conf
                } else if s.last_energy > 0.0 && now - s.last_energy < 20.0 {
                    1
                } else {
                    0
                },
                snr: s.snr,
                steps: if heard { s.steps } else { 0 },
                step_snr: if heard { s.step_snr } else { [f32::NAN; 4] },
                note: s.note.clone(),
                dist_km: f64::NAN,
                bearing: f64::NAN,
                ..HfbState::default()
            };
            let (mut b1, mut b24) = (f32::NAN, f32::NAN);
            for p in s.hist.iter().filter(|p| p.heard) {
                if b24.is_nan() || p.snr > b24 {
                    b24 = p.snr;
                }
                if now - p.t < 3600.0 && (b1.is_nan() || p.snr > b1) {
                    b1 = p.snr;
                }
            }
            if heard {
                if b1.is_nan() || s.snr > b1 {
                    b1 = s.snr;
                }
                if b24.is_nan() || s.snr > b24 {
                    b24 = s.snr;
                }
            }
            o.best1h = b1;
            o.best24h = b24;
            o.spark = s
                .hist
                .iter()
                .skip(s.hist.len().saturating_sub(48))
                .map(|p| p.snr)
                .collect();
            if let Some((la, lo)) = self.obs {
                let (km, br) = great_circle(la, lo, b.lat, b.lon);
                o.dist_km = km;
                o.bearing = br;
            }
            let bd = &mut t.bands[band_index_of(b.khz)];
            bd.total += 1;
            if o.in_span {
                bd.in_span += 1;
            }
            if o.heard {
                bd.heard += 1;
                t.heard_now += 1;
                if o.dist_km.is_finite() && (bd.best_km.is_nan() || o.dist_km > bd.best_km) {
                    bd.best_km = o.dist_km;
                }
            }
            t.beacons.push(o);
        }
        if let Some(s) = self.sel.and_then(|i| self.stat.get(i)) {
            t.history = s.hist.iter().copied().collect();
        }
        t
    }
}
