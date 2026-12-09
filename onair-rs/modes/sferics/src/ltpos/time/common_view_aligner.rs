// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl CommonViewAligner {
    pub fn set_ref(&mut self, r: RefTx) {
        self.reference = r;
    }
    pub fn reference(&self) -> &RefTx {
        &self.reference
    }
    pub fn period_ns(&self) -> f64 {
        if self.reference.baud > 0.0 {
            1e9 / self.reference.baud
        } else {
            0.0
        }
    }
    pub fn stations(&self) -> usize {
        self.st.len()
    }
    pub fn report(
        &mut self,
        station: u32,
        anchor_ns: i64,
        sigma_ns: f64,
        lat: f64,
        lon: f64,
        absolute: bool,
        pm: &PropModel,
    ) {
        let delay_ns = propagation_s(
            pm,
            geodesic_m(self.reference.lat, self.reference.lon, lat, lon).0,
        ) * 1e9;
        self.st.insert(
            station,
            CvSt {
                anchor_ns,
                sigma_ns,
                delay_ns,
                absolute,
            },
        );
    }
    /// (correction ns, its 1-sigma ns, tied to UTC) of a station.
    pub fn correction(&self, station: u32) -> Option<(f64, f64, bool)> {
        let s = self.st.get(&station)?;
        let t = self.period_ns();
        if !(t > 0.0) {
            return None;
        }
        let r0 = self.st.values().next()?.anchor_ns;
        let phase = |s: &CvSt| (s.anchor_ns.wrapping_sub(r0) as f64) % t;
        let mut e = Cd::default();
        let mut s_e = 0.0;
        let mut n_abs = 0;
        for v in self.st.values().filter(|v| v.absolute) {
            let th = 2.0 * PI * (phase(v) - v.delay_ns) / t;
            e += Cd::new(th.cos(), th.sin());
            s_e += v.sigma_ns * v.sigma_ns;
            n_abs += 1;
        }
        let mut ep = 0.0;
        if n_abs > 0 {
            ep = e.arg() / (2.0 * PI) * t;
            s_e = s_e.sqrt() / n_abs as f64;
        }
        let corr = if s.absolute {
            0.0
        } else {
            wrap_period(ep + s.delay_ns - phase(s), t)
        };
        let prop = 2e-4 * s.delay_ns;
        let sg = if s.absolute {
            s.sigma_ns
        } else {
            (s.sigma_ns * s.sigma_ns + s_e * s_e + prop * prop).sqrt()
        };
        Some((corr, sg, n_abs > 0))
    }
}
