// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Iridium test signal (port of `core/src/iridium/iridium_gen.cpp`): the satellites of a simple Iridium constellation model
// (66 satellites, 6 planes, 780 km, 86.4 degrees) seen from Dubai, each sending ring alerts (IRA) on the simplex channels,
// broadcast (IBC) and sync (ISY) bursts on its broadcast channel, pager messages (MSG), ACARS and SafetyCast in short burst
// data (IDA) and voice-like traffic bursts, with the Doppler shift and rate of its pass. DQPSK at 25 ksym/s, root raised cosine 0.4.

use super::*;

pub(super) fn tx_taps() -> &'static Vec<f32> {
    static T: OnceLock<Vec<f32>> = OnceLock::new();
    T.get_or_init(|| {
        let g = (OS as f32).sqrt();
        rrc_taps(OS as f64, RRC_ALPHA, 5)
            .into_iter()
            .map(|v| v * g)
            .collect()
    })
}

impl Shaped {
    pub(super) fn end_sec(&self) -> f64 {
        self.ts + (self.s.len() - self.delay) as f64 / FSB
    }
}

pub(super) fn shape(b: &TestBurst) -> Shaped {
    let sym = burst_symbols(&b.bits, b.downlink, b.preamble);
    let h = tx_taps();
    let l = h.len();
    let mut s = vec![C::default(); sym.len() * OS + l];
    for (k, &q) in sym.iter().enumerate() {
        let p = PT[q as usize] * b.amplitude;
        for i in 0..l {
            s[k * OS + i] += p * h[i];
        }
    }
    Shaped {
        s,
        delay: (l - 1) / 2,
        ts: b.start_sec,
        f: b.freq_hz,
        dr: b.doppler_rate,
        phase: b.phase,
    }
}

pub(super) fn render(sh: &Shaped, t0: f64, dt: f64, out: &mut [C]) {
    let t_beg = sh.ts - sh.delay as f64 / FSB;
    let t_end = sh.ts + (sh.s.len() as f64 - 3.0 - sh.delay as f64) / FSB;
    let i0 = (((t_beg - t0) / dt).ceil() as i64).max(0);
    let i1 = (((t_end - t0) / dt).floor() as i64).min(out.len() as i64 - 1);
    if i1 < i0 {
        return;
    }
    let tau0 = t0 + i0 as f64 * dt - sh.ts;
    let phi0 = sh.phase + 2.0 * PI * (sh.f * tau0 + 0.5 * sh.dr * tau0 * tau0);
    let mut ph = (phi0.cos(), phi0.sin());
    let a = 2.0 * PI * (sh.f * dt + sh.dr * tau0 * dt + 0.5 * sh.dr * dt * dt);
    let mut step = (a.cos(), a.sin());
    let c = 2.0 * PI * sh.dr * dt * dt;
    let chirp = (c.cos(), c.sin());
    let du = dt * FSB;
    let mut u = tau0 * FSB + sh.delay as f64;
    let s = &sh.s;
    for i in i0..=i1 {
        let k = u as i64;
        let x = (u - k as f64) as f32;
        let v = if k >= 1 && (k as usize) + 2 < s.len() {
            let k = k as usize;
            let w = lagrange4(x);
            s[k - 1] * w[0] + s[k] * w[1] + s[k + 1] * w[2] + s[k + 2] * w[3]
        } else if k >= 0 && (k as usize) + 1 < s.len() {
            s[k as usize] * (1.0 - x) + s[k as usize + 1] * x
        } else {
            C::default()
        };
        out[i as usize] += v * C::new(ph.0 as f32, ph.1 as f32);
        ph = (ph.0 * step.0 - ph.1 * step.1, ph.0 * step.1 + ph.1 * step.0);
        step = (
            step.0 * chirp.0 - step.1 * chirp.1,
            step.0 * chirp.1 + step.1 * chirp.0,
        );
        if (i - i0) & 4095 == 4095 {
            let m = (ph.0 * ph.0 + ph.1 * ph.1).sqrt();
            ph = (ph.0 / m, ph.1 / m);
            let m = (step.0 * step.0 + step.1 * step.1).sqrt();
            step = (step.0 / m, step.1 / m);
        }
        u += du;
    }
}

/// Renders bursts into a buffer (adds to it); sample i is at t0 + i / (rate (1 + sro_ppm 1e-6)).
pub fn render_bursts(bursts: &[TestBurst], rate: f64, t0: f64, out: &mut [C], sro_ppm: f64) {
    let dt = 1.0 / (rate * (1.0 + sro_ppm * 1e-6));
    for b in bursts {
        render(&shape(b), t0, dt, out);
    }
}

pub(super) fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(super) fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(super) fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

pub(super) fn sat_ecef(p: i32, s: i32, t: f64) -> V3 {
    let a = RE + ALT_KM;
    let n = (MU / (a * a * a)).sqrt();
    let raan = (RAAN0 + p as f64 * 31.6).to_radians();
    let inc = 86.4f64.to_radians();
    let u = (s as f64 * 360.0 / 11.0 + p as f64 * 360.0 / 22.0).to_radians() + n * t;
    let x = a * (raan.cos() * u.cos() - raan.sin() * u.sin() * inc.cos());
    let y = a * (raan.sin() * u.cos() + raan.cos() * u.sin() * inc.cos());
    let z = a * u.sin() * inc.sin();
    let th = WE * t;
    [x * th.cos() + y * th.sin(), -x * th.sin() + y * th.cos(), z]
}

pub(super) fn observer() -> V3 {
    let (la, lo) = (OBS_LAT.to_radians(), OBS_LON.to_radians());
    [
        RE * la.cos() * lo.cos(),
        RE * la.cos() * lo.sin(),
        RE * la.sin(),
    ]
}

pub(super) fn range_km(p: i32, s: i32, t: f64) -> f64 {
    norm(sub(sat_ecef(p, s, t), observer()))
}

pub(super) fn elevation(p: i32, s: i32, t: f64) -> f64 {
    let o = observer();
    let r = sub(sat_ecef(p, s, t), o);
    (dot(r, o) / (norm(r) * norm(o))).asin().to_degrees()
}

/// All satellites above `min_elev` seen from Dubai at time t (seconds of the model), highest first.
pub fn sky(t: f64, min_elev: f64, carrier_hz: f64) -> Vec<SkySat> {
    let mut v = Vec::new();
    for p in 0..6 {
        for s in 0..11 {
            let el = elevation(p, s, t);
            if el < min_elev {
                continue;
            }
            let e = sat_ecef(p, s, t);
            let dop = |tt: f64| {
                -carrier_hz * (range_km(p, s, tt + 0.5) - range_km(p, s, tt - 0.5)) / CLIGHT
            };
            v.push(SkySat {
                id: 2 + p * 16 + s,
                elev_deg: el,
                lat: e[2].atan2(e[0].hypot(e[1])).to_degrees(),
                lon: e[1].atan2(e[0]).to_degrees(),
                alt_km: norm(e) - RE,
                doppler_hz: dop(t),
                doppler_rate: (dop(t + 1.0) - dop(t - 1.0)) / 2.0,
            });
        }
    }
    v.sort_by(|a, b| {
        b.elev_deg
            .partial_cmp(&a.elev_deg)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    v
}

/// The start time in the model for this seed and number of satellites.
pub fn sky_start(seed: u32, n_sats: usize) -> f64 {
    let period = 2.0 * PI * ((RE + ALT_KM).powi(3) / MU).sqrt();
    let base = (seed % 64) as f64 * 97.0;
    let (mut best_t, mut best_n) = (base, 0usize);
    let mut t = base;
    while t < base + period {
        let n = [0.0, 30.0, 60.0]
            .iter()
            .map(|d| sky(t + d, 3.0, 1626e6).len())
            .min()
            .unwrap_or(0);
        if n >= n_sats {
            return t;
        }
        if n > best_n {
            best_n = n;
            best_t = t;
        }
        t += 5.0;
    }
    best_t
}

pub(super) fn destination(lat: f64, lon: f64, d_km: f64, brg: f64) -> (f64, f64) {
    let (p1, l1, d) = (lat.to_radians(), lon.to_radians(), d_km / RE);
    let p2 = (p1.sin() * d.cos() + p1.cos() * d.sin() * brg.cos()).asin();
    let l2 = l1 + (brg.sin() * d.sin() * p1.cos()).atan2(d.cos() - p1.sin() * p2.sin());
    let mut lon2 = l2.to_degrees();
    lon2 -= 360.0 * (lon2 / 360.0).round();
    (p2.to_degrees(), lon2)
}

/// 48 spot beams in rings around the sub-point (3, 9, 15, 21 beams): a stand-in for the real beam pattern.
pub(super) fn beam_centre(s: &SkySat, heading: f64, beam: i32) -> (f64, f64) {
    const CNT: [i32; 4] = [3, 9, 15, 21];
    const RAD: [f64; 4] = [300.0, 900.0, 1500.0, 2100.0];
    let (mut ring, mut idx) = (0usize, beam);
    while ring < 3 && idx >= CNT[ring] {
        idx -= CNT[ring];
        ring += 1;
    }
    let brg = heading + 2.0 * PI * idx as f64 / CNT[ring] as f64 + ring as f64 * 0.3;
    destination(s.lat, s.lon, RAD[ring], brg)
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            esn0_db: 24.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            n_sats: 3,
            seed: 0,
            voice: true,
            doppler: true,
            sbd: true,
            centre_hz: 1626.25e6,
        }
    }
}
