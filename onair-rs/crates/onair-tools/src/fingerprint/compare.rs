// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl WidePsd {
    pub const N: usize = 8192;

    pub fn new(rate: f64, memory_sec: f64) -> WidePsd {
        let n = Self::N;
        let rate = if rate > 0.0 && rate.is_finite() {
            rate
        } else {
            1.0
        };
        let seg_t = n as f64 / rate;
        WidePsd {
            rate,
            alpha: (-seg_t / memory_sec.max(seg_t)).exp(),
            win: (0..n)
                .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos())
                .collect(),
            p: vec![0.0; n],
            discard: 0,
            skip_seg: (rate / n as f64 / 150.0).floor().max(1.0) as usize,
            last_pow: 0.0,
            norm: 0.0,
            acc: Vec::with_capacity(n),
            segs: 0,
        }
    }
    pub fn ready(&self) -> bool {
        self.segs > 0
    }
    pub fn bin_hz(&self) -> f64 {
        self.rate / Self::N as f64
    }
    pub fn add(&mut self, x: &[Cf]) {
        let n = Self::N;
        let mut i = 0;
        while i < x.len() {
            if self.discard > 0 {
                let d = self.discard.min(x.len() - i);
                self.discard -= d;
                i += d;
                continue;
            }
            let take = (n - self.acc.len()).min(x.len() - i);
            self.acc.extend_from_slice(&x[i..i + take]);
            i += take;
            if self.acc.len() < n {
                continue;
            }
            let pw = self.acc.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n as f64;
            let jump = self.last_pow > 0.0 && (pw - self.last_pow).abs() > 0.25 * self.last_pow;
            self.last_pow = pw;
            if jump || !pw.is_finite() {
                self.acc.clear();
                self.discard = (self.skip_seg - 1) * n;
                continue;
            }
            let wp: f64 = self.win.iter().map(|w| w * w).sum();
            let mut b: Vec<Cd> = self
                .acc
                .iter()
                .zip(&self.win)
                .map(|(v, w)| Cd::new(v.re as f64 * w, v.im as f64 * w))
                .collect();
            fft(&mut b, false);
            let a = self.alpha;
            self.norm = a * self.norm + (1.0 - a);
            for (k, v) in b.iter().enumerate() {
                let d = &mut self.p[(k + n / 2) % n];
                *d = a * *d + (1.0 - a) * v.norm_sqr() / wp;
            }
            self.segs += 1;
            self.acc.clear();
            self.discard = (self.skip_seg - 1) * n;
        }
    }
    /// Fills the spur fields of `f`. `occ_bw_hz`: the width of the signal
    /// itself around the carrier.
    pub fn spurs(&self, carrier_offset_hz: f64, occ_bw_hz: f64, f: &mut Features) {
        let n = Self::N as i64;
        f.spurs.clear();
        f.image_dbc = 99.0;
        f.spur_valid = false;
        f.rx_offset_hz = carrier_offset_hz;
        if self.segs == 0 || self.norm <= 0.0 {
            return;
        }
        let p: Vec<f64> = self.p.iter().map(|v| v / self.norm).collect();
        let bh = self.bin_hz();
        let kc = (carrier_offset_hz / bh).round() as i64 + n / 2;
        let occ = ((occ_bw_hz / 2.0 / bh).ceil() as i64).max(2);
        if kc - occ < 2 || kc + occ >= n - 2 {
            return;
        }
        let at = |k: i64| p[k.clamp(0, n - 1) as usize];
        let pc: f64 = (kc - occ..=kc + occ).map(at).sum();
        if pc <= 0.0 {
            return;
        }
        let bl = 64i64;
        let nbk = n / bl;
        let fl: Vec<f64> = (0..nbk)
            .map(|b| {
                let v: Vec<f64> = (b * bl..(b + 1) * bl)
                    .filter(|&k| k < kc - occ - 4 || k > kc + occ + 4)
                    .map(at)
                    .collect();
                if v.is_empty() { 0.0 } else { pct(&v, 50.0) }
            })
            .collect();
        let floor_at = |k: i64| fl[(k / bl).clamp(0, nbk - 1) as usize];
        let sum7 = |k: i64| (-3..=3).map(|j| at(k + j)).sum::<f64>() - 7.0 * floor_at(k);
        let kimg = n - kc;
        if (kimg - kc).abs() > occ + 8 {
            let mut best = kimg;
            for j in -2..=2 {
                if at(kimg + j) > at(best) {
                    best = kimg + j;
                }
            }
            let s = sum7(best);
            if s > 7.0 * floor_at(best) * 3.0 {
                f.image_dbc = 10.0 * (s / pc).log10();
            }
        }
        let mut cand: Vec<(i64, f64)> = Vec::new();
        for k in 4..n - 4 {
            if (k - kc).abs() <= occ + 4 || (k - n / 2).abs() <= 4 || (k - kimg).abs() <= 3 {
                continue;
            }
            if (-3..=3).any(|j| at(k + j) > at(k)) || at(k) < floor_at(k) * 10.0 {
                continue;
            }
            let s = sum7(k);
            if s <= 0.0 {
                continue;
            }
            let dbc = 10.0 * (s / pc).log10();
            if dbc > -85.0 {
                cand.push((k, dbc));
            }
        }
        cand.sort_by(|a, b| b.1.total_cmp(&a.1));
        for &(k, dbc) in cand.iter().take(6) {
            let (l0, l1, l2) = (
                (at(k - 1) + 1e-30).ln(),
                (at(k) + 1e-30).ln(),
                (at(k + 1) + 1e-30).ln(),
            );
            let den = l0 - 2.0 * l1 + l2;
            let dk = if den.abs() > 1e-9 {
                (0.5 * (l0 - l2) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            f.spurs.push(Spur {
                off_hz: ((k - kc) as f64 + dk) * bh,
                dbc,
            });
        }
        f.spur_valid = true;
    }
}

impl Default for MatchOptions {
    fn default() -> Self {
        MatchOptions { cfo_tol_hz: 3.0 }
    }
}

fn abs_hz(a: &Features) -> f64 {
    (a.tuned_hz + a.cfo_hz) / (1.0 + a.rx_ppm * 1e-6)
}

/// Similarity of two fingerprints of the same kind.
pub fn compare(a: &Features, b: &Features, mo: &MatchOptions) -> Match {
    let mut m = Match::default();
    if !a.valid || !b.valid || a.kind != b.kind {
        return m;
    }
    let add = |m: &mut Match, name: &str, diff: f64, tol: f64, w: f64| {
        let d = diff.abs() / tol;
        let d = if d.is_finite() { d } else { 10.0 };
        m.parts.push(Part {
            name: name.into(),
            d,
            w,
        });
    };
    add(
        &mut m,
        "carrier offset",
        abs_hz(a) - abs_hz(b),
        mo.cfo_tol_hz.max(3.0 * a.cfo_std_hz.hypot(b.cfo_std_hz)),
        3.0,
    );
    if a.pilot && b.pilot {
        add(
            &mut m,
            "pilot frequency",
            a.pilot_err_hz - b.pilot_err_hz,
            0.05,
            3.0,
        );
        add(
            &mut m,
            "pilot level",
            a.pilot_dev_hz - b.pilot_dev_hz,
            0.04 * a.pilot_dev_hz.max(b.pilot_dev_hz) + 30.0,
            1.5,
        );
        add(
            &mut m,
            "pilot jitter",
            a.pilot_jitter_deg - b.pilot_jitter_deg,
            1.5 + 0.3 * a.pilot_jitter_deg.max(b.pilot_jitter_deg),
            1.0,
        );
    }
    if a.carrier_only && b.carrier_only && a.duration_s.min(b.duration_s) > 0.3 {
        add(
            &mut m,
            "warm-up drift",
            a.drift_hz_per_s - b.drift_hz_per_s,
            1.0 + 0.3 * a.drift_hz_per_s.abs().max(b.drift_hz_per_s.abs()),
            1.5,
        );
    }
    if !a.carrier_only && !b.carrier_only {
        add(
            &mut m,
            "deviation",
            a.dev_p95_hz - b.dev_p95_hz,
            0.5 * a.dev_p95_hz.max(b.dev_p95_hz) + 1.0,
            0.5,
        );
        if a.tilt_valid && b.tilt_valid {
            add(
                &mut m,
                "pre-emphasis",
                a.tilt_db_oct - b.tilt_db_oct,
                3.0,
                0.5,
            );
        }
    }
    for k in 0..4 {
        if a.hum[k] <= 0.0 && b.hum[k] <= 0.0 {
            continue;
        }
        let fl = if a.kind == Kind::Am { 0.05 } else { 0.5 };
        let da = 20.0 * (a.hum[k].max(fl) / fl).log10();
        let db = 20.0 * (b.hum[k].max(fl) / fl).log10();
        add(&mut m, "mains hum", da - db, 6.0, 0.7);
    }
    if a.transient && b.transient {
        add(
            &mut m,
            "rise time",
            (a.rise_us.max(1.0) / b.rise_us.max(1.0)).ln(),
            0.35,
            2.0,
        );
        add(
            &mut m,
            "overshoot",
            a.overshoot_pct - b.overshoot_pct,
            8.0,
            0.7,
        );
        add(
            &mut m,
            "start-up chirp",
            a.chirp_hz - b.chirp_hz,
            25.0 + 0.25 * a.chirp_hz.abs().max(b.chirp_hz.abs()),
            1.5,
        );
        add(
            &mut m,
            "settling",
            a.settle_ms - b.settle_ms,
            2.0 + 0.4 * a.settle_ms.max(b.settle_ms),
            1.5,
        );
    }
    if a.spur_valid && b.spur_valid {
        let (mut sd, mut cnt) = (0.0, 0);
        for (p, q) in [(a, b), (b, a)] {
            for s in p.spurs.iter().filter(|s| s.dbc >= -60.0) {
                sd += match q.spurs.iter().find(|t| (s.off_hz - t.off_hz).abs() < 400.0) {
                    Some(t) => ((s.dbc - t.dbc).abs() / 4.0).powi(2),
                    None => 9.0,
                };
                cnt += 1;
            }
        }
        if cnt > 0 {
            m.parts.push(Part {
                name: "spurs".into(),
                d: (sd / cnt as f64).sqrt(),
                w: 2.0,
            });
        }
        if a.image_dbc < 90.0
            && b.image_dbc < 90.0
            && (a.rx_offset_hz - b.rx_offset_hz).abs() < 25_000.0
        {
            add(&mut m, "I/Q image", a.image_dbc - b.image_dbc, 3.0, 0.7);
        }
    }
    // Each part adds w d^2 (the spurs part too: d = sqrt(sd / cnt)).
    let num: f64 = m.parts.iter().map(|p| p.w * p.d * p.d).sum();
    let den: f64 = m.parts.iter().map(|p| p.w).sum();
    m.weight = den;
    let pen: f64 = m
        .parts
        .iter()
        .filter(|p| p.d > 2.0)
        .map(|p| (p.d - 2.0).powi(2))
        .sum();
    m.score = 100.0 * (-0.5 * (num / den.max(1e-9) + pen)).exp();
    m
}

impl Library {
    pub fn add(&mut self, name: &str, f: &Features, note: &str) {
        self.items.push(Entry {
            name: name.into(),
            note: note.into(),
            created: std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs() as i64)
                .unwrap_or(0),
            f: f.clone(),
        });
    }
    pub fn remove(&mut self, i: usize) -> bool {
        if i < self.items.len() {
            self.items.remove(i);
            true
        } else {
            false
        }
    }
    /// Best matches first; only entries of the same kind.
    pub fn rank(&self, f: &Features, mo: &MatchOptions) -> Vec<(usize, Match)> {
        let mut r: Vec<(usize, Match)> = self
            .items
            .iter()
            .enumerate()
            .filter(|(_, e)| e.f.kind == f.kind)
            .map(|(i, e)| (i, compare(f, &e.f, mo)))
            .collect();
        r.sort_by(|a, b| b.1.score.total_cmp(&a.1.score));
        r
    }
    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).unwrap_or_default()
    }
    pub fn from_json(s: &str) -> Result<Library, String> {
        serde_json::from_str(s).map_err(|e| e.to_string())
    }
}

/// From a clip: channelise the carrier at `offset_hz`, analyse, and (with a
/// wide enough clip) measure spurs and the image.
pub fn fingerprint_clip(x: &[Cf], rate: f64, offset_hz: f64, o: &Options) -> Features {
    let mut ch = Channel::new(rate, offset_hz, o.kind, 0.0);
    let mut z = Vec::new();
    for c in x.chunks(65536) {
        ch.push(c, &mut z);
    }
    let mut opt = *o;
    opt.noise_lag1 = ch.noise_lag1();
    let mut f = analyse(&z, ch.out_rate(), &opt);
    if f.valid && x.len() >= WidePsd::N {
        let mut w = WidePsd::new(rate, 0.5);
        w.add(x);
        let occ = match o.kind {
            Kind::Wfm => 200e3,
            Kind::Nfm => 16e3,
            Kind::Am => 10e3,
        };
        w.spurs(offset_hz + f.cfo_hz, occ, &mut f);
    }
    f
}
