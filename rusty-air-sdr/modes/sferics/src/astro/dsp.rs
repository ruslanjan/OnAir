// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Radio astronomy (hydrogen line) maths: frequency <-> radial velocity, DC spike removal, on - off / off,
//! frequency-switch folding, polynomial baseline outside a line window, smoothing, the peak, and the CSV of a spectrum.
//! Pure functions on power spectra (linear power per bin, lowest frequency first, centre bin = the radio's frequency).
//! Port of core/src/astro/astro_dsp.cpp.

/// km/s
pub const C_KMS: f64 = 299_792.458;
/// Neutral hydrogen, 21 cm.
pub const HI_HZ: f64 = 1_420.405_751e6;

/// H I and the four OH lines.
pub const LINES: [(&str, f64); 5] = [
    ("H I 1420.4058 MHz", HI_HZ),
    ("OH 1612.231 MHz", 1612.231e6),
    ("OH 1665.402 MHz", 1665.402e6),
    ("OH 1667.359 MHz", 1667.359e6),
    ("OH 1720.530 MHz", 1720.530e6),
];

/// Radio convention, topocentric (no LSR correction): v = c (f0 - f) / f0, positive = receding.
pub fn velocity_kms(hz: f64, rest_hz: f64) -> f64 {
    C_KMS * (rest_hz - hz) / rest_hz
}
pub fn freq_for_velocity(kms: f64, rest_hz: f64) -> f64 {
    rest_hz * (1.0 - kms / C_KMS)
}

/// Bins centre - half .. centre + half replaced by a straight line between their neighbours.
pub fn remove_dc(p: &mut [f64], half: i32) {
    let n = p.len() as i64;
    let c = n / 2;
    if half < 0 || n < 2 * half as i64 + 3 {
        return;
    }
    let a = (c - half as i64 - 1) as usize;
    let b = (c + half as i64 + 1) as usize;
    for i in a + 1..b {
        p[i] = p[a] + (p[b] - p[a]) * (i - a) as f64 / (b - a) as f64;
    }
}

/// Least-squares polynomial (degree 0 .. 9) through y[i] where use[i], x scaled to -1 .. 1; the curve at every bin.
pub fn poly_baseline(y: &[f64], used: &[bool], degree: i32) -> Vec<f64> {
    let n = y.len();
    let mut out = vec![0.0; n];
    if n == 0 || degree < 0 || used.len() != n {
        return out;
    }
    let m = degree.min(9) as usize + 1;
    let mut a = vec![0.0; m * m];
    let mut b = vec![0.0; m];
    let mut pw = vec![0.0; m];
    let xof = |i: usize| {
        if n > 1 {
            2.0 * i as f64 / (n - 1) as f64 - 1.0
        } else {
            0.0
        }
    };
    let mut cnt = 0;
    for i in 0..n {
        if !used[i] || !y[i].is_finite() {
            continue;
        }
        let x = xof(i);
        pw[0] = 1.0;
        for k in 1..m {
            pw[k] = pw[k - 1] * x;
        }
        for r in 0..m {
            b[r] += pw[r] * y[i];
            for c in 0..m {
                a[r * m + c] += pw[r] * pw[c];
            }
        }
        cnt += 1;
    }
    if cnt < m {
        return out;
    }
    for col in 0..m {
        let mut piv = col;
        for r in col + 1..m {
            if a[r * m + col].abs() > a[piv * m + col].abs() {
                piv = r;
            }
        }
        if !(a[piv * m + col].abs() >= 1e-300) {
            return out;
        }
        if piv != col {
            for k in 0..m {
                a.swap(col * m + k, piv * m + k);
            }
            b.swap(col, piv);
        }
        for r in col + 1..m {
            let f = a[r * m + col] / a[col * m + col];
            for k in col..m {
                a[r * m + k] -= f * a[col * m + k];
            }
            b[r] -= f * b[col];
        }
    }
    let mut c = vec![0.0; m];
    for r in (0..m).rev() {
        let mut s = b[r];
        for k in r + 1..m {
            s -= a[r * m + k] * c[k];
        }
        c[r] = s / a[r * m + r];
    }
    for (i, o) in out.iter_mut().enumerate() {
        let x = xof(i);
        *o = c.iter().rev().fold(0.0, |v, &ck| v * x + ck);
    }
    out
}

/// Boxcar of width w bins (1 = none), edges shortened.
pub fn smooth(y: &[f64], w: usize) -> Vec<f64> {
    if w <= 1 || y.is_empty() {
        return y.to_vec();
    }
    let n = y.len() as i64;
    let h = (w / 2) as i64;
    let mut cs = vec![0.0; y.len() + 1];
    for i in 0..y.len() {
        cs[i + 1] = cs[i] + y[i];
    }
    (0..n)
        .map(|i| {
            let a = (i - h).max(0);
            let b = (i - h + w as i64).min(n);
            (cs[b as usize] - cs[a as usize]) / (b - a).max(1) as f64
        })
        .collect()
}

#[derive(Clone, Debug)]
pub struct Params {
    pub centre_hz: f64,
    /// Sample rate = span, Hz.
    pub rate: f64,
    pub rest_hz: f64,
    /// DC spike: bins each side of the centre bridged (-1 off).
    pub dc_half: i32,
    /// Baseline polynomial (-1 none).
    pub degree: i32,
    pub window: bool,
    pub win_lo_kms: f64,
    pub win_hi_kms: f64,
    /// Fraction of the band at each edge left out of the fit and the peak search.
    pub edge: f64,
    pub smooth_bins: usize,
    /// Frequency switching: the off phase is the same sky with the radio shifted by this.
    pub switch_hz: f64,
    pub fold: bool,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            centre_hz: HI_HZ,
            rate: 0.0,
            rest_hz: HI_HZ,
            dc_half: 2,
            degree: 3,
            window: true,
            win_lo_kms: -150.0,
            win_hi_kms: 150.0,
            edge: 0.08,
            smooth_bins: 1,
            switch_hz: 0.0,
            fold: true,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Result {
    pub freq_hz: Vec<f64>,
    pub vel_kms: Vec<f64>,
    /// (on - off) / off, or on / median - 1 without a reference; baseline removed.
    pub ratio: Vec<f64>,
    pub baseline: Vec<f64>,
    pub in_window: Vec<bool>,
    pub peak: Option<usize>,
    pub peak_hz: f64,
    pub peak_kms: f64,
    pub peak_ratio: f64,
    pub rms: f64,
    pub snr: f64,
}

fn median(v: &[f64]) -> f64 {
    crate::util::median(v, 1.0)
}

/// on: the integrated spectrum; off: the reference (cold sky / off source) or the frequency-switched phase, or empty.
pub fn process(on_in: &[f64], off_in: &[f64], p: &Params) -> Result {
    let mut r = Result::default();
    let n = on_in.len();
    if n < 16 || !(p.rate > 0.0) {
        return r;
    }
    let bin = p.rate / n as f64;
    let mut on = on_in.to_vec();
    let mut off = if off_in.len() == n {
        off_in.to_vec()
    } else {
        Vec::new()
    };
    remove_dc(&mut on, p.dc_half);
    if !off.is_empty() {
        remove_dc(&mut off, p.dc_half);
    }
    let (wlo, whi) = (
        p.win_lo_kms.min(p.win_hi_kms),
        p.win_lo_kms.max(p.win_hi_kms),
    );
    for i in 0..n {
        let f = p.centre_hz + (i as f64 - (n / 2) as f64) * bin;
        let v = velocity_kms(f, p.rest_hz);
        r.freq_hz.push(f);
        r.vel_kms.push(v);
        r.in_window.push(p.window && v >= wlo && v <= whi);
    }
    let mut y: Vec<f64> = if !off.is_empty() {
        (0..n)
            .map(|i| {
                if off[i] > 0.0 {
                    (on[i] - off[i]) / off[i]
                } else {
                    0.0
                }
            })
            .collect()
    } else {
        let md = median(&on).max(1e-30);
        on.iter().map(|v| v / md - 1.0).collect()
    };
    for v in y.iter_mut() {
        if !v.is_finite() {
            *v = 0.0;
        }
    }
    let e = ((p.edge.clamp(0.0, 0.5) * n as f64) as usize).min(n / 2 - 4);
    let sh: i64 = if !off.is_empty() && p.switch_hz != 0.0 {
        (p.switch_hz / bin).round().clamp(-(n as f64), n as f64) as i64
    } else {
        0
    };
    let mut used = vec![false; n];
    for i in e..n - e {
        let mut u = !r.in_window[i];
        let j = i as i64 + sh;
        if sh != 0 && j >= 0 && (j as usize) < n && r.in_window[j as usize] {
            u = false;
        }
        used[i] = u;
    }
    if p.dc_half >= 0 {
        let c = (n / 2) as i64;
        for i in c - p.dc_half as i64 - 1..=c + p.dc_half as i64 + 1 {
            if i >= 0 && (i as usize) < n {
                used[i as usize] = false;
            }
        }
    }
    r.baseline = if p.degree >= 0 {
        poly_baseline(&y, &used, p.degree)
    } else {
        vec![0.0; n]
    };
    for i in 0..n {
        y[i] -= r.baseline[i];
    }
    if sh != 0 && p.fold {
        let mut f = y.clone();
        for i in 0..n as i64 {
            let j = i - sh;
            if j >= 0 && (j as usize) < n {
                f[i as usize] = (y[i as usize] - y[j as usize]) / 2.0;
            }
        }
        y = f;
    }
    r.ratio = smooth(&y, p.smooth_bins.max(1));
    let (mut s2, mut ns) = (0.0, 0);
    for i in e..n - e {
        if used[i] {
            s2 += r.ratio[i] * r.ratio[i];
            ns += 1;
        }
    }
    r.rms = if ns > 0 { (s2 / ns as f64).sqrt() } else { 0.0 };
    let e1 = e.max(1);
    let mut pk: Option<usize> = None;
    for i in e1..n - e1 {
        if p.window && !r.in_window[i] {
            continue;
        }
        if pk.is_none_or(|k| r.ratio[i] > r.ratio[k]) {
            pk = Some(i);
        }
    }
    if let Some(pk) = pk
        && pk > 0
        && pk < n - 1
    {
        let (a, b, c) = (r.ratio[pk - 1], r.ratio[pk], r.ratio[pk + 1]);
        let d = a - 2.0 * b + c;
        let mut pos = pk as f64
            + if d < 0.0 {
                (0.5 * (a - c) / d).clamp(-0.5, 0.5)
            } else {
                0.0
            };
        let (mut lo, mut hi) = (pk, pk);
        while lo > e && r.ratio[lo - 1] > 0.5 * b {
            lo -= 1;
        }
        while hi + 1 + e < n && r.ratio[hi + 1] > 0.5 * b {
            hi += 1;
        }
        let (mut sw, mut sx) = (0.0, 0.0);
        for i in lo..=hi {
            let w = r.ratio[i] - 0.5 * b;
            sw += w;
            sx += w * i as f64;
        }
        if b > 0.0 && sw > 0.0 && hi - lo >= 2 {
            pos = sx / sw;
        }
        r.peak = Some(pk);
        r.peak_hz = p.centre_hz + (pos - (n / 2) as f64) * bin;
        r.peak_kms = velocity_kms(r.peak_hz, p.rest_hz);
        r.peak_ratio = b;
        r.snr = if r.rms > 0.0 { b / r.rms } else { 0.0 };
    }
    r
}

/// CSV: "# " comment lines, a header, then freq_hz,velocity_kms,power_db,ratio,baseline per bin.
pub fn to_csv(r: &Result, on: &[f64], p: &Params, integration_s: f64) -> String {
    let mut s = format!(
        "# RustyAirSDR radio astronomy spectrum\n# center_hz={:.3}\n# rest_hz={:.3}\n# rate_hz={:.3}\n# bins={}\n# integration_s={:.3}\n",
        p.centre_hz,
        p.rest_hz,
        p.rate,
        on.len(),
        integration_s
    );
    s += "# velocity: radio convention, topocentric (no LSR correction)\nfreq_hz,velocity_kms,power_db,ratio,baseline\n";
    for i in 0..on.len().min(r.freq_hz.len()) {
        s += &format!(
            "{:.3},{:.4},{:.5},{:.8e},{:.8e}\n",
            r.freq_hz[i],
            r.vel_kms[i],
            10.0 * on[i].max(1e-30).log10(),
            r.ratio[i],
            r.baseline[i]
        );
    }
    s
}

#[derive(Clone, Debug, Default)]
pub struct CsvSpectrum {
    pub centre_hz: f64,
    pub rest_hz: f64,
    pub rate: f64,
    pub integration_s: f64,
    pub freq_hz: Vec<f64>,
    pub vel_kms: Vec<f64>,
    pub power_db: Vec<f64>,
    pub ratio: Vec<f64>,
    pub baseline: Vec<f64>,
}

pub fn from_csv(text: &str) -> Option<CsvSpectrum> {
    let mut out = CsvSpectrum::default();
    let mut header = false;
    for l in text.lines() {
        let l = l.trim_end_matches('\r');
        if l.is_empty() {
            continue;
        }
        if let Some(rest) = l.strip_prefix("# ") {
            if let Some((k, v)) = rest.split_once('=') {
                let v: f64 = v.trim().parse().unwrap_or(0.0);
                match k {
                    "center_hz" => out.centre_hz = v,
                    "rest_hz" => out.rest_hz = v,
                    "rate_hz" => out.rate = v,
                    "integration_s" => out.integration_s = v,
                    _ => {}
                }
            }
            continue;
        }
        if l.starts_with('#') {
            continue;
        }
        if !header {
            if l.starts_with("freq_hz") {
                header = true;
                continue;
            }
            return None;
        }
        let v: Vec<f64> = l.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        if v.len() != 5 {
            return None;
        }
        out.freq_hz.push(v[0]);
        out.vel_kms.push(v[1]);
        out.power_db.push(v[2]);
        out.ratio.push(v[3]);
        out.baseline.push(v[4]);
    }
    (header && !out.freq_hz.is_empty()).then_some(out)
}
