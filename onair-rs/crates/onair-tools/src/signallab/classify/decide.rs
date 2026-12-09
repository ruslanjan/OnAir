// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn mod_features(x: &[Cf], fs: f64, bw_hz: f64, segs: Option<&[Burst]>) -> ModFeatures {
    let mut f = ModFeatures {
        bw_hz,
        ..Default::default()
    };
    if x.len() < 64 {
        return f;
    }
    let sg = segs_of(x, segs);
    let tot: usize = sg.iter().map(|b| b.len()).sum();
    let stride = (tot / 200_000).max(1);
    // envelope
    let mut amp = Vec::new();
    for b in &sg {
        amp.extend((b.start..b.end).step_by(stride).map(|i| x[i].norm()));
    }
    let na = amp.len() as f64;
    let (mut m1, mut m2, mut m4) = (0.0f64, 0.0f64, 0.0f64);
    for &a in &amp {
        let a = a as f64;
        m1 += a;
        m2 += a * a;
        m4 += a * a * a * a;
    }
    m1 /= na;
    m2 /= na;
    m4 /= na;
    f.env_cv = if m1 > 0.0 {
        (m2 - m1 * m1).max(0.0).sqrt() / m1
    } else {
        0.0
    };
    f.env_kurt = if m2 > 0.0 { m4 / (m2 * m2) } else { 0.0 };
    let lv = kmeans1d(&amp, 2, 25);
    f.ask2_ratio = if lv[1] > 0.0 {
        (lv[0] / lv[1]) as f64
    } else {
        0.0
    };
    let low = amp.iter().filter(|a| **a < 0.3 * lv[1]).count();
    f.low_frac = low as f64 / na;
    for n in [1usize, 2, 4, 8] {
        let (s, hz) = line_score(x, &sg, n, fs);
        f.line[n] = s;
        f.line_hz[n] = hz;
    }
    // instantaneous frequency, smoothed a little, where the amplitude is real
    let l = ((0.75 * fs / bw_hz.max(1.0)).round() as usize).max(1);
    let mut fr: Vec<f32> = Vec::new();
    let gate = 0.4 * lv[1];
    for b in &sg {
        let seg = &x[b.start..b.end];
        let fi = inst_freq(seg, fs);
        let sm = crate::util::moving_average(&fi, l);
        let mut i = l;
        while i < sm.len() {
            if seg[i].norm() > gate && seg[i - l / 2].norm() > gate {
                fr.push(sm[i]);
            }
            i += stride;
        }
    }
    if fr.len() > 200 {
        let mean = fr.iter().map(|v| *v as f64).sum::<f64>() / fr.len() as f64;
        let mut prev_sep = 0.0;
        for k in [2usize, 4, 8] {
            let c = kmeans1d(&fr, k, 25);
            let mut cnt = vec![0usize; k];
            let mut w = 0.0f64;
            for &v in &fr {
                let mut j = 0;
                let mut bd = (v - c[0]).abs();
                for (i, ci) in c.iter().enumerate().skip(1) {
                    if (v - ci).abs() < bd {
                        bd = (v - ci).abs();
                        j = i;
                    }
                }
                cnt[j] += 1;
                w += (bd as f64) * (bd as f64);
            }
            let bsum: f64 = (0..k)
                .map(|i| cnt[i] as f64 * (c[i] as f64 - mean).powi(2))
                .sum();
            let sep = if w > 0.0 { bsum / w } else { 0.0 };
            f.freq_sep_k[k] = sep;
            let mn = cnt.iter().copied().min().unwrap_or(0);
            let dm = (1..k).map(|i| (c[i] - c[i - 1]) as f64).sum::<f64>() / (k - 1) as f64;
            let dv = (1..k)
                .map(|i| ((c[i] - c[i - 1]) as f64 - dm).powi(2))
                .sum::<f64>();
            let unif = if dm > 0.0 {
                (dv / (k - 1) as f64).sqrt() / dm
            } else {
                1.0
            };
            let need = match k {
                2 => 5.0,
                4 => 9.0,
                _ => 16.0,
            };
            // more levels only when each is well populated, evenly spaced and
            // the split pays off
            let better = k == 2 || (unif < 0.3 && sep > 2.2 * prev_sep);
            if sep >= need && mn as f64 >= 0.5 / k as f64 * fr.len() as f64 && better {
                f.freq_clusters = k;
                f.freq_sep = sep;
                for i in 0..k {
                    f.freq_levels[i] = c[i] as f64;
                }
            } else if k > 2 && f.freq_clusters == k / 2 {
                break;
            }
            prev_sep = sep;
        }
    }
    // OFDM cyclic prefix: autocorrelation of the longest segment
    {
        let mut lb = sg[0];
        for b in &sg {
            if b.len() > lb.len() {
                lb = *b;
            }
        }
        let n = lb.len().min(65536);
        let nn = next_pow2(2 * n);
        let mut b = vec![Complex64::new(0.0, 0.0); nn];
        for i in 0..n {
            b[i] = c64(x[lb.start + i]);
        }
        fft(&mut b, false);
        for v in b.iter_mut() {
            *v = Complex64::new(v.norm_sqr(), 0.0);
        }
        fft(&mut b, true);
        let r0 = b[0].norm();
        let lmin = ((8.0 * fs / bw_hz.max(1.0)) as usize).max(16);
        let lmax = (n / 4).min(8192);
        for l in lmin..lmax {
            let c = if r0 > 0.0 {
                b[l].norm() / r0 * n as f64 / (n - l) as f64
            } else {
                0.0
            };
            if c > f.cp_corr {
                f.cp_corr = c;
                f.cp_lag = l;
            }
        }
    }
    // flatness inside the band
    {
        let mut act: Vec<Cf> = Vec::new();
        for b in &sg {
            act.extend_from_slice(&x[b.start..b.end]);
            if act.len() > 400_000 {
                break;
            }
        }
        let p = psd(&act, 1024);
        let bin = fs / 1024.0;
        let (mut lg, mut ar, mut c) = (0.0, 0.0, 0);
        for (i, pv) in p.iter().enumerate() {
            let hz = (i as f64 - 512.0) * bin;
            if hz.abs() > 0.4 * bw_hz {
                continue;
            }
            lg += pv.max(1e-30).ln();
            ar += pv;
            c += 1;
        }
        f.flatness = if c > 0 && ar > 0.0 {
            (lg / c as f64).exp() / (ar / c as f64)
        } else {
            0.0
        };
    }
    f
}

pub fn classify(x: &[Cf], fs: f64, bw_hz: f64, segs: Option<&[Burst]>) -> ModResult {
    let mut r = ModResult {
        f: mod_features(x, fs, bw_hz, segs),
        ..Default::default()
    };
    let f = r.f.clone();
    let mut g: Vec<ModGuess> = Vec::new();
    let mut add = |m: Mod, order: usize, s: f64, why: String| {
        if s > 0.0 {
            g.push(ModGuess {
                modulation: m,
                order,
                confidence: s,
                why,
            });
        }
    };
    let const_env = f.env_cv < 0.25;
    if f.low_frac > 0.12 && f.ask2_ratio < 0.3 {
        add(
            Mod::Ook,
            2,
            0.55 + 0.4 * (f.low_frac / 0.35).min(1.0),
            format!(
                "{:.0} % of the burst is near zero (two amplitude levels, low/high {:.2})",
                f.low_frac * 100.0,
                f.ask2_ratio
            ),
        );
    } else if f.ask2_ratio > 0.2
        && f.ask2_ratio < 0.75
        && f.env_cv > 0.2
        && f.line[1] > K_LINE
        && f.line_hz[1].abs() < 0.05 * bw_hz.max(1.0)
        && f.freq_clusters == 0
    {
        add(
            Mod::Ask,
            2,
            0.6,
            format!(
                "two amplitude levels ({:.2}) and a carrier line",
                f.ask2_ratio
            ),
        );
    }
    if f.freq_clusters >= 2 {
        let mut s = (0.45 + f.freq_sep / 60.0).clamp(0.45, 0.95);
        if !const_env {
            s *= 0.5;
        }
        if f.low_frac > 0.12 {
            s *= 0.3;
        }
        add(
            Mod::Fsk,
            f.freq_clusters,
            s,
            format!(
                "{} instantaneous-frequency levels, separation {:.1}, envelope variation {:.2}",
                f.freq_clusters, f.freq_sep, f.env_cv
            ),
        );
        // fewer levels stay candidates: Gaussian filtering (GMSK) splits two
        // tones into several levels
        for k in [4usize, 2] {
            if k < f.freq_clusters {
                add(
                    Mod::Fsk,
                    k,
                    s * if k == 2 { 0.6 } else { 0.7 },
                    format!(
                        "{k} instantaneous-frequency levels also fit (separation {:.1})",
                        f.freq_sep_k[k]
                    ),
                );
            }
        }
        let k = f.freq_clusters;
        r.deviation_hz = (f.freq_levels[k - 1] - f.freq_levels[0]) / 2.0;
        r.tone_spacing_hz = (f.freq_levels[k - 1] - f.freq_levels[0]) / (k - 1) as f64;
    }
    // phase-shift keying: the x^M line where x^(M/2) has none
    let ps = if (f.freq_clusters >= 2 && const_env) || f.low_frac > 0.12 {
        0.3
    } else {
        1.0
    };
    let psk_score = |m: usize| (0.5 + 0.45 * ((f.line[m] - K_LINE) / (6.0 * K_LINE)).min(1.0)) * ps;
    if f.line[2] > K_LINE {
        add(
            Mod::Psk,
            2,
            psk_score(2),
            format!("x^2 line {:.0} (carrier squared): two phases", f.line[2]),
        );
        // a two-phase preamble in front of QPSK / 8PSK data also squares to a line
        if f.line[4] > K_LINE {
            add(
                Mod::Psk,
                4,
                psk_score(2) * 0.45,
                "x^4 line too: four phases with a two-phase preamble?".into(),
            );
        }
        if f.line[8] > K_LINE8 {
            add(
                Mod::Psk,
                8,
                psk_score(2) * 0.3,
                "x^8 line too: eight phases with a two-phase preamble?".into(),
            );
        }
    } else if f.line[4] > K_LINE {
        let ringy = f.env_cv > 0.42;
        add(
            Mod::Psk,
            4,
            psk_score(4) * if ringy { 0.6 } else { 1.0 },
            format!(
                "x^4 line {:.0}, no x^2 line: four phases (or QAM)",
                f.line[4]
            ),
        );
        add(
            Mod::Qam,
            16,
            psk_score(4) * if ringy { 0.7 } else { 0.25 },
            "x^4 line with a strongly varying envelope: QAM-like".into(),
        );
    } else if f.line[8] > K_LINE8 {
        add(
            Mod::Psk,
            8,
            ps * (0.5 + 0.45 * ((f.line[8] - K_LINE8) / (6.0 * K_LINE8)).min(1.0)),
            format!("x^8 line {:.0}, none at x^4: eight phases", f.line[8]),
        );
    }
    if f.env_kurt > 1.75 && f.cp_corr > 0.1 && f.line[2] < K_LINE && f.line[4] < K_LINE {
        add(
            Mod::Ofdm,
            0,
            (0.5 + f.cp_corr * 2.0).min(0.95),
            format!(
                "Gaussian-like envelope (kurtosis {:.2}) with a cyclic-prefix echo {:.2} at lag {}",
                f.env_kurt, f.cp_corr, f.cp_lag
            ),
        );
    } else if f.env_kurt > 1.8
        && f.flatness > 0.8
        && f.line[2] < K_LINE
        && f.line[4] < K_LINE
        && f.freq_clusters == 0
    {
        add(
            Mod::Ofdm,
            0,
            0.3,
            "noise-like envelope and a flat spectrum, but no cyclic prefix seen".into(),
        );
        r.spread_hint = true;
    }
    let sum = 0.25 + g.iter().map(|m| m.confidence).sum::<f64>();
    for m in g.iter_mut() {
        m.confidence /= sum;
    }
    g.sort_by(|a, b| b.confidence.total_cmp(&a.confidence));
    r.ranked = g;
    r
}
