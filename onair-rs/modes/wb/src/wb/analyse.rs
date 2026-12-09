// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The workbench measurements of a capture: spectrum, noise floor, peaks,
//! bandwidths (-3, -20 dB, 99 %), SNR, power over time with its bursts, and
//! the symbol rate from cyclostationary lines.
//! Port of core/src/wb/wb_measure.cpp.

use crate::common::{FftBox, Win, db, lin, percentile, phase_step, welch};
use crate::measure::{SpecView, detect, measure};
use onair_core::Complex32;

/// A spectral peak: frequency from the capture's centre, level dBFS, -3 dB width.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Peak {
    pub freq_hz: f64,
    pub level_db: f64,
    pub width_hz: f64,
}

/// A burst in time (seconds from the capture start).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Burst {
    pub start_s: f64,
    pub len_s: f64,
    pub peak_db: f64,
    pub mean_db: f64,
}

/// The symbol rate estimate.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SymEstimate {
    pub baud: f64,
    pub strength_db: f64,
    pub method: &'static str,
    /// (rate, strength dB), best first.
    pub cands: Vec<(f64, f64)>,
}

/// Up to `top_n` peaks standing `min_over` dB above `floor_db`, at least
/// `min_sep` bins apart, strongest first, with parabolic interpolation.
pub fn find_peaks(
    d: &[f32],
    f0: f64,
    bin_hz: f64,
    top_n: usize,
    floor_db: f64,
    min_over: f64,
    min_sep: usize,
) -> Vec<Peak> {
    let n = d.len();
    let mut c: Vec<(usize, f32)> = (1..n.saturating_sub(1))
        .filter(|&i| d[i] >= d[i - 1] && d[i] > d[i + 1] && d[i] as f64 >= floor_db + min_over)
        .map(|i| (i, d[i]))
        .collect();
    c.sort_by(|a, b| b.1.total_cmp(&a.1));
    let mut taken: Vec<usize> = Vec::new();
    let mut out = Vec::new();
    for (i, _) in c {
        if taken.iter().any(|&t| t.abs_diff(i) < min_sep) {
            continue;
        }
        taken.push(i);
        let (a, b, cc) = (d[i - 1] as f64, d[i] as f64, d[i + 1] as f64);
        let den = a - 2.0 * b + cc;
        let off = if den.abs() > 1e-9 {
            (0.5 * (a - cc) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let lvl = b - 3.0;
        let (mut l, mut r) = (i, i);
        while l > 0 && d[l] as f64 > lvl {
            l -= 1;
        }
        while r < n - 1 && d[r] as f64 > lvl {
            r += 1;
        }
        let cross = |inn: usize, o: usize| {
            let (vi, vo) = (d[inn] as f64, d[o] as f64);
            if (vi - vo).abs() < 1e-9 {
                o as f64
            } else {
                inn as f64 + (o as f64 - inn as f64) * (vi - lvl) / (vi - vo)
            }
        };
        let lx = if l < i { cross(l + 1, l) } else { i as f64 };
        let rx = if r > i { cross(r - 1, r) } else { i as f64 };
        out.push(Peak {
            freq_hz: f0 + (i as f64 + off) * bin_hz,
            level_db: b - 0.25 * (a - cc) * off,
            width_hz: (rx - lx).max(0.0) * bin_hz,
        });
        if out.len() >= top_n {
            break;
        }
    }
    out
}

/// Bursts in a power series (dB per step of `step` s, starting at `t0`).
/// Returns (bursts, threshold dB, duty cycle). Nothing when the level moves
/// less than 6 dB (a continuous signal, or nothing).
pub fn detect_bursts(p: &[f32], step: f64, t0: f64) -> (Vec<Burst>, f64, f64) {
    if p.len() < 8 {
        return (Vec::new(), 0.0, 1.0);
    }
    let mut v = p.to_vec();
    let lo = percentile(&mut v, 0.10) as f64;
    let hi = percentile(&mut v, 0.98) as f64;
    if hi - lo < 6.0 {
        return (Vec::new(), lo, 1.0);
    }
    let thr = lo + 0.5 * (hi - lo);
    let off = thr - 1.5;
    let mut out: Vec<Burst> = Vec::new();
    let close = |st: usize, end: usize, out: &mut Vec<Burst>| {
        if end - st < 2 {
            return;
        }
        let pk = p[st..end].iter().map(|&x| x as f64).fold(-300.0, f64::max);
        let sum: f64 = p[st..end].iter().map(|&x| lin(x as f64)).sum();
        out.push(Burst {
            start_s: t0 + st as f64 * step,
            len_s: (end - st) as f64 * step,
            peak_db: pk,
            mean_db: db(sum / (end - st) as f64),
        });
    };
    let (mut on, mut st, mut on_count) = (false, 0, 0usize);
    for (i, &x) in p.iter().enumerate() {
        let x = x as f64;
        if !on && x > thr {
            on = true;
            st = i;
        } else if on && x < off {
            on = false;
            close(st, i, &mut out);
        }
        if on {
            on_count += 1;
        }
    }
    if on {
        close(st, p.len(), &mut out);
    }
    // merge bursts split by a one-step dip
    let mut m: Vec<Burst> = Vec::new();
    for b in out {
        if let Some(last) = m.last_mut()
            && b.start_s - (last.start_s + last.len_s) <= 1.01 * step
        {
            last.len_s = b.start_s + b.len_s - last.start_s;
            last.peak_db = last.peak_db.max(b.peak_db);
            continue;
        }
        m.push(b);
    }
    (m, thr, on_count as f64 / p.len() as f64)
}

/// The symbol rate from spectral lines of three features (envelope, frequency
/// steps, envelope steps). None for fewer than 4096 samples or no line 6 dB
/// over its surroundings.
pub fn estimate_symbol_rate(x: &[Complex32], rate: f64) -> Option<SymEstimate> {
    if x.len() < 4096 || !(rate > 0.0) {
        return None;
    }
    let n = x.len().min(1 << 20);
    let x = &x[..n];
    let center = |v: &mut [f32]| {
        let m = v.iter().map(|&a| a as f64).sum::<f64>() / v.len() as f64;
        v.iter_mut().for_each(|a| *a = (*a as f64 - m) as f32);
    };
    let mut f1: Vec<f32> = x.iter().map(|v| v.norm_sqr()).collect();
    center(&mut f1);
    let mut d = vec![0f32; n];
    for i in 1..n {
        d[i] = phase_step(x[i - 1], x[i]);
    }
    let mut ds = vec![0f32; n];
    for i in 1..n - 1 {
        ds[i] = (d[i - 1] + 2.0 * d[i] + d[i + 1]) * 0.25;
    }
    let mut f2 = vec![0f32; n];
    for i in 2..n {
        f2[i] = (ds[i] - ds[i - 1]).abs();
    }
    center(&mut f2);
    let mut f3 = vec![0f32; n];
    for i in 1..n {
        f3[i] = (x[i].norm() - x[i - 1].norm()).abs();
    }
    center(&mut f3);
    for f in [&mut f1, &mut f2, &mut f3] {
        f.iter_mut().for_each(|v| {
            if !v.is_finite() {
                *v = 0.0
            }
        });
    }
    let l = (1usize << ((n as f64 / 4.0).log2().floor() as u32)).clamp(2048, 1 << 16);
    let w = Win::Hann.make(l);
    let names = ["envelope", "frequency steps", "envelope steps"];
    let mut lines: Vec<(f64, f64, usize)> = Vec::new();
    let mut fft = FftBox::new(l);
    let mut buf = vec![Complex32::default(); l];
    for (fi, feat) in [&f1, &f2, &f3].iter().enumerate() {
        let mut acc = vec![0f64; l / 2];
        let mut cnt = 0;
        let mut p = 0;
        while p + l <= n {
            for i in 0..l {
                buf[i] = Complex32::new(feat[p + i] * w[i], 0.0);
            }
            fft.run(&mut buf);
            for i in 0..l / 2 {
                acc[i] += buf[i].norm_sqr() as f64;
            }
            cnt += 1;
            p += l / 2;
        }
        if cnt == 0 {
            continue;
        }
        let ww = (l / 128).max(16);
        let lg: Vec<f64> = acc.iter().map(|&a| 10.0 * (a + 1e-30).log10()).collect();
        let lo = 8usize.max((l as f64 * 8.0 / rate) as usize);
        let hi = l / 4;
        let mut win = Vec::new();
        for i in lo..hi {
            if !(acc[i] >= acc[i - 1] && acc[i] > acc[i + 1]) {
                continue;
            }
            win.clear();
            for j in i.saturating_sub(ww).max(1)..(i + ww).min(l / 2) {
                if j.abs_diff(i) > 3 {
                    win.push(lg[j] as f32);
                }
            }
            if win.len() < 8 {
                continue;
            }
            let med = percentile(&mut win, 0.5) as f64;
            let st = lg[i] - med;
            if st < 6.0 {
                continue;
            }
            let (a, b, c) = (lg[i - 1], lg[i], lg[i + 1]);
            let den = a - 2.0 * b + c;
            let off = if den.abs() > 1e-9 {
                (0.5 * (a - c) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            lines.push(((i as f64 + off) * rate / l as f64, st, fi));
        }
    }
    if lines.is_empty() {
        return None;
    }
    lines.sort_by(|a, b| b.1.total_cmp(&a.1));
    // the strongest line may be a harmonic of the rate: a line at 1/k of it that is nearly as strong is the rate
    let mut best = lines[0];
    for k in (2..=5).rev() {
        if let Some(l) = lines
            .iter()
            .find(|l| (l.0 * k as f64 - best.0).abs() < 0.03 * best.0 && l.1 > best.1 - 10.0)
        {
            best = *l;
            break;
        }
    }
    let mut est = SymEstimate {
        baud: best.0,
        strength_db: best.1,
        method: names[best.2],
        cands: Vec::new(),
    };
    for l in &lines {
        if est.cands.len() < 6 && !est.cands.iter().any(|c| (c.0 - l.0).abs() < 0.02 * l.0) {
            est.cands.push((l.0, l.1));
        }
    }
    Some(est)
}

/// What the spectrum of a capture says.
#[derive(Clone, Debug, Default)]
pub struct SpecMeasure {
    pub psd: Vec<f32>,
    pub psd_f0: f64,
    pub bin_hz: f64,
    pub enbw: f64,
    pub floor_db: f64,
    pub peak_db: f64,
    pub peaks: Vec<Peak>,
    pub carrier_hz: f64,
    pub bw3_hz: f64,
    pub bw20_hz: f64,
    pub bw20_limited: bool,
    pub obw_lo_hz: f64,
    pub obw_hi_hz: f64,
    pub obw_hz: f64,
    pub centre_hz: f64,
    pub snr_db: f64,
    pub band_power_db: f64,
    /// Channel power of the strongest signal's region.
    pub signal_power_db: f64,
}

/// Spectrum, floor, peaks and widths of `x` in `f0 ..= f1` (0, 0: all).
pub fn spectrum_measure(
    x: &[Complex32],
    rate: f64,
    fft: usize,
    win: Win,
    f0: f64,
    f1: f64,
) -> Option<SpecMeasure> {
    let mut nfft = fft.clamp(64, 1 << 16);
    while nfft > 64 && nfft > x.len() {
        nfft /= 2;
    }
    let (psd, enbw) = welch(x, nfft, win, 0.5);
    if psd.is_empty() {
        return None;
    }
    let mut m = SpecMeasure {
        bin_hz: rate / nfft as f64,
        psd_f0: -rate / 2.0,
        enbw,
        ..SpecMeasure::default()
    };
    let (f0, f1) = if f1 > f0 {
        (f0.max(-rate / 2.0), f1.min(rate / 2.0))
    } else {
        (-rate / 2.0, rate / 2.0)
    };
    let nb = psd.len();
    let bin_of = |f: f64| ((f - m.psd_f0) / m.bin_hz).round();
    let k0 = bin_of(f0).clamp(0.0, (nb - 1) as f64) as usize;
    let k1 = (bin_of(f1).clamp(0.0, (nb - 1) as f64) as usize).max((k0 + 1).min(nb - 1));
    let band = &psd[k0..=k1];
    let mut v = band.to_vec();
    m.floor_db = percentile(&mut v, 0.2) as f64 + 0.8;
    m.peak_db = band.iter().cloned().fold(f32::MIN, f32::max) as f64;
    let band_f0 = m.psd_f0 + k0 as f64 * m.bin_hz;
    m.peaks = find_peaks(band, band_f0, m.bin_hz, 12, m.floor_db, 8.0, 4);
    m.carrier_hz = m.peaks.first().map_or(0.0, |p| p.freq_hz);
    let allp: f64 = band.iter().map(|&b| lin(b as f64)).sum();
    m.band_power_db = db(allp / enbw);
    // The strongest signal in the band (the explorer's detection and measurement): its 99 % band,
    // centre, -3 dB width and SNR (top over floor). The C++ app took the 99 % of all the power over a
    // percentile floor, which the noise's own scatter widens to the whole band at low SNR.
    let v = SpecView {
        db: band,
        f0: band_f0,
        bin_hz: m.bin_hz,
        enbw,
    };
    let found = detect(&v, 6.0, 3, 64);
    let main = found
        .iter()
        .max_by(|a, b| a.power_db.total_cmp(&b.power_db))
        .map(|m| {
            // one signal may show as several regions (the tones of an FSK, the lines of FM): take in the
            // regions within the region's own width (at least 64 bins) of it and not 20 dB weaker, then
            // measure the whole
            let (mut lo, mut hi) = (m.lo_hz, m.hi_hz);
            loop {
                let w = (hi - lo).max(64.0 * v.bin_hz);
                let mut grew = false;
                for s in &found {
                    if s.power_db > m.power_db - 20.0
                        && s.lo_hz <= hi + w
                        && s.hi_hz >= lo - w
                        && (s.lo_hz < lo || s.hi_hz > hi)
                    {
                        lo = lo.min(s.lo_hz);
                        hi = hi.max(s.hi_hz);
                        grew = true;
                    }
                }
                if !grew {
                    break;
                }
            }
            if lo < m.lo_hz || hi > m.hi_hz {
                measure(&v, lo, hi, None)
            } else {
                m.clone()
            }
        });
    match main {
        Some(s) => {
            m.obw_hz = s.obw_hz;
            m.obw_lo_hz = s.obw_centre_hz - s.obw_hz / 2.0;
            m.obw_hi_hz = s.obw_centre_hz + s.obw_hz / 2.0;
            m.centre_hz = s.obw_centre_hz;
            m.snr_db = s.snr_db;
            m.bw3_hz = s.bw3_hz;
            m.bw20_hz = s.bw20_hz;
            m.bw20_limited = s.bw20_at_floor;
            m.signal_power_db = s.power_db;
        }
        None => {
            m.centre_hz = 0.5 * (f0 + f1);
            m.obw_lo_hz = f0;
            m.obw_hi_hz = f1;
            m.obw_hz = f1 - f0;
            m.signal_power_db = m.band_power_db;
        }
    }
    m.psd = psd;
    Some(m)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wb::Kind;
    use crate::wb::signal::{GenSpec, generate};

    #[test]
    fn tones_peaks_and_levels() {
        let rate = 48_000.0;
        let f = [1234.5, -7000.0, 15000.0];
        let a = [0.1f64, 0.03, 0.01];
        let x: Vec<Complex32> = (0..1 << 18)
            .map(|i| {
                let mut v = Complex32::default();
                for k in 0..3 {
                    let p = 2.0 * std::f64::consts::PI * f[k] * i as f64 / rate;
                    v += Complex32::new((a[k] * p.cos()) as f32, (a[k] * p.sin()) as f32);
                }
                v
            })
            .collect();
        let m = spectrum_measure(&x, rate, 8192, Win::Hann, 0.0, 0.0).unwrap();
        assert!(m.peaks.len() >= 3);
        for k in 0..3 {
            assert!((m.peaks[k].freq_hz - f[k]).abs() < 3.0, "{:?}", m.peaks[k]);
            assert!(
                (m.peaks[k].level_db - 20.0 * a[k].log10()).abs() < 1.0,
                "{:?}",
                m.peaks[k]
            );
        }
        let m = spectrum_measure(&x, rate, 8192, Win::Hann, 5000.0, 20000.0).unwrap();
        assert!((m.peaks[0].freq_hz - 15000.0).abs() < 3.0);
    }

    /// Symbol rates of 2-FSK, 4-FSK, GMSK, OOK, BPSK, QPSK, 8PSK, 16-QAM within 2 % at 37 dB Es/N0
    /// (25 dB over the whole band, as the C++ test: no band filter here).
    #[test]
    fn symbol_rates() {
        let cases = [
            (Kind::Fsk2, 19200.0, 1200.0),
            (Kind::Fsk4, 38400.0, 2400.0),
            (Kind::Gmsk, 38400.0, 2400.0),
            (Kind::Ask, 16000.0, 1000.0),
            (Kind::Bpsk, 38400.0, 2400.0),
            (Kind::Qpsk, 38400.0, 2400.0),
            (Kind::Psk8, 38400.0, 2400.0),
            (Kind::Qam16, 38400.0, 2400.0),
        ];
        for (kind, rate, baud) in cases {
            let r = generate(&GenSpec {
                kind,
                rate,
                baud,
                nbits: 8000,
                snr_db: 37.0,
                differential: true,
                ..GenSpec::default()
            });
            let e = estimate_symbol_rate(&r.x, rate).unwrap_or_else(|| panic!("{kind:?}: none"));
            assert!(
                (e.baud - baud).abs() < 0.02 * baud,
                "{kind:?}: {} vs {baud} ({})",
                e.baud,
                e.method
            );
        }
        assert!(estimate_symbol_rate(&[Complex32::default(); 100], 1e3).is_none());
    }

    #[test]
    fn a_burst_between_noise() {
        let r = generate(&GenSpec {
            kind: Kind::Fsk2,
            rate: 19200.0,
            baud: 1200.0,
            nbits: 600,
            snr_db: 25.0,
            lead_s: 0.2,
            tail_s: 0.3,
            ..GenSpec::default()
        });
        let blk = 16;
        let p: Vec<f32> =
            r.x.chunks_exact(blk)
                .map(|c| db(c.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / blk as f64) as f32)
                .collect();
        let (b, _, duty) = detect_bursts(&p, blk as f64 / r.rate, 0.0);
        assert_eq!(b.len(), 1, "{b:?}");
        let len = (r.signal_end - r.signal_start) as f64 / r.rate;
        assert!((b[0].start_s - 0.2).abs() < 0.01);
        assert!((b[0].len_s - len).abs() < 0.03 * len);
        assert!(duty > 0.4 && duty < 0.6, "duty {duty}");
    }
}
