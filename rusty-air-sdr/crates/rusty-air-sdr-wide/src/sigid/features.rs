// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The signals of a span, strongest first (at most `max_n`), at least
/// `threshold_db` above the noise floor.
pub fn find_regions(x: &[Complex32], fs: f64, max_n: usize, threshold_db: f64) -> Vec<Region> {
    if x.len() < 4096 || !(fs > 0.0) {
        return Vec::new();
    }
    let p = psd(x, fs, fs / 4096.0);
    let mut r = p.span_regions(threshold_db);
    merge_wide(x, fs, &mut r);
    r.sort_by(|a, b| b.power_db.total_cmp(&a.power_db));
    r.truncate(max_n);
    r
}

/// A wide signal of a few dB over the floor (a GSM cell) shows in fine bins
/// only as the lines that poke out of it: a comb 1.733 kHz apart, the
/// repeating dummy bursts of every slot. Those read as a dozen narrow
/// "signals" of a kHz or two, each named something else. In coarse bins the
/// signal stands as one plateau: when it is wide and the fine regions inside
/// it are pieces (two or more, or one that covers little of it), the plateau
/// is the signal.
fn merge_wide(x: &[Complex32], fs: f64, r: &mut Vec<Region>) {
    let c = psd(x, fs, fs / 256.0);
    for w in c.span_regions(WIDE_THR_DB) {
        if w.bw_hz < WIDE_MIN_HZ {
            continue;
        }
        let inside = |q: &Region| q.centre_hz >= w.lo_hz && q.centre_hz <= w.hi_hz;
        let (n, covered) = r
            .iter()
            .filter(|q| inside(q))
            .fold((0, 0.0), |(n, c), q| (n + 1, c + q.bw_hz));
        // one fine region that is most of it is the same signal, measured finer
        if n < 2 && covered >= WIDE_MAX_COVER * w.bw_hz {
            continue;
        }
        r.retain(|q| !inside(q));
        r.push(w);
    }
}

/// The coarse plateau: dB over the floor, its width at least, and the share
/// of it a single fine region inside covers to be left as it is.
const WIDE_THR_DB: f64 = 3.0;
const WIDE_MIN_HZ: f64 = 120e3;
const WIDE_MAX_COVER: f64 = 0.5;

/// The signal a click at `click_hz` lands on, or a channel of
/// `fallback_width_hz` around the click when there is none.
pub fn region_at(x: &[Complex32], fs: f64, click_hz: f64, fallback_width_hz: f64) -> Region {
    find_regions(x, fs, 64, 6.0)
        .into_iter()
        .find(|r| click_hz >= r.lo_hz && click_hz <= r.hi_hz)
        .unwrap_or(Region {
            lo_hz: click_hz - fallback_width_hz / 2.0,
            hi_hz: click_hz + fallback_width_hz / 2.0,
            centre_hz: click_hz,
            bw_hz: fallback_width_hz,
            ..Region::default()
        })
}

/// On and off: the duty, the bursts and their spacing (the C++ `gate`, simplified).
pub(super) fn gate(w: &mut Work, f: &mut Features, sig_bw: f64) {
    let m = w.y.len();
    let block_sec = (40.0 / sig_bw.max(1.0)).clamp(20e-6, 1e-3);
    let bl = ((block_sec * w.fsd) as usize).max(4);
    let nb = m / bl;
    w.on = vec![true; m];
    w.core = vec![true; m];
    w.runs = vec![(0, m)];
    f.duty = 1.0;
    f.bursts = 0;
    if nb < 8 {
        return;
    }
    let p: Vec<f64> = (0..nb)
        .map(|b| {
            w.y[b * bl..(b + 1) * bl]
                .iter()
                .map(|v| v.norm_sqr() as f64)
                .sum::<f64>()
                / bl as f64
        })
        .collect();
    let lo = quantile(&p, 0.10).max(w.noise);
    let mut hi = quantile(&p, 0.90);
    if hi < 4.0 * lo {
        hi = quantile(&p, 1.0 - (0.002 * nb as f64).max(3.0) / nb as f64);
    }
    let noise_max = 1.0 + 2.5 * ((nb as f64).ln() / bl as f64).sqrt();
    if hi < 4.0 * lo || hi < 2.0 * w.noise || hi < 1.6 * noise_max * lo {
        return;
    }
    let thr = (lo * hi).sqrt();
    let mut ob: Vec<bool> = p.iter().map(|&v| v > thr).collect();
    for b in 1..nb.saturating_sub(1) {
        if !ob[b] && ob[b - 1] && ob[b + 1] {
            ob[b] = true;
        }
    }
    let on_count = ob.iter().filter(|&&b| b).count();
    if on_count as f64 / nb as f64 > 0.97 {
        return;
    }
    w.runs.clear();
    let mut lens = Vec::new();
    let mut b = 0;
    while b < nb {
        if !ob[b] {
            b += 1;
            continue;
        }
        let mut e = b;
        while e < nb && ob[e] {
            e += 1;
        }
        w.runs
            .push((b.saturating_sub(1) * bl, ((e + 1) * bl).min(m)));
        lens.push((e - b) as f64 * bl as f64 / w.fsd);
        b = e;
    }
    for i in 0..m {
        w.core[i] = i / bl < nb && ob[i / bl];
        w.on[i] = false;
    }
    for &(a, e) in &w.runs {
        w.on[a..e].iter_mut().for_each(|v| *v = true);
    }
    f.duty = w.core.iter().filter(|&&c| c).count() as f64 / m as f64;
    f.bursts = w.runs.len();
    f.burst_ms = median(&lens) * 1e3;
    if w.runs.len() >= 4 {
        let gaps: Vec<f64> = w
            .runs
            .windows(2)
            .map(|r| (r[1].0 - r[0].0) as f64 / w.fsd)
            .collect();
        let md = median(&gaps);
        let near = gaps
            .iter()
            .filter(|&&g| (1..=3).any(|k| (g / md - k as f64).abs() < 0.1))
            .count();
        if near * 10 >= gaps.len() * 6 {
            f.burst_period_ms = md * 1e3;
        }
    }
}

pub(super) fn power_lines(w: &mut Work, f: &mut Features) {
    let m = w.y.len().min(1 << 20);
    let pw = [1, 2, 4, 8];
    for j in 0..4 {
        let z: Vec<Complex32> = (0..m)
            .map(|i| {
                let v = w.y[i];
                let a = v.norm();
                if !w.core[i] || a < 1e-12 {
                    return Complex32::default();
                }
                let u = v / a;
                let mut r = u;
                for _ in 1..pw[j] {
                    r *= u;
                }
                r
            })
            .collect();
        w.p[j] = power_spec(&z);
        let l = find_line(&w.p[j], w.fsd, -w.fsd * 0.48, w.fsd * 0.48);
        f.line_db[j] = if l.ok { l.db } else { 0.0 };
        f.line_hz[j] = l.hz;
    }
}

/// pi/4-DQPSK (TETRA, TETRA DMO, the US and Japanese TDMA systems): each
/// symbol turns the phase by an odd multiple of 45 degrees, so x^4 changes
/// its sign with every symbol. Its spectrum has two lines one symbol rate
/// apart (at 4 f0 - Rs/2 and 4 f0 + Rs/2) and none between them, where
/// plain QPSK has its one line. The 8th power has a line at the centre
/// too, but it needs about 6 dB more signal: off the air the classifier
/// read TETRA as FM without this test. Returns the symbol rate and the
/// weaker line, dB.
pub(super) fn pi4_test(w: &Work, f: &Features, sig_w: f64, env_rate: Line) -> Option<(f64, f64)> {
    if !(f.env_kurt > 1.06 && f.env_kurt < 1.7) {
        return None;
    }
    let p = &w.p[2];
    let edge = 0.48 * w.fsd;
    let a = find_line(p, w.fsd, -edge, edge);
    if !a.ok || a.db < 15.0 {
        return None;
    }
    let mut b = Line::default();
    for sgn in [-1.0, 1.0] {
        let (near, far) = (a.hz + sgn * 0.45 * sig_w, a.hz + sgn * 1.3 * sig_w);
        let (lo, hi) = (near.min(far).max(-edge), near.max(far).min(edge));
        let l = find_line(p, w.fsd, lo, hi);
        if hi > lo && l.ok && l.db > b.db {
            b = l;
        }
    }
    if !b.ok || b.db < 14.0 || b.db < a.db - 10.0 {
        return None;
    }
    let rs = (b.hz - a.hz).abs();
    let tol = (3.0 * w.fsd / p.len().max(1) as f64).max(0.02 * rs);
    let mid = (a.hz + b.hz) / 2.0;
    let m = find_line(p, w.fsd, mid - tol, mid + tol);
    if m.ok && m.db > a.db.min(b.db) - 6.0 {
        return None;
    }
    // the envelope's own symbol rate line, when there is one, must agree
    if env_rate.ok && env_rate.db > 12.0 {
        let r = env_rate.hz / rs;
        if !((r - 1.0).abs() < 0.03 || (r - 2.0).abs() < 0.06 || (r - 0.5).abs() < 0.015) {
            return None;
        }
    }
    Some((rs, a.db.min(b.db)))
}

/// OFDM: the cyclic prefix shows as a peak of the autocorrelation at the
/// useful symbol length (computed with an FFT over the whole capture).
pub(super) fn ofdm_test(w: &Work, f: &mut Features) -> bool {
    let m = w.y.len().min(1 << 19);
    if m < 4096 {
        return false;
    }
    let n = (2 * m).next_power_of_two();
    let mut b = vec![Complex32::default(); n];
    for i in 0..m {
        if w.on[i] {
            b[i] = w.y[i];
        }
    }
    let mut planner = FftPlanner::new();
    planner.plan_fft_forward(n).process(&mut b);
    for v in &mut b {
        *v = Complex32::new(v.norm_sqr(), 0.0);
    }
    planner.plan_fft_inverse(n).process(&mut b);
    let r0 = b[0].re.max(1e-30) as f64;
    let tmin = 16usize;
    let tmax = (m / 4).min(n / 2);
    if tmax <= tmin + 16 {
        return false;
    }
    let mag: Vec<f64> = (tmin..tmax).map(|l| b[l].norm() as f64 / r0).collect();
    let med = median(&mag).max(1e-9);
    let (mut bi, mut bv) = (0, 0.0);
    for (i, &v) in mag.iter().enumerate() {
        if v > bv {
            bv = v;
            bi = i;
        }
    }
    let ratio = bv / med;
    if ratio > 8.0 && bv > 0.02 {
        f.ofdm_tu_sec = (bi + tmin) as f64 / w.fsd;
        f.ofdm_corr = bv;
        return true;
    }
    false
}

/// Symbols of the smoothed discriminator at `rs`, the best timing phase per
/// block of up to 128 symbols; NaN between bursts.
fn sample_symbols(w: &Work, rs: f64, mid: f64) -> Vec<f64> {
    let mut out = Vec::new();
    let sps = w.fsd / rs;
    if sps < 2.0 || w.ds.len() < 2 {
        return out;
    }
    let at = |t: f64| {
        let i = t as usize;
        if i + 1 >= w.ds.len() {
            return w.ds[w.ds.len() - 1] as f64;
        }
        let fr = t - i as f64;
        w.ds[i] as f64 * (1.0 - fr) + w.ds[i + 1] as f64 * fr
    };
    for &(a, b) in &w.runs {
        let (a, b) = (a as f64 + sps, b as f64 - sps - 1.0);
        if b - a < 16.0 * sps {
            continue;
        }
        let mut t0 = a;
        while t0 + sps < b {
            let ns = ((b - t0) / sps).floor().min(128.0) as usize;
            if ns < 8 {
                break;
            }
            let (mut bp, mut be) = (0, -1.0);
            for ph in 0..16 {
                let e: f64 = (0..ns)
                    .map(|i| {
                        let v = at(t0 + ph as f64 / 16.0 * sps + i as f64 * sps) - mid;
                        v * v
                    })
                    .sum();
                if e > be {
                    be = e;
                    bp = ph;
                }
            }
            for i in 0..ns {
                out.push(at(t0 + bp as f64 / 16.0 * sps + i as f64 * sps));
            }
            t0 += ns as f64 * sps;
        }
        out.push(f64::NAN);
    }
    out
}

/// FSK: levels at the symbol instants. Returns the symbols and their middle.
pub(super) fn fsk_test(w: &Work, f: &mut Features, rs: f64) -> Option<(Vec<f64>, f64)> {
    let on: Vec<f64> = (0..w.ds.len())
        .filter(|&i| w.on[i])
        .map(|i| w.ds[i] as f64)
        .collect();
    if on.len() < 256 {
        return None;
    }
    let syms = sample_symbols(w, rs, median(&on));
    let v: Vec<f64> = syms.iter().copied().filter(|s| !s.is_nan()).collect();
    if v.len() < 64 {
        return None;
    }
    if let Some((c, cnt, spread)) = kmeans(&v, 4) {
        let (s1, s2, s3) = (c[1] - c[0], c[2] - c[1], c[3] - c[2]);
        let span = c[3] - c[0];
        let min_cnt = *cnt.iter().min().unwrap_or(&0);
        let r = span / s2.max(1e-9);
        if s1.min(s2).min(s3) > 2.2 * spread
            && min_cnt as f64 > 0.06 * v.len() as f64
            && r > 2.0
            && r < 4.6
        {
            let mid = (c[0] + c[3]) / 2.0;
            f.fsk_levels = 4;
            for j in 0..4 {
                f.dev_hz[j] = c[j] - mid;
            }
            f.dev_spread = spread;
            return Some((syms, mid));
        }
    }
    let (c, cnt, spread) = kmeans(&v, 2)?;
    let sep = c[1] - c[0];
    if sep > 3.0 * spread && cnt[0].min(cnt[1]) as f64 > 0.1 * v.len() as f64 {
        let mid = (c[0] + c[1]) / 2.0;
        f.fsk_levels = 2;
        f.dev_hz = [c[0] - mid, c[1] - mid, 0.0, 0.0];
        f.dev_spread = spread;
        return Some((syms, mid));
    }
    None
}

pub(super) fn smooth(w: &mut Work, rs: f64) {
    let k = ((0.4 * w.fsd / rs.max(1.0)).round() as usize).max(1);
    w.ds = vec![0.0; w.d.len()];
    let mut acc = 0.0f64;
    for i in 0..w.d.len() {
        acc += w.d[i] as f64;
        if i >= k {
            acc -= w.d[i - k] as f64;
        }
        let c = i.saturating_sub(k / 2);
        w.ds[c] = (acc / k as f64) as f32;
    }
}

/// Count `word` (L bits) in the bit stream (and its inverse), with at most
/// `max_err` bit errors. 255 = no bit.
pub(super) fn count_word(b: &[u8], word: u64, l: usize, max_err: u32) -> usize {
    let mut hits = 0;
    let mut i = 0;
    let mask = if l >= 64 { u64::MAX } else { (1u64 << l) - 1 };
    let mut reg = 0u64;
    let mut valid = 0;
    while i < b.len() {
        if b[i] > 1 {
            valid = 0;
            i += 1;
            continue;
        }
        reg = ((reg << 1) | b[i] as u64) & mask;
        valid += 1;
        if valid >= l {
            let e = (reg ^ word).count_ones();
            let ei = (reg ^ (!word & mask)).count_ones();
            if e <= max_err || ei <= max_err {
                hits += 1;
                valid = 0;
            }
        }
        i += 1;
    }
    hits
}

/// The table rates near `rs` (within 1.2 %), else `rs`.
pub(super) fn snap(sigs: &[Signature], rs: f64) -> f64 {
    let (mut best, mut be) = (rs, 0.012);
    for s in sigs.iter().filter(|s| s.k.source == 0) {
        for &r in s.k.rates {
            if r > 1.0 && (rs / r - 1.0).abs() < be {
                be = (rs / r - 1.0).abs();
                best = r;
            }
        }
    }
    best
}

pub(super) fn related(a: Mod, b: Mod) -> bool {
    use Mod::*;
    let g = |m: Mod| match m {
        Fsk2 | Gmsk | Fsk4 => 1,
        Bpsk | Qpsk | Pi4Dqpsk | Psk8 | Qam => 2,
        Am | Carrier | Pulse => 3,
        Fm => 4,
        _ => 0,
    };
    g(a) != 0 && g(a) == g(b)
}

// ---------------------------------------------------------------- identify

/// Identify the signal in `x` (at `fs`); see the module text.
pub fn identify(x: &[Complex32], fs: f64, o: &Options) -> IdResult {
    let t0 = std::time::Instant::now();
    let mut r = identify_impl(x, fs, o);
    r.ms = t0.elapsed().as_secs_f64() * 1e3;
    r
}
