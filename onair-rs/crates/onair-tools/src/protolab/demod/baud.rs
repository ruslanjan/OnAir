// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The state of each sample: 2 levels at the mid-range, 4 at three
/// thresholds, two channels as a 2-bit state.
fn quantise(s: &Soft, levels: usize) -> Vec<i32> {
    let n = s.a.len();
    if s.two_channels() {
        return (0..n)
            .map(|i| (if s.a[i] > 0.0 { 2 } else { 0 }) | (if s.b[i] > 0.0 { 1 } else { 0 }))
            .collect();
    }
    let lo = pctf(&s.a, 0.05);
    let hi = pctf(&s.a, 0.95);
    if levels == 4 {
        let t0 = lo + (hi - lo) / 6.0;
        let t1 = lo + (hi - lo) / 2.0;
        let t2 = lo + (hi - lo) * 5.0 / 6.0;
        s.a.iter()
            .map(|v| {
                if *v > t2 {
                    3
                } else if *v > t1 {
                    2
                } else if *v > t0 {
                    1
                } else {
                    0
                }
            })
            .collect()
    } else {
        let mid = 0.5 * (lo + hi);
        s.a.iter().map(|v| (*v > mid) as i32).collect()
    }
}

/// A centred moving average with the edges repeated.
fn boxcar(x: &[f32], w: usize) -> Vec<f32> {
    if w <= 1 || x.is_empty() {
        return x.to_vec();
    }
    let n = x.len();
    let h = w / 2;
    let mut acc = 0.0f64;
    for i in 0..w {
        acc += x[i.saturating_sub(h).min(n - 1)] as f64;
    }
    let mut y = Vec::with_capacity(n);
    for i in 0..n {
        y.push((acc / w as f64) as f32);
        let add = (i + w - h).min(n - 1);
        let sub = i.saturating_sub(h);
        acc += x[add] as f64 - x[sub] as f64;
    }
    y
}

fn runs_of(q: &[i32]) -> Vec<Run> {
    let mut r: Vec<Run> = Vec::new();
    for &v in q {
        match r.last_mut() {
            Some(l) if l.level == v => l.len += 1.0,
            _ => r.push(Run { level: v, len: 1.0 }),
        }
    }
    r
}

fn smoothed(b: &Soft, w: usize) -> Soft {
    Soft {
        a: boxcar(&b.a, w),
        b: if b.two_channels() {
            boxcar(&b.b, w)
        } else {
            Vec::new()
        },
    }
}

fn estimate_with(bursts: &[&Soft], fs: f64, w: usize) -> BaudEstimate {
    let mut est = BaudEstimate::default();
    let mut runs: Vec<f64> = Vec::new();
    for b in bursts {
        if b.a.len() < 32 {
            continue;
        }
        let sm = smoothed(b, w);
        let q = quantise(&sm, if b.two_channels() { 4 } else { 2 });
        let r = runs_of(&q);
        for x in r.iter().take(r.len().saturating_sub(1)).skip(1) {
            if x.len >= 1.5 {
                runs.push(x.len);
            }
        }
    }
    if runs.len() < 6 {
        return est;
    }
    let mut sorted = runs.clone();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let p10 = sorted[sorted.len() / 10];
    let umax = (p10 * 1.35).max(3.0);
    let (mut best_u, mut best_s) = (0.0, -1.0);
    let mut scan: Vec<(f64, f64)> = Vec::new();
    let mut u = 2.0;
    while u <= umax {
        let s = runs.iter().map(|r| (2.0 * PI * r / u).cos()).sum::<f64>() / runs.len() as f64;
        scan.push((u, s));
        if s > best_s {
            best_s = s;
            best_u = u;
        }
        u *= 1.004;
    }
    // the largest unit that explains the runs nearly as well as the best
    let mut pick = best_u;
    for p in &scan {
        if p.1 >= 0.93 * best_s && p.0 > pick * 0.97 && p.1 > 0.6 {
            pick = pick.max(p.0);
        }
    }
    let (mut top, mut top_s) = (pick, -2.0);
    for p in &scan {
        if (p.0 - pick).abs() < pick * 0.04 && p.1 > top_s {
            top_s = p.1;
            top = p.0;
        }
    }
    // mean symbol length over the short runs (1 to 3 symbols)
    let (mut num, mut den) = (0.0, 0.0);
    for r in &runs {
        let k = (r / top).round().max(1.0);
        if k <= 3.0 {
            num += r;
            den += k;
        }
    }
    if den <= 0.0 {
        return est;
    }
    let u = num / den;
    est.baud = fs / u;
    let sc = runs.iter().map(|r| (2.0 * PI * r / u).cos()).sum::<f64>();
    est.quality = (sc / runs.len() as f64).clamp(0.0, 1.0);
    // autocorrelation of the transitions of the first long burst: a second opinion
    if let Some(b) = bursts.iter().find(|b| b.a.len() >= 256) {
        let sm = Soft {
            a: boxcar(&b.a, w),
            b: Vec::new(),
        };
        let q = quantise(&sm, 2);
        let n = q.len().min(20000);
        let t: Vec<f32> = (0..n)
            .map(|i| if i > 0 && q[i] != q[i - 1] { 1.0 } else { 0.0 })
            .collect();
        let max_l = (n / 2).min((umax * 12.0) as usize);
        let mut a = vec![0f64; max_l.max(1)];
        let mut mx = 0.0f64;
        for l in 2..max_l {
            let s: f64 = (0..n - l).map(|i| (t[i] * t[i + l]) as f64).sum();
            a[l] = s;
            mx = mx.max(s);
        }
        for l in 3..max_l.saturating_sub(1) {
            if a[l] >= 0.6 * mx && a[l] >= a[l - 1] && a[l] >= a[l + 1] && mx > 0.0 {
                est.from_autocorr = fs / l as f64;
                break;
            }
        }
    }
    est.smoothing = w;
    est
}

/// The frequency or envelope of a noisy burst chatters around the slicing
/// level, so the intervals are measured with several smoothing widths and
/// the cleanest wins. Then the edges of each burst are fitted to a line
/// (time = start + symbol index x length) for a precise length.
pub fn estimate_baud(bursts: &[&Soft], fs: f64, levels: usize) -> BaudEstimate {
    let mut best = BaudEstimate::default();
    if !(fs > 0.0) {
        return best;
    }
    for w in [1usize, 2, 3, 4, 6, 8, 12, 16, 24, 32, 48] {
        let e = estimate_with(bursts, fs, w);
        if e.baud > 0.0
            && e.baud < fs / 1.6
            && (w as f64) <= (0.4 * fs / e.baud).max(1.0)
            && e.quality > best.quality + 0.01
        {
            best = e;
        }
    }
    if best.baud <= 0.0 {
        return best;
    }
    let sm: Vec<Soft> = bursts
        .iter()
        .filter(|b| b.a.len() >= 64)
        .map(|b| smoothed(b, best.smoothing))
        .collect();
    let mut u = fs / best.baud;
    for _ in 0..4 {
        let (mut sxy, mut sxx) = (0.0, 0.0);
        for x in &sm {
            let r = runs_of(&quantise(x, if x.two_channels() { 4 } else { levels }));
            let mut t = Vec::new();
            let mut nn = Vec::new();
            let (mut pos, mut cnt, mut last_edge) = (0.0, 0.0, 0.0);
            let mut have = false;
            for i in 0..r.len() {
                let sliver = r[i].len < 0.5 * u && i > 0 && i + 1 < r.len();
                if !sliver && i > 0 {
                    if have {
                        cnt += ((pos - last_edge) / u).round().max(1.0);
                    }
                    t.push(pos);
                    nn.push(cnt);
                    last_edge = pos;
                    have = true;
                }
                pos += r[i].len;
            }
            if t.len() < 4 {
                continue;
            }
            let mt = t.iter().sum::<f64>() / t.len() as f64;
            let mn = nn.iter().sum::<f64>() / t.len() as f64;
            for j in 0..t.len() {
                sxy += (nn[j] - mn) * (t[j] - mt);
                sxx += (nn[j] - mn) * (nn[j] - mn);
            }
        }
        if sxx <= 0.0 {
            break;
        }
        let nu = sxy / sxx;
        if nu < 0.85 * u || nu > 1.15 * u {
            break;
        }
        u = nu;
    }
    best.baud = fs / u;
    best
}

/// The bits at the symbol centres, with a clock that follows the
/// transitions. `levels` 2 (1 bit per symbol) or 4 (2 bits, Gray).
pub fn slice_bits(s: &Soft, fs: f64, baud: f64, levels: usize, invert: bool) -> Vec<u8> {
    let mut bits = Vec::new();
    if s.a.len() < 8 || !(baud > 0.0) || !(fs > 0.0) {
        return bits;
    }
    let mut spb = fs / baud;
    if spb < 1.5 {
        return bits;
    }
    let f = smoothed(s, (spb * 0.5).round().max(1.0) as usize);
    let runs = runs_of(&quantise(&f, levels));
    // glitches shorter than 0.4 symbol go into the run before them
    let mut r: Vec<Run> = Vec::new();
    for x in runs {
        match r.last_mut() {
            Some(l) if x.len < 0.4 * spb || l.level == x.level => l.len += x.len,
            _ => r.push(x),
        }
    }
    let mut m: Vec<Run> = Vec::new();
    for x in r {
        match m.last_mut() {
            Some(l) if l.level == x.level => l.len += x.len,
            _ => m.push(x),
        }
    }
    let two = s.two_channels();
    let top = if two { 3 } else { levels as i32 - 1 };
    const GRAY: [i32; 4] = [0, 1, 3, 2];
    for i in 0..m.len() {
        let mut k = ((m[i].len / spb).round() as i64).max(1) as usize;
        if i + 1 == m.len() {
            k = k.min(16);
        }
        if i > 0 && i + 1 < m.len() && (2..=8).contains(&k) {
            spb += 0.05 * (m[i].len / k as f64 - spb);
        }
        let level = if invert { top - m[i].level } else { m[i].level };
        for _ in 0..k.min(100_000) {
            if two {
                bits.push(((level >> 1) & 1) as u8);
                bits.push((level & 1) as u8);
            } else if levels == 4 {
                let g = GRAY[(level & 3) as usize];
                bits.push(((g >> 1) & 1) as u8);
                bits.push((g & 1) as u8);
            } else {
                bits.push((level & 1) as u8);
            }
        }
    }
    bits
}
