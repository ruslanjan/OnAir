// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! JT65 (A / B / C): 126 symbols of 4096 / 11025 s, 65-FSK (tone 0 sync, 2 .. 65 data) with spacing 2.692 Hz x 1 / 2 / 4,
//! 60 s periods; 72-bit messages as 12 six-bit symbols of a Reed-Solomon (63,12) code over GF(64), 7 x 9 interleaving, Gray code.
//! Decoder: a spectrogram at 11025 Hz -> the sync pattern over frequency and time -> a fine fit (and Doppler drift) -> the 64
//! tone energies of every data symbol -> symbol probabilities -> Reed-Solomon errors-and-erasures decoding with erasures of the
//! least reliable symbols (fixed counts, then random sets drawn by reliability rank) -> the codeword nearest the received
//! energies, with a plausibility test. Port of core/src/hfdig/hfdig_jt65.cpp (after WSJT-X lib/gen65.f90, interleave63.f90,
//! sync65.f90 and K. Karn's Reed-Solomon codec, GPL-3).

use crate::common::{AUDIO_RATE, FtxDecode, Slot};
use crate::dsp::{self, Cand, igray_inv, log_i0};
use std::collections::HashSet;
use std::sync::OnceLock;

const NPRC: [u8; 126] = [
    1, 0, 0, 1, 1, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0, 0, 1, 0, 0, 0, 1,
    1, 1, 0, 0, 1, 1, 1, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0, 1, 1, 0, 0, 1, 1,
    0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 0, 1, 0,
    1, 1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1,
];

struct Gf {
    ex: [u8; 256],
    lg: [u8; 64],
}

fn gf() -> &'static Gf {
    static G: OnceLock<Gf> = OnceLock::new();
    G.get_or_init(|| {
        let mut g = Gf {
            ex: [0; 256],
            lg: [0; 64],
        };
        let mut x = 1usize;
        for i in 0..63 {
            g.ex[i] = x as u8;
            g.lg[x] = i as u8;
            x <<= 1;
            if x & 64 != 0 {
                x ^= 0x43;
            }
        }
        for i in 63..256 {
            g.ex[i] = g.ex[i - 63];
        }
        g
    })
}

impl Gf {
    fn mul(&self, a: u8, b: u8) -> u8 {
        if a != 0 && b != 0 {
            self.ex[self.lg[a as usize] as usize + self.lg[b as usize] as usize]
        } else {
            0
        }
    }
    fn inv(&self, a: u8) -> u8 {
        self.ex[(63 - self.lg[a as usize] as usize) % 63]
    }
    fn pw(&self, e: i64) -> u8 {
        self.ex[e.rem_euclid(63) as usize]
    }
}

const FCR: i64 = 3;
const NROOTS: usize = 51;

fn gen_poly() -> &'static [u8] {
    static G: OnceLock<Vec<u8>> = OnceLock::new();
    G.get_or_init(|| {
        let f = gf();
        let mut p = vec![1u8];
        for j in 0..NROOTS {
            let r = f.pw(FCR + j as i64);
            let mut q = vec![0u8; p.len() + 1];
            for i in 0..p.len() {
                q[i + 1] ^= p[i];
                q[i] ^= f.mul(p[i], r);
            }
            p = q;
        }
        p
    })
}

/// RS(63,12): dgen = the 12 data symbols -> the 63 symbols before interleaving (parity first, as WSJT-X / Karn).
pub fn rs_encode63(dgen: &[u8; 12]) -> [u8; 63] {
    let f = gf();
    let g = gen_poly();
    let mut reg = [0u8; NROOTS];
    for i in 0..12 {
        let fb = dgen[11 - i] ^ reg[0];
        for j in 0..NROOTS - 1 {
            reg[j] = reg[j + 1] ^ f.mul(fb, g[NROOTS - 1 - j]);
        }
        reg[NROOTS - 1] = f.mul(fb, g[0]);
    }
    let mut sent = [0u8; 63];
    for i in 0..NROOTS {
        sent[NROOTS - 1 - i] = reg[i];
    }
    sent[NROOTS..].copy_from_slice(dgen);
    sent
}

fn syndromes(cw: &[u8; 63]) -> [u8; NROOTS] {
    let f = gf();
    let mut s = [0u8; NROOTS];
    for (j, sj) in s.iter_mut().enumerate() {
        let a = f.pw(FCR + j as i64);
        let mut v = 0u8;
        for &c in cw {
            v = f.mul(v, a) ^ c;
        }
        *sj = v;
    }
    s
}

/// Errors and erasures (indices into the codeword, cw[0] = the highest power). Returns the number of symbols changed.
pub fn rs_decode63(cw: &mut [u8; 63], era: &[usize]) -> Option<usize> {
    let f = gf();
    let ne = era.len();
    if ne > NROOTS {
        return None;
    }
    let s = syndromes(cw);
    if s.iter().all(|&v| v == 0) {
        return Some(0);
    }
    let mut gam = vec![1u8];
    for &e in era {
        let x = f.pw(62 - e as i64);
        let mut q = vec![0u8; gam.len() + 1];
        for i in 0..gam.len() {
            q[i] ^= gam[i];
            q[i + 1] ^= f.mul(gam[i], x);
        }
        gam = q;
    }
    let mut t = [0u8; NROOTS];
    for j in 0..NROOTS {
        let mut v = 0u8;
        for i in 0..=ne.min(j) {
            v ^= f.mul(gam[i], s[j - i]);
        }
        t[j] = v;
    }
    let nn = NROOTS - ne;
    let mut c = vec![1u8];
    let mut b = vec![1u8];
    let (mut l, mut m, mut bb) = (0usize, 1usize, 1u8);
    for n in 0..nn {
        let mut d = t[ne + n];
        for i in 1..=l.min(c.len() - 1) {
            d ^= f.mul(c[i], t[ne + n - i]);
        }
        if d == 0 {
            m += 1;
            continue;
        }
        let coef = f.mul(d, f.inv(bb));
        let mut cn = c.clone();
        if cn.len() < b.len() + m {
            cn.resize(b.len() + m, 0);
        }
        for i in 0..b.len() {
            cn[i + m] ^= f.mul(coef, b[i]);
        }
        if 2 * l <= n {
            b = c.clone();
            l = n + 1 - l;
            bb = d;
            m = 1;
        } else {
            m += 1;
        }
        c = cn;
    }
    if ne + 2 * l > NROOTS {
        return None;
    }
    let mut lam = vec![0u8; gam.len() + c.len() - 1];
    for i in 0..gam.len() {
        for j in 0..c.len() {
            lam[i + j] ^= f.mul(gam[i], c[j]);
        }
    }
    let mut deg = lam.len() - 1;
    while deg > 0 && lam[deg] == 0 {
        deg -= 1;
    }
    if deg != ne + l {
        return None;
    }
    let mut pos = Vec::with_capacity(deg);
    for p in 0..63 {
        let xinv = -(62 - p as i64);
        let mut v = 0u8;
        for (i, &li) in lam.iter().enumerate().take(deg + 1) {
            v ^= f.mul(li, f.pw(xinv * i as i64));
        }
        if v == 0 {
            pos.push(p);
        }
    }
    if pos.len() != deg {
        return None;
    }
    let mut om = [0u8; NROOTS];
    for i in 0..NROOTS {
        let mut v = 0u8;
        for j in 0..=deg.min(i) {
            v ^= f.mul(lam[j], s[i - j]);
        }
        om[i] = v;
    }
    let mut out = *cw;
    for &p in &pos {
        let xe = 62 - p as i64;
        let mut num = 0u8;
        for (i, &o) in om.iter().enumerate() {
            num ^= f.mul(o, f.pw(-xe * i as i64));
        }
        let mut den = 0u8;
        let mut i = 1;
        while i <= deg {
            den ^= f.mul(lam[i], f.pw(-xe * (i as i64 - 1)));
            i += 2;
        }
        if den == 0 {
            return None;
        }
        out[p] ^= f.mul(f.mul(num, f.pw(xe * (1 - FCR))), f.inv(den));
    }
    if syndromes(&out).iter().any(|&v| v != 0) {
        return None;
    }
    let changed = out.iter().zip(cw.iter()).filter(|(a, b)| a != b).count();
    *cw = out;
    Some(changed)
}

fn interleave63(inp: &[u8; 63]) -> [u8; 63] {
    let mut out = [0u8; 63];
    for i in 0..7 {
        for j in 0..9 {
            out[j + 9 * i] = inp[i + 7 * j];
        }
    }
    out
}

/// 126 tones: 0 sync, 2 + gray(symbol) data.
pub fn tones(msg: &str) -> Option<Vec<u8>> {
    if msg.trim().is_empty() {
        return None;
    }
    let dgen = crate::jt72::pack(msg);
    let tx = interleave63(&rs_encode63(&dgen));
    let mut t = vec![0u8; 126];
    let mut k = 0;
    for j in 0..126 {
        if NPRC[j] == 0 {
            let s = tx[k];
            k += 1;
            t[j] = (s ^ (s >> 1)) + 2;
        }
    }
    Some(t)
}

const RATE: f64 = 11025.0;
const N: usize = 4096;
const HOP: usize = 1024;
const MIN_SYNC: f32 = 0.7;
const MAX_CAND: usize = 16;
const TRIALS: usize = 3000;
const ERA_WIDTH: f64 = 70.0;

fn sync_tones() -> Vec<i8> {
    NPRC.iter().map(|&v| if v != 0 { 0 } else { -1 }).collect()
}

struct Ok65 {
    d: FtxDecode,
    start: i64,
    freq: f64,
}

/// Decodes one slot of JT65 (s.sub: 0 A, 1 B, 2 C).
pub fn decode(s: &Slot) -> Vec<FtxDecode> {
    let mut res = Vec::new();
    let mult = 1i64 << s.sub.min(2);
    let df = RATE / N as f64;
    let mut y = dsp::resample(&s.x, AUDIO_RATE, RATE);
    let t0 = 1.0;
    let bin_lo = ((s.f_lo / df).floor() as i64).max(2);
    let f_max_bin = (s.f_hi / df).ceil() as i64;
    let bin_hi = (N as i64 / 2 - 2).min(f_max_bin + 66 * mult + 2);
    let st = sync_tones();
    let mut seen = HashSet::new();
    for pass in 0..3 {
        let sg = dsp::spectrogram(&y, N, HOP, bin_lo, bin_hi, true);
        if sg.frames < 4 * 125 + 1 {
            return res;
        }
        let lag_lo = (((t0 + s.dt_min - s.x0) * RATE / HOP as f64).floor()).max(0.0) as usize;
        let lag_hi = ((t0 + s.dt_max - s.x0) * RATE / HOP as f64)
            .ceil()
            .min((sg.frames - 1 - 4 * 125) as f64);
        if lag_hi < lag_lo as f64 {
            return res;
        }
        let nb = (sg.n_bins as i64).min(f_max_bin - bin_lo + 1).max(0) as usize;
        let cands = dsp::sync_scan(
            &sg,
            &st,
            mult,
            4,
            lag_lo,
            lag_hi as usize,
            nb,
            MIN_SYNC,
            MAX_CAND,
            3,
        );
        let mut taken: Vec<(f64, f64)> = Vec::new();
        let mut found = false;
        for c in cands {
            let f = c.bin as f64 * df;
            if taken
                .iter()
                .any(|sp| f > sp.0 - 3.0 * df && f < sp.1 + 3.0 * df)
            {
                continue;
            }
            let Some(ok) = try_candidate(&y, s, &c, t0, mult, df) else {
                continue;
            };
            if let Some(tn) = tones(&ok.d.msg) {
                let fr: Vec<f64> = tn
                    .iter()
                    .map(|&t| ok.freq + f64::from(t) * df * mult as f64)
                    .collect();
                dsp::subtract_tones(&mut y, RATE, ok.start, N, &fr);
            }
            taken.push((ok.freq, ok.freq + 66.0 * mult as f64 * df));
            found = true;
            if !seen.insert(ok.d.msg.clone()) {
                continue;
            }
            let mut d = ok.d;
            d.pass = pass;
            res.push(d);
        }
        if !found {
            break;
        }
    }
    res
}

fn try_candidate(y: &[f32], s: &Slot, c: &Cand, t0: f64, mult: i64, df: f64) -> Option<Ok65> {
    let st = sync_tones();
    let mut bs = (c.lag * HOP) as i64;
    let mut bf = c.bin as f64 * df;
    let step = df * mult as f64;
    dsp::fine_fit(y, RATE, N, &st, step, &mut bs, &mut bf, df);
    let eps = dsp::drift_search(y, RATE, N, &st, step, bs, &mut bf, df);
    let yw;
    let yy: &[f32] = if eps != 0.0 {
        yw = dsp::warp_drift(y, eps, bs as f64 + 0.5 * 126.0 * N as f64, RATE);
        dsp::fine_fit(&yw, RATE, N, &st, step, &mut bs, &mut bf, df);
        &yw
    } else {
        y
    };
    let b0 = (bf / df).round() as i64;
    let shift = bf - b0 as f64 * df;
    let nb = (66 * mult + 1) as usize;
    let mut pw = vec![vec![0f32; nb]; 126];
    for (i, p) in pw.iter_mut().enumerate() {
        dsp::symbol_powers(yy, RATE, bs + (i * N) as i64, N, shift, b0, p);
    }
    let (mut es, mut nn, mut ns) = (0f64, 0f64, 0usize);
    for i in 0..126 {
        if NPRC[i] != 0 {
            es += f64::from(pw[i][0]);
            ns += 1;
        }
        nn += f64::from(pw[i][mult as usize]);
    }
    es /= ns as f64;
    nn /= 126.0;
    if !(nn > 0.0) {
        return None;
    }
    let sig = (es - nn).max(0.05 * nn);
    let mut q = vec![[0f64; 64]; 63];
    let mut hard = [0u8; 63];
    let mut rel = [0f64; 63];
    let mut k = 0;
    for i in 0..126 {
        if NPRC[i] != 0 {
            continue;
        }
        let tp = k;
        k += 1;
        let mut l = [0f64; 64];
        let mut mx = -1e300f64;
        for g in 0..64 {
            let e = f64::from(pw[i][(g + 2) * mult as usize]);
            l[g] = log_i0(2.0 * (sig * e).sqrt() / nn);
            mx = mx.max(l[g]);
        }
        let mut tot = 0.0;
        for v in &mut l {
            *v = (*v - mx).exp();
            tot += *v;
        }
        let (ii, jj) = (tp / 9, tp % 9);
        let cw = 62 - (ii + 7 * jj);
        for g in 0..64 {
            q[cw][igray_inv(g)] = (l[g] / tot).max(1e-12);
        }
        let mut bv = 0;
        for v in 1..64 {
            if q[cw][v] > q[cw][bv] {
                bv = v;
            }
        }
        hard[cw] = bv as u8;
        rel[cw] = q[cw][bv];
    }
    let mut order: Vec<usize> = (0..63).collect();
    order.sort_by(|&a, &b| rel[a].total_cmp(&rel[b]));
    let mut best_cost = 1e300;
    let mut best_cw = [0u8; 63];
    let mut best_ne: Option<usize> = None;
    let mut attempt = |era: &[usize], best_ne: &mut Option<usize>| {
        let mut cw = hard;
        if rs_decode63(&mut cw, era).is_none() {
            return;
        }
        let cost: f64 = (0..63)
            .map(|i| q[i][hard[i] as usize].ln() - q[i][cw[i] as usize].ln())
            .sum();
        if cost < best_cost {
            best_cost = cost;
            best_cw = cw;
            *best_ne = Some(era.len());
        }
    };
    for ne in (0..=48).step_by(3) {
        attempt(&order[..ne], &mut best_ne);
    }
    if best_ne.is_none_or(|n| n > 30) {
        let mut rs = 0x9E37_79B9_7F4A_7C15u64;
        let mut rnd = || {
            rs ^= rs << 13;
            rs ^= rs >> 7;
            rs ^= rs << 17;
            ((rs >> 11) as f64 + 0.5) / 9_007_199_254_740_992.0
        };
        let mut era = Vec::with_capacity(51);
        for _ in 0..TRIALS {
            era.clear();
            for (r, &o) in order.iter().enumerate() {
                if era.len() >= 50 {
                    break;
                }
                if (r as f64) < ERA_WIDTH && rnd() < 1.0 - r as f64 / ERA_WIDTH {
                    era.push(o);
                }
            }
            attempt(&era, &mut best_ne);
        }
    }
    let ne = best_ne?;
    let mut sent = [0u8; 63];
    for i in 0..63 {
        sent[62 - i] = best_cw[i];
    }
    let (msg, free) = crate::jt72::unpack(&sent[51..]);
    if msg.is_empty() {
        return None;
    }
    let avg_p: f64 = (0..63).map(|i| q[i][best_cw[i] as usize]).sum::<f64>() / 63.0;
    let ok = if free {
        ne == 0 && avg_p > 0.35
    } else {
        avg_p > 0.12 || ne == 0
    };
    let snr = 10.0 * (sig / nn * df / 2500.0).log10();
    if !ok || snr < -28.0 {
        return None;
    }
    let mut d = FtxDecode {
        msg,
        hz: bf as f32,
        dt: (bs as f64 / RATE + s.x0 - t0) as f32,
        snr_db: snr.round() as f32,
        ..FtxDecode::default()
    };
    d.fill_call_grid();
    Some(Ok65 {
        d,
        start: bs,
        freq: bf,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rs_corrects_errors_and_erasures() {
        let d: [u8; 12] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];
        let mut cw = rs_encode63(&d);
        // reversed order as the decoder sees it
        cw.reverse();
        let good = cw;
        for i in 0..20 {
            cw[i * 3] ^= 0x15;
        }
        let era: Vec<usize> = (0..10).map(|i| i * 3).collect();
        assert!(rs_decode63(&mut cw, &era).is_some());
        assert_eq!(cw, good);
    }
}
