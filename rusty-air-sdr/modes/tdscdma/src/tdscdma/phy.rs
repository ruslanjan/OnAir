// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TD-SCDMA (UTRA TDD 1.28 Mcps) codes, the test transmitter and the cell search. References: TS 25.221 (frame and
//! burst structure 5A.1, 5A.2.2, 5A.3.5; the basic midamble codes, Annex AA, with the binary to complex rule of 5A.2.3)
//! and TS 25.223 (the SYNC-DL codes, Annex AA.1; their phase quadruples, 8.1.1; the code groups and cell parameters
//! and their cycling with the SFN, Tables 7E and 7F).

use super::tables::{MID_HEX, SCR, SYNC_DL_HEX};
use crate::util::{
    Cd, FftPair, Rng, at, db, filter_centred, polar, remainder, rrc_taps, shape_chips,
};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

pub const CHIP_RATE: f64 = 1.28e6;
/// The working rate: two samples per chip.
pub const FS: f64 = 2.0 * CHIP_RATE;
/// 5 ms.
pub const SUBFRAME_CHIPS: usize = 6400;
/// SYNC-DL starts after time slot 0 and the DwPTS guard (TS 25.221 Figure 18I).
pub const SYNC_DL_CHIP: usize = 864 + 32;
/// The time slot 0 midamble start.
pub const MID_CHIP: usize = 352;
/// SYNC-DL phase quadruples (TS 25.223 Table 8), degrees: S1 = a P-CCPCH in the next 4 sub-frames, S2 = none.
pub const S1: [i32; 4] = [135, 45, 225, 135];
pub const S2: [i32; 4] = [315, 225, 315, 45];
const H: i32 = 12;
const ROLL_OFF: f64 = 0.22;

fn hex_bits(h: &str, n: usize) -> Vec<f32> {
    let mut v = Vec::with_capacity(n);
    for c in h.chars() {
        let d = c.to_digit(16).unwrap_or(0);
        for b in (0..4).rev() {
            if v.len() < n {
                v.push(if (d >> b) & 1 != 0 { 1.0 } else { -1.0 });
            }
        }
    }
    v
}

/// j^e.
fn jpow(e: i64) -> Complex32 {
    match e.rem_euclid(4) {
        0 => Complex32::new(1.0, 0.0),
        1 => Complex32::new(0.0, 1.0),
        2 => Complex32::new(-1.0, 0.0),
        _ => Complex32::new(0.0, -1.0),
    }
}

/// SYNC-DL code `code` (64 chips): s_i (-j)^i, i from 1 (TS 25.223 8.1).
pub fn sync_dl(code: usize) -> Vec<Complex32> {
    let b = hex_bits(SYNC_DL_HEX[code & 31], 64);
    (0..64).map(|i| jpow(-(i as i64 + 1)) * b[i]).collect()
}

/// Basic midamble `code` (128 chips): m_i j^i, i from 1 (TS 25.221 5A.2.3).
pub fn basic_midamble(code: usize) -> Vec<Complex32> {
    let b = hex_bits(MID_HEX[code & 127], 128);
    (0..128).map(|i| jpow(i as i64 + 1) * b[i]).collect()
}

/// The 144 chip midamble of shift `k` (1 ..= kk) of a basic code, kk = 8 in time slot 0 (W = 128 / kk).
pub fn midamble(code: usize, k: usize, kk: usize) -> Vec<Complex32> {
    let m = basic_midamble(code);
    let w = 128 / kk;
    (0..144).map(|i| m[(i + (kk - k) * w) % 128]).collect()
}

/// The cell parameter used in a frame with odd SFN, given the one of even SFN (TS 25.223 Table 7F).
pub fn odd_param(even: usize) -> usize {
    even ^ 1
}

/// One test cell.
#[derive(Clone, Debug)]
pub struct TxCell {
    /// The initial cell parameter (used in even SFN frames); its code group is `cell_param / 4`.
    pub cell_param: usize,
    /// SFN of the first frame.
    pub sfn0: i64,
    pub amp: f64,
    /// Where the first sub-frame starts (chips, may be negative).
    pub chip_offset: i64,
    /// Send S2 (no P-CCPCH) in every second quadruple instead of always S1.
    pub s2_every: bool,
}

/// The complex baseband of one cell at `FS` (no carrier offset, no noise), `samples` long.
pub fn generate_cell(c: &TxCell, samples: usize, seed: u64) -> Vec<Complex32> {
    let mut rng = Rng::new(seed);
    let n_chips = samples / 2 + 2 * H as usize;
    let mut ch = vec![Complex32::new(0.0, 0.0); n_chips];
    let sd = sync_dl(c.cell_param / 4);
    let qp = |bits: u32| {
        Complex32::new(
            if bits & 1 != 0 { -1.0 } else { 1.0 },
            if bits & 2 != 0 { -1.0 } else { 1.0 },
        ) * std::f32::consts::FRAC_1_SQRT_2
    };
    let sf = SUBFRAME_CHIPS as i64;
    let first = if c.chip_offset <= 0 {
        -c.chip_offset / sf
    } else {
        -((c.chip_offset + sf - 1) / sf)
    };
    let mut s = first;
    loop {
        let base = c.chip_offset + s * sf;
        if base >= n_chips as i64 {
            break;
        }
        let abs = 2 * c.sfn0 + s; // absolute sub-frame count (2 per frame)
        let sfn = abs.div_euclid(2);
        let param = if sfn & 1 != 0 {
            odd_param(c.cell_param)
        } else {
            c.cell_param
        };
        let quad = abs.rem_euclid(4) as usize;
        let qn = abs.div_euclid(4);
        let ph = if c.s2_every && qn & 1 != 0 {
            S2[quad]
        } else {
            S1[quad]
        };
        let mut put = |chip: i64, v: Complex32| {
            let k = base + chip;
            if k >= 0 && k < n_chips as i64 {
                ch[k as usize] += v;
            }
        };
        // time slot 0: the two P-CCPCH codes (SF 16, the cell's scrambling code) with random data, the midambles m(1) + m(2)
        let sc = &SCR[param & 127];
        for f in 0..2 {
            let start = if f == 1 { 496 } else { 0 };
            for sym in 0..22 {
                let d1 = qp(rng.next_u32() & 3);
                let d2 = qp(rng.next_u32() & 3);
                for q in 0..16 {
                    let i = sym * 16 + q;
                    // OVSF codes c16^(1) = all ones and c16^(2) = (+1 x 8, -1 x 8)
                    let o2 = if q < 8 { 1.0 } else { -1.0 };
                    let v = (d1 + d2 * o2) * f32::from(sc[q]) * jpow(-((i % 16) as i64 + 1)) * 0.5;
                    put(start + i as i64, v);
                }
            }
        }
        let m1 = midamble(param, 1, 8);
        let m2 = midamble(param, 2, 8);
        for i in 0..144 {
            put(
                (MID_CHIP + i) as i64,
                (m1[i] + m2[i]) * std::f32::consts::FRAC_1_SQRT_2,
            );
        }
        // DwPTS: 32 chips guard, the SYNC-DL turned by the quadruple's phase relative to m(1)
        let rot = Complex32::from_polar(1.0, (f64::from(ph) * PI / 180.0) as f32);
        for i in 0..64 {
            put((SYNC_DL_CHIP + i) as i64, sd[i] * rot);
        }
        // time slots 4 - 6: downlink traffic with the cell's midamble m(3)
        let m3 = midamble(param, 3, 8);
        let ts4 = 864 + 96 + 96 + 160 + 3 * 864;
        for t in 0..3 {
            let ts = ts4 + t * 864;
            for i in 0..704 {
                let chip = ts + if i < 352 { i } else { i + 144 };
                let re = if rng.next_u32() & 1 != 0 { -0.5 } else { 0.5 };
                let im = if rng.next_u32() & 1 != 0 { -0.5 } else { 0.5 };
                put(
                    chip as i64,
                    Complex32::new(re, im) * std::f32::consts::SQRT_2,
                );
            }
            for i in 0..144 {
                put((ts + 352 + i) as i64, m3[i]);
            }
        }
        s += 1;
    }
    let h = rrc_taps(H, ROLL_OFF, 2.0);
    let mut out = shape_chips(&ch, &h, samples);
    for v in out.iter_mut() {
        *v *= c.amp as f32;
    }
    out
}

/// One cell found.
#[derive(Clone, Debug, Default)]
pub struct Found {
    /// SYNC-DL code = code group.
    pub sync_dl: usize,
    /// The initial cell parameter (even SFN); `None` when the midamble was not identified.
    pub cell_param: Option<usize>,
    /// The first whole frame of the block has an even SFN (`Some(true)`), odd, or unknown.
    pub even_first: Option<bool>,
    /// The first sub-frame start in the block (samples at `FS`).
    pub subframe_start: usize,
    pub quad_s1: usize,
    pub quad_s2: usize,
    pub cfo_hz: f64,
    pub level_dbfs: f64,
    pub snr_db: f64,
    /// How clearly the midamble chose the parameter (best over second best pair).
    pub mid_score: f64,
    pub subframes: usize,
}

/// Search options.
#[derive(Clone, Copy, Debug)]
pub struct SearchOpts {
    pub max_cells: usize,
    pub thresh: f64,
}

impl Default for SearchOpts {
    fn default() -> Self {
        SearchOpts {
            max_cells: 6,
            thresh: 6.0,
        }
    }
}

/// Finds the cells in a block at `FS` (at least four sub-frames; 80 ms is the usual block).
pub fn search(x: &[Complex32], o: &SearchOpts, fft: &mut Option<FftPair>) -> Vec<Found> {
    let mut out = Vec::new();
    let sfs = 2 * SUBFRAME_CHIPS; // samples per sub-frame
    let n = x.len();
    if n < 4 * sfs {
        return out;
    }
    let h = rrc_taps(H, ROLL_OFF, 2.0);
    let mut y = filter_centred(x, &h, 0.5);
    // ---- SYNC-DL: FFT correlation with each code, folded over the sub-frames
    let mut nn = 1;
    while nn < n + 256 {
        nn <<= 1;
    }
    if fft.as_ref().is_none_or(|f| f.n != nn) {
        *fft = Some(FftPair::new(nn));
    }
    let Some(f) = fft.as_ref() else { return out };
    let mut yy = vec![Complex32::new(0.0, 0.0); nn];
    yy[..n].copy_from_slice(&y);
    f.fwd.process(&mut yy);
    let n_sub = (n - 256) / sfs;
    let mut fold = vec![vec![0f32; sfs]; 32];
    let mut r = vec![Complex32::new(0.0, 0.0); nn];
    for (c, fc) in fold.iter_mut().enumerate() {
        r.fill(Complex32::new(0.0, 0.0));
        for (i, v) in sync_dl(c).into_iter().enumerate() {
            r[2 * i] = v;
        }
        f.fwd.process(&mut r);
        for k in 0..nn {
            r[k] = yy[k] * r[k].conj();
        }
        f.inv.process(&mut r);
        for t in 0..n_sub * sfs {
            fc[t % sfs] += r[t].norm_sqr();
        }
    }
    let mut all: Vec<f32> = fold
        .iter()
        .flat_map(|fc| fc.iter().step_by(8).copied())
        .collect();
    let mid = all.len() / 2;
    all.select_nth_unstable_by(mid, f32::total_cmp);
    let med = f64::from(all[mid]).max(1e-30);
    let mut cands: Vec<(usize, usize, f64)> = Vec::new();
    for (c, fc) in fold.iter().enumerate() {
        let mut bt = 0;
        for t in 1..sfs {
            if fc[t] > fc[bt] {
                bt = t;
            }
        }
        let v = f64::from(fc[bt]);
        if v > o.thresh * med {
            cands.push((c, bt, v));
        }
    }
    cands.sort_by(|a, b| b.2.total_cmp(&a.2));
    for &(code, t_peak, _) in &cands {
        if out.len() >= o.max_cells {
            break;
        }
        let s = sync_dl(code);
        // the first whole sub-frame
        let mut t0 = t_peak as i64 - 2 * SYNC_DL_CHIP as i64;
        while t0 < 0 {
            t0 += sfs as i64;
        }
        let t0 = t0 as usize;
        if n < t0 + 16 {
            continue;
        }
        let subs = (n - t0 - 16) / sfs;
        if subs < 2 {
            continue;
        }
        let sd_at = |y: &[Complex32], t: usize, i0: usize, i1: usize, w: f64| -> Cd {
            let mut a = Cd::new(0.0, 0.0);
            for i in i0..i1 {
                let tt = t as f64 + 2.0 * i as f64;
                let v = at(y, t + 2 * i) * s[i].conj();
                a += Cd::new(f64::from(v.re), f64::from(v.im)) * polar(-w * tt);
            }
            a
        };
        // the carrier from the two halves of every SYNC-DL
        let mut d = Cd::new(0.0, 0.0);
        for k in 0..subs {
            let t = t0 + k * sfs + 2 * SYNC_DL_CHIP;
            d += sd_at(&y, t, 32, 64, 0.0) * sd_at(&y, t, 0, 32, 0.0).conj();
        }
        let w = d.arg() / 64.0; // rad per sample (32 chips = 64 samples apart)
        let mut fd = Found {
            sync_dl: code,
            subframe_start: t0,
            subframes: subs,
            cfo_hz: w * FS / (2.0 * PI),
            ..Found::default()
        };
        // ---- per sub-frame: the midambles of the code group, the SYNC-DL phase against m(1)
        let mut sdv = vec![Cd::new(0.0, 0.0); subs];
        let mut score = vec![[0f64; 4]; subs];
        let mut h1 = vec![[Cd::new(0.0, 0.0); 4]; subs];
        let base: Vec<Vec<Complex32>> = (0..4).map(|p| basic_midamble(4 * code + p)).collect();
        let ref1: Vec<Vec<Complex32>> = (0..4)
            .map(|p| midamble(4 * code + p, 1, 8)[16..].to_vec())
            .collect();
        let (mut pw, mut pn) = (0.0, 0.0);
        let mut win = [Cd::new(0.0, 0.0); 128];
        for k in 0..subs {
            let sb = t0 + k * sfs;
            sdv[k] = sd_at(&y, sb + 2 * SYNC_DL_CHIP, 0, 64, w) / 64.0;
            for (i, wv) in win.iter_mut().enumerate() {
                let idx = sb + 2 * (MID_CHIP + 16 + i);
                let v = at(&y, idx);
                *wv = Cd::new(f64::from(v.re), f64::from(v.im)) * polar(-w * idx as f64);
            }
            for p in 0..4 {
                let b = &base[p];
                let mut best = 0f64;
                for sh in 0..128 {
                    let mut a = Cd::new(0.0, 0.0);
                    for i in 0..128 {
                        let r = b[(i + sh) & 127];
                        a += win[i] * Cd::new(f64::from(r.re), -f64::from(r.im));
                    }
                    best = best.max(a.norm_sqr());
                }
                score[k][p] = best;
                let mut a = Cd::new(0.0, 0.0);
                for i in 0..128 {
                    let r = ref1[p][i];
                    a += win[i] * Cd::new(f64::from(r.re), -f64::from(r.im));
                }
                h1[k][p] = a / 128.0;
            }
            pw += sdv[k].norm_sqr();
            for i in 0..32 {
                pn += f64::from(at(&y, sb + 2 * (864 + i)).norm_sqr()); // the DwPTS guard
            }
        }
        fd.level_dbfs = db(pw / subs as f64);
        fd.snr_db = 10.0
            * ((pw / subs as f64) / (pn / (32.0 * subs as f64)).max(1e-20))
                .max(1e-6)
                .log10();
        // ---- the parameter pair and the frame alignment: frames of 2 sub-frames alternate between p and p ^ 1
        let par_of = |k: usize, a: usize, p: usize| if ((k + a) / 2) & 1 != 0 { p ^ 1 } else { p };
        let (mut best_h, mut bp, mut ba) = (-1.0, 0, 0);
        for p in 0..4 {
            for a in 0..2 {
                let sum: f64 = (0..subs).map(|k| score[k][par_of(k, a, p)]).sum();
                if sum > best_h {
                    best_h = sum;
                    bp = p;
                    ba = a;
                }
            }
        }
        // the competitor that matters: the other pair (p ^ 2) with any alignment
        let mut other = 0f64;
        for a in 0..2 {
            let sum: f64 = (0..subs).map(|k| score[k][par_of(k, a, bp ^ 2)]).sum();
            other = other.max(sum);
        }
        fd.mid_score = if other > 0.0 { best_h / other } else { 0.0 };
        // ---- the SYNC-DL phase quadruples: where they start is an even SFN, sub-frame 0. A carrier offset error turns
        // every phase by the same angle (the SYNC-DL comes about 0.4 ms after the midamble), so that common angle is
        // searched too: the smallest one that explains the most quadruples.
        let phs: Vec<f64> = (0..subs)
            .map(|k| (sdv[k] * h1[k][par_of(k, ba, bp)].conj()).arg() * 180.0 / PI)
            .collect();
        let (mut best_off, mut best_cnt, mut s1, mut s2, mut best_delta) = (None, 0, 0, 0, 999i32);
        for delta in (-175i32..=180).step_by(5) {
            for off in 0..4 {
                let (mut cnt, mut c1, mut c2) = (0, 0, 0);
                let mut k0 = (4 - off) % 4;
                while k0 + 4 <= subs {
                    let (mut m1, mut m2) = (0, 0);
                    for j in 0..4 {
                        let ph = phs[k0 + j] - f64::from(delta);
                        let near = |deg: i32| remainder(ph - f64::from(deg), 360.0).abs() < 40.0;
                        m1 += usize::from(near(S1[j]));
                        m2 += usize::from(near(S2[j]));
                    }
                    // S1 and S2 differ in every position: 3 of 4 phases are enough to tell them apart
                    if m1 >= 3 && m2 <= 1 {
                        cnt += 1;
                        c1 += 1;
                    } else if m2 >= 3 && m1 <= 1 {
                        cnt += 1;
                        c2 += 1;
                    }
                    k0 += 4;
                }
                if cnt > best_cnt || (cnt == best_cnt && cnt > 0 && delta.abs() < best_delta.abs())
                {
                    best_cnt = cnt;
                    best_off = Some(off);
                    s1 = c1;
                    s2 = c2;
                    best_delta = delta;
                }
            }
        }
        fd.quad_s1 = s1;
        fd.quad_s2 = s2;
        // the common angle is the carrier error times the time from the midamble window's centre to the SYNC-DL's centre
        if best_cnt > 0 {
            let dt = ((SYNC_DL_CHIP + 32) as f64 - (MID_CHIP + 16 + 64) as f64) / CHIP_RATE;
            fd.cfo_hz += f64::from(best_delta) / 360.0 / dt;
        }
        if let Some(off) = best_off
            && fd.mid_score > 1.3
        {
            let k0 = (4 - off) % 4; // a sub-frame 0 of an even SFN frame
            fd.cell_param = Some(4 * code + par_of(k0, ba, bp));
            // the first whole frame of the block starts at sub-frame ba; its parity relative to the even frame at k0
            fd.even_first = Some(((k0 as i64 - ba as i64) / 2) % 2 == 0);
        } else if fd.mid_score > 1.3 {
            fd.cell_param = Some(4 * code + (bp & 2)); // the pair is known, not which one is the initial
        }
        // a code that only correlates with another cell's signal: no midamble of its group and no SYNC-DL above the guard
        if !((fd.mid_score >= 1.5 && fd.snr_db > -3.0) || fd.snr_db > 3.0) {
            continue;
        }
        // take this cell's SYNC-DL out, so that a weaker cell's SYNC-DL is measured cleanly
        for k in 0..subs {
            let t = t0 + k * sfs + 2 * SYNC_DL_CHIP;
            for i in 0..64 {
                let idx = t + 2 * i;
                if idx < n {
                    let sv = Cd::new(f64::from(s[i].re), f64::from(s[i].im));
                    let v = sdv[k] * sv * polar(w * idx as f64);
                    y[idx] -= Complex32::new(v.re as f32, v.im as f32);
                }
            }
        }
        out.push(fd);
    }
    out
}
