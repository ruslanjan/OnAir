// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SSB search and PBCH decoding in a block of samples, one candidate SS_REF and one subcarrier spacing at a time: the
//! block is brought down to 128 x SCS for the PSS search (three N_ID2, a few carrier offset hypotheses, correlation
//! energy folded over the 20 ms SSB period), then each PSS peak is taken at 256 x SCS: fine timing and carrier offset
//! from the PSS, N_ID1 from the SSS (equalised by the PSS), the SSB index from the PBCH DMRS, the channel from the
//! DMRS, and the PBCH polar decoded (CRC24C) into the MIB. SS-RSRP, SS-RSRQ and SS-SINR come from the SSS and the DMRS.

use super::phy::{
    Mib, Numerology, pbch_data_res, pbch_decode, pbch_dmrs, pbch_dmrs_res, pss, ssb_first_symbol,
    sss,
};
use crate::dsp::{fft_plan, resample_block};
use onair_core::Complex32;
use rustfft::Fft;
use std::f64::consts::PI;
use std::sync::{Arc, OnceLock};

const ND: usize = 128;
const NS: usize = 256;
const NFFT: usize = 4096;
const PERIOD: f64 = 0.020;
/// The FFT window starts this far into the cyclic prefix (SSB-rate samples).
const DELTA: usize = 4;
const ZERO: Complex32 = Complex32::new(0.0, 0.0);

#[derive(Clone, Copy, Debug)]
pub struct Beam {
    /// The SSB index (beam); negative while only the DMRS index is known (-1 - index).
    pub ssb_idx: i32,
    pub rsrp_db: f32,
}

#[derive(Clone, Debug)]
pub struct CellResult {
    pub pci: usize,
    pub nid1: usize,
    pub nid2: usize,
    pub scs_khz: u32,
    /// Against the candidate frequency.
    pub cfo_hz: f64,
    pub pss_db: f32,
    pub sss_sig: f32,
    pub mib: Option<Mib>,
    pub issb_bar: usize,
    pub rsrp_db: f32,
    pub rsrq_db: f32,
    pub sinr_db: f32,
    pub beams: Vec<Beam>,
    pub pbch_ok: usize,
    pub pbch_tried: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct SearchOpts {
    pub max_cfo_hz: f64,
    pub scs_khz: u32,
    pub min_pss_db: f32,
    pub max_cells: usize,
}

impl SearchOpts {
    pub fn new(scs_khz: u32, max_cfo_hz: f64) -> SearchOpts {
        SearchOpts {
            max_cfo_hz,
            scs_khz,
            min_pss_db: 10.0,
            max_cells: 6,
        }
    }
}

fn unit_pss(n2: usize, n: usize) -> Vec<Complex32> {
    let d = pss(n2);
    let mut b = vec![ZERO; n];
    for (i, &v) in d.iter().enumerate() {
        b[(i + n - 64) % n] = Complex32::new(v, 0.0);
    }
    fft_plan(n, true).process(&mut b);
    let e: f32 = b.iter().map(|v| v.norm_sqr()).sum::<f32>().sqrt();
    b.iter().map(|v| v / e).collect()
}

struct Tpl {
    /// The PSS spectrum over an NFFT block at 128 x SCS (conjugated, / NFFT).
    spec: [Vec<Complex32>; 3],
    /// The PSS useful part at 256 x SCS, unit energy.
    time_s: [Vec<Complex32>; 3],
    /// SSS sequences [nid2][nid1].
    sss: Vec<[f32; 127]>,
}

fn tpl() -> &'static Tpl {
    static T: OnceLock<Tpl> = OnceLock::new();
    T.get_or_init(|| {
        let fwd = fft_plan(NFFT, false);
        let spec = std::array::from_fn(|n2| {
            let mut s = vec![ZERO; NFFT];
            s[..ND].copy_from_slice(&unit_pss(n2, ND));
            fwd.process(&mut s);
            s.iter().map(|v| v.conj() / NFFT as f32).collect()
        });
        let time_s = std::array::from_fn(|n2| unit_pss(n2, NS));
        let sss = (0..3 * 336).map(|i| sss(i % 336, i / 336)).collect();
        Tpl { spec, time_s, sss }
    })
}

struct Peak {
    nid2: usize,
    cfo: f64,
    t: usize,
    db: f32,
}

/// PSS peaks of the folded correlation energy: per N_ID2 up to `per` peaks, strongest first.
fn pss_peaks(
    y: &[Complex32],
    fs_d: f64,
    scs: f64,
    max_cfo: f64,
    min_db: f32,
    per: usize,
) -> Vec<Peak> {
    let mut out = Vec::new();
    let p = (PERIOD * fs_d).round() as usize;
    if y.len() < ND * 4 {
        return out;
    }
    let shift = 16i64;
    let nh = ((max_cfo / (scs / 2.0) - 0.3).ceil().max(0.0) as i64).min(16);
    let step = NFFT - ND;
    let nc = y.len() - ND + 1;
    let fwd = fft_plan(NFFT, false);
    let inv = fft_plan(NFFT, true);
    let nhyp = (2 * nh + 1) as usize;
    let fl = p.min(nc).max(1);
    let mut fold = vec![vec![0f32; fl]; 3 * nhyp];
    let mut b = vec![ZERO; NFFT];
    let mut c = vec![ZERO; NFFT];
    let t = tpl();
    let mut s = 0;
    while s < nc {
        for (i, v) in b.iter_mut().enumerate() {
            *v = y.get(s + i).copied().unwrap_or(ZERO);
        }
        fwd.process(&mut b);
        for n2 in 0..3 {
            let tt = &t.spec[n2];
            for h in -nh..=nh {
                let sh = h * shift;
                for i in 0..NFFT {
                    c[i] = b[i] * tt[(i as i64 - sh).rem_euclid(NFFT as i64) as usize];
                }
                inv.process(&mut c);
                let fo = &mut fold[n2 * nhyp + (h + nh) as usize];
                for (tq, cv) in c.iter().enumerate().take(step) {
                    if s + tq >= nc {
                        break;
                    }
                    fo[(s + tq) % fl] += cv.norm_sqr();
                }
            }
        }
        s += step;
    }
    for n2 in 0..3 {
        let mean: Vec<f64> = (0..nhyp)
            .map(|h| {
                (fold[n2 * nhyp + h].iter().map(|&v| v as f64).sum::<f64>() / fl as f64).max(1e-30)
            })
            .collect();
        for _ in 0..per {
            let (mut bh, mut bt, mut bdb) = (0usize, 0usize, -100f32);
            for h in 0..nhyp {
                let fo = &fold[n2 * nhyp + h];
                let (pk, &pv) = fo
                    .iter()
                    .enumerate()
                    .max_by(|a, b| a.1.total_cmp(b.1))
                    .unwrap_or((0, &0.0));
                let db = (10.0 * ((pv as f64).max(1e-30) / mean[h]).log10()) as f32;
                if db > bdb {
                    bdb = db;
                    bh = h;
                    bt = pk;
                }
            }
            if bdb < min_db || !bdb.is_finite() {
                break;
            }
            out.push(Peak {
                nid2: n2,
                cfo: (bh as f64 - nh as f64) * scs / 2.0,
                t: bt,
                db: bdb,
            });
            for h in 0..nhyp {
                let fo = &mut fold[n2 * nhyp + h];
                for d in -(ND as i64)..=ND as i64 {
                    fo[(bt as i64 + d).rem_euclid(fl as i64) as usize] = 0.0;
                }
            }
        }
    }
    out.sort_by(|a, b| b.db.total_cmp(&a.db));
    out
}

fn dot_conj(y: &[Complex32], t: &[Complex32]) -> Complex32 {
    y.iter().zip(t).map(|(a, b)| b.conj() * a).sum()
}

/// One SSB: the four symbols' subcarriers 0..239.
#[derive(Clone)]
struct Ssb {
    y: [[Complex32; 240]; 4],
}

struct Ctx<'a> {
    x: &'a [Complex32],
    fs: f64,
    off: f64,
    scs: f64,
    fs_s: f64,
    nm: Numerology,
    fft: Arc<dyn Fft<f32>>,
}

impl Ctx<'_> {
    /// The samples at 256 x SCS from input position `from`, mixed down by off + cfo.
    fn take(&self, from: f64, cfo: f64, len: usize) -> Vec<Complex32> {
        resample_block(
            self.x,
            self.fs,
            self.fs_s,
            self.off + cfo,
            self.fs_s.min(248.0 * self.scs),
            from,
            len,
            1.0,
        )
    }

    /// u0: the PSS useful start within w.
    fn ssb_at(&self, w: &[Complex32], u0: usize) -> Option<Ssb> {
        let mut s = Ssb {
            y: [[ZERO; 240]; 4],
        };
        let mut b = vec![ZERO; NS];
        for l in 0..4 {
            let st = (u0 + l * (NS + 18)).checked_sub(DELTA)?;
            if st + NS > w.len() {
                return None;
            }
            b.copy_from_slice(&w[st..st + NS]);
            self.fft.process(&mut b);
            for k in 0..240 {
                let kb = k as i64 - 120;
                let a = 2.0 * PI * kb as f64 * DELTA as f64 / NS as f64;
                s.y[l][k] = b[kb.rem_euclid(NS as i64) as usize]
                    * Complex32::new(a.cos() as f32, a.sin() as f32)
                    / NS as f32;
            }
        }
        Some(s)
    }
}

struct Chan {
    h: [[Complex32; 240]; 4],
    noise: f32,
}

/// The channel from the DMRS of one SSB index hypothesis: smoothed over neighbouring DMRS, interpolated along k; the
/// noise from the residual.
fn dmrs_channel(s: &Ssb, pci: usize, issb: usize) -> Chan {
    let mut ch = Chan {
        h: [[ZERO; 240]; 4],
        noise: 1e-12,
    };
    let r = pbch_dmrs(pci, issb);
    let re = pbch_dmrs_res(pci);
    let z: Vec<Complex32> = (0..144)
        .map(|j| s.y[re[j].l][re[j].k] * r[j].conj())
        .collect();
    let mut zs = vec![ZERO; 144];
    let (mut res, mut nres) = (0f64, 0usize);
    for j in 0..144i64 {
        let mut a = ZERO;
        let mut c = 0;
        for d in -2i64..=2 {
            let q = j + d;
            if !(0..144).contains(&q) {
                continue;
            }
            let (rq, rj) = (re[q as usize], re[j as usize]);
            if rq.l != rj.l || (rq.k as i64 - rj.k as i64).abs() != 4 * d.abs() {
                continue;
            }
            a += z[q as usize];
            c += 1;
        }
        zs[j as usize] = a / c.max(1) as f32;
        if c == 5 {
            res += (z[j as usize] - zs[j as usize]).norm_sqr() as f64;
            nres += 1;
        }
    }
    ch.noise = if nres > 0 {
        (res / nres as f64 * 5.0 / 4.0).max(1e-14) as f32
    } else {
        1e-12
    };
    for l in 1..=3 {
        let (ks, hs): (Vec<usize>, Vec<Complex32>) = (0..144)
            .filter(|&j| re[j].l == l)
            .map(|j| (re[j].k, zs[j]))
            .unzip();
        let mut i = 0;
        for k in 0..240 {
            while i + 1 < ks.len() && ks[i + 1] <= k {
                i += 1;
            }
            ch.h[l][k] = if k <= ks[0] {
                hs[0]
            } else if i + 1 >= ks.len() || ks[i + 1] - ks[i] > 4 {
                hs[i]
            } else {
                let a = (k - ks[i]) as f32 / (ks[i + 1] - ks[i]) as f32;
                hs[i] * (1.0 - a) + hs[i + 1] * a
            };
        }
    }
    ch
}

fn dmrs_metric(s: &Ssb, pci: usize, issb: usize) -> f32 {
    let r = pbch_dmrs(pci, issb);
    let re = pbch_dmrs_res(pci);
    let mut m = 0.0;
    for l in 1..=3 {
        let mut acc = ZERO;
        for j in 0..143 {
            if re[j].l != l || re[j + 1].l != l || re[j + 1].k - re[j].k != 4 {
                continue;
            }
            let a = s.y[l][re[j].k] * r[j].conj();
            let b = s.y[l][re[j + 1].k] * r[j + 1].conj();
            acc += b * a.conj();
        }
        m += acc.norm();
    }
    m
}

/// Searches a block (rate `fs`, the candidate SS_REF at `offset_hz`) for SSBs of one subcarrier spacing and decodes
/// their PBCH.
pub fn search_decode(x: &[Complex32], fs: f64, offset_hz: f64, o: &SearchOpts) -> Vec<CellResult> {
    let mut out: Vec<CellResult> = Vec::new();
    let scs = o.scs_khz as f64 * 1e3;
    let (fs_d, fs_s) = (ND as f64 * scs, NS as f64 * scs);
    if !(fs.is_finite() && offset_hz.is_finite())
        || fs < fs_s * 0.97
        || (x.len() as f64) < fs * 0.012
    {
        return out;
    }
    let c = Ctx {
        x,
        fs,
        off: offset_hz,
        scs,
        fs_s,
        nm: Numerology {
            scs_khz: o.scs_khz,
            nfft: NS,
        },
        fft: fft_plan(NS, false),
    };
    let n_d = (x.len() as f64 * fs_d / fs).floor() as usize;
    let y = resample_block(x, fs, fs_d, offset_hz, fs_d.min(130.0 * scs), 0.0, n_d, 1.0);
    let peaks = pss_peaks(&y, fs_d, scs, o.max_cfo_hz, o.min_pss_db, 10);
    let p = (PERIOD * fs_d).round() as usize;
    let to_in = fs / fs_d;
    let wlen = 4 * (NS + 18) + 2 * 40;
    let t = tpl();
    struct Anchor {
        pss: Vec<f64>,
        cfo: f64,
        noise: f64,
        ok: bool,
    }
    let mut anchors: Vec<Anchor> = Vec::new();
    for (tried, pk) in peaks.iter().enumerate() {
        if tried >= o.max_cells * 4 {
            break;
        }
        let mut at = Vec::new();
        let mut tt = pk.t;
        while tt + 4 * (ND + 9) + ND < n_d {
            at.push(tt as f64 * to_in);
            tt += p.max(1);
        }
        if at.is_empty() {
            continue;
        }
        let ts = &t.time_s[pk.nid2];
        let mut cfo = pk.cfo;
        let mut u0s = vec![40usize; at.len()];
        let mut ws: Vec<Vec<Complex32>> = vec![Vec::new(); at.len()];
        for _pass in 0..2 {
            let mut split = ZERO;
            for m in 0..at.len() {
                ws[m] = c.take(at[m] - 40.0 * fs / fs_s, cfo, wlen);
                let w = &ws[m];
                let (mut best, mut bv) = (40usize, -1f32);
                for u in 34..=46 {
                    let v = dot_conj(&w[u..u + NS], ts).norm_sqr();
                    if v > bv {
                        bv = v;
                        best = u;
                    }
                }
                u0s[m] = best;
                let c1 = dot_conj(&w[best..best + NS / 2], &ts[..NS / 2]);
                let c2 = dot_conj(&w[best + NS / 2..best + NS], &ts[NS / 2..]);
                split += c2 * c1.conj();
            }
            if split.norm() > 0.0 {
                cfo += split.arg() as f64 / (2.0 * PI * (NS / 2) as f64 / fs_s);
            }
        }
        let ss: Vec<Ssb> = (0..at.len())
            .filter_map(|m| c.ssb_at(&ws[m], u0s[m]))
            .collect();
        if ss.is_empty() {
            continue;
        }
        let d_p = pss(pk.nid2);
        let mut score = vec![0f32; 336];
        for s in &ss {
            let e: Vec<Complex32> = (0..127)
                .map(|i| s.y[2][56 + i] * (s.y[0][56 + i] * d_p[i]).conj())
                .collect();
            for (n1, sc) in score.iter_mut().enumerate() {
                let d = &t.sss[pk.nid2 * 336 + n1];
                let a: Complex32 = e.iter().zip(d.iter()).map(|(&v, &q)| v * q).sum();
                *sc += a.norm();
            }
        }
        let nid1 = score
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map_or(0, |(i, _)| i);
        let mu = score
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != nid1)
            .map(|(_, &v)| v as f64)
            .sum::<f64>()
            / 335.0;
        let sd = (score
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != nid1)
            .map(|(_, &v)| (v as f64 - mu).powi(2))
            .sum::<f64>()
            / 334.0)
            .sqrt()
            + 1e-30;
        let sig = ((score[nid1] as f64 - mu) / sd) as f32;
        if sig.is_nan() || sig < 4.5 {
            continue;
        }
        let pci = 3 * nid1 + pk.nid2;
        let mut r = CellResult {
            pci,
            nid1,
            nid2: pk.nid2,
            scs_khz: o.scs_khz,
            cfo_hz: cfo,
            pss_db: pk.db,
            sss_sig: sig,
            mib: None,
            issb_bar: 0,
            rsrp_db: -200.0,
            rsrq_db: -99.0,
            sinr_db: -99.0,
            beams: Vec::new(),
            pbch_ok: 0,
            pbch_tried: 0,
        };
        let mut dm = [0f32; 8];
        for s in &ss {
            for (i, v) in dm.iter_mut().enumerate() {
                *v += dmrs_metric(s, pci, i);
            }
        }
        let issb = dm
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map_or(0, |(i, _)| i);
        r.issb_bar = issb;
        let dm_next = dm
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != issb)
            .map(|(_, &v)| v)
            .fold(0f32, f32::max);
        let issb_sure = dm[issb] > 1.6 * dm_next;
        let d_s = sss(nid1, pk.nid2);
        // the residual carrier offset from the phase two symbols later: the SSS against the PSS, and the DMRS of
        // symbol 3 against symbol 1 (unambiguous to +-SCS / 4)
        {
            let mut acc = ZERO;
            let rr = pbch_dmrs(pci, issb);
            let mre = pbch_dmrs_res(pci);
            for s in &ss {
                for i in 0..127 {
                    acc += s.y[2][56 + i] * d_s[i] * (s.y[0][56 + i] * d_p[i]).conj();
                }
                for j in 0..60 {
                    let z1 = s.y[1][mre[j].k] * rr[j].conj();
                    let z3 = s.y[3][mre[84 + j].k] * rr[84 + j].conj();
                    acc += z3 * z1.conj();
                }
            }
            if acc.norm() > 0.0 {
                r.cfo_hz += acc.arg() as f64 / (2.0 * PI * 2.0 * (NS + 18) as f64 / fs_s);
            }
        }
        let (mut rsrp, mut rssi, mut noise) = (0f64, 0f64, 0f64);
        let dre = pbch_data_res(pci);
        let mut llr = vec![0f32; 864];
        for s in &ss {
            let ch = dmrs_channel(s, pci, issb);
            let ps: f64 = (0..127).map(|i| s.y[2][56 + i].norm_sqr() as f64).sum();
            let tot: f64 =
                s.y.iter()
                    .flat_map(|row| row.iter())
                    .map(|v| v.norm_sqr() as f64)
                    .sum();
            rsrp += (ps / 127.0 - ch.noise as f64).max(1e-15);
            rssi += tot / 4.0;
            noise += ch.noise as f64;
            if r.mib.is_some() && r.pbch_tried >= 2 {
                continue;
            }
            for (j, re) in dre.iter().enumerate() {
                let z = s.y[re.l][re.k] * ch.h[re.l][re.k].conj();
                llr[2 * j] = z.re / ch.noise;
                llr[2 * j + 1] = z.im / ch.noise;
            }
            r.pbch_tried += 1;
            if let Some(m) = pbch_decode(&llr, pci, issb, 8) {
                if r.mib.is_none() {
                    r.mib = Some(m);
                }
                r.pbch_ok += 1;
            }
        }
        let k = ss.len() as f64;
        rsrp /= k;
        rssi /= k;
        noise /= k;
        r.rsrp_db = (10.0 * rsrp.log10()) as f32;
        r.rsrq_db = (10.0 * (20.0 * rsrp / rssi.max(1e-15)).log10()) as f32;
        r.sinr_db = (10.0 * (rsrp / noise.max(1e-15)).log10()) as f32;
        let mut an = Anchor {
            pss: Vec::new(),
            cfo: 0.0,
            noise: 1.0,
            ok: false,
        };
        if let Some(m) = &r.mib {
            an.ok = true;
            an.cfo = cfo;
            an.noise = noise;
            an.pss = (0..at.len())
                .map(|m| at[m] + (u0s[m] as f64 - 40.0) * fs / fs_s)
                .collect();
            r.beams.push(Beam {
                ssb_idx: m.ssb_idx as i32,
                rsrp_db: r.rsrp_db,
            });
        } else if issb_sure {
            r.beams.push(Beam {
                ssb_idx: -1 - issb as i32,
                rsrp_db: r.rsrp_db,
            });
        }
        // another peak of the same cell (another beam) joins it
        if let Some(qi) = out.iter().position(|q| q.pci == r.pci) {
            if an.ok && (!anchors[qi].ok || r.rsrp_db > out[qi].rsrp_db) {
                anchors[qi] = an;
            }
            let q = &mut out[qi];
            if let Some(b0) = r.beams.first()
                && !q.beams.iter().any(|b| b.ssb_idx == b0.ssb_idx)
            {
                q.beams.push(*b0);
            }
            if r.rsrp_db > q.rsrp_db && (r.mib.is_some() || q.mib.is_none()) {
                let beams = std::mem::take(&mut q.beams);
                *q = r;
                q.beams = beams;
            } else if q.mib.is_none() && r.mib.is_some() {
                q.mib = r.mib;
                q.issb_bar = r.issb_bar;
            }
        } else if r.mib.is_some() || sig >= 6.0 {
            out.push(r);
            anchors.push(an);
        }
        if out.len() >= o.max_cells {
            break;
        }
    }
    // the other SSBs of every decoded cell, at the places the burst gives them: their PSS and SSS power, coherent over
    // 16 subcarriers and averaged over the periods
    for (q, an) in out.iter_mut().zip(&anchors) {
        let Some(mib) = q.mib else { continue };
        if !an.ok {
            continue;
        }
        let lm = if mib.lmax == 4 && q.issb_bar >= 4 {
            4
        } else {
            8
        };
        let i0 = mib.ssb_idx;
        let Some(l0) = ssb_first_symbol(i0, lm) else {
            continue;
        };
        let d_p = pss(q.nid2);
        let d_s = sss(q.nid1, q.nid2);
        let ts = &t.time_s[q.nid2];
        for j in 0..lm {
            if j == i0 || q.beams.iter().any(|b| b.ssb_idx == j as i32) {
                continue;
            }
            let Some(lj) = ssb_first_symbol(j, lm) else {
                continue;
            };
            let dj = ((c.nm.sym_start(lj) + c.nm.cp_len(lj)) as f64
                - (c.nm.sym_start(l0) + c.nm.cp_len(l0)) as f64)
                * fs
                / fs_s;
            let (mut pw, mut np) = (0f64, 0usize);
            for &t0 in &an.pss {
                let w = c.take(t0 + dj - 40.0 * fs / fs_s, an.cfo, wlen);
                let (mut best, mut bv) = (40usize, -1f32);
                for u in 38..=42 {
                    let v = dot_conj(&w[u..u + NS], ts).norm_sqr();
                    if v > bv {
                        bv = v;
                        best = u;
                    }
                }
                let Some(s) = c.ssb_at(&w, best) else {
                    continue;
                };
                for b0 in (0..127).step_by(16) {
                    let len = 16.min(127 - b0);
                    let (mut a, mut e) = (ZERO, ZERO);
                    for i in b0..b0 + len {
                        a += s.y[0][56 + i] * d_p[i];
                        e += s.y[2][56 + i] * d_s[i];
                    }
                    pw += (a.norm_sqr() + e.norm_sqr()) as f64 / (len * len) as f64
                        - an.noise / len as f64 * 2.0;
                    np += 2;
                }
            }
            if np == 0 {
                continue;
            }
            pw /= np as f64;
            if pw > an.noise * 0.125 {
                q.beams.push(Beam {
                    ssb_idx: j as i32,
                    rsrp_db: (10.0 * pw.log10()) as f32,
                });
            }
        }
    }
    for q in out.iter_mut() {
        // beams known from their DMRS index only: the SSB index under the cell's Lmax (dropped when no MIB gave it)
        let mut bs: Vec<Beam> = Vec::new();
        for b in &q.beams {
            let mut v = *b;
            if v.ssb_idx < 0 {
                let Some(m) = q.mib else { continue };
                let ib = -1 - v.ssb_idx;
                v.ssb_idx = if m.lmax == 4 { ib & 3 } else { ib };
            }
            if let Some(o2) = bs.iter_mut().find(|o2| o2.ssb_idx == v.ssb_idx) {
                o2.rsrp_db = o2.rsrp_db.max(v.rsrp_db);
            } else {
                bs.push(v);
            }
        }
        bs.sort_by_key(|b| b.ssb_idx);
        q.beams = bs;
    }
    out
}
