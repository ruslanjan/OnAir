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
use rusty_air_sdr_core::Complex32;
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

mod blind;
mod decode;
pub use blind::blind_offsets;
pub use decode::*;
