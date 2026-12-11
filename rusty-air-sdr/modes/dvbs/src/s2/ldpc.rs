// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-S2 LDPC codes (EN 302 307 section 5.3.2; the same layered decoder as the DVB-T2 one of the dvbt crate), after `core/src/dsp/ldpc.cpp`: the IRA encoder and the layered
//! normalised min-sum decoder (`LdpcCode::decodeFast`), all 360 checks of a layer at once so that the loops vectorise.
//! Information bit `c` of group `g` with table address `a` is in check `(a + c q) mod m`; layer `a mod q`, shift `a / q`.

use super::ldpc_tables::TABLES;
use std::sync::{Arc, Mutex, OnceLock};

const Z: usize = 360;
const BIG: f32 = 1e4;

/// One code.
pub struct LdpcCode {
    pub k: usize,
    pub n: usize,
    q: usize,
    groups: usize,
    /// Per layer: (group, shift).
    layers: Vec<Vec<(u32, u16)>>,
    /// Per group: its addresses (for the encoder).
    rows: Vec<Vec<u16>>,
    base: Vec<usize>,
}

/// Work buffers of the decoder (one per thread).
#[derive(Default)]
pub struct LdpcWork {
    inf: Vec<f32>,
    par: Vec<f32>,
    msg: Vec<f32>,
    l: Vec<f32>,
}

impl LdpcCode {
    /// The code from an address table in the DVB-S2 layout: for every group of 360 information bits the number of
    /// addresses followed by the addresses.
    pub fn from_table(k: usize, n: usize, table: &[u16]) -> Option<LdpcCode> {
        if n <= k || !(n - k).is_multiple_of(Z) || !k.is_multiple_of(Z) {
            return None;
        }
        let m = n - k;
        let q = m / Z;
        let groups = k / Z;
        let mut rows = Vec::with_capacity(groups);
        let mut i = 0;
        while i < table.len() {
            let cnt = table[i] as usize;
            let row = table.get(i + 1..i + 1 + cnt)?;
            rows.push(row.to_vec());
            i += 1 + cnt;
        }
        if rows.len() != groups || rows.iter().flatten().any(|&a| a as usize >= m) {
            return None;
        }
        let mut layers = vec![Vec::new(); q];
        for (g, row) in rows.iter().enumerate() {
            for &a in row {
                layers[a as usize % q].push((g as u32, (a as usize / q) as u16));
            }
        }
        let mut base = vec![0usize; q + 1];
        for r in 0..q {
            base[r + 1] = base[r] + (layers[r].len() + 2) * Z;
        }
        Some(LdpcCode {
            k,
            n,
            q,
            groups,
            layers,
            rows,
            base,
        })
    }

    /// Parity bits for `bits[..k]` written to `bits[k..n]` (one bit per byte).
    pub fn encode(&self, bits: &mut [u8]) {
        if bits.len() < self.n {
            return;
        }
        let m = self.n - self.k;
        let (info, par) = bits.split_at_mut(self.k);
        let par = &mut par[..m];
        par.fill(0);
        for (g, row) in self.rows.iter().enumerate() {
            for c in 0..Z {
                if info[g * Z + c] & 1 == 0 {
                    continue;
                }
                for &a in row {
                    par[(a as usize + c * self.q) % m] ^= 1;
                }
            }
        }
        for j in 1..m {
            par[j] ^= par[j - 1];
        }
    }

    /// Decodes `llr` (n values, positive = 0); the hard decisions of all n bits go to `hard`. Returns the iterations
    /// used when every parity check is met.
    pub fn decode(
        &self,
        llr: &[f32],
        max_iter: usize,
        alpha: f32,
        hard: &mut Vec<u8>,
        w: &mut LdpcWork,
    ) -> Option<usize> {
        let (q, g, k) = (self.q, self.groups, self.k);
        hard.clear();
        hard.resize(self.n, 0);
        if llr.len() < self.n {
            return None;
        }
        let stride = Z + 1;
        w.inf.clear();
        w.inf.extend(llr[..g * Z].iter().map(|&v| {
            if v.is_finite() {
                v.clamp(-BIG, BIG)
            } else {
                0.0
            }
        }));
        w.par.clear();
        w.par.resize(q * stride, 0.0);
        for r in 0..q {
            w.par[r * stride] = BIG;
            for mm in 0..Z {
                let v = llr[k + r + q * mm];
                w.par[r * stride + 1 + mm] = if v.is_finite() {
                    v.clamp(-BIG, BIG)
                } else {
                    0.0
                };
            }
        }
        w.msg.clear();
        w.msg.resize(self.base[q], 0.0);
        let mut ok = self.syndrome_ok(w);
        let mut it = 0;
        while !ok && it < max_iter {
            for r in 0..q {
                let cn = &self.layers[r];
                let nc = cn.len() + 2;
                w.l.resize(nc * Z, 0.0);
                let mr = &mut w.msg[self.base[r]..self.base[r + 1]];
                // parity sources: P(r) at offset r*stride+1, the previous one at (r-1)*stride+1 or P(q-1) - 1
                let pa = r * stride + 1;
                let pb = if r > 0 {
                    (r - 1) * stride + 1
                } else {
                    (q - 1) * stride
                };
                for j in 0..nc {
                    let lj = &mut w.l[j * Z..(j + 1) * Z];
                    let mj = &mr[j * Z..(j + 1) * Z];
                    if j < cn.len() {
                        let (gg, s) = (cn[j].0 as usize, cn[j].1 as usize);
                        let src = &w.inf[gg * Z..(gg + 1) * Z];
                        for mm in s..Z {
                            lj[mm] = src[mm - s] - mj[mm];
                        }
                        for mm in 0..s {
                            lj[mm] = src[mm + Z - s] - mj[mm];
                        }
                    } else {
                        let o = if j == cn.len() { pa } else { pb };
                        let src = &w.par[o..o + Z];
                        for mm in 0..Z {
                            lj[mm] = src[mm] - mj[mm];
                        }
                    }
                }
                let mut min1 = [1e30f32; Z];
                let mut min2 = [1e30f32; Z];
                let mut idx1 = [u32::MAX; Z];
                let mut sg = [0u32; Z];
                for j in 0..nc {
                    let lj: &[f32; Z] = match w.l[j * Z..(j + 1) * Z].try_into() {
                        Ok(v) => v,
                        Err(_) => continue,
                    };
                    accumulate(lj, j as u32, &mut min1, &mut min2, &mut idx1, &mut sg);
                }
                for j in 0..nc {
                    let lj: &mut [f32; Z] = match (&mut w.l[j * Z..(j + 1) * Z]).try_into() {
                        Ok(v) => v,
                        Err(_) => continue,
                    };
                    let mj: &mut [f32; Z] = match (&mut mr[j * Z..(j + 1) * Z]).try_into() {
                        Ok(v) => v,
                        Err(_) => continue,
                    };
                    apply(lj, mj, j as u32, alpha, &min1, &min2, &idx1, &sg);
                    if j < cn.len() {
                        let (gg, s) = (cn[j].0 as usize, cn[j].1 as usize);
                        let dst = &mut w.inf[gg * Z..(gg + 1) * Z];
                        for mm in s..Z {
                            dst[mm - s] += lj[mm];
                        }
                        for mm in 0..s {
                            dst[mm + Z - s] += lj[mm];
                        }
                    } else {
                        let o = if j == cn.len() { pa } else { pb };
                        let dst = &mut w.par[o..o + Z];
                        for mm in 0..Z {
                            dst[mm] += lj[mm];
                        }
                    }
                }
                w.par[(q - 1) * stride] = BIG;
            }
            it += 1;
            if self.syndrome_ok(w) {
                ok = true;
                break;
            }
        }
        for i in 0..g * Z {
            hard[i] = (w.inf[i] < 0.0) as u8;
        }
        for r in 0..q {
            for mm in 0..Z {
                hard[k + r + q * mm] = (w.par[r * stride + 1 + mm] < 0.0) as u8;
            }
        }
        ok.then_some(it)
    }

    fn syndrome_ok(&self, w: &LdpcWork) -> bool {
        let q = self.q;
        let stride = Z + 1;
        let mut p = [0u8; Z];
        for r in 0..q {
            for mm in 0..Z {
                let a = (w.par[r * stride + 1 + mm] < 0.0) as u8;
                let b = if r > 0 {
                    (w.par[(r - 1) * stride + 1 + mm] < 0.0) as u8
                } else if mm > 0 {
                    (w.par[(q - 1) * stride + mm] < 0.0) as u8
                } else {
                    0
                };
                p[mm] = a ^ b;
            }
            for &(g, s) in &self.layers[r] {
                let src = &w.inf[g as usize * Z..(g as usize + 1) * Z];
                let s = s as usize;
                for mm in s..Z {
                    p[mm] ^= (src[mm - s] < 0.0) as u8;
                }
                for mm in 0..s {
                    p[mm] ^= (src[mm + Z - s] < 0.0) as u8;
                }
            }
            if p.iter().any(|&v| v != 0) {
                return false;
            }
        }
        true
    }
}

#[inline(always)]
fn accumulate(
    lj: &[f32; Z],
    ju: u32,
    min1: &mut [f32; Z],
    min2: &mut [f32; Z],
    idx1: &mut [u32; Z],
    sg: &mut [u32; Z],
) {
    for mm in 0..Z {
        let x = lj[mm];
        let a = x.abs();
        let m1 = min1[mm];
        let lt = a < m1;
        min2[mm] = if lt { m1 } else { min2[mm].min(a) };
        idx1[mm] = if lt { ju } else { idx1[mm] };
        min1[mm] = m1.min(a);
        sg[mm] ^= x.to_bits() & 0x8000_0000;
    }
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn apply(
    lj: &mut [f32; Z],
    mj: &mut [f32; Z],
    ju: u32,
    alpha: f32,
    min1: &[f32; Z],
    min2: &[f32; Z],
    idx1: &[u32; Z],
    sg: &[u32; Z],
) {
    for mm in 0..Z {
        let x = lj[mm];
        let mag = if idx1[mm] == ju { min2[mm] } else { min1[mm] } * alpha;
        let sb = (sg[mm] ^ x.to_bits()) & 0x8000_0000;
        let nm = f32::from_bits(mag.to_bits() | sb);
        let old = mj[mm];
        mj[mm] = nm;
        lj[mm] = nm - old;
    }
}

/// The code of a DVB-S2 rate index (0 = 1/4 ... 10 = 9/10) and frame size, built once.
pub fn ldpc_for(short: bool, rate: usize) -> Option<Arc<LdpcCode>> {
    static CACHE: OnceLock<Mutex<Vec<(bool, usize, Arc<LdpcCode>)>>> = OnceLock::new();
    let c = CACHE.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(g) = c.lock()
        && let Some(e) = g.iter().find(|e| e.0 == short && e.1 == rate)
    {
        return Some(e.2.clone());
    }
    let (n, k, _, _) = super::phy::code_dims(rate, short)?;
    let table = TABLES.get(short as usize)?.get(rate)?;
    let code = Arc::new(LdpcCode::from_table(k, n, table)?);
    if let Ok(mut g) = c.lock() {
        g.push((short, rate, code.clone()));
    }
    Some(code)
}

/// Fraction of the parity checks that hard decisions of `llr` (n values, positive = 0) fail.
impl LdpcCode {
    pub fn syndrome_fraction(&self, llr: &[f32]) -> f64 {
        if llr.len() < self.n {
            return 1.0;
        }
        let m = self.n - self.k;
        let mut chk = vec![0u8; m];
        for (g, row) in self.rows.iter().enumerate() {
            for c in 0..Z {
                if llr[g * Z + c] >= 0.0 {
                    continue;
                }
                for &a in row {
                    chk[(a as usize + c * self.q) % m] ^= 1;
                }
            }
        }
        let p = &llr[self.k..self.n];
        let mut bad = 0usize;
        let mut prev = 0u8;
        for j in 0..m {
            let b = (p[j] < 0.0) as u8;
            bad += (chk[j] ^ b ^ prev) as usize;
            prev = b;
        }
        bad as f64 / m as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encode_decode_all_codes() {
        let mut w = LdpcWork::default();
        for (short, rates) in [(false, 0..11usize), (true, 0..10usize)] {
            for rate in rates {
                let c = ldpc_for(short, rate).expect("code");
                let mut bits = vec![0u8; c.n];
                let mut s = 12345u32;
                for b in bits[..c.k].iter_mut() {
                    s = s.wrapping_mul(1103515245).wrapping_add(12345);
                    *b = ((s >> 16) & 1) as u8;
                }
                c.encode(&mut bits);
                let mut llr: Vec<f32> = bits
                    .iter()
                    .map(|&b| if b == 0 { 2.0 } else { -2.0 })
                    .collect();
                // a few errors
                for i in (0..c.n).step_by(97) {
                    llr[i] = -llr[i] * 0.5;
                }
                let mut hard = Vec::new();
                let it = c.decode(&llr, 50, 0.78, &mut hard, &mut w);
                assert!(it.is_some(), "short {short} rate {rate}");
                assert_eq!(hard, bits, "short {short} rate {rate}");
            }
        }
    }
}
