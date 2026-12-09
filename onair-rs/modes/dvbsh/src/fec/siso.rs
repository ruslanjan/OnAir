// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// De-scrambles a decoded EFRAME, checks the CRCs and rebuilds the packets (transport_error_indicator set on the
/// packets whose CRC fails).
pub fn parse_eframe(sbits: &[u8], out: &mut [[u8; 188]; PACKETS]) -> EframeInfo {
    let mut e = EframeInfo::default();
    let b: Vec<u8> = sbits[..TC_INPUT]
        .iter()
        .zip(eframe_prbs())
        .map(|(s, r)| (s ^ r) & 1)
        .collect();
    e.header_ok = crc16_bits(&b[..98]) as u32 == get_bits(&b, 98, 16) && get_bits(&b, 0, 2) == 3;
    e.cbcounter = get_bits(&b, 74, 24);
    let sync = if e.header_ok {
        get_bits(&b, 34, 8) as u8
    } else {
        0x47
    };
    for (k, p) in out.iter_mut().enumerate() {
        let base = HEADER_BITS + k * UP_BITS;
        p[0] = sync;
        for i in 0..187 {
            p[1 + i] = get_bits(&b, base + i * 8, 8) as u8;
        }
        e.pkt_ok[k] = crc16_bytes(&p[1..188]) as u32 == get_bits(&b, base + 187 * 8, 16);
        if e.pkt_ok[k] {
            e.packets_ok += 1;
        } else {
            p[1] |= 0x80;
        }
    }
    e
}

/// Interleaver output addresses: encoder 2 reads d[addr[k]], k = 0..K-1 (K = 12282 or 1146).
pub fn turbo_interleaver(k: usize) -> Arc<Vec<u32>> {
    static C: OnceLock<Mutex<HashMap<usize, Arc<Vec<u32>>>>> = OnceLock::new();
    cache(&C, k, || {
        const T6: [u32; 32] = [
            3, 27, 15, 13, 29, 5, 1, 31, 3, 9, 15, 31, 17, 5, 39, 1, 19, 27, 15, 13, 45, 5, 33, 15,
            13, 9, 15, 31, 17, 5, 15, 33,
        ];
        const T9: [u32; 32] = [
            13, 335, 87, 15, 15, 1, 333, 11, 13, 1, 121, 155, 1, 175, 421, 5, 509, 215, 47, 425,
            295, 229, 427, 83, 409, 387, 193, 57, 501, 313, 489, 391,
        ];
        let mut n = 0u32;
        while (1usize << (n + 5)) < k && n < 20 {
            n += 1;
        }
        let tab = if n == 6 { &T6 } else { &T9 };
        let mut a = Vec::with_capacity(k);
        let mask = (1u32 << n) - 1;
        let mut c: u32 = 0;
        while a.len() < k && c < (1u32 << (n + 5)) {
            let msb = ((c >> 5) + 1) & mask;
            let lsb = (msb.wrapping_mul(tab[(c & 31) as usize])) & mask;
            let mut rev = 0u32;
            for i in 0..5 {
                rev |= ((c >> i) & 1) << (4 - i);
            }
            let addr = (rev << n) | lsb;
            if (addr as usize) < k {
                a.push(addr);
            }
            c += 1;
        }
        a
    })
}

/// One constituent decoder (log-MAP, linear correction). ls: systematic channel LLR (K + 3, the tail included), la:
/// a-priori (K), lp0 / lp1: parities (K + 3). le: extrinsic out (K), app: a-posteriori out (K).
pub(super) fn siso(
    ls: &[f32],
    la: &[f32],
    lp0: &[f32],
    lp1: &[f32],
    k_len: usize,
    alpha: &mut Vec<[f32; 8]>,
    le: &mut [f32],
    app: &mut [f32],
) {
    let t = trellis();
    let n = k_len + 3;
    alpha.clear();
    alpha.resize(n + 1, [NEG; 8]);
    alpha[0][0] = 0.0;
    let gam = |k: usize, g: &mut [f32; 8]| {
        let lu = ls[k] + if k < k_len { la[k] } else { 0.0 };
        for u in 0..2 {
            for a in 0..2 {
                for b in 0..2 {
                    g[u * 4 + a * 2 + b] = 0.5
                        * ((if u != 0 { -lu } else { lu })
                            + (if a != 0 { -lp0[k] } else { lp0[k] })
                            + (if b != 0 { -lp1[k] } else { lp1[k] }));
                }
            }
        }
    };
    let gi = |s: usize, u: usize| u * 4 + t.p0[s][u] * 2 + t.p1[s][u];
    let mut g = [0f32; 8];
    for k in 0..n {
        gam(k, &mut g);
        let ac = alpha[k];
        let mut an = [NEG; 8];
        if k >= 3 && k < k_len {
            for (ns, a) in an.iter_mut().enumerate() {
                let [(s0, u0), (s1, u1)] = t.pred[ns];
                *a = maxs(ac[s0] + g[gi(s0, u0)], ac[s1] + g[gi(s1, u1)]);
            }
            let r = an[0];
            an.iter_mut().for_each(|v| *v -= r);
        } else {
            for st in 0..8 {
                if ac[st] <= NEG_HALF {
                    continue;
                }
                for u in 0..2 {
                    if k >= k_len && u != t.tail_u[st] {
                        continue;
                    }
                    let ns = t.next[st][u];
                    let v = ac[st] + g[gi(st, u)];
                    an[ns] = if an[ns] <= NEG_HALF {
                        v
                    } else {
                        maxs(an[ns], v)
                    };
                }
            }
            let r = if an[0] > NEG_HALF {
                an[0]
            } else {
                an.iter().copied().fold(NEG, f32::max)
            };
            for v in an.iter_mut() {
                if *v > NEG_HALF {
                    *v -= r;
                }
            }
        }
        alpha[k + 1] = an;
    }
    let mut beta = [NEG; 8];
    beta[0] = 0.0;
    for k in (0..n).rev() {
        let ac = alpha[k];
        gam(k, &mut g);
        let mut m0 = NEG;
        let mut m1 = NEG;
        let mut bn = [NEG; 8];
        let full = k >= 3 && k < k_len && beta.iter().all(|&b| b > NEG_HALF);
        if full {
            let mut b0 = [0f32; 8];
            let mut b1 = [0f32; 8];
            for st in 0..8 {
                b0[st] = beta[t.next[st][0]] + g[gi(st, 0)];
                b1[st] = beta[t.next[st][1]] + g[gi(st, 1)];
                bn[st] = maxs(b0[st], b1[st]);
            }
            m0 = ac[0] + b0[0];
            m1 = ac[0] + b1[0];
            for st in 1..8 {
                m0 = maxs(m0, ac[st] + b0[st]);
                m1 = maxs(m1, ac[st] + b1[st]);
            }
        } else {
            for st in 0..8 {
                for u in 0..2 {
                    if k >= k_len && u != t.tail_u[st] {
                        continue;
                    }
                    let ns = t.next[st][u];
                    if beta[ns] <= NEG_HALF {
                        continue;
                    }
                    let b = beta[ns] + g[gi(st, u)];
                    bn[st] = if bn[st] <= NEG_HALF {
                        b
                    } else {
                        maxs(bn[st], b)
                    };
                    if k < k_len && ac[st] > NEG_HALF {
                        let m = ac[st] + b;
                        if u != 0 {
                            m1 = if m1 <= NEG_HALF { m } else { maxs(m1, m) };
                        } else {
                            m0 = if m0 <= NEG_HALF { m } else { maxs(m0, m) };
                        }
                    }
                }
            }
        }
        let r = if bn[0] > NEG_HALF {
            bn[0]
        } else {
            bn.iter().copied().fold(NEG, f32::max)
        };
        for st in 0..8 {
            beta[st] = if bn[st] > NEG_HALF { bn[st] - r } else { NEG };
        }
        if k < k_len {
            let l = (m0 - m1).clamp(-80.0, 80.0);
            let l = if l.is_finite() { l } else { 0.0 };
            app[k] = l;
            le[k] = l - ls[k] - la[k];
        }
    }
}

/// Encodes `info` (K bits, one per byte) with pattern `pat`: ntcb(pat, K) coded bits in transmission order.
pub fn turbo_encode(info: &[u8], pat: usize, coded: &mut Vec<u8>) {
    let k_len = info.len();
    let t = trellis();
    let addr = turbo_interleaver(k_len);
    let n = k_len + 3;
    let mut out: [Vec<u8>; 6] = Default::default();
    for o in out.iter_mut() {
        o.resize(n, 0);
    }
    let (mut s1, mut s2) = (0usize, 0usize);
    for k in 0..k_len {
        let u = (info[k] & 1) as usize;
        let v = (info[addr[k] as usize] & 1) as usize;
        out[0][k] = u as u8;
        out[1][k] = t.p0[s1][u] as u8;
        out[2][k] = t.p1[s1][u] as u8;
        s1 = t.next[s1][u];
        out[3][k] = v as u8;
        out[4][k] = t.p0[s2][v] as u8;
        out[5][k] = t.p1[s2][v] as u8;
        s2 = t.next[s2][v];
    }
    for k in k_len..n {
        let u = t.tail_u[s1];
        out[0][k] = u as u8;
        out[1][k] = t.p0[s1][u] as u8;
        out[2][k] = t.p1[s1][u] as u8;
        s1 = t.next[s1][u];
        let u = t.tail_u[s2];
        out[3][k] = u as u8;
        out[4][k] = t.p0[s2][u] as u8;
        out[5][k] = t.p1[s2][u] as u8;
        s2 = t.next[s2][u];
    }
    let m = output_map(k_len, pat);
    coded.clear();
    coded.extend(m.iter().map(|&(o, p)| out[o as usize][p as usize]));
}

impl TurboDecoder {
    /// Soft decoding of K info bits. `llr`: ntcb(pat, K) channel LLRs (> 0 bit 0; 0 erased) in the encoder's output
    /// order. Returns the iterations used; stops early when `stop` (on the hard decisions) returns true.
    pub fn decode(
        &mut self,
        llr: &[f32],
        k_len: usize,
        pat: usize,
        max_iter: usize,
        info: &mut Vec<u8>,
        stop: &dyn Fn(&[u8]) -> bool,
    ) -> usize {
        info.clear();
        info.resize(k_len, 0);
        if !valid_pat(pat) || k_len == 0 {
            return 0;
        }
        let addr = turbo_interleaver(k_len);
        let m = output_map(k_len, pat);
        let n = k_len + 3;
        for v in self.l.iter_mut() {
            v.clear();
            v.resize(n, 0.0);
        }
        for (&(o, p), &v) in m.iter().zip(llr.iter()) {
            let v = if v.is_finite() { v } else { 0.0 };
            self.l[o as usize][p as usize] += v; // repeated tail symbols add up
        }
        let z = |v: &mut Vec<f32>, len: usize| {
            v.clear();
            v.resize(len, 0.0);
        };
        z(&mut self.ls2, n);
        z(&mut self.la1, k_len);
        z(&mut self.la2, k_len);
        z(&mut self.le1, k_len);
        z(&mut self.le2, k_len);
        z(&mut self.app1, k_len);
        z(&mut self.app2, k_len);
        for k in 0..k_len {
            self.ls2[k] = self.l[0][addr[k] as usize] + self.l[3][k];
        }
        for k in k_len..n {
            self.ls2[k] = self.l[3][k];
        }
        let max_iter = max_iter.max(1);
        let mut it = 1;
        while it <= max_iter {
            siso(
                &self.l[0],
                &self.la1,
                &self.l[1],
                &self.l[2],
                k_len,
                &mut self.alpha,
                &mut self.le1,
                &mut self.app1,
            );
            for k in 0..k_len {
                self.la2[k] = self.le1[addr[k] as usize];
            }
            siso(
                &self.ls2,
                &self.la2,
                &self.l[4],
                &self.l[5],
                k_len,
                &mut self.alpha,
                &mut self.le2,
                &mut self.app2,
            );
            for k in 0..k_len {
                let a = addr[k] as usize;
                self.la1[a] = self.le2[k];
                self.app1[a] = self.app2[k];
            }
            for k in 0..k_len {
                info[k] = (self.app1[k] < 0.0) as u8;
            }
            if stop(info) {
                break;
            }
            it += 1;
        }
        it.min(max_iter)
    }
}

/// The 48 branch delays L(0..47) from the receiver's point of view, in interleaver cycles (one cycle = 48 IU).
/// `data_cu_per_sh`: 816 for OFDM. None for an invalid parameter set.
pub fn ti_delays(c: &TiConfig, data_cu_per_sh: usize) -> Option<Vec<usize>> {
    let mut l = vec![0usize; BRANCHES];
    if !(1..=63).contains(&c.common_multiplier)
        || c.late_taps > 48
        || !(1..=63).contains(&c.slices)
        || c.slice_distance > 255
        || c.non_late_increment > 63
    {
        return None;
    }
    let cm = c.common_multiplier as usize;
    let lt = c.late_taps as usize;
    for (j, v) in l.iter_mut().enumerate().take(lt) {
        *v = j * cm;
    }
    if lt == 48 {
        return Some(l);
    }
    let non_late = if lt == 0 {
        c.slices as usize
    } else {
        c.slices as usize - 1
    };
    if non_late == 0 || !(48 - lt).is_multiple_of(non_late) {
        return None;
    }
    let per_slice = (48 - lt) / non_late;
    let late_slices = c.slices as usize - non_late;
    let slice_offset = data_cu_per_sh / 3 * c.slice_distance as usize;
    for s in 0..non_late {
        for i in 0..per_slice {
            l[lt + s * per_slice + i] =
                (s + late_slices) * slice_offset + i * cm * c.non_late_increment as usize;
        }
    }
    Some(l)
}

impl<T: Copy + Default> TimeInterleaver<T> {
    pub fn configure(&mut self, l: &[usize], receiver: bool) {
        self.lmax = l.iter().copied().max().unwrap_or(0);
        self.depth = (0..BRANCHES)
            .map(|j| {
                let v = l.get(j).copied().unwrap_or(0);
                if receiver { v } else { self.lmax - v }
            })
            .collect();
        self.fifo = self
            .depth
            .iter()
            .map(|&d| vec![T::default(); d * IU_BITS])
            .collect();
        self.pos = vec![0; BRANCHES];
        self.branch = 0;
    }
    pub fn lmax(&self) -> usize {
        self.lmax
    }
    pub fn set_branch(&mut self, b: usize) {
        self.branch = b % BRANCHES;
    }
    /// One IU in, one IU out.
    pub fn process(&mut self, inp: &[T], out: &mut [T]) {
        if self.depth.len() != BRANCHES {
            out[..IU_BITS].copy_from_slice(&inp[..IU_BITS]);
            return;
        }
        let j = self.branch;
        self.branch = (self.branch + 1) % BRANCHES;
        let d = self.depth[j];
        if d == 0 {
            out[..IU_BITS].copy_from_slice(&inp[..IU_BITS]);
            return;
        }
        let at = self.pos[j] * IU_BITS;
        let cell = &mut self.fifo[j][at..at + IU_BITS];
        out[..IU_BITS].copy_from_slice(cell);
        cell.copy_from_slice(&inp[..IU_BITS]);
        self.pos[j] = (self.pos[j] + 1) % d;
    }
}
