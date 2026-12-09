// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow receive chain at one internal rate (4, 8 or 16 Msps): front end, STF delay-and-correlate detector (lag 8 us), and per
// candidate the long training symbols (timing, residual offset, channel), the SIG field of the S1G_1M / S1G_SHORT / S1G_LONG
// preambles (the long one told by the QBPSK rotation of its second SIG symbol) and the data field (BCC, MCS 0 - 10, one stream).
// Several streams, STBC, LDPC, A-MPDU and NDP are reported from the SIG field only. Port of core/src/halow/halow_chain.cpp and
// halow_demod.cpp.

use super::*;

impl Demod {
    pub(super) fn new(n: usize) -> Self {
        Demod {
            n,
            fft: fft_plan(n, false),
            y: vec![Complex32::default(); n],
        }
    }
    pub(super) fn fft_win(&self, x: &[Complex32], y: &mut [Complex32]) {
        y[..self.n].copy_from_slice(&x[..self.n]);
        self.fft.process(&mut y[..self.n]);
        let g = 1.0 / self.n as f32;
        y[..self.n].iter_mut().for_each(|v| *v *= g);
    }

    /// Common phase and slope from the pilots; residual mean squared error.
    pub(super) fn pilot_fit(
        y: &[Complex32],
        n: usize,
        lays: &[Layout],
        pol_idx: usize,
        h: &[Complex32],
    ) -> (f64, f64, f64) {
        let pol = pilot_polarity(pol_idx);
        let mut pr: Vec<(i32, (f64, f64), f32)> = Vec::new();
        let (mut ar, mut ai) = (0f64, 0f64);
        for l in lays {
            for (i, &k) in l.pilot_k.iter().enumerate() {
                let r0 = ((if i % 4 == 3 { -1 } else { 1 }) * pol) as f32;
                let r = y[bin(k, n)] * h[bin(k, n)].conj() * r0;
                pr.push((k, (r.re as f64, r.im as f64), r0));
                ar += r.re as f64;
                ai += r.im as f64;
            }
        }
        if pr.is_empty() {
            return (0.0, 0.0, 0.0);
        }
        let a = ai.atan2(ar);
        let (mut num, mut den) = (0.0, 0.0);
        for &(k, (re, im), _) in &pr {
            let (c, s) = (a.cos(), -a.sin());
            let th = (im * c + re * s).atan2(re * c - im * s);
            num += k as f64 * th;
            den += (k as f64) * (k as f64);
        }
        let b = if den > 0.0 { num / den } else { 0.0 };
        let mut e = 0.0;
        for &(k, _, r0) in &pr {
            let d = y[bin(k, n)] * polar(-(a + b * k as f64)) - h[bin(k, n)] * r0;
            e += d.norm_sqr() as f64;
        }
        (a, b, e / pr.len() as f64)
    }

    /// SIG symbol: the copies of the layout added with their channel weights; soft bits for BPSK (re) and QBPSK (im).
    pub(super) fn sig_sym(
        &mut self,
        x: &[Complex32],
        lays: &[Layout],
        pol_idx: usize,
        h: &[Complex32],
        re: &mut Vec<f32>,
        im: &mut Vec<f32>,
        nsum: &mut f64,
        ncnt: &mut usize,
    ) {
        let n = self.n;
        let mut y = std::mem::take(&mut self.y);
        self.fft_win(x, &mut y);
        let (a, b, _) = Self::pilot_fit(&y, n, lays, pol_idx, h);
        re.clear();
        re.resize(lays[0].data_k.len(), 0.0);
        im.clear();
        im.resize(lays[0].data_k.len(), 0.0);
        for l in lays {
            for (i, &k) in l.data_k.iter().enumerate() {
                if k == 0 {
                    continue;
                }
                let hk = h[bin(k, n)];
                let z = y[bin(k, n)] * hk.conj() * polar(-(a + b * k as f64));
                re[i] += z.re;
                im[i] += z.im;
                let h2 = hk.norm_sqr();
                if h2 > 1e-12 {
                    let (zr, zi) = (z.re / h2, z.im / h2);
                    let e1 = (zr.abs() - 1.0).powi(2) + zi * zi;
                    let e2 = (zi.abs() - 1.0).powi(2) + zr * zr;
                    *nsum += e1.min(e2) as f64;
                    *ncnt += 1;
                }
            }
        }
        self.y = y;
    }

    /// Data symbol: equalised tones and their noise variance per real dimension.
    pub(super) fn data_sym(
        &mut self,
        x: &[Complex32],
        lay: &Layout,
        pol_idx: usize,
        h: &[Complex32],
        sigma2_ltf: f32,
        z: &mut Vec<Complex32>,
        nv: &mut Vec<f32>,
    ) {
        let n = self.n;
        let mut y = std::mem::take(&mut self.y);
        self.fft_win(x, &mut y);
        let (a, b, resid) = Self::pilot_fit(&y, n, std::slice::from_ref(lay), pol_idx, h);
        let s2 = (1.5 * sigma2_ltf).max(resid as f32);
        z.clear();
        z.resize(lay.data_k.len(), Complex32::default());
        nv.clear();
        nv.resize(lay.data_k.len(), 1e9);
        for (i, &k) in lay.data_k.iter().enumerate() {
            if k == 0 {
                continue;
            }
            let hk = h[bin(k, n)];
            let h2 = hk.norm_sqr();
            if h2 < 1e-14 {
                continue;
            }
            z[i] = y[bin(k, n)] * hk.conj() * polar(-(a + b * k as f64)) * (1.0 / h2);
            nv[i] = (s2 / h2 * 0.5).max(1e-7);
        }
        self.y = y;
    }
}

/// Soft coded bits of one data symbol in transmit order.
pub(super) fn symbol_llr(
    z: &[Complex32],
    nv: &[f32],
    wi: &WidthInfo,
    mcs: u32,
    coded: &mut Vec<f32>,
) {
    let m = mcs_info(mcs);
    let nb = m.nbpscs;
    let ncbps = wi.nsd * nb;
    let mut il = vec![0f32; ncbps];
    let mut l = [0f32; 8];
    for t in 0..z.len().min(wi.nsd) {
        demap_qam(z[t], nv[t], nb, &mut l);
        il[t * nb..t * nb + nb].copy_from_slice(&l[..nb]);
    }
    let raw: Vec<f32> = (0..ncbps)
        .map(|k| il[interleave_j(wi.ncol, wi.nrow * nb, ncbps, nb, k)])
        .collect();
    if m.rep {
        coded.extend((0..ncbps / 2).map(|i| raw[i] + raw[i + ncbps / 2]));
    } else {
        coded.extend_from_slice(&raw);
    }
}

/// Coded bits of the whole data field -> PSDU bytes.
pub(super) fn decode_data_field(
    coded: &[f32],
    w: usize,
    mcs: u32,
    nsym: usize,
    len: usize,
) -> Option<Vec<u8>> {
    let m = mcs_info(mcs);
    let nd = data_bits_per_sym(w, mcs, 1);
    let nes = encoders(w, mcs, 1);
    if nd == 0 || nsym == 0 {
        return None;
    }
    let eff = if m.rep {
        info(w).nsd / 2
    } else {
        info(w).nsd * m.nbpscs
    };
    if coded.len() < nsym * eff {
        return None;
    }
    let bits: Vec<u8> = if nes == 1 {
        let upto = 2 * (8 + 8 * len + 6);
        let mut d = depuncture(&coded[..nsym * eff], m.num, m.den, nsym * nd * 2);
        d.truncate(upto);
        viterbi(&d)
    } else {
        let s = (m.nbpscs / 2).max(1);
        let mut co = vec![Vec::new(); nes];
        let (mut at, mut e) = (0, 0);
        while at < nsym * eff {
            for i in 0..s {
                if let Some(&v) = coded.get(at + i) {
                    co[e].push(v);
                }
            }
            at += s;
            e = (e + 1) % nes;
        }
        let per = nsym * nd / nes;
        let st: Vec<Vec<u8>> = co
            .iter()
            .map(|c| viterbi(&depuncture(c, m.num, m.den, per * 2)))
            .collect();
        let total = nsym * nd - 6 * nes;
        (0..total)
            .map(|i| st[i % nes].get(i / nes).copied().unwrap_or(0))
            .collect()
    };
    let need = 8 + 8 * len;
    if len < 1 || bits.len() < need + 6 {
        return None;
    }
    let sc = scrambler_from(&bits, bits.len());
    let mut psdu = vec![0u8; len];
    for (i, p) in psdu.iter_mut().enumerate() {
        for b in 0..8 {
            let j = 8 + 8 * i + b;
            *p |= (bits[j] ^ sc[j]) << b;
        }
    }
    Some(psdu)
}
