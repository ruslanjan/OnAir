// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from the OnAir C++ `core/src/echolink/gsm610.cpp`, which is written from the algorithm description of ETSI EN 300 961
// (GSM 06.10): the 16-bit fixed-point arithmetic of its section 5, preprocessing, LPC analysis, short-term analysis and synthesis
// filters, long-term predictor, RPE grid selection and APCM quantisation. See THIRD_PARTY.md.

use super::*;

fn grid_selection(x: &[Word; 40], xm: &mut [Word; 13]) -> i16 {
    let mut em: i32 = 0;
    let mut mc = 0;
    for m in 0..4 {
        let mut l: i32 = 0;
        for i in 0..13 {
            let t = (x[m + 3 * i] >> 2) as i32;
            l = l.wrapping_add(t * t);
        }
        l = l.wrapping_shl(1);
        if m == 0 || l > em {
            em = l;
            mc = m;
        }
    }
    for i in 0..13 {
        xm[i] = x[mc + 3 * i];
    }
    mc as i16
}

fn xmaxc_to_exp_mant(xmaxc: Word) -> (Word, Word) {
    let mut exp: Word = 0;
    if xmaxc > 15 {
        exp = (xmaxc >> 3) - 1;
    }
    let mut mant = xmaxc.wrapping_sub(exp << 3);
    if mant == 0 {
        exp = -4;
        mant = 7;
    } else {
        while mant <= 7 {
            mant = (mant << 1) | 1;
            exp -= 1;
        }
        mant -= 8;
    }
    (exp, mant)
}

fn apcm_quantize(xm: &[Word; 13], xmc: &mut [i16; 13]) -> (Word, Word, i16) {
    let xmax = xm.iter().map(|&x| gabs(x)).max().unwrap_or(0);
    let mut exp: Word = 0;
    let mut temp = xmax >> 9;
    let mut itest = false;
    for _ in 0..=5 {
        itest |= temp <= 0;
        temp >>= 1;
        if !itest {
            exp += 1;
        }
    }
    let xmaxc = add((xmax >> (exp + 5)) as i32, (exp as i32) << 3);
    let (exp, mant) = xmaxc_to_exp_mant(xmaxc);
    let t1 = 6 - exp as i32;
    let t2 = NRFAC[mant as usize];
    for i in 0..13 {
        let mut t = ((xm[i] as i32) << t1) as Word;
        t = mult(t, t2);
        t >>= 12;
        xmc[i] = t + 4;
    }
    (mant, exp, xmaxc)
}

fn apcm_inverse(xmc: &[i16; 13], mant: Word, exp: Word) -> [Word; 13] {
    let t1 = FAC[mant as usize];
    let t2 = sub(6, exp as i32);
    let t3 = asl(1, sub(t2 as i32, 1) as i32);
    std::array::from_fn(|i| {
        let mut t = ((xmc[i] as i32) * 2 - 7) as Word;
        t = ((t as i32) << 12) as Word;
        t = mult_r(t1, t);
        t = add(t as i32, t3 as i32);
        asr(t, t2 as i32)
    })
}

fn grid_positioning(mc: usize, xmp: &[Word; 13], ep: &mut [Word]) {
    ep[..40].fill(0);
    for i in 0..13 {
        ep[mc + 3 * i] = xmp[i];
    }
}

impl BitW<'_> {
    fn put(&mut self, v: i16, n: u32) {
        for i in (0..n).rev() {
            if self.bit & 7 == 0 {
                self.p[self.bit >> 3] = 0;
            }
            if (v as u16 >> i) & 1 != 0 {
                self.p[self.bit >> 3] |= 0x80 >> (self.bit & 7);
            }
            self.bit += 1;
        }
    }
}

impl BitR<'_> {
    fn get(&mut self, n: u32) -> i16 {
        let mut v = 0u16;
        for _ in 0..n {
            v = (v << 1) | ((self.p[self.bit >> 3] >> (7 - (self.bit & 7))) & 1) as u16;
            self.bit += 1;
        }
        v as i16
    }
}

/// Packs the parameters into a 33-byte frame.
pub fn pack(p: &GsmParams) -> [u8; FRAME_BYTES] {
    let mut out = [0u8; FRAME_BYTES];
    let mut w = BitW {
        p: &mut out,
        bit: 0,
    };
    w.put(0xD, 4);
    for i in 0..8 {
        w.put(p.larc[i], LAR_BITS[i]);
    }
    for s in 0..4 {
        w.put(p.nc[s], 7);
        w.put(p.bc[s], 2);
        w.put(p.mc[s], 2);
        w.put(p.xmaxc[s], 6);
        for i in 0..13 {
            w.put(p.xmc[s][i], 3);
        }
    }
    out
}

/// Unpacks a frame. The bool is false when the 0xD signature is missing (the parameters are still unpacked).
pub fn unpack(b: &[u8; FRAME_BYTES]) -> (GsmParams, bool) {
    let mut r = BitR { p: b, bit: 0 };
    let ok = r.get(4) == 0xD;
    let mut p = GsmParams::default();
    for i in 0..8 {
        p.larc[i] = r.get(LAR_BITS[i]);
    }
    for s in 0..4 {
        p.nc[s] = r.get(7);
        p.bc[s] = r.get(2);
        p.mc[s] = r.get(2);
        p.xmaxc[s] = r.get(6);
        for i in 0..13 {
            p.xmc[s][i] = r.get(3);
        }
    }
    (p, ok)
}

impl Default for GsmEncoder {
    fn default() -> Self {
        GsmEncoder {
            dp0: [0; 280],
            z1: 0,
            l_z2: 0,
            mp: 0,
            u: [0; 8],
            larpp: [[0; 8]; 2],
            j: 0,
        }
    }
}

impl GsmEncoder {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Encodes 160 samples into parameters.
    pub fn encode_params(&mut self, pcm: &[i16; FRAME_SAMPLES]) -> GsmParams {
        let mut p = GsmParams::default();
        let mut so = [0 as Word; 160];
        // 4.2.1 - 4.2.3 preprocessing: downscaling, offset compensation, pre-emphasis
        for k in 0..160 {
            let so_k = (pcm[k] >> 3) << 2;
            let s1 = so_k.wrapping_sub(self.z1);
            self.z1 = so_k;
            let mut l_s2 = (s1 as i32) << 15;
            let msp = (self.l_z2 >> 15) as Word;
            let lsp = (self.l_z2 - ((msp as i32) << 15)) as Word;
            l_s2 = l_s2.wrapping_add(mult_r(lsp, 32735) as i32);
            let l_temp = msp as i32 * 32735;
            self.l_z2 = l_add(l_temp, l_s2);
            let l_t2 = l_add(self.l_z2, 16384);
            let msp2 = mult_r(self.mp, -28180);
            self.mp = (l_t2 >> 15) as Word;
            so[k] = add(self.mp as i32, msp2 as i32);
        }
        // LPC analysis
        let mut l_acf = [0i32; 9];
        let mut lar = [0 as Word; 8];
        autocorrelation(&mut so, &mut l_acf);
        reflection_coefficients(&l_acf, &mut lar);
        transform_to_lar(&mut lar);
        quantize_lar(&lar, &mut p.larc);
        // short-term analysis filter
        let j = self.j;
        self.j ^= 1;
        let j1 = self.j;
        let mut cur = [0 as Word; 8];
        decode_lar(&p.larc, &mut cur);
        self.larpp[j] = cur;
        let prev = self.larpp[j1];
        let mut larp = coeff0_12(&prev, &cur);
        larp_to_rp(&mut larp);
        st_analysis(&mut self.u, &larp, &mut so[0..13]);
        let mut larp = coeff13_26(&prev, &cur);
        larp_to_rp(&mut larp);
        st_analysis(&mut self.u, &larp, &mut so[13..27]);
        let mut larp = coeff27_39(&prev, &cur);
        larp_to_rp(&mut larp);
        st_analysis(&mut self.u, &larp, &mut so[27..40]);
        let mut larp = cur;
        larp_to_rp(&mut larp);
        st_analysis(&mut self.u, &larp, &mut so[40..160]);
        // subframes
        let mut e = [0 as Word; 50];
        for k in 0..4 {
            let base = 120 + 40 * k;
            let d = &so[k * 40..k * 40 + 40];
            let (bc, nc) = ltp_parameters(d, &self.dp0, base);
            p.bc[k] = bc;
            p.nc[k] = nc;
            let bp = QLB[bc as usize];
            let mut dpp = [0 as Word; 40];
            for i in 0..40 {
                dpp[i] = mult_r(bp, self.dp0[base + i - nc as usize]);
                e[5 + i] = sub(d[i] as i32, dpp[i] as i32);
            }
            let mut x = [0 as Word; 40];
            let mut xm = [0 as Word; 13];
            weighting_filter(&e, &mut x);
            p.mc[k] = grid_selection(&x, &mut xm);
            let (mant, exp, xmaxc) = apcm_quantize(&xm, &mut p.xmc[k]);
            p.xmaxc[k] = xmaxc;
            let xmp = apcm_inverse(&p.xmc[k], mant, exp);
            grid_positioning(p.mc[k] as usize, &xmp, &mut e[5..45]);
            for i in 0..40 {
                self.dp0[base + i] = add(e[5 + i] as i32, dpp[i] as i32);
            }
        }
        self.dp0.copy_within(160..280, 0);
        p
    }

    /// Encodes 160 samples into a 33-byte frame.
    pub fn encode(&mut self, pcm: &[i16; FRAME_SAMPLES]) -> [u8; FRAME_BYTES] {
        let p = self.encode_params(pcm);
        pack(&p)
    }
}

impl Default for GsmDecoder {
    fn default() -> Self {
        GsmDecoder {
            dp0: [0; 280],
            nrp: 40,
            v: [0; 9],
            larpp: [[0; 8]; 2],
            j: 0,
            msr: 0,
        }
    }
}

impl GsmDecoder {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn decode_params(&mut self, p: &GsmParams) -> [i16; FRAME_SAMPLES] {
        let mut wt = [0 as Word; 160];
        let drp = 120usize;
        for j in 0..4 {
            let (exp, mant) = xmaxc_to_exp_mant(p.xmaxc[j]);
            let xmp = apcm_inverse(&p.xmc[j], mant, exp);
            let mut erp = [0 as Word; 40];
            grid_positioning((p.mc[j] & 3) as usize, &xmp, &mut erp);
            // 4.3.2 long-term synthesis
            let nr = if p.nc[j] < 40 || p.nc[j] > 120 {
                self.nrp
            } else {
                p.nc[j]
            };
            self.nrp = nr;
            let brp = QLB[(p.bc[j] & 3) as usize];
            for k in 0..40 {
                self.dp0[drp + k] = add(
                    erp[k] as i32,
                    mult_r(brp, self.dp0[drp + k - nr as usize]) as i32,
                );
            }
            self.dp0.copy_within(drp - 80..drp + 40, drp - 120);
            wt[j * 40..j * 40 + 40].copy_from_slice(&self.dp0[drp..drp + 40]);
        }
        // 4.3.3 short-term synthesis
        let jj = self.j;
        self.j ^= 1;
        let j1 = self.j;
        let mut cur = [0 as Word; 8];
        decode_lar(&p.larc, &mut cur);
        self.larpp[jj] = cur;
        let prev = self.larpp[j1];
        let mut s = [0 as Word; 160];
        let mut larp = coeff0_12(&prev, &cur);
        larp_to_rp(&mut larp);
        st_synthesis(&mut self.v, &larp, &wt[0..13], &mut s[0..13]);
        let mut larp = coeff13_26(&prev, &cur);
        larp_to_rp(&mut larp);
        st_synthesis(&mut self.v, &larp, &wt[13..27], &mut s[13..27]);
        let mut larp = coeff27_39(&prev, &cur);
        larp_to_rp(&mut larp);
        st_synthesis(&mut self.v, &larp, &wt[27..40], &mut s[27..40]);
        let mut larp = cur;
        larp_to_rp(&mut larp);
        st_synthesis(&mut self.v, &larp, &wt[40..160], &mut s[40..160]);
        // 4.3.5 - 4.3.7 de-emphasis, upscaling, truncation
        for x in s.iter_mut() {
            self.msr = add(*x as i32, mult_r(self.msr, 28180) as i32);
            *x = add(self.msr as i32, self.msr as i32) & (0xFFF8u16 as i16);
        }
        s
    }

    /// Decodes a 33-byte frame. None (the caller plays silence) when the frame has no 0xD signature.
    pub fn decode(&mut self, b: &[u8; FRAME_BYTES]) -> Option<[i16; FRAME_SAMPLES]> {
        let (p, ok) = unpack(b);
        ok.then(|| self.decode_params(&p))
    }
}
