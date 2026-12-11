// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The acquisition, synchronisation and deinterleaving are adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors,
// https://github.com/theori-io/nrsc5): src/acquire.c (cyclic prefix correlation, filter taps, AM carrier tracking), src/sync.c (Costas
// loops on the reference subcarriers, integer offset search, block sync, channel estimate, MER, AM training symbols) and src/decode.c
// (interleavers). The soft demapping and the modulators are OnAir's own. Port of `core/src/hdr/hdr_phy.cpp`.

use super::*;

impl FmTx {
    pub fn new() -> Self {
        FmTx {
            x: vec![C::new(0.0, 0.0); FFT_FM],
            shape: window_shape(FFT_FM, CP_FM),
            ifft: FftPlanner::new().plan_fft_inverse(FFT_FM),
        }
    }

    /// One L1 block: `pm` 32 rows of 720 bits of the 20 primary main partitions; `px` (MP2 / MP3) 32 rows of the extended partition bits.
    pub fn block(
        &mut self,
        pm: &[u8],
        px: Option<&[u8]>,
        bc: usize,
        psmi: i32,
        amp: f32,
        out: &mut Vec<C>,
    ) {
        let cm = compat(psmi);
        let ppb = match cm {
            2 => 11,
            3 => 12,
            5 | 6 | 11 => 14,
            _ => 10,
        };
        let np = match cm {
            2 => 1,
            3 => 2,
            _ => 0,
        };
        const RSID_OF: [usize; 4] = [2, 1, 0, 3];
        let mut rr = [[0u8; 32]; 61];
        for (col, rcol) in rr.iter_mut().enumerate() {
            let rsid = if col <= 30 {
                RSID_OF[col % 4]
            } else {
                RSID_OF[(60 - col) % 4]
            };
            let mut r = [0u8; 32];
            let (res2, sci, res1, p3isi, res0) = (0u8, 0u8, 0u8, 1u8, 0u8);
            let r1 = (rsid >> 1) as u8;
            let r0 = (rsid & 1) as u8;
            r[..7].copy_from_slice(&[0, 1, 1, 0, 0, 1, 0]);
            r[7] = res2;
            r[8] = res2;
            r[9] = 1;
            r[10] = r1;
            r[11] = r0;
            r[12] = sci;
            r[13] = sci ^ r1 ^ r0;
            r[14] = 0;
            r[15] = res1;
            for i in 0..4 {
                r[16 + i] = ((bc >> (3 - i)) & 1) as u8;
            }
            r[20] = res1 ^ (((bc >> 3) ^ (bc >> 2) ^ (bc >> 1) ^ bc) & 1) as u8;
            r[21] = 1;
            r[22] = 1;
            r[23] = p3isi;
            r[24] = res0;
            let mut par = p3isi ^ res0;
            for i in 0..6 {
                r[25 + i] = ((psmi >> (5 - i)) & 1) as u8;
                par ^= r[25 + i];
            }
            r[31] = par;
            let mut prev = 0;
            for i in 0..32 {
                prev ^= r[i];
                rcol[i] = prev;
            }
        }
        let qp = |a: u8, b: u8| {
            C::new(
                if a != 0 { 1.0 } else { -1.0 },
                if b != 0 { 1.0 } else { -1.0 },
            )
        };
        for n in 0..BLK {
            self.x.fill(C::new(0.0, 0.0));
            let x = &mut self.x;
            let mut put = |sc: i32, v: C| x[((sc + FFT_FM as i32) as usize) % FFT_FM] = v * amp;
            for i in 0..=ppb {
                let lo = if rr[i][n] != 0 {
                    C::new(1.0, 1.0)
                } else {
                    C::new(-1.0, -1.0)
                };
                let hi = if rr[60 - i][n] != 0 {
                    C::new(1.0, 1.0)
                } else {
                    C::new(-1.0, -1.0)
                };
                put(-546 + (i * PW) as i32, lo);
                put(546 - (i * PW) as i32, hi);
            }
            if let Some(px) = px
                && np > 0
            {
                let xr = &px[n * np * 72..];
                let mut q = 0;
                for p in 10..10 + np {
                    for j in 1..PW {
                        put(-546 + (p * PW + j) as i32, qp(xr[q], xr[q + 1]));
                        q += 2;
                    }
                }
                for p in (10..10 + np).rev() {
                    for j in 1..PW {
                        put(546 - ((p + 1) * PW) as i32 + j as i32, qp(xr[q], xr[q + 1]));
                        q += 2;
                    }
                }
            }
            let row = &pm[n * 720..(n + 1) * 720];
            for p in 0..20 {
                let first = if p < 10 {
                    -546 + (p * PW) as i32
                } else {
                    356 + ((p - 10) * PW) as i32
                };
                for j in 1..PW {
                    let c = p * 36 + (j - 1) * 2;
                    put(first + j as i32, qp(row[c], row[c + 1]));
                }
            }
            self.ifft.process(&mut self.x);
            for j in 0..SYM_FM {
                out.push((self.x[j % FFT_FM] * self.shape[j]).conj());
            }
        }
    }
}

pub fn am_qam64(w: u8) -> C {
    const LV: [f32; 8] = [-3.5, 3.5, -0.5, 0.5, -2.5, 2.5, -1.5, 1.5];
    C::new(LV[(w & 7) as usize], LV[((w >> 3) & 7) as usize])
}
pub fn am_qam16(w: u8) -> C {
    const LV: [f32; 4] = [-1.5, 1.5, -0.5, 0.5];
    C::new(LV[(w & 3) as usize], LV[((w >> 2) & 3) as usize])
}
pub fn am_qpsk(w: u8) -> C {
    C::new(
        if w & 1 != 0 { 0.5 } else { -0.5 },
        if w & 2 != 0 { 0.5 } else { -0.5 },
    )
}

/// Amplitude scale of each AM sideband.
#[derive(Debug, Clone, Copy, Default)]
pub struct AmLevels {
    pub pri: f32,
    pub sec: f32,
    pub ter: f32,
    pub pids: f32,
    pub reference: f32,
}

/// AM modulator: 32 symbols of 4320 samples at 744187.5 Hz per block.
pub struct AmTx {
    pub(super) x: Vec<C>,
    pub(super) shape: Vec<f32>,
    pub(super) ifft: Arc<dyn Fft<f32>>,
}

impl Default for AmTx {
    fn default() -> Self {
        Self::new()
    }
}

impl AmTx {
    pub fn new() -> Self {
        AmTx {
            x: vec![C::new(0.0, 0.0); 4096],
            shape: window_shape(4096, 16 * CP_AM),
            ifft: FftPlanner::new().plan_fft_inverse(4096),
        }
    }

    /// The words of the PL, PU (6 bits), S (4 bits) and T (2 bits) matrices of this block (32 x 25 row-major), the PIDS words (32 x 2),
    /// the block count 0..7. MA3: S and T are 6-bit words too.
    #[allow(clippy::too_many_arguments)]
    pub fn block(
        &mut self,
        pl: &[u8],
        pu: &[u8],
        s: &[u8],
        t: &[u8],
        pids: &[u8],
        bc: usize,
        lv: &AmLevels,
        out: &mut Vec<C>,
        ma3: bool,
    ) {
        const N: usize = 4096;
        const CP: usize = 16 * CP_AM;
        let off = 16 * ((FFT_AM - CP_AM) / 2);
        let mut r = [0u8; 32];
        r[..7].copy_from_slice(&[0, 1, 1, 0, 0, 1, 0]);
        let smi: u8 = if ma3 { 2 } else { 1 };
        r[9] = 1;
        for i in 0..3 {
            r[17 + i] = ((bc >> (2 - i)) & 1) as u8;
        }
        r[20] = (((bc >> 2) ^ (bc >> 1) ^ bc) & 1) as u8;
        r[21] = 1;
        r[22] = 1;
        let mut par = 0;
        for i in 0..5 {
            r[26 + i] = (smi >> (4 - i)) & 1;
            par ^= r[26 + i];
        }
        r[31] = par;
        for n in 0..BLK {
            self.x.fill(C::new(0.0, 0.0));
            let x = &mut self.x;
            let pair = |x: &mut Vec<C>, sc: usize, v: C| {
                x[sc] = v;
                x[N - sc] = -v.conj();
            };
            let lower = |x: &mut Vec<C>, sc: usize, v: C| x[N - sc] = -v.conj();
            pair(
                x,
                1,
                C::new(0.0, if r[n] != 0 { 0.5 } else { -0.5 }) * lv.reference,
            );
            if !ma3 {
                pair(x, PIDS_INNER, am_qam16(pids[n * 2]) * lv.pids);
                pair(x, PIDS_OUTER, am_qam16(pids[n * 2 + 1]) * lv.pids);
            } else {
                lower(x, PIDS_INNER, am_qam16(pids[n * 2]) * lv.pids);
                x[PIDS_INNER] = am_qam16(pids[n * 2 + 1]) * lv.pids;
            }
            for c in 0..AM_COLS {
                let e = n * AM_COLS + c;
                if !ma3 {
                    x[OUTER_START + c] = am_qam64(pu[e]) * lv.pri;
                    lower(x, OUTER_START + c, am_qam64(pl[e]) * lv.pri);
                    pair(x, MIDDLE_START + c, am_qam16(s[e]) * lv.sec);
                    pair(x, INNER_START + c, am_qpsk(t[e]) * lv.ter);
                } else {
                    x[INNER_START + c] = am_qam64(pu[e]) * lv.pri;
                    lower(x, INNER_START + c, am_qam64(pl[e]) * lv.pri);
                    x[MIDDLE_START + c] = am_qam64(s[e]) * lv.sec;
                    lower(x, MIDDLE_START + c, am_qam64(t[e]) * lv.ter);
                }
            }
            self.ifft.process(&mut self.x);
            for j in 0..N + CP {
                out.push(self.x[(j + off) % N] * self.shape[j]);
            }
        }
    }
}
