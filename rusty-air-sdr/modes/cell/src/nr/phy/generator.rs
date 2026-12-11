// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal generator.

use super::*;

#[derive(Clone, Debug)]
pub struct GenCell {
    pub pci: usize,
    pub scs_khz: u32,
    pub lmax: usize,
    /// The SSBs sent in each burst.
    pub ssb_mask: u32,
    /// Per SSB index, dB (empty: all 0 dB).
    pub beam_db: Vec<f32>,
    /// SSB burst period.
    pub period_ms: usize,
    /// sfn / hrf are the start; ssb_idx is set per SSB.
    pub mib: Mib,
    /// Fill the other symbols and the subcarriers around the SSB with random QPSK (other channels).
    pub load: bool,
    pub seed: u64,
}

impl GenCell {
    pub fn new(pci: usize, scs_khz: u32, lmax: usize, sfn: usize) -> GenCell {
        GenCell {
            pci,
            scs_khz,
            lmax,
            ssb_mask: if lmax == 8 { 0xFF } else { 0x0F },
            beam_db: Vec::new(),
            period_ms: 20,
            mib: Mib {
                sfn,
                scs30: scs_khz == 30,
                ..Mib::default()
            },
            load: true,
            seed: 5 + pci as u64,
        }
    }
}

/// `n_half` half frames from `g.mib.sfn` / `g.mib.hrf` at rate 256 * scs, rms about 0.2 on the SSB symbols.
pub fn generate(g: &GenCell, n_half: usize) -> Vec<Complex32> {
    let nm = Numerology {
        scs_khz: g.scs_khz,
        nfft: 256,
    };
    let (hl, nf) = (nm.half_len(), nm.nfft);
    let zero = Complex32::new(0.0, 0.0);
    let mut out = vec![zero; hl * n_half];
    let mut rng = Rng::new(g.seed);
    let ifft = fft_plan(nf, true);
    let pci = g.pci.min(1007);
    let d_p = pss(pci % 3);
    let d_s = sss(pci / 3, pci % 3);
    let data_re = pbch_data_res(pci);
    let dmrs_re = pbch_dmrs_res(pci);
    let qp = FRAC_1_SQRT_2;
    let scale = 0.2 / 240f32.sqrt();
    let mut grid = vec![zero; nf];
    let bin = |k: i32| ((k - 120 + nf as i32) as usize) % nf;
    let lmax = g.lmax.clamp(1, 8);
    let per_period = (g.period_ms / 5).max(1);
    let put_sym = |grid: &mut Vec<Complex32>, out: &mut Vec<Complex32>, half: usize, l: usize| {
        ifft.process(grid);
        let cp = nm.cp_len(l);
        let st = half * hl + nm.sym_start(l);
        for i in 0..cp {
            out[st + i] = grid[nf - cp + i] * scale;
        }
        for i in 0..nf {
            out[st + cp + i] = grid[i] * scale;
        }
    };
    for h in 0..n_half {
        let hf = h + g.mib.hrf as usize;
        let sfn = (g.mib.sfn + hf / 2) & 1023;
        let hrf = hf & 1 != 0;
        let mut ssb_at = vec![usize::MAX; nm.syms_per_half()];
        if hf.is_multiple_of(per_period) {
            for i in 0..lmax {
                if (g.ssb_mask >> i) & 1 != 0
                    && let Some(l) = ssb_first_symbol(i, lmax)
                {
                    ssb_at[l] = i;
                }
            }
        }
        let mut l = 0;
        while l < nm.syms_per_half() {
            if ssb_at[l] == usize::MAX {
                if g.load {
                    grid.fill(zero);
                    for k in -8..248 {
                        grid[bin(k)] = qpsk(&mut rng, qp) * 0.7;
                    }
                    put_sym(&mut grid, &mut out, h, l);
                }
                l += 1;
                continue;
            }
            let i = ssb_at[l];
            let gain = g.beam_db.get(i).map_or(1.0, |d| 10f32.powf(d / 20.0));
            let m = Mib {
                sfn,
                hrf,
                ssb_idx: i,
                lmax,
                ..g.mib
            };
            let e = pbch_encode(&m, pci);
            let issb = if lmax == 4 { i + 4 * hrf as usize } else { i };
            let r = pbch_dmrs(pci, issb);
            let mut sym = [[zero; 240]; 4];
            for n in 0..127 {
                sym[0][56 + n] = Complex32::new(d_p[n], 0.0);
                sym[2][56 + n] = Complex32::new(d_s[n], 0.0);
            }
            for (j, re) in data_re.iter().enumerate() {
                sym[re.l][re.k] = Complex32::new(
                    qp * (1.0 - 2.0 * e[2 * j] as f32),
                    qp * (1.0 - 2.0 * e[2 * j + 1] as f32),
                );
            }
            for (j, re) in dmrs_re.iter().enumerate() {
                sym[re.l][re.k] = r[j];
            }
            for (s, row) in sym.iter().enumerate() {
                grid.fill(zero);
                if g.load {
                    for k in (-8..0).chain(240..248) {
                        grid[bin(k)] = qpsk(&mut rng, qp) * 0.7;
                    }
                }
                for (k, &v) in row.iter().enumerate() {
                    if v != zero {
                        grid[bin(k as i32)] = v * gain;
                    }
                }
                if l + s < nm.syms_per_half() {
                    put_sym(&mut grid, &mut out, h, l + s);
                }
            }
            l += 4;
        }
    }
    out
}

pub(super) fn qpsk(rng: &mut Rng, qp: f32) -> Complex32 {
    let b = rng.next_u32();
    Complex32::new(
        if b & 1 != 0 { -qp } else { qp },
        if b & 2 != 0 { -qp } else { qp },
    )
}
