// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The control region: PCFICH code words, PHICH groups and REGs.

use super::*;

pub const CFI_CODE: [[u8; 32]; 3] = [
    [
        0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1,
        0, 1,
    ],
    [
        1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1,
        1, 0,
    ],
    [
        1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0,
        1, 1,
    ],
];

/// A resource element group: 4 REs (subcarriers k) in symbol l.
#[derive(Clone, Copy, Debug, Default)]
pub struct Reg {
    pub l: usize,
    pub k0: usize,
    pub k: [usize; 4],
}

pub struct Control {
    pub pcfich: Vec<Reg>,
    pub phich: Vec<Reg>,
    /// Quadruplet i of the PDCCH bit stream: its REG.
    pub pdcch_quad: Vec<Reg>,
    pub n_cce: usize,
}

pub fn phich_groups(c: &CellCfg) -> usize {
    let ng = [1.0 / 6.0, 0.5, 1.0, 2.0][c.phich_res & 3];
    (ng * c.n_rb as f64 / 8.0 - 1e-9).ceil() as usize
}

pub(super) fn regs_of(c: &CellCfg, l: usize) -> Vec<Reg> {
    let nsc = 12 * c.n_rb;
    let rs = l == 0 || (l == 1 && c.ports == 4);
    let mut v = Vec::new();
    if rs {
        for k0 in (0..nsc).step_by(6) {
            let mut r = Reg { l, k0, k: [0; 4] };
            let mut n = 0;
            for k in k0..k0 + 6 {
                if k % 3 != (c.pci % 6) % 3 && n < 4 {
                    r.k[n] = k;
                    n += 1;
                }
            }
            v.push(r);
        }
    } else {
        for k0 in (0..nsc).step_by(4) {
            v.push(Reg {
                l,
                k0,
                k: [k0, k0 + 1, k0 + 2, k0 + 3],
            });
        }
    }
    v
}

pub fn ctrl_syms(cfi: usize, n_rb: usize) -> usize {
    cfi + usize::from(n_rb <= 10)
}

pub fn control(c: &CellCfg, cfi_in: usize) -> Control {
    let cfi = ctrl_syms(cfi_in, c.n_rb).min(4);
    let nsc = 12 * c.n_rb;
    let regs: Vec<Vec<Reg>> = (0..cfi).map(|l| regs_of(c, l)).collect();
    let mut used: Vec<Vec<u8>> = regs.iter().map(|r| vec![0; r.len()]).collect();
    let mut o = Control {
        pcfich: Vec::new(),
        phich: Vec::new(),
        pdcch_quad: Vec::new(),
        n_cce: 0,
    };
    let kb = 6 * (c.pci % (2 * c.n_rb));
    for i in 0..4 {
        let k = (kb + (i * c.n_rb / 2) * 6) % nsc;
        for (j, r) in regs[0].iter().enumerate() {
            if r.k0 == k {
                used[0][j] = 1;
                o.pcfich.push(*r);
            }
        }
    }
    let free: Vec<Vec<usize>> = (0..cfi)
        .map(|l| (0..regs[l].len()).filter(|&j| used[l][j] == 0).collect())
        .collect();
    let n0 = free[0].len().max(1);
    for m in 0..phich_groups(c) {
        for i in 0..3 {
            let l = if c.phich_dur == 1 && cfi >= 3 { i } else { 0 };
            let nl = free[l].len();
            if nl == 0 {
                continue;
            }
            let ni = (c.pci * nl / n0 + m + i * nl / 3) % nl;
            let j = free[l][ni];
            used[l][j] = 2;
            o.phich.push(regs[l][j]);
        }
    }
    let mut list = Vec::new();
    let mut pos = vec![0usize; cfi];
    for k in 0..nsc {
        for l in 0..cfi {
            let p = &mut pos[l];
            if *p < regs[l].len() && regs[l][*p].k0 == k {
                if used[l][*p] == 0 {
                    list.push(regs[l][*p]);
                }
                *p += 1;
            }
        }
    }
    let m = list.len();
    o.n_cce = m / 9;
    if m == 0 {
        return o;
    }
    let rr = m.div_ceil(32);
    let nd = 32 * rr - m;
    let w: Vec<usize> = (0..32 * rr)
        .map(|kk| (kk % rr) * 32 + SUBBLOCK_PERM_CONV[kk / rr])
        .filter(|&y| y >= nd)
        .map(|y| y - nd)
        .collect();
    o.pdcch_quad = vec![Reg::default(); m];
    for (mp, reg) in list.iter().enumerate() {
        o.pdcch_quad[w[(mp + c.pci) % m]] = *reg;
    }
    o
}
