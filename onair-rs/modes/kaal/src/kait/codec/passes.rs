// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The subband layout and the bitplane passes.

use super::*;

// ---------------------------------------------------------------- bands
#[derive(Default)]
pub(super) struct Band {
    pub(super) comp: usize,
    pub(super) orient: usize,
    pub(super) level: usize,
    pub(super) rank: usize,
    pub(super) ox: usize,
    pub(super) oy: usize,
    pub(super) bw: usize,
    pub(super) bh: usize,
    pub(super) parent: Option<usize>,
    pub(super) q: Vec<i32>,
    pub(super) neg: Vec<u8>,
    pub(super) sv: Vec<u8>,
    pub(super) sp: Vec<i8>,
    pub(super) lp: Vec<i8>,
}

pub(super) struct Layout {
    pub(super) w: [usize; 3],
    pub(super) h: [usize; 3],
    pub(super) lv: [usize; 3],
    pub(super) bands: Vec<Band>,
}

pub(super) fn make_layout(w: usize, h: usize, l: usize) -> Layout {
    let (cwf, chf) = (w.div_ceil(2), h.div_ceil(2));
    let mut ly = Layout {
        w: [w, cwf, cwf],
        h: [h, chf, chf],
        lv: [l, l.saturating_sub(1), l.saturating_sub(1)],
        bands: Vec::new(),
    };
    let mut cw: Vec<Vec<usize>> = vec![Vec::new(); 3];
    let mut ch: Vec<Vec<usize>> = vec![Vec::new(); 3];
    for c in 0..3 {
        cw[c].push(ly.w[c]);
        ch[c].push(ly.h[c]);
        for _ in 0..ly.lv[c] {
            let (a, b) = (
                cw[c][cw[c].len() - 1].div_ceil(2),
                ch[c][ch[c].len() - 1].div_ceil(2),
            );
            cw[c].push(a);
            ch[c].push(b);
        }
    }
    let add = |bands: &mut Vec<Band>, comp, orient, level, rank, ox, oy, bw, bh| {
        bands.push(Band {
            comp,
            orient,
            level,
            rank,
            ox,
            oy,
            bw,
            bh,
            ..Band::default()
        });
        bands.len() - 1
    };
    for c in 0..3 {
        let lv = ly.lv[c];
        add(&mut ly.bands, c, 0, lv, l, 0, 0, cw[c][lv], ch[c][lv]);
    }
    let mut idx = vec![vec![None; l + 2]; 3];
    for r in (1..=l).rev() {
        for c in 0..3 {
            let lvl = if c == 0 { r } else { r - 1 };
            if lvl < 1 || lvl > ly.lv[c] {
                continue;
            }
            let (pw, ph) = (cw[c][lvl - 1], ch[c][lvl - 1]);
            let (lw, lh) = (cw[c][lvl], ch[c][lvl]);
            let (hw, hh) = (pw - lw, ph - lh);
            idx[c][lvl] = Some(add(&mut ly.bands, c, 1, lvl, r, lw, 0, hw, lh));
            add(&mut ly.bands, c, 2, lvl, r, 0, lh, lw, hh);
            add(&mut ly.bands, c, 3, lvl, r, lw, lh, hw, hh);
        }
    }
    let lv = ly.lv;
    for b in ly.bands.iter_mut() {
        if b.orient == 0 || b.level >= lv[b.comp] {
            continue;
        }
        if let Some(base) = idx[b.comp][b.level + 1] {
            b.parent = Some(base + (b.orient - 1));
        }
    }
    for b in ly.bands.iter_mut() {
        let n = b.bw * b.bh;
        b.q = vec![0; n];
        b.neg = vec![0; n];
        b.sv = vec![0; (b.bw + 2) * (b.bh + 2)];
        b.sp = vec![-1; n];
        b.lp = vec![-1; n];
    }
    ly
}

// ---------------------------------------------------------------- the passes
pub(super) struct Passes {
    pub(super) sig_p: [[[[Prob; 2]; 6]; 2]; 4],
    pub(super) grp_p: [[[Prob; 4]; 2]; 4],
    pub(super) ref_p: [Prob; 3],
    pub(super) sgn_p: [Prob; 9],
}

pub(super) fn nb_count(sv: &[u8], pi: usize, w: usize) -> usize {
    [
        pi - 1,
        pi + 1,
        pi - w,
        pi + w,
        pi - w - 1,
        pi - w + 1,
        pi + w - 1,
        pi + w + 1,
    ]
    .iter()
    .filter(|&&i| sv[i] != 0)
    .count()
}

impl Passes {
    pub(super) fn new() -> Self {
        Passes {
            sig_p: [[[[Prob::default(); 2]; 6]; 2]; 4],
            grp_p: [[[Prob::default(); 4]; 2]; 4],
            ref_p: [Prob::default(); 3],
            sgn_p: [Prob::default(); 9],
        }
    }

    pub(super) fn sig_pass<C: Coder>(&mut self, rc: &mut C, ly: &mut Layout, p: i32) -> bool {
        let t = 1i32 << p;
        for bi in 0..ly.bands.len() {
            let (bw, bh) = (ly.bands[bi].bw, ly.bands[bi].bh);
            if bw == 0 || bh == 0 {
                continue;
            }
            // the parent's significance map, copied out (it is never written in this band's loop)
            let par = ly.bands[bi].parent.and_then(|pi| {
                let pb = &ly.bands[pi];
                (pb.bw > 0 && pb.bh > 0).then(|| (pb.bw, pb.bh, pb.sv.clone()))
            });
            let b = &mut ly.bands[bi];
            let w = bw + 2;
            let lc = usize::from(b.rank >= 3);
            for y in 0..bh {
                let mut x0 = 0;
                while x0 < bw {
                    let len = 8.min(bw - x0);
                    let mut quiet = true;
                    'q: for dy in 0..3 {
                        let row = (y + dy) * w;
                        for xx in x0..x0 + len + 2 {
                            if b.sv[row + xx] != 0 {
                                quiet = false;
                                break 'q;
                            }
                        }
                    }
                    if quiet {
                        let mut pc = 0;
                        if let Some((pbw, pbh, psv)) = &par {
                            let pw = pbw + 2;
                            let py = (y >> 1).min(pbh - 1);
                            for px in (x0 >> 1)..=((x0 + len - 1) >> 1) {
                                let pxc = px.min(pbw - 1);
                                if psv[(py + 1) * pw + pxc + 1] != 0 {
                                    pc += 1;
                                }
                            }
                        }
                        let mut flag = 0;
                        if !C::DEC && (0..len).any(|xx| b.q[y * bw + x0 + xx] >= t) {
                            flag = 1;
                        }
                        flag = rc.code(&mut self.grp_p[b.orient][lc][pc.min(3)], flag);
                        if rc.stopped() {
                            return false;
                        }
                        if flag == 0 {
                            x0 += 8;
                            continue;
                        }
                    }
                    for xx in x0..x0 + len {
                        let pi = (y + 1) * w + xx + 1;
                        if b.sv[pi] != 0 {
                            continue;
                        }
                        let qi = y * bw + xx;
                        let nb = nb_count(&b.sv, pi, w);
                        let mut ps = 0;
                        if let Some((pbw, pbh, psv)) = &par {
                            let (px, py) = ((xx >> 1).min(pbw - 1), (y >> 1).min(pbh - 1));
                            ps = usize::from(psv[(py + 1) * (pbw + 2) + px + 1] != 0);
                        }
                        let mut bit = if C::DEC { 0 } else { u32::from(b.q[qi] >= t) };
                        bit = rc.code(&mut self.sig_p[b.orient][lc][nb.min(5)][ps], bit);
                        if rc.stopped() {
                            return false;
                        }
                        if bit != 0 {
                            let sctx = 3 * usize::from(b.sv[pi - 1]) + usize::from(b.sv[pi - w]);
                            let mut s = if C::DEC { 0 } else { u32::from(b.neg[qi]) };
                            s = rc.code(&mut self.sgn_p[sctx.min(8)], s);
                            if rc.stopped() {
                                return false;
                            }
                            b.sv[pi] = 1 + s as u8;
                            b.sp[qi] = p as i8;
                            b.lp[qi] = p as i8;
                            if C::DEC {
                                b.q[qi] = t;
                                b.neg[qi] = s as u8;
                            }
                        }
                    }
                    x0 += 8;
                }
            }
        }
        true
    }

    pub(super) fn ref_pass<C: Coder>(&mut self, rc: &mut C, ly: &mut Layout, p: i32) -> bool {
        for b in ly.bands.iter_mut() {
            if b.bw == 0 || b.bh == 0 {
                continue;
            }
            let w = b.bw + 2;
            for y in 0..b.bh {
                for x in 0..b.bw {
                    let qi = y * b.bw + x;
                    if i32::from(b.sp[qi]) <= p {
                        continue;
                    }
                    let first = i32::from(b.sp[qi]) == p + 1;
                    let ctx = if first {
                        usize::from(nb_count(&b.sv, (y + 1) * w + x + 1, w) > 0)
                    } else {
                        2
                    };
                    let mut bit = if C::DEC {
                        0
                    } else {
                        ((b.q[qi] >> p) & 1) as u32
                    };
                    bit = rc.code(&mut self.ref_p[ctx], bit);
                    if rc.stopped() {
                        return false;
                    }
                    if C::DEC && bit != 0 {
                        b.q[qi] |= 1 << p;
                    }
                    b.lp[qi] = p as i8;
                }
            }
        }
        true
    }
}
