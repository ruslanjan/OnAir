// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl T2Demod {
    /// The data symbols of the frame: equalised logical cells (frequency de-interleaved) and their noise.
    pub(super) fn data_symbols(
        &mut self,
        anchor: f64,
        pm: &PilotMap,
        syms: usize,
        shift: i64,
    ) -> Option<(Vec<Complex32>, Vec<f32>)> {
        let k = pm.k;
        let kc = ((k - 1) / 2) as f64;
        let n_p2 = pm.n_p2;
        let dx = pm.dx;
        let gn = (k - 1) / dx + 1;
        // FFT of every symbol (P2 included, for their pilots), common phase / slope chained from symbol to symbol
        let mut ys: Vec<Vec<Complex32>> = Vec::with_capacity(syms);
        let mut types_all: Vec<Vec<u8>> = Vec::with_capacity(syms);
        let mut y = Vec::new();
        let mut work = Vec::new();
        let (mut cum_a, mut cum_b) = (0f64, 0f64);
        let mut prev_known: Vec<Option<Complex32>> = Vec::new();
        for s in 0..syms {
            let st = self.sym_start(anchor, s);
            self.symbol(st, k, shift, &mut y, &mut work);
            let mut t = Vec::new();
            pm.symbol_types(s, syms, &mut t);
            // pilot ratios of this symbol
            let known: Vec<Option<Complex32>> = (0..k)
                .map(|kk| match t[kk] {
                    CELL_P2_PILOT | CELL_SCATTERED | CELL_CONTINUAL => {
                        Some(y[kk] / pm.pilot(s, kk, t[kk]))
                    }
                    _ => None,
                })
                .collect();
            if s > 0 {
                // carriers known in both symbols
                let mut prod: Vec<(usize, Complex32)> = Vec::new();
                for kk in 0..k {
                    if let (Some(a), Some(b)) = (known[kk], prev_known[kk]) {
                        prod.push((kk, a * b.conj()));
                    }
                }
                if prod.len() >= 4 {
                    // the common phase only: a timing slope chained from symbol to symbol would add its noise up
                    // (times the carrier index) over the frame; the clock error is taken out by the symbol positions
                    let beta = 0.0f64;
                    let (mut ar, mut ai) = (0f64, 0f64);
                    for &(_, z) in &prod {
                        ar += z.re as f64;
                        ai += z.im as f64;
                    }
                    let alpha = ai.atan2(ar);
                    if alpha.is_finite() && beta.is_finite() {
                        cum_a = (cum_a + alpha) % (2.0 * PI);
                        cum_b += beta;
                    }
                }
            }
            prev_known = known;
            rotate(&mut y, -(cum_a - cum_b * kc), -cum_b);
            ys.push(y.clone());
            types_all.push(t);
        }
        // pilot observations on the grid (carriers multiple of dx): per grid carrier, (symbol, ratio)
        let mut obs: Vec<Vec<(usize, Complex32)>> = vec![Vec::new(); gn];
        let mut amp2 = (0f64, 0usize);
        for s in 0..syms {
            let t = &types_all[s];
            for gi in 0..gn {
                let kk = gi * dx;
                if kk >= k {
                    break;
                }
                let ty = t[kk];
                if matches!(ty, CELL_P2_PILOT | CELL_SCATTERED | CELL_CONTINUAL) {
                    let pv = pm.pilot(s, kk, ty);
                    obs[gi].push((s, ys[s][kk] / pv));
                    if ty == CELL_SCATTERED {
                        amp2.0 += (pv * pv) as f64;
                        amp2.1 += 1;
                    }
                }
            }
        }
        // noise from scattered pilots in time: the middle of three observations dy apart
        let dy = pm.dy;
        let (e, sp, cnt) = second_difference(&obs, dy, n_p2);
        // the time smoothing the channel allows: when observations further apart differ no more than neighbours
        // (a still channel), the channel is averaged over a longer window, which takes the noise out of it
        let mut half = 0usize;
        if cnt > 8 {
            let narrow = e / cnt as f64;
            for wide in [4 * dy, 8 * dy] {
                let (ew, _, cw) = second_difference(&obs, wide, n_p2);
                if cw > 8 && ew / (cw as f64) < 1.3 * narrow {
                    half = wide;
                } else {
                    break;
                }
            }
        }
        self.smooth = half;
        let amp_sq = if amp2.1 > 0 {
            amp2.0 / amp2.1 as f64
        } else {
            1.0
        };
        let s2p = if cnt > 8 { e / cnt as f64 / 1.5 } else { 0.01 };
        let sigma2 = (s2p * amp_sq).max(1e-6);
        if cnt > 8 {
            // the data cells' SNR: |H|^2 against the noise of a unit cell
            self.snr_db = (10.0 * (sp / cnt as f64 / (s2p * amp_sq).max(1e-12)).log10()) as f32;
        }
        // per data symbol: time interpolation on the grid, frequency interpolation, equalisation, de-interleaving
        let tau0 = f64::NAN;
        let mut cells = Vec::new();
        let mut n0 = Vec::new();
        let mut grid = vec![Complex32::new(0.0, 0.0); gn];
        let mut h = Vec::new();
        let mut idx = vec![0usize; gn];
        for s in n_p2..syms {
            for gi in 0..gn {
                let o = &obs[gi];
                // the last observation at or before s, and the first after
                while idx[gi] + 1 < o.len() && o[idx[gi] + 1].0 <= s {
                    idx[gi] += 1;
                }
                let v = if o.is_empty() {
                    Complex32::new(1.0, 0.0)
                } else if half > 0 {
                    local_linear(o, s, half)
                } else {
                    let (sa, a) = o[idx[gi]];
                    if sa == s || idx[gi] + 1 >= o.len() || sa > s {
                        a
                    } else {
                        let (sb, b) = o[idx[gi] + 1];
                        let w = (s - sa) as f32 / (sb - sa) as f32;
                        a + (b - a) * w
                    }
                };
                grid[gi] = v;
            }
            self.interp.run(&grid, dx, k, self.n, tau0, &mut h);
            let t = &types_all[s];
            let yv = &ys[s];
            let mut sc = Vec::with_capacity(pm.c_data);
            let mut sn = Vec::with_capacity(pm.c_data);
            for kk in 0..k {
                if t[kk] == CELL_DATA {
                    let hh = h[kk];
                    let g2 = hh.norm_sqr().max(1e-12);
                    sc.push(yv[kk] * hh.conj() / g2);
                    sn.push(((sigma2 / 2.0) / g2 as f64).min(1e6) as f32);
                }
            }
            let hs = freq_seq(self.fft_code, sc.len(), s & 1 == 1);
            let base = cells.len();
            cells.resize(base + sc.len(), Complex32::new(0.0, 0.0));
            n0.resize(base + sc.len(), 1.0);
            for (j, &hj) in hs.iter().enumerate().take(sc.len()) {
                let d = base + hj as usize;
                if d < cells.len() {
                    cells[d] = sc[j];
                    n0[d] = sn[j];
                }
            }
        }
        Some((cells, n0))
    }

    pub(super) fn decode_plp(
        &mut self,
        pre: &L1Pre,
        post: &L1Post,
        p2: &[Complex32],
        p2n0: &[f32],
        data: &[Complex32],
        dn0: &[f32],
    ) {
        // the PLP: the one asked for, else the first data PLP
        let idx = post
            .plps
            .iter()
            .position(|p| self.want_plp.is_none_or(|w| w == p.id) && (p.kind == 1 || p.kind == 2))
            .or_else(|| post.plps.iter().position(|p| p.kind == 1 || p.kind == 2));
        let Some(idx) = idx else {
            self.note = "no data PLP".into();
            return;
        };
        let c = &post.plps[idx];
        let Some(dynp) = post.dynamic.get(idx) else {
            return;
        };
        let f = PlpFec {
            short: c.fec_type == 0,
            rate: c.cod as u8,
            modulation: c.modulation as u8,
            rotation: c.rotation != 0,
        };
        self.plp = Some(f);
        self.plp_id = Some(c.id);
        let Some(d) = dims(&f) else {
            self.note = "PLP FEC not supported".into();
            return;
        };
        if c.kind == 2 && post.sub_slices > 1 {
            self.note = "sub-sliced PLP not supported".into();
            return;
        }
        if c.time_il_type != 0 || c.frame_interval > 1 {
            self.note = "time interleaving over several frames not supported".into();
            return;
        }
        let _ = pre;
        let blocks = dynp.num_blocks as usize;
        let start = dynp.start as usize;
        let need = blocks * d.cells_per_block;
        if blocks == 0 {
            return;
        }
        let total = p2.len() + data.len();
        if start + need > total {
            self.note = "PLP larger than the frame".into();
            return;
        }
        let mut cells = Vec::with_capacity(need);
        let mut n0 = Vec::with_capacity(need);
        for a in start..start + need {
            if a < p2.len() {
                cells.push(p2[a]);
                n0.push(p2n0[a]);
            } else {
                cells.push(data[a - p2.len()]);
                n0.push(dn0[a - p2.len()]);
            }
        }
        let ti = c.time_il_length as usize;
        let mut dc = Vec::new();
        let mut dn = Vec::new();
        let mut buf = Vec::new();
        cell_deinterleave(&f, blocks, ti, &cells, &mut dc, &mut buf);
        let mut bufn = Vec::new();
        cell_deinterleave(&f, blocks, ti, &n0, &mut dn, &mut bufn);
        if dc.len() < need || dn.len() < need {
            return;
        }
        let (Some(ldpc), Some(bch)) = (ldpc_for(f.short, f.rate), bch_for(f.short, d.t)) else {
            return;
        };
        let map = bit_map(&f);
        let rnd = bb_randomiser();
        let cpb = d.cells_per_block;
        let results: Vec<Option<Vec<u8>>> = (0..blocks)
            .into_par_iter()
            .map_init(
                || (vec![0f32; d.n_ldpc], Vec::new(), LdpcWork::default()),
                |(llr, hard, work), b| {
                    let cs = &dc[b * cpb..(b + 1) * cpb];
                    let ns = &dn[b * cpb..(b + 1) * cpb];
                    qam_demap_block(&f, cs, ns, llr, Some(&map));
                    let ok = ldpc.decode(llr, 50, 0.78, hard, work).is_some();
                    let mut word = hard[..d.k_ldpc].to_vec();
                    let fixed = bch.decode(&mut word);
                    if fixed < 0 && !ok {
                        return None;
                    }
                    if fixed < 0 {
                        return None;
                    }
                    let mut bytes = vec![0u8; d.k_bch / 8];
                    for (i, byte) in bytes.iter_mut().enumerate() {
                        let mut v = 0u8;
                        for q in 0..8 {
                            v = (v << 1) | (word[i * 8 + q] ^ rnd[i * 8 + q]);
                        }
                        *byte = v;
                    }
                    Some(bytes)
                },
            )
            .collect();
        let mut sink = Collect(&mut self.out, &mut self.packets);
        for r in results {
            match r {
                Some(bytes) => {
                    self.blocks_ok += 1;
                    self.bb.push(&bytes, &mut sink);
                }
                None => {
                    self.blocks_failed += 1;
                    self.bb.lost(&mut sink);
                }
            }
        }
        if self.packets > 0 && self.blocks_ok > 0 {
            self.level = 3;
            self.note.clear();
        }
    }
}
