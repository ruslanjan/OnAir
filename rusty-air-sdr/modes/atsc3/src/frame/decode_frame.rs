// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Decodes the frame that starts at `x` (frame rate, after the bootstrap).
pub fn decode_frame(x: &[C32], bs: &Bootstrap) -> FrameResult {
    let mut r = FrameResult {
        preamble: decode_preamble(x, bs),
        ..Default::default()
    };
    let (Some(l1), Some(d)) = (r.preamble.basic.clone(), r.preamble.detail.clone()) else {
        return r;
    };
    if d.subframes.is_empty() {
        return r;
    }
    let mut pos = r.preamble.samples;
    let nsub = (l1.num_subframes as usize + 1).min(d.subframes.len());
    for si in 0..nsub {
        let Some(s) = subframe_params(&l1, &d, si) else {
            return r;
        };
        if si == 0 {
            r.subframe = Some(s);
        }
        let len = (s.fft_size + s.guard) * s.num_symbols;
        if x.len() < pos + len {
            if si == 0 {
                return r;
            }
            break;
        }
        let Some(sub) = demodulate_subframe(&s, &x[pos..pos + len]) else {
            return r;
        };
        pos += len;
        if si == 0 {
            r.noise_var = sub.snr_noise;
        }
        let (mut all, mut noise, mut weight) = (Vec::new(), Vec::new(), Vec::new());
        if si == 0 {
            all = r.preamble.leftover.clone();
            noise = vec![r.preamble.leftover_noise; all.len()];
            weight = vec![1.0; all.len()];
        }
        all.extend_from_slice(&sub.cells);
        noise.extend_from_slice(&sub.noise);
        weight.extend_from_slice(&sub.weights);
        let sfd = &d.subframes[si];
        for pl in &sfd.plps {
            let fp = FramePlp {
                id: pl.id,
                fec_type: pl.fec_type,
                modulation: pl.modulation,
                cod: pl.cod,
                bb_packets: Vec::new(),
            };
            let mut pr = PlpResult {
                id: pl.id,
                cfg: fp.clone(),
                ..Default::default()
            };
            let a = PlpAlloc {
                start: pl.start as usize,
                size: pl.size as usize,
                dispersed: pl.plp_type == 1,
                num_subslices: pl.num_subslices as usize,
                subslice_interval: pl.subslice_interval as usize,
            };
            let ldm = ldm_core_of(sfd, pl);
            let cells_of = |first: usize, count: usize| -> (Vec<C32>, Vec<f32>, f64) {
                let mut c = Vec::with_capacity(count);
                let mut w = Vec::with_capacity(count);
                let mut nsum = 0.0f64;
                for i in 0..count {
                    let idx = plp_cell_index(&a, first + i);
                    let mut cell = all.get(idx).copied().unwrap_or(c32(0.0, 0.0));
                    let mut n = noise.get(idx).copied().unwrap_or(0.0) as f64;
                    let mut wt = weight.get(idx).copied().unwrap_or(0.0);
                    if ldm.on {
                        let b2 = ldm.beta * ldm.beta;
                        let nn = n / b2 + ldm.alpha2;
                        cell /= ldm.beta as f32;
                        if wt > 0.0 && n > 0.0 {
                            wt = (nn / (n / (b2 * wt as f64) + ldm.alpha2)) as f32;
                        }
                        n = nn;
                    }
                    c.push(cell);
                    w.push(wt);
                    nsum += n;
                }
                (c, w, nsum)
            };
            let Some(cfg) = plp_bicm(&fp) else {
                r.plps.push(pr);
                continue;
            };
            let Some(bicm) = bicm_for(cfg) else {
                r.plps.push(pr);
                continue;
            };
            let cb = bicm.cells();
            if pl.layer != 0 || a.size == 0 {
                r.plps.push(pr);
                continue;
            }
            match pl.ti_mode {
                1 => {
                    let (c, w, nsum) = cells_of(0, a.size);
                    pr.noise = (nsum / a.size as f64).max(0.002) as f32;
                    pr.cti = Some(CtiCells {
                        cells: c,
                        weights: w,
                        rows: cti_rows(pl.cti_depth, pl.ti_extended_interleaving != 0),
                        start_row: pl.cti_start_row as usize,
                        fec_block_start: pl.cti_fec_block_start as usize,
                    });
                }
                0 => {
                    let first = (pl.fec_block_start as usize).min(a.size);
                    let whole = (a.size - first) / cb;
                    let mut blocks = Vec::with_capacity(whole);
                    let mut nsum = 0.0;
                    for b in 0..whole {
                        let (c, w, ns) = cells_of(first + b * cb, cb);
                        nsum += ns;
                        blocks.push((c, w));
                    }
                    let nz = (nsum / (whole.max(1) * cb) as f64).max(0.002) as f32;
                    pr.noise = nz;
                    decode_blocks(cfg, &blocks, nz, &mut pr);
                    if first > 0 || first + whole * cb < a.size {
                        let (h, hw, _) = cells_of(0, first);
                        let (t, tw, _) = cells_of(first + whole * cb, a.size - first - whole * cb);
                        pr.head = h;
                        pr.head_w = hw;
                        pr.tail = t;
                        pr.tail_w = tw;
                    }
                }
                2 if pl.hti_inter_subframe == 0 && !pl.hti_num_fec_blocks.is_empty() => {
                    let n_ti = pl.hti_num_ti_blocks as usize + 1;
                    let n_fec_if = pl.hti_num_fec_blocks[0] as usize + 1;
                    let n_max = (pl.hti_num_fec_blocks_max as usize + 1).div_ceil(n_ti);
                    if n_fec_if * cb <= a.size {
                        let mut blocks = Vec::new();
                        let mut nsum = 0.0;
                        let mut first = 0;
                        let ci = pl.hti_cell_interleaver != 0;
                        for t in 0..n_ti {
                            let nf = hti_blocks_in_ti_block(n_fec_if, n_ti, t);
                            let (c, w, ns) = cells_of(first, nf * cb);
                            nsum += ns;
                            first += nf * cb;
                            let de = hti_deinterleave(&c, cb, nf, n_max, ci);
                            let wc: Vec<C32> = w.iter().map(|&v| c32(v, 0.0)).collect();
                            let dw = hti_deinterleave(&wc, cb, nf, n_max, ci);
                            for f in 0..nf {
                                if (f + 1) * cb <= de.len() && (f + 1) * cb <= dw.len() {
                                    blocks.push((
                                        de[f * cb..(f + 1) * cb].to_vec(),
                                        dw[f * cb..(f + 1) * cb].iter().map(|v| v.re).collect(),
                                    ));
                                }
                            }
                        }
                        let nz = (nsum / (n_fec_if * cb) as f64).max(0.002) as f32;
                        pr.noise = nz;
                        decode_blocks(cfg, &blocks, nz, &mut pr);
                    }
                }
                _ => {}
            }
            r.plps.push(pr);
        }
    }
    r.ok = true;
    r
}
