// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn prot_for(detail: bool, mode: usize) -> Prot {
    let base = |rate15, kldpc, nparity, ng, pi, so, po, eta, pa_num, pa_den, pb, nuc| Prot {
        rate15,
        kldpc,
        nparity,
        ng_info: ng,
        parity_interleave: pi,
        short_order: so,
        parity_order: po,
        eta,
        pa_num,
        pa_den,
        pb,
        rc_num: 0,
        rc_den: 1,
        rd: 0,
        rep_on: false,
        nuc,
    };
    if !detail {
        let m = mode.clamp(1, 5) - 1;
        const ETA: [usize; 5] = [2, 2, 2, 4, 6];
        const B: [i64; 5] = [9360, 11460, 12360, 12292, 12350];
        const N: [Nuc; 5] = [Nuc::Qpsk, Nuc::Qpsk, Nuc::Qpsk, Nuc::N16, Nuc::N64];
        let mut p = base(
            3,
            3240,
            12960,
            9,
            false,
            &SO_BASIC[..],
            &PO_BASIC[..],
            ETA[m],
            0,
            1,
            B[m],
            N[m],
        );
        p.rc_num = 0;
        p.rc_den = 1;
        p.rd = 3672;
        p.rep_on = mode == 1;
        return p;
    }
    match mode {
        1 => {
            let mut p = base(
                3,
                3240,
                12960,
                9,
                false,
                &SO1[..],
                &PO1[..],
                2,
                7,
                2,
                0,
                Nuc::Qpsk,
            );
            p.rc_num = 61;
            p.rc_den = 16;
            p.rd = -508;
            p.rep_on = true;
            p
        }
        2 => base(
            3,
            3240,
            12960,
            9,
            false,
            &SO2[..],
            &PO2[..],
            2,
            2,
            1,
            6036,
            Nuc::Qpsk,
        ),
        3 => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO3[..],
            &PO3[..],
            2,
            11,
            16,
            4653,
            Nuc::Qpsk,
        ),
        4 => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO4[..],
            &PO4[..],
            4,
            29,
            32,
            3200,
            Nuc::N16,
        ),
        5 => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO5[..],
            &PO5[..],
            6,
            3,
            4,
            4284,
            Nuc::N64,
        ),
        6 => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO4[..],
            &PO4[..],
            8,
            11,
            16,
            4900,
            Nuc::N256a,
        ),
        _ => base(
            6,
            6480,
            9720,
            18,
            true,
            &SO7[..],
            &PO7[..],
            8,
            49,
            256,
            8246,
            Nuc::N256b,
        ),
    }
}

pub(super) fn encode_block(p: &Prot, mut bits: Vec<u8>) -> Option<Vec<C32>> {
    let ksig = bits.len();
    let z = sizes_for(p, ksig)?;
    let scr = bb_scramble_sequence(ksig);
    for (b, s) in bits.iter_mut().zip(&scr) {
        *b ^= s;
    }
    bits.resize(z.nouter, 0);
    bch_code(true)?.encode(&mut bits, ksig);
    let pos = info_positions(p, z.nouter);
    let mut cw = vec![0u8; p.kldpc];
    for i in 0..z.nouter {
        cw[pos[i]] = bits[i];
    }
    ldpc_code(16200, p.rate15)?.encode(&mut cw);
    if p.parity_interleave {
        let mut u = cw.clone();
        for s in 0..360 {
            for t in 0..27 {
                u[p.kldpc + 360 * t + s] = cw[p.kldpc + 27 * s + t];
            }
        }
        cw = u;
    }
    let mut y = cw.clone();
    for j in p.ng_info..45 {
        let src = p.parity_order[j - p.ng_info];
        y[360 * j..360 * (j + 1)].copy_from_slice(&cw[360 * src..360 * (src + 1)]);
    }
    let cw = y;
    let mut word: Vec<u8> = (0..z.nouter).map(|i| cw[pos[i]]).collect();
    for i in 0..z.nrep {
        word.push(cw[p.kldpc + i % p.nparity]);
    }
    for i in 0..p.nparity - z.npunc {
        word.push(cw[p.kldpc + i]);
    }
    if word.len() != z.total {
        return None;
    }
    let cons = signalling_constellation(p.nuc);
    Some(
        (0..z.rows)
            .map(|i| {
                let mut label = 0usize;
                for j in 0..p.eta {
                    label = (label << 1) | word[word_index(p, z.rows, i, j)] as usize;
                }
                cons[label]
            })
            .collect(),
    )
}

pub(super) fn decode_block(
    p: &Prot,
    cells: &[C32],
    noise: f32,
    ksig: usize,
    w: &[f32],
) -> Option<Vec<u8>> {
    let z = sizes_for(p, ksig)?;
    if cells.len() < z.rows {
        return None;
    }
    let cons = signalling_constellation(p.nuc);
    let m = 1usize << p.eta;
    let nv = noise.max(1e-4);
    let mut word = vec![0f32; z.total];
    for i in 0..z.rows {
        let mut b0 = [f32::MAX; 8];
        let mut b1 = [f32::MAX; 8];
        let c = cells[i];
        let c = if c.re.is_finite() && c.im.is_finite() {
            c
        } else {
            c32(0.0, 0.0)
        };
        for (lab, &pt) in cons.iter().enumerate().take(m) {
            let d = (c - pt).norm_sqr();
            for j in 0..p.eta {
                if (lab >> (p.eta - 1 - j)) & 1 != 0 {
                    b1[j] = b1[j].min(d);
                } else {
                    b0[j] = b0[j].min(d);
                }
            }
        }
        let g = w.get(i).copied().unwrap_or(1.0);
        for j in 0..p.eta {
            word[word_index(p, z.rows, i, j)] = ((b1[j] - b0[j]) / nv * g).clamp(-30.0, 30.0);
        }
    }
    let pos = info_positions(p, z.nouter);
    let mut llr = vec![30.0f32; 16200];
    for i in 0..z.nouter {
        llr[pos[i]] = word[i];
    }
    let mut par = vec![0f32; p.nparity];
    for i in 0..z.nrep {
        par[i % p.nparity] += word[z.nouter + i];
    }
    for i in 0..p.nparity - z.npunc {
        par[i] += word[z.nouter + z.nrep + i];
    }
    let mut x = vec![0f32; p.nparity];
    for j in p.ng_info..45 {
        let src = p.parity_order[j - p.ng_info];
        x[360 * (src - p.ng_info)..360 * (src - p.ng_info + 1)]
            .copy_from_slice(&par[360 * (j - p.ng_info)..360 * (j - p.ng_info + 1)]);
    }
    if p.parity_interleave {
        let mut c = vec![0f32; p.nparity];
        for s in 0..360 {
            for t in 0..27 {
                c[27 * s + t] = x[360 * t + s];
            }
        }
        x = c;
    }
    llr[p.kldpc..].copy_from_slice(&x);
    let code = ldpc_code(16200, p.rate15)?;
    let mut hard = Vec::new();
    let mut lw = LdpcWork::default();
    code.decode(&llr, 60, 0.8, &mut hard, &mut lw)?;
    let mut bits: Vec<u8> = (0..z.nouter).map(|i| hard[pos[i]]).collect();
    if bch_code(true)?.decode(&mut bits) < 0 {
        return None;
    }
    bits.truncate(ksig);
    let scr = bb_scramble_sequence(ksig);
    for (b, s) in bits.iter_mut().zip(&scr) {
        *b ^= s;
    }
    Some(bits)
}

/// The bits of L1-Detail padded to `size_bytes` (0: the smallest) with the CRC at the end.
pub fn pack_l1_detail(b: &L1Basic, d: &L1Detail, size_bytes: usize) -> Vec<u8> {
    let mut w = BitWriter::default();
    let p = |w: &mut BitWriter, v: u32, n: usize| w.put(v as u64, n);
    p(&mut w, d.version, 4);
    p(&mut w, d.bonded_bsid.len() as u32, 3);
    for &id in &d.bonded_bsid {
        p(&mut w, id, 16);
        p(&mut w, 0, 3);
    }
    if b.time_info_flag != 0 {
        p(&mut w, d.time_sec, 32);
        p(&mut w, d.time_msec, 10);
        if b.time_info_flag != 1 {
            p(&mut w, d.time_usec, 10);
            if b.time_info_flag != 2 {
                p(&mut w, d.time_nsec, 10);
            }
        }
    }
    let num_rf = d.bonded_bsid.len();
    for (i, sf) in d
        .subframes
        .iter()
        .enumerate()
        .take(b.num_subframes as usize + 1)
    {
        if i > 0 {
            p(&mut w, sf.mimo, 1);
            p(&mut w, sf.miso, 2);
            p(&mut w, sf.fft_size, 2);
            p(&mut w, sf.reduced_carriers, 3);
            p(&mut w, sf.guard_interval, 4);
            p(&mut w, sf.num_ofdm_symbols, 11);
            p(&mut w, sf.sp_pattern, 5);
            p(&mut w, sf.sp_boost, 3);
            p(&mut w, sf.sbs_first, 1);
            p(&mut w, sf.sbs_last, 1);
        }
        if b.num_subframes > 0 {
            p(&mut w, sf.subframe_multiplex, 1);
        }
        p(&mut w, sf.frequency_interleaver, 1);
        let sbs = if i == 0 {
            b.first_sub_sbs_first != 0 || b.first_sub_sbs_last != 0
        } else {
            sf.sbs_first != 0 || sf.sbs_last != 0
        };
        if sbs {
            p(&mut w, sf.sbs_null_cells, 13);
        }
        p(&mut w, sf.plps.len().saturating_sub(1) as u32, 6);
        let mimo = if i == 0 { b.first_sub_mimo } else { sf.mimo } != 0;
        for q in &sf.plps {
            p(&mut w, q.id, 6);
            p(&mut w, q.lls_flag, 1);
            p(&mut w, q.layer, 2);
            p(&mut w, q.start, 24);
            p(&mut w, q.size, 24);
            p(&mut w, q.scrambler_type, 2);
            p(&mut w, q.fec_type, 4);
            if q.fec_type <= 5 {
                p(&mut w, q.modulation, 4);
                p(&mut w, q.cod, 4);
            }
            p(&mut w, q.ti_mode, 2);
            if q.ti_mode == 0 {
                p(&mut w, q.fec_block_start, 15);
            } else if q.ti_mode == 1 {
                p(&mut w, q.cti_fec_block_start, 22);
            }
            if num_rf > 0 {
                p(&mut w, q.num_channel_bonded, 3);
                if q.num_channel_bonded > 0 {
                    p(&mut w, q.channel_bonding_format, 2);
                    for k in 0..=q.num_channel_bonded as usize {
                        p(&mut w, q.bonded_rf_id.get(k).copied().unwrap_or(0), 3);
                    }
                }
            }
            if mimo {
                p(&mut w, q.mimo_stream_combining, 1);
                p(&mut w, q.mimo_iq_interleaving, 1);
                p(&mut w, q.mimo_ph, 1);
            }
            if q.layer == 0 {
                p(&mut w, q.plp_type, 1);
                if q.plp_type == 1 {
                    p(&mut w, q.num_subslices, 14);
                    p(&mut w, q.subslice_interval, 24);
                }
                if (q.ti_mode == 1 || q.ti_mode == 2) && q.modulation == 0 {
                    p(&mut w, q.ti_extended_interleaving, 1);
                }
                if q.ti_mode == 1 {
                    p(&mut w, q.cti_depth, 3);
                    p(&mut w, q.cti_start_row, 11);
                } else if q.ti_mode == 2 {
                    p(&mut w, q.hti_inter_subframe, 1);
                    p(&mut w, q.hti_num_ti_blocks, 4);
                    p(&mut w, q.hti_num_fec_blocks_max, 12);
                    if q.hti_inter_subframe == 0 {
                        p(
                            &mut w,
                            q.hti_num_fec_blocks.first().copied().unwrap_or(0),
                            12,
                        );
                    } else {
                        for k in 0..=q.hti_num_ti_blocks as usize {
                            p(
                                &mut w,
                                q.hti_num_fec_blocks.get(k).copied().unwrap_or(0),
                                12,
                            );
                        }
                    }
                    p(&mut w, q.hti_cell_interleaver, 1);
                }
            } else {
                p(&mut w, q.ldm_injection_level, 5);
            }
        }
    }
    if d.version >= 1 {
        p(&mut w, d.bsid, 16);
    }
    let min_bytes = (w.b.len() + 32).div_ceil(8);
    let bytes = size_bytes.max(min_bytes).max(25);
    while w.b.len() < bytes * 8 - 32 {
        w.b.push(0);
    }
    let crc = l1_crc32(&w.b);
    w.put(crc as u64, 32);
    w.b
}
