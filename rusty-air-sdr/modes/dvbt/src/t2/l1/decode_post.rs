// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn walk_pre(io: &mut dyn Io, p: &mut L1Pre) {
    let mut f1 = (p.s2 >> 1) & 7;
    let mut f2 = p.s2 & 1;
    io.io(&mut p.kind, 8);
    io.io(&mut p.bwt_ext, 1);
    io.io(&mut p.s1, 3);
    io.io(&mut f1, 3);
    io.io(&mut f2, 1);
    p.s2 = (f1 << 1) | f2;
    io.io(&mut p.repetition, 1);
    io.io(&mut p.guard_interval, 3);
    io.io(&mut p.papr, 4);
    io.io(&mut p.l1_mod, 4);
    io.io(&mut p.l1_cod, 2);
    io.io(&mut p.l1_fec, 2);
    io.io(&mut p.post_size, 18);
    io.io(&mut p.post_info_size, 18);
    io.io(&mut p.pilot_pattern, 4);
    io.io(&mut p.tx_id_avail, 8);
    io.io(&mut p.cell_id, 16);
    io.io(&mut p.network_id, 16);
    io.io(&mut p.system_id, 16);
    io.io(&mut p.num_frames, 8);
    io.io(&mut p.num_data_syms, 12);
    io.io(&mut p.regen, 3);
    io.io(&mut p.post_extension, 1);
    io.io(&mut p.num_rf, 3);
    io.io(&mut p.cur_rf, 3);
    io.io(&mut p.version, 4);
    io.io(&mut p.post_scrambled, 1);
    io.io(&mut p.lite, 1);
    io.io(&mut p.reserved, 4);
}

pub(super) fn walk_post(io: &mut dyn Io, pre: &L1Pre, fef: bool, p: &mut L1Post) {
    io.io(&mut p.sub_slices, 15);
    io.io(&mut p.num_plp, 8);
    io.io(&mut p.num_aux, 4);
    io.io(&mut p.aux_rfu, 8);
    let nrf = pre.num_rf.max(1) as usize;
    p.rf.resize(nrf, (0, 0));
    for r in p.rf.iter_mut() {
        io.io(&mut r.0, 3);
        io.io(&mut r.1, 32);
    }
    if fef {
        io.io(&mut p.fef_type, 4);
        io.io(&mut p.fef_length, 22);
        io.io(&mut p.fef_interval, 8);
    }
    p.plps.resize(p.num_plp as usize, PlpConf::default());
    for q in p.plps.iter_mut() {
        io.io(&mut q.id, 8);
        io.io(&mut q.kind, 3);
        io.io(&mut q.payload_type, 5);
        io.io(&mut q.ff, 1);
        io.io(&mut q.first_rf, 3);
        io.io(&mut q.first_frame_idx, 8);
        io.io(&mut q.group_id, 8);
        io.io(&mut q.cod, 3);
        io.io(&mut q.modulation, 3);
        io.io(&mut q.rotation, 1);
        io.io(&mut q.fec_type, 2);
        io.io(&mut q.num_blocks_max, 10);
        io.io(&mut q.frame_interval, 8);
        io.io(&mut q.time_il_length, 8);
        io.io(&mut q.time_il_type, 1);
        io.io(&mut q.in_band_a, 1);
        io.io(&mut q.in_band_b, 1);
        io.io(&mut q.reserved1, 11);
        io.io(&mut q.plp_mode, 2);
        io.io(&mut q.static_flag, 1);
        io.io(&mut q.static_pad, 1);
    }
    io.io(&mut p.fef_length_msb, 2);
    io.io(&mut p.reserved2, 30);
    p.aux_conf.resize(p.num_aux as usize, 0);
    for a in p.aux_conf.iter_mut() {
        io.io(a, 32);
    }
    io.io(&mut p.frame_idx, 8);
    io.io(&mut p.sub_slice_interval, 22);
    io.io(&mut p.type2_start, 22);
    io.io(&mut p.change_counter, 8);
    io.io(&mut p.start_rf_idx, 3);
    io.io(&mut p.dyn_reserved1, 8);
    p.dynamic.resize(p.num_plp as usize, PlpDyn::default());
    for d in p.dynamic.iter_mut() {
        io.io(&mut d.id, 8);
        io.io(&mut d.start, 22);
        io.io(&mut d.num_blocks, 10);
        io.io(&mut d.reserved2, 8);
    }
    io.io(&mut p.dyn_reserved3, 8);
    p.aux_dyn.resize(p.num_aux as usize, 0);
    for a in p.aux_dyn.iter_mut() {
        io.io64(a, 48);
    }
}

pub fn unpack_post(pre: &L1Pre, bits: &[u8], fef: bool) -> Option<L1Post> {
    let mut p = L1Post::default();
    {
        let mut pk = Reader {
            b: bits,
            pos: 0,
            fail: false,
        };
        let (mut ss, mut np, mut na, mut rfu) = (0, 0, 0, 0);
        pk.io(&mut ss, 15);
        pk.io(&mut np, 8);
        pk.io(&mut na, 4);
        pk.io(&mut rfu, 8);
        if pk.fail {
            return None;
        }
        p.num_plp = np;
        p.num_aux = na;
    }
    let mut r = Reader {
        b: bits,
        pos: 0,
        fail: false,
    };
    walk_post(&mut r, pre, fef, &mut p);
    if r.fail {
        return None;
    }
    p.ext_bits = bits.len() - r.pos;
    Some(p)
}

/// An L1 cell from its bits (MSB first).
pub fn map_cell(m: u32, b: u32) -> Complex32 {
    match m {
        0 => Complex32::new(if b & 1 != 0 { -1.0 } else { 1.0 }, 0.0),
        1 => {
            let a = std::f32::consts::FRAC_1_SQRT_2;
            Complex32::new(
                if b & 2 != 0 { -a } else { a },
                if b & 1 != 0 { -a } else { a },
            )
        }
        2 => {
            let a = 1.0 / 10f32.sqrt();
            let re = if b & 8 != 0 { -1.0 } else { 1.0 } * if b & 2 != 0 { 1.0 } else { 3.0 };
            let im = if b & 4 != 0 { -1.0 } else { 1.0 } * if b & 1 != 0 { 1.0 } else { 3.0 };
            Complex32::new(re * a, im * a)
        }
        _ => {
            let a = 1.0 / 42f32.sqrt();
            const LV: [f32; 4] = [7.0, 5.0, 1.0, 3.0];
            let re = if b & 32 != 0 { -1.0 } else { 1.0 }
                * LV[(((b >> 2) & 2) | ((b >> 1) & 1)) as usize];
            let im = if b & 16 != 0 { -1.0 } else { 1.0 } * LV[(((b >> 1) & 2) | (b & 1)) as usize];
            Complex32::new(re * a, im * a)
        }
    }
}

/// L1-pre from 1840 equalised cells (`n0` per real dimension).
pub fn decode_pre(y: &[Complex32], n0: &[f32]) -> (L1Result, Option<L1Pre>) {
    let mut r = L1Result::default();
    let Some(c) = codes() else { return (r, None) };
    if y.len() < 1840 || n0.len() < 1840 {
        return (r, None);
    }
    let punct = pre_punct();
    let mut llr = vec![0f32; FRAME];
    let mut k = 0;
    let next = |k: &mut usize| {
        let v = y[*k].re * 2.0 / n0[*k].max(1e-6);
        *k += 1;
        if v.is_finite() { v } else { 0.0 }
    };
    for l in llr.iter_mut().take(200) {
        *l = next(&mut k);
    }
    for l in llr.iter_mut().take(KBCH14).skip(200) {
        *l = BIG;
    }
    for i in 0..NPAR {
        llr[KBCH14 + i] = next(&mut k);
    }
    for i in 0..FRAME - NBCH14 {
        if !punct[i] {
            llr[NBCH14 + i] = next(&mut k);
        }
    }
    let mut hard = Vec::new();
    r.ldpc_ok = ldpc_decode(&c.pre, &llr, &mut hard);
    let mut word = hard[..NBCH14].to_vec();
    r.bch_ok = c.bch.decode(&mut word) >= 0;
    let want = word[168..200]
        .iter()
        .fold(0u32, |a, &b| (a << 1) | b as u32);
    r.crc_ok = crc32_bits(&word[..168]) == want;
    if r.crc_ok
        && let Some(p) = unpack_pre(&word[..168])
    {
        r.ok = true;
        return (r, Some(p));
    }
    (r, None)
}

pub(super) fn post_pad_map(ksig: usize, m: u32) -> Vec<bool> {
    let pp = match m {
        2 => &POST_PADDING_16,
        3 => &POST_PADDING_64,
        _ => &POST_PADDING_BQ,
    };
    let mut pad = vec![false; KBCH12];
    let (mm, last) = if ksig <= 360 {
        (19, 360 - ksig)
    } else {
        let mm = (KBCH12 - ksig) / 360;
        (mm, KBCH12 - ksig - 360 * mm)
    };
    for &g in &pp[..mm] {
        let cnt = if g == 19 { 192 } else { 360 };
        for w in 0..cnt {
            pad[g * 360 + w] = true;
        }
    }
    let idx = if pp[mm] == 19 {
        pp[mm] * 360 + 192 - last
    } else {
        pp[mm] * 360 + 360 - last
    };
    for w in 0..last {
        if let Some(v) = pad.get_mut(idx + w) {
            *v = true;
        }
    }
    pad
}

pub(super) fn encode_block(bits: &[u8], m: u32, mult: usize) -> Vec<Complex32> {
    let Some(c) = codes() else { return Vec::new() };
    let ksig = bits.len();
    let d = post_dims(ksig, mult);
    let pad = post_pad_map(ksig, m);
    let mut cw = vec![0u8; FRAME];
    let mut idx = 0;
    for n in 0..KBCH12 {
        if !pad[n] {
            cw[n] = bits[idx];
            idx += 1;
        }
    }
    c.bch.encode(&mut cw, KBCH12);
    c.post.encode(&mut cw);
    let punct = post_punct(d.npunc, m);
    let mut s = Vec::with_capacity(d.npost);
    for n in 0..KBCH12 {
        if !pad[n] {
            s.push(cw[n]);
        }
    }
    s.extend_from_slice(&cw[KBCH12..NBCH12]);
    for n in 0..FRAME - NBCH12 {
        if !punct[n] {
            s.push(cw[NBCH12 + n]);
        }
    }
    let mut t = s.clone();
    if m == 2 || m == 3 {
        let cols = if m == 2 { 8 } else { 12 };
        let rows = s.len() / cols;
        for k in 0..rows {
            for w in 0..cols {
                t[k * cols + w] = s[rows * w + k];
            }
        }
    }
    let nb = mod_bits(m);
    let mut out = Vec::new();
    match m {
        0 => out.extend(s.iter().map(|&b| map_cell(0, b as u32))),
        1 => {
            for p in s.chunks_exact(2) {
                out.push(map_cell(1, ((p[0] << 1) | p[1]) as u32));
            }
        }
        _ => {
            let mux: &[usize] = if m == 2 { &MUX16 } else { &MUX64 };
            let grp = 2 * nb;
            let mut i = 0;
            while i + grp <= s.len() {
                let mut a = 0u32;
                let mut b = 0u32;
                for e in 0..nb {
                    a = (a << 1) | t[i + mux[e]] as u32;
                }
                for e in nb..grp {
                    b = (b << 1) | t[i + mux[e]] as u32;
                }
                out.push(map_cell(m, a));
                out.push(map_cell(m, b));
                i += grp;
            }
        }
    }
    out
}

/// L1-post from its cells.
pub fn decode_post(
    y: &[Complex32],
    n0: &[f32],
    pre: &L1Pre,
    n_p2: usize,
    fef: bool,
) -> (L1Result, Option<L1Post>) {
    let mut r = L1Result::default();
    let Some(c) = codes() else { return (r, None) };
    let Some(ncell) = post_cells(pre, n_p2) else {
        return (r, None);
    };
    if y.len() < ncell || n0.len() < ncell {
        return (r, None);
    }
    let m = pre.l1_mod;
    let ksig = pre.post_info_size as usize + 32;
    let d = post_dims(ksig, post_multiple(m, n_p2));
    let nb = mod_bits(m);
    let mut lt = vec![0f32; d.npost];
    let mut tmp = [0f32; 6];
    if m <= 1 {
        for cc in 0..ncell {
            demap_cell(m, y[cc], n0[cc], &mut tmp);
            lt[cc * nb..cc * nb + nb].copy_from_slice(&tmp[..nb]);
        }
    } else {
        let mux: &[usize] = if m == 2 { &MUX16 } else { &MUX64 };
        let grp = 2 * nb;
        let mut g = 0;
        let mut cc = 0;
        while g + grp <= d.npost {
            for h in 0..2 {
                demap_cell(m, y[cc + h], n0[cc + h], &mut tmp);
                for e in 0..nb {
                    lt[g + mux[h * nb + e]] = tmp[e];
                }
            }
            g += grp;
            cc += 2;
        }
    }
    let mut ls = lt.clone();
    if m == 2 || m == 3 {
        let cols = if m == 2 { 8 } else { 12 };
        let rows = d.npost / cols;
        for k in 0..rows {
            for w in 0..cols {
                ls[rows * w + k] = lt[k * cols + w];
            }
        }
    }
    let pad = post_pad_map(ksig, m);
    let punct = post_punct(d.npunc, m);
    let mut llr = vec![0f32; FRAME];
    let mut k = 0;
    for n in 0..KBCH12 {
        if pad[n] {
            llr[n] = BIG;
        } else {
            llr[n] = ls.get(k).copied().unwrap_or(0.0);
            k += 1;
        }
    }
    for n in 0..NPAR {
        llr[KBCH12 + n] = ls.get(k).copied().unwrap_or(0.0);
        k += 1;
    }
    for n in 0..FRAME - NBCH12 {
        if !punct[n] && k < ls.len() {
            llr[NBCH12 + n] = ls[k];
            k += 1;
        }
    }
    let mut hard = Vec::new();
    r.ldpc_ok = ldpc_decode(&c.post, &llr, &mut hard);
    let mut word = hard[..NBCH12].to_vec();
    r.bch_ok = c.bch.decode(&mut word) >= 0;
    let mut bits: Vec<u8> = (0..KBCH12).filter(|&n| !pad[n]).map(|n| word[n]).collect();
    if bits.len() != ksig {
        return (r, None);
    }
    if pre.post_is_scrambled() {
        for (b, rr) in bits.iter_mut().zip(post_randomiser()) {
            *b ^= rr;
        }
    }
    let want = bits[ksig - 32..]
        .iter()
        .fold(0u32, |a, &b| (a << 1) | b as u32);
    r.crc_ok = crc32_bits(&bits[..ksig - 32]) == want;
    if r.crc_ok
        && let Some(p) = unpack_post(pre, &bits[..ksig - 32], fef)
    {
        r.ok = true;
        return (r, Some(p));
    }
    (r, None)
}
