// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Port of `core/src/cubesat/cubesat_proto.cpp` and `cubesat_more.cpp`, re-implemented there after gr-satellites (Daniel Estevez EA4GPZ
// and contributors, GPL-3.0-or-later: u482c_decode, ccsds_concatenated_deframer, usp_deframer, ngham_deframer, mobitex_deframer,
// tubix20_reframer) and ngham.c of the NGHam reference code (Jon Petter Skagmo LA3JPA, LGPL-3.0).

use super::*;

pub(super) fn usp_code(soft: &[f32]) -> usize {
    let mut corr = [0f32; 2];
    for (c, v) in corr.iter_mut().enumerate() {
        for (k, &s) in soft.iter().take(64).enumerate() {
            let s = if s.is_finite() { s } else { 0.0 };
            *v += if (USP_PLS[c] >> (63 - k)) & 1 != 0 {
                s
            } else {
                -s
            };
        }
    }
    usize::from(corr[1] > corr[0])
}

/// The soft symbols that follow the sync word of a frame whose PLS is `soft[..64]`.
pub fn usp_frame_symbols(pls: &[f32]) -> usize {
    let dl = if usp_code(pls) == 1 { 223 } else { 48 };
    USP_PLS_BITS + (dl + 32) * 16
}

/// soft: the PLS and the coded block (> 0 is a 1). The AX.25 frame, the byte errors and the data block length.
pub fn usp_decode(soft: &[f32]) -> Option<(Vec<u8>, usize, usize)> {
    if soft.len() < USP_PLS_BITS + 2 * 8 * 80 {
        return None;
    }
    let data_len = if usp_code(soft) == 1 { 223 } else { 48 };
    let nsym = (data_len + 32) * 16;
    if soft.len() < 64 + nsym {
        return None;
    }
    let bits = conv_viterbi(&soft[64..64 + nsym], ConvKind::Ccsds, false)?;
    let mut d = pack_bits(&bits, (data_len + 32) * 8);
    ccsds_randomize(&mut d);
    let e = rs_decode_dual(&mut d)?;
    let len = d[2] as usize | ((d[3] as usize) << 8);
    if len == 0 || len + 4 > data_len {
        return None;
    }
    Some((d[4..4 + len].to_vec(), e, data_len))
}

/// The size index nearest the tag (at most 6 bit errors).
pub fn ngham_size(tag: u32) -> Option<usize> {
    let (best, d) = (0..7)
        .map(|i| (i, (tag ^ NGH_TAG[i]).count_ones()))
        .min_by_key(|&(_, d)| d)?;
    (d <= 6).then_some(best)
}

/// Sync word, size tag and scrambled code word. `rs`: false sends no parity (zeros).
pub fn ngham_encode(payload: &[u8], flags: u8, rs: bool) -> Vec<u8> {
    let len = payload.len().min(220);
    let sz = NGH_PL.iter().position(|&p| len <= p).unwrap_or(6);
    let mut v = Vec::new();
    put_u32(&mut v, SYNC_NGHAM);
    let t = NGH_TAG[sz];
    v.extend_from_slice(&[(t >> 16) as u8, (t >> 8) as u8, t as u8]);
    let mut cw = vec![((NGH_PL[sz] - len) as u8 & 0x1F) | ((flags << 5) & 0xE0)];
    cw.extend_from_slice(&payload[..len]);
    let crc = crc16_x25(&cw);
    cw.extend_from_slice(&crc.to_be_bytes());
    cw.resize(NGH_FULL[sz], 0);
    let nr = NGH_CW[sz] - NGH_FULL[sz];
    let par = if rs {
        rs_parity_n(&cw, nr)
    } else {
        vec![0u8; nr]
    };
    cw.extend(par);
    ccsds_randomize(&mut cw);
    v.extend(cw);
    v
}

/// After the sync word: the payload, the RS byte errors (0 when the CRC passed at once) and the flags.
pub fn ngham_decode(a: &[u8]) -> Option<(Vec<u8>, usize, u8)> {
    if a.len() < 3 + 47 {
        return None;
    }
    let best = ngham_size(((a[0] as u32) << 16) | ((a[1] as u32) << 8) | a[2] as u32)?;
    let cw_len = NGH_CW[best];
    if a.len() < 3 + cw_len {
        return None;
    }
    let mut cw = a[3..3 + cw_len].to_vec();
    ccsds_randomize(&mut cw);
    let check = |c: &[u8]| -> Option<(Vec<u8>, u8)> {
        let pad = (c[0] & 0x1F) as usize;
        let len = NGH_PL[best].checked_sub(pad)?;
        let crc = crc16_x25(&c[..len + 1]);
        if crc != u16::from_be_bytes([c[len + 1], c[len + 2]]) {
            return None;
        }
        Some((c[1..1 + len].to_vec(), c[0] >> 5))
    };
    if let Some((p, f)) = check(&cw) {
        return Some((p, 0, f));
    }
    let e = rs_decode_n(&mut cw, cw_len - NGH_FULL[best])?;
    let (p, f) = check(&cw)?;
    Some((p, e, f))
}

pub fn mob_header(v: MobitexVariant) -> usize {
    if v == MobitexVariant::Beesat1 { 3 } else { 11 }
}

pub fn mobitex_max_bytes(v: MobitexVariant) -> usize {
    mob_header(v) + 32 * MOB_BLOCK
}

impl MobLfsr {
    pub(super) fn next(&mut self) -> u8 {
        let out = (self.0 & 1) as u8;
        let nb = (self.0 & 0x22).count_ones() & 1;
        self.0 = (self.0 >> 1) | (nb << 9);
        out
    }
}

/// Sync word, header, blocks. control[0] low 5 bits are set to the block count - 1.
pub fn mobitex_encode(f: &MobitexFrame, nx: bool, variant: MobitexVariant) -> Vec<u8> {
    let nb = f.blocks.len().clamp(1, 32);
    let mut v = Vec::new();
    v.extend_from_slice(&(if nx { SYNC_MOBITEX_NX } else { SYNC_MOBITEX }).to_be_bytes());
    let c0 = (f.control[0] & 0xE0) | ((nb - 1) as u8 & 0x1F);
    let c1 = f.control[1];
    v.push(c0);
    v.push(c1);
    v.push((((hamming12_encode(c0) & 0xF) << 4) | (hamming12_encode(c1) & 0xF)) as u8);
    if variant != MobitexVariant::Beesat1 {
        let mut cs: Vec<u8> = f.callsign.bytes().take(6).collect();
        cs.resize(6, b' ');
        let crc = crc16_xmodem(&cs);
        v.extend(cs);
        v.extend_from_slice(&crc.to_be_bytes());
    }
    let mut lf = MobLfsr(0x1FF);
    for b in 0..nb {
        let mut d = f.blocks.get(b).cloned().unwrap_or_default();
        d.resize(18, 0);
        let crc = crc16_x25(&d);
        d.extend_from_slice(&crc.to_be_bytes());
        let mut coded = Vec::with_capacity(30);
        for i in (0..20).step_by(2) {
            let w0 = hamming12_encode(d[i]);
            let w1 = hamming12_encode(d[i + 1]);
            coded.push((w0 >> 4) as u8);
            coded.push((((w0 & 0xF) << 4) | (w1 >> 8)) as u8);
            coded.push(w1 as u8);
        }
        let y = bits_of(&coded);
        let mut x = vec![0u8; 240];
        for (i, &bit) in y.iter().enumerate() {
            x[interleave_index(i)] = bit;
        }
        for bit in x.iter_mut() {
            *bit ^= lf.next();
        }
        v.extend(pack_bits(&x, 240));
    }
    v
}

pub(super) fn callsign_ok(t: &[u8]) -> bool {
    crc16_xmodem(&t[..6]) == u16::from_be_bytes([t[6], t[7]])
}

/// The callsign field (8 bytes) with up to `max_flips` bit errors put right: the corrected bytes and the flips.
pub(super) fn fix_callsign(cs: &[u8], max_flips: usize) -> Option<([u8; 8], usize)> {
    let mut t = [0u8; 8];
    t.copy_from_slice(&cs[..8]);
    if callsign_ok(&t) {
        return Some((t, 0));
    }
    if max_flips == 0 {
        return None;
    }
    for i in 0..64 {
        t[i >> 3] ^= 1 << (i & 7);
        if callsign_ok(&t) {
            return Some((t, 1));
        }
        if max_flips >= 2 {
            for j in i + 1..64 {
                t[j >> 3] ^= 1 << (j & 7);
                if callsign_ok(&t) {
                    return Some((t, 2));
                }
                t[j >> 3] ^= 1 << (j & 7);
            }
        }
        t[i >> 3] ^= 1 << (i & 7);
    }
    None
}

pub(super) fn control_bytes(a: &[u8]) -> Option<(u8, u8, usize)> {
    let (c0, s0) = hamming12_decode(((a[0] as u16) << 4) | (a[2] >> 4) as u16);
    let (c1, s1) = hamming12_decode(((a[1] as u16) << 4) | (a[2] & 0xF) as u16);
    if s0 == 2 || s1 == 2 {
        return None;
    }
    Some((c0, c1, usize::from(s0 == 1) + usize::from(s1 == 1)))
}

/// The frame's length in bits after the sync word, from its header (the early check of the stream hunter); None: not a frame.
pub fn mobitex_early(a: &[u8], variant: MobitexVariant, check_call: bool) -> Option<usize> {
    if a.len() < 11 {
        return None;
    }
    let (c0, _, _) = control_bytes(a)?;
    if check_call {
        fix_callsign(&a[3..11], 2)?;
    }
    let nb = if variant == MobitexVariant::Beesat9 {
        32
    } else {
        (c0 & 0x1F) as usize + 1
    };
    let hv = if variant == MobitexVariant::Beesat1 {
        MobitexVariant::Beesat1
    } else {
        MobitexVariant::Default
    };
    Some((mob_header(hv) + nb * MOB_BLOCK) * 8)
}

/// After the sync word: header and blocks. None when the control FEC, the callsign CRC (up to 2 bits flipped) or every block CRC fails.
pub fn mobitex_decode(a: &[u8], variant: MobitexVariant) -> Option<MobitexFrame> {
    let hl = mob_header(variant);
    if a.len() < hl + MOB_BLOCK {
        return None;
    }
    let mut f = MobitexFrame::default();
    let (c0, c1, e) = control_bytes(a)?;
    f.bit_errors = e;
    f.control = [c0, c1];
    let nb = if variant == MobitexVariant::Beesat9 {
        32
    } else {
        (c0 & 0x1F) as usize + 1
    };
    let mut cs_bytes = [0u8; 8];
    if variant != MobitexVariant::Beesat1 {
        let (t, flips) = fix_callsign(&a[3..11], 2)?;
        if t[..6].iter().any(|&c| !(0x20..=0x7E).contains(&c)) {
            return None;
        }
        cs_bytes = t;
        f.bit_errors += flips;
        f.callsign = String::from_utf8_lossy(&t[..6]).trim_end().to_string();
    }
    if (a.len() - hl) / MOB_BLOCK < nb {
        return None;
    }
    let mut lf = MobLfsr(0x1FF);
    let mut ok_blocks = 0;
    let mut err_map = 0u32;
    for b in 0..nb {
        let start = hl + b * MOB_BLOCK;
        let mut x = bits_of(&a[start..start + MOB_BLOCK]);
        for bit in x.iter_mut() {
            *bit ^= lf.next();
        }
        let y: Vec<u8> = (0..240).map(|i| x[interleave_index(i)]).collect();
        let by = pack_bits(&y, 240);
        let mut d = Vec::with_capacity(20);
        for i in (0..MOB_BLOCK).step_by(3) {
            let w0 = ((by[i] as u16) << 4) | (by[i + 1] >> 4) as u16;
            let w1 = (((by[i + 1] & 0xF) as u16) << 8) | by[i + 2] as u16;
            let (m0, e0) = hamming12_decode(w0);
            let (m1, e1) = hamming12_decode(w1);
            f.bit_errors += usize::from(e0 == 1) + usize::from(e1 == 1);
            d.push(m0);
            d.push(m1);
        }
        let ok = crc16_x25(&d[..18]) == u16::from_be_bytes([d[18], d[19]]);
        if ok {
            ok_blocks += 1;
        } else {
            err_map |= 1 << b;
        }
        d.truncate(18);
        f.blocks.push(d);
        f.block_ok.push(ok);
    }
    if ok_blocks == 0 {
        return None;
    }
    let r = &mut f.reframed;
    r.push(c0);
    r.push(c1);
    if variant != MobitexVariant::Beesat1 {
        r.extend_from_slice(&cs_bytes);
    }
    for d in &f.blocks {
        r.extend_from_slice(d);
    }
    r.push(0xAA);
    r.extend_from_slice(&err_map.to_le_bytes());
    r.push(0xBB);
    Some(f)
}
