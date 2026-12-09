// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The fields only (no padding, no CRC).
pub fn pack_l1(l1: &L1Part2) -> Vec<u8> {
    let mut bits = Vec::new();
    let mut w = W(&mut bits);
    let gi = l1.guard_interval & 3;
    let (pb, ob) = pos_bits(gi);
    w.io(l1.network_id as i64, 16);
    w.io(l1.system_id as i64, 16);
    w.io(l1.start_frequency, 24);
    w.io(l1.bandwidth, 16);
    w.io(gi as i64, 2);
    w.io(l1.frame_length as i64, 10);
    w.io(l1.change_counter as i64, 8);
    w.io(l1.slices.len() as i64, 8);
    w.io(l1.notches.len() as i64, 4);
    for s in &l1.slices {
        w.io(s.id as i64, 8);
        w.io(s.tune_pos, pb);
        w.io(s.offset_left, ob);
        w.io(s.offset_right, ob);
        w.io(s.ti_depth as i64, 2);
        w.io(s.slice_type as i64, 1);
        if s.slice_type == 1 {
            w.io(s.fec_header_type as i64, 1);
        }
        w.io(s.const_conf as i64, 1);
        w.io(s.left_notch as i64, 1);
        w.io(s.plps.len() as i64, 8);
        for p in &s.plps {
            w.io(p.id as i64, 8);
            w.io(p.bundled as i64, 1);
            w.io(p.plp_type as i64, 2);
            w.io(p.payload_type as i64, 5);
            if p.plp_type == 0 || p.plp_type == 1 {
                w.io(p.group_id as i64, 8);
            }
            if s.slice_type == 0 {
                w.io(p.start as i64, 14);
                w.io(p.fec_type as i64, 1);
                w.io(p.modulation as i64, 3);
                w.io(p.cod as i64, 3);
            }
            w.io(p.psi_si_reprocessing as i64, 1);
            if p.psi_si_reprocessing == 0 {
                w.io(p.ts_id as i64, 16);
                w.io(p.on_id as i64, 16);
            }
            w.io(p.reserved1 as i64, 8);
        }
        w.io(s.reserved2 as i64, 8);
    }
    for n in &l1.notches {
        w.io(n.start, pb);
        w.io(n.width, ob);
        w.io(n.reserved3 as i64, 8);
    }
    w.io(l1.reserved_tone as i64, 1);
    w.io(l1.ews as i64, 1);
    w.io(l1.version as i64, 4);
    w.io(l1.reserved4 as i64, 11);
    bits
}

/// The fields (the caller has checked the CRC).
pub fn unpack_l1(bits: &[u8]) -> Option<L1Part2> {
    let mut r = R {
        b: bits,
        pos: 0,
        fail: false,
    };
    let mut l1 = L1Part2 {
        network_id: r.get(16) as u16,
        system_id: r.get(16) as u16,
        start_frequency: r.get(24),
        bandwidth: r.get(16),
        guard_interval: r.get(2) as u8,
        frame_length: r.get(10) as u16,
        change_counter: r.get(8) as u8,
        ..Default::default()
    };
    let n_slices = r.get(8);
    let n_notch = r.get(4);
    let (pb, ob) = pos_bits(l1.guard_interval);
    for _ in 0..n_slices {
        if r.fail {
            break;
        }
        let mut s = L1DataSlice {
            id: r.get(8) as u8,
            tune_pos: r.get(pb),
            offset_left: r.gets(ob),
            offset_right: r.gets(ob),
            ti_depth: r.get(2) as u8,
            slice_type: r.get(1) as u8,
            ..Default::default()
        };
        if s.slice_type == 1 {
            s.fec_header_type = r.get(1) as u8;
        }
        s.const_conf = r.get(1) as u8;
        s.left_notch = r.get(1) as u8;
        let n_plp = r.get(8);
        for _ in 0..n_plp {
            if r.fail {
                break;
            }
            let mut p = L1Plp {
                id: r.get(8) as u8,
                bundled: r.get(1) as u8,
                plp_type: r.get(2) as u8,
                payload_type: r.get(5) as u8,
                ..Default::default()
            };
            if p.plp_type == 0 || p.plp_type == 1 {
                p.group_id = r.get(8) as u8;
            }
            if s.slice_type == 0 {
                p.start = r.get(14) as u32;
                p.fec_type = r.get(1) as u8;
                p.modulation = r.get(3) as u8;
                p.cod = r.get(3) as u8;
            }
            p.psi_si_reprocessing = r.get(1) as u8;
            if p.psi_si_reprocessing == 0 {
                p.ts_id = r.get(16) as u16;
                p.on_id = r.get(16) as u16;
            }
            p.reserved1 = r.get(8) as u8;
            s.plps.push(p);
        }
        s.reserved2 = r.get(8) as u8;
        l1.slices.push(s);
    }
    for _ in 0..n_notch {
        if r.fail {
            break;
        }
        l1.notches.push(L1Notch {
            start: r.get(pb),
            width: r.get(ob),
            reserved3: r.get(8) as u8,
        });
    }
    l1.reserved_tone = r.get(1) as u8;
    l1.ews = r.get(1) as u8;
    l1.version = r.get(4) as u8;
    l1.reserved4 = r.get(11) as u16;
    (!r.fail && l1.guard_interval <= 1 && n_slices >= 1).then_some(l1)
}

/// Decodes one block; the ksig bits when the BCH check passes.
pub(super) fn decode_block(
    y: &[Complex32],
    n0: &[f32],
    ksig: usize,
    multiple: usize,
) -> Option<Vec<u8>> {
    let c = codes()?;
    block_bits(ksig, multiple)?;
    let d = post_dims(ksig, multiple);
    let ncell = d.npost / ETA;
    if y.len() < ncell || n0.len() < ncell {
        return None;
    }
    let mut lt = vec![0f32; d.npost];
    let mut tmp = [0f32; 4];
    let mut g = 0;
    let mut cc = 0;
    while g + 8 <= d.npost {
        for h in 0..2 {
            demap(1, &y[cc + h..cc + h + 1], &n0[cc + h..cc + h + 1], &mut tmp);
            for e in 0..4 {
                lt[g + MUX16[h * 4 + e]] = tmp[e];
            }
        }
        g += 8;
        cc += 2;
    }
    let cols = 8;
    let rows = d.npost / cols;
    let mut ls = lt.clone();
    for k in 0..rows {
        for w in 0..cols {
            ls[rows * w + k] = lt[k * cols + w];
        }
    }
    let pad = pad_map(ksig);
    let punct = punct_map(d.npunc);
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
    let mut w = LdpcWork::default();
    for alpha in [0.8, 0.66, 0.9] {
        if c.ldpc.decode(&llr, 100, alpha, &mut hard, &mut w).is_some() {
            break;
        }
    }
    if hard.len() < NBCH12 {
        return None;
    }
    let mut word = hard[..NBCH12].to_vec();
    if c.bch.decode(&mut word) < 0 {
        return None;
    }
    let bits: Vec<u8> = (0..KBCH12).filter(|&n| !pad[n]).map(|n| word[n]).collect();
    (bits.len() == ksig).then_some(bits)
}
