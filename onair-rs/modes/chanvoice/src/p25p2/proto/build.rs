// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The MAC PDU coding (RS(63,35), CRC-12) is read from OP25's p25p2_tdma.cc behaviour (GPL-3), credited in THIRD_PARTY.md.

//! MAC PDU and message builders, AMBE+2 frame order.

use super::*;

pub fn mac_ptt(
    n: usize,
    src: u32,
    group: u32,
    alg: i32,
    key: u32,
    mi: Option<&[u8; 9]>,
) -> Vec<u8> {
    let mut v = vec![0u8; PTT_LEN];
    v[0] = header_byte(MAC_PTT, 0);
    v[PTT_ALG_OFF] = alg as u8;
    put16(&mut v[PTT_KEY_OFF..], key);
    if let Some(mi) = mi {
        v[PTT_MI_OFF..PTT_MI_OFF + 9].copy_from_slice(mi);
    }
    put24(&mut v[PTT_SRC_OFF..], src);
    put16(&mut v[PTT_GRP_OFF..], group);
    pad(v, n)
}
pub fn mac_end_ptt(n: usize, src: u32, group: u32, cc: u32) -> Vec<u8> {
    let mut v = vec![0u8; PTT_LEN];
    v[0] = header_byte(MAC_END_PTT, 0);
    put16(&mut v[END_COLOR_OFF..], cc & 0xFFF);
    put24(&mut v[PTT_SRC_OFF..], src);
    put16(&mut v[PTT_GRP_OFF..], group);
    pad(v, n)
}
pub fn mac_active(n: usize, svc: u8, group: u32, src: u32) -> Vec<u8> {
    let mut v = vec![
        header_byte(MAC_ACTIVE, 0),
        MSG_GRP_V_USER,
        svc,
        0,
        0,
        0,
        0,
        0,
    ];
    put16(&mut v[3..], group);
    put24(&mut v[5..], src);
    pad(v, n)
}
pub fn mac_active_uu(n: usize, svc: u8, target: u32, src: u32) -> Vec<u8> {
    let mut v = vec![
        header_byte(MAC_ACTIVE, 0),
        MSG_UU_V_USER,
        svc,
        0,
        0,
        0,
        0,
        0,
        0,
    ];
    put24(&mut v[3..], target);
    put24(&mut v[6..], src);
    pad(v, n)
}
pub fn mac_signal(n: usize, msgs: &[Vec<u8>]) -> Vec<u8> {
    let mut v = vec![header_byte(MAC_SIGNAL, 0)];
    for m in msgs {
        v.extend_from_slice(m);
    }
    pad(v, n)
}
pub fn mac_idle(n: usize) -> Vec<u8> {
    pad(vec![header_byte(MAC_IDLE, 0)], n)
}
pub fn msg_grp_v_grant(svc: u64, ch: u64, group: u64, src: u64) -> Vec<u8> {
    arg_msg(
        MSG_GRP_V_GRANT,
        ((svc & 0xFF) << 56) | ((ch & 0xFFFF) << 40) | ((group & 0xFFFF) << 24) | (src & 0xFFFFFF),
    )
}
pub fn msg_uu_v_grant(ch: u64, target: u64, src: u64) -> Vec<u8> {
    arg_msg(
        MSG_UU_V_GRANT,
        ((ch & 0xFFFF) << 48) | ((target & 0xFFFFFF) << 24) | (src & 0xFFFFFF),
    )
}
pub fn msg_rfss_sts(lra: u64, sys: u64, rfss: u64, site: u64, ch: u64, ssc: u64) -> Vec<u8> {
    arg_msg(
        MSG_RFSS_STS,
        ((lra & 0xFF) << 56)
            | ((sys & 0xFFF) << 40)
            | ((rfss & 0xFF) << 32)
            | ((site & 0xFF) << 24)
            | ((ch & 0xFFFF) << 8)
            | (ssc & 0xFF),
    )
}
pub fn msg_net_sts(lra: u64, wacn: u64, sys: u64, ch: u64, ssc: u64) -> Vec<u8> {
    arg_msg(
        MSG_NET_STS,
        ((lra & 0xFF) << 56)
            | ((wacn & 0xFFFFF) << 36)
            | ((sys & 0xFFF) << 24)
            | ((ch & 0xFFFF) << 8)
            | (ssc & 0xFF),
    )
}
pub fn msg_adj_sts(lra: u64, sys: u64, rfss: u64, site: u64, ch: u64, ssc: u64) -> Vec<u8> {
    let mut m = msg_rfss_sts(lra, sys, rfss, site, ch, ssc);
    m[0] = MSG_ADJ_STS;
    m
}
pub fn msg_iden_up(id: u64, bw125: u64, tx_off: u64, spacing125: u64, base5: u64) -> Vec<u8> {
    arg_msg(
        MSG_IDEN_UP,
        ((id & 15) << 60)
            | ((bw125 & 0x1FF) << 51)
            | ((tx_off & 0x1FF) << 42)
            | ((spacing125 & 0x3FF) << 32)
            | (base5 & 0xFFFF_FFFF),
    )
}

/// mbelib's AMBE+2 code words (`fr[4][24]`, row major) of the 72 voice bits of a frame as sent: each bit's row and
/// column (TIA-102.BAAC, as `ambePos` / `ambeGet` in the C++ p25p2_proto.cpp, DSD-FME and XMC_SDR).
pub fn ambe_frame(v: &[u8; 72]) -> [u8; 96] {
    const C0: [u8; 24] = [
        23, 5, 22, 4, 21, 3, 20, 2, 19, 1, 18, 0, 17, 16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6,
    ];
    const C1: [u8; 23] = [
        10, 9, 8, 7, 6, 5, 22, 4, 21, 3, 20, 2, 19, 1, 18, 0, 17, 16, 15, 14, 13, 12, 11,
    ];
    const C2: [u8; 11] = [3, 2, 1, 0, 10, 9, 8, 7, 6, 5, 4];
    const C3: [u8; 14] = [13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0];
    const ROW: [u8; 72] = [
        0, 0, 1, 2, 0, 0, 1, 2, 0, 0, 1, 2, 0, 0, 1, 2, 0, 0, 1, 3, 0, 0, 1, 3, 0, 1, 1, 3, 0, 1,
        1, 3, 0, 1, 1, 3, 0, 1, 1, 3, 0, 1, 1, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3,
        0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3,
    ];
    let cols: [&[u8]; 4] = [&C0, &C1, &C2, &C3];
    let mut q = [0usize; 4];
    let mut fr = [0u8; 96];
    for (x, &b) in v.iter().enumerate() {
        let r = ROW[x] as usize;
        let c = cols[r][q[r]] as usize;
        q[r] += 1;
        fr[r * 24 + c] = b & 1;
    }
    fr
}
