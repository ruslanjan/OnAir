// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Packet layers of the radio-control and mesh links (no radio): Reticulum over RNode LoRa, ExpressLRS OTA frames, MAVLink v1 / v2
// inside SiK radio packets (plain and Golay coded), FrSky D8 / D16, FlySky AFHDS / AFHDS 2A and Futaba S-FHSS. Receive only.
// Port of core/src/rclink/rc_proto.cpp. Sources (formats read, re-implemented): RNS Packet.py / Identity.py, RNode_Firmware,
// ExpressLRS OTA.h / OTA.cpp, mavlink.io, SiK radio firmware, DIY-Multiprotocol-TX-Module (FrSky, FlySky, Futaba layouts).

use super::*;

// ---------------------------------------------------------------- Reticulum

#[derive(Clone, Debug, Default)]
pub struct RnodeReassembly {
    pub(super) seq: Option<u8>,
    pub(super) first: Vec<u8>,
}

/// One RNode LoRa payload: strips the header byte and joins a two-part split. None: only the first half so far.
pub fn rnode_unframe(p: &[u8], st: &mut RnodeReassembly) -> Option<Vec<u8>> {
    if p.len() < 2 {
        return None;
    }
    let seq = p[0] >> 4;
    if p[0] & 1 != 0 {
        if st.seq == Some(seq) && !st.first.is_empty() {
            let mut v = std::mem::take(&mut st.first);
            v.extend_from_slice(&p[1..]);
            st.seq = None;
            return Some(v);
        }
        st.seq = Some(seq);
        st.first = p[1..].to_vec();
        return None;
    }
    st.seq = None;
    st.first.clear();
    Some(p[1..].to_vec())
}

pub fn reticulum_parse(p: &[u8]) -> Decoded {
    let mut d = Decoded::new(RETICULUM);
    let n = p.len();
    if n < 19 {
        return d;
    }
    let (flags, hops) = (p[0], p[1]);
    let hdr = flags >> 6 & 1;
    let ctx_flag = flags >> 5 & 1;
    let transport = flags >> 4 & 1;
    let dst_type = (flags >> 2 & 3) as usize;
    let pkt_type = (flags & 3) as usize;
    if flags & 0x80 != 0 || hops >= 128 {
        return d;
    }
    let addr = if hdr != 0 { 32 } else { 16 };
    if n < 2 + addr + 2 {
        return d;
    }
    let dest = &p[2 + if hdr != 0 { 16 } else { 0 }..][..16];
    let context = p[2 + addr];
    let data = &p[2 + addr + 1..];
    let dn = data.len();
    d.ok = true;
    d.id = hex_compact(dest);
    d.kind = ["DATA", "ANNOUNCE", "LINKREQUEST", "PROOF"][pkt_type].into();
    d.detail = format!(
        "{}, {hops} hops, {dn} bytes",
        ["single", "group", "plain", "link"][dst_type]
    );
    if hdr != 0 && transport != 0 {
        d.detail += &format!(", via {}", &hex_compact(&p[2..18])[..8]);
    }
    if pkt_type == 0 && dst_type != 2 {
        d.encrypted = true;
    }
    if pkt_type == 1 {
        let ratchet = if ctx_flag != 0 { 32 } else { 0 };
        let fixed = 64 + 10 + 10 + ratchet + 64;
        if dn < fixed {
            d.ok = false;
            return d;
        }
        let publ = &data[..64];
        let name_hash = &data[64..74];
        let random = &data[74..84];
        let rat = &data[84..84 + ratchet];
        let sig = &data[84 + ratchet..fixed];
        let app = &data[fixed..];
        let mut signed = dest.to_vec();
        for s in [publ, name_hash, random, rat, app] {
            signed.extend_from_slice(s);
        }
        if !ed25519_verify(&publ[32..], &signed, sig) {
            d.ok = false;
            return d;
        }
        let identity = sha256(publ);
        let mut material = name_hash.to_vec();
        material.extend_from_slice(&identity[..16]);
        if sha256(&material)[..16] != *dest {
            d.ok = false;
            return d;
        }
        d.detail = format!(
            "identity {}, {hops} hops, signature good",
            hex_compact(&identity[..8])
        );
        let text: String = app
            .iter()
            .take(40)
            .filter(|&&c| (32..127).contains(&c))
            .map(|&c| c as char)
            .collect();
        if text.len() >= 3 {
            d.detail += &format!(", \"{text}\"");
        }
    } else if context != 0 {
        d.detail += &format!(", context 0x{context:02X}");
    }
    d
}

/// An announce packet (tests and the test signal).
pub fn reticulum_announce(
    seed: &[u8; 32],
    x25519: &[u8; 32],
    full_name: &str,
    random: &[u8; 10],
    app: &[u8],
    hops: u8,
) -> Vec<u8> {
    let ed = ed25519_public(seed);
    let mut publ = x25519.to_vec();
    publ.extend_from_slice(&ed);
    let identity = sha256(&publ);
    let name_hash = sha256(full_name.as_bytes());
    let mut material = name_hash[..10].to_vec();
    material.extend_from_slice(&identity[..16]);
    let dest = sha256(&material);
    let mut sd = dest[..16].to_vec();
    sd.extend_from_slice(&publ);
    sd.extend_from_slice(&name_hash[..10]);
    sd.extend_from_slice(random);
    sd.extend_from_slice(app);
    let sig = ed25519_sign(seed, &sd);
    let mut out = vec![0x01, hops];
    out.extend_from_slice(&dest[..16]);
    out.push(0);
    out.extend_from_slice(&publ);
    out.extend_from_slice(&name_hash[..10]);
    out.extend_from_slice(random);
    out.extend_from_slice(&sig);
    out.extend_from_slice(app);
    out
}
