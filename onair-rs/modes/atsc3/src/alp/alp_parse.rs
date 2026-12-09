// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Parses one complete ALP packet.
pub fn alp_parse(a: &[u8]) -> Option<Parsed> {
    let n = a.len();
    let b = a;
    if n < 1 {
        return None;
    }
    let ty = b[0] >> 5;
    if ty == 7 {
        let mut numts = ((b[0] >> 1) & 15) as usize;
        if numts == 0 {
            numts = 16;
        }
        let ahf = b[0] & 1 != 0;
        let hdm = ahf && b.get(1).is_some_and(|v| v & 0x80 != 0);
        let mut t = if ahf { 2 } else { 1 };
        let need = t + if hdm {
            187 + (numts - 1) * 184
        } else {
            numts * 187
        };
        if n < need {
            return None;
        }
        let mut p = AlpPacket {
            ptype: ALP_TS,
            ..Default::default()
        };
        let (h1, h2, h3) = (b[t], b[t + 1], b[t + 2]);
        for i in 0..numts {
            p.data.push(0x47);
            if !hdm || i == 0 {
                p.data.extend_from_slice(&b[t..t + 187]);
                t += 187;
            } else {
                p.data.extend_from_slice(&[
                    h1,
                    h2,
                    (h3 & 0xF0) | (h3.wrapping_add(i as u8) & 0x0F),
                ]);
                p.data.extend_from_slice(&b[t..t + 184]);
                t += 184;
            }
        }
        return Some(Parsed {
            packets: vec![p],
            segment: None,
        });
    }
    if n < 3 {
        return None;
    }
    let pc = (b[0] >> 4) & 1;
    let hm = (b[0] >> 3) & 1;
    let (mut sif, mut hef, mut first) = (false, false, true);
    let (mut sn, mut lsi) = (0u8, false);
    let mut pos = 2;
    let mut count = 0usize;
    if pc == 0 && hm == 1 {
        sif = (b[2] >> 1) & 1 != 0;
        hef = b[2] & 1 != 0;
        pos = 3;
    } else if pc == 1 && hm == 0 {
        sif = (b[2] >> 1) & 1 != 0;
        hef = b[2] & 1 != 0;
        sn = b[2] >> 3;
        lsi = (b[2] >> 2) & 1 != 0;
        first = sn == 0;
        pos = 3;
    } else if pc == 1 {
        sif = b[2] & 1 != 0;
        count = ((b[2] >> 1) & 7) as usize;
        pos = 3 + ((count + 1) * 12).div_ceil(8);
        if pos > n {
            return None;
        }
    }
    let mut p = AlpPacket {
        ptype: ty,
        ..Default::default()
    };
    if ty == ALP_SIGNALING && first {
        let h = b.get(pos..pos + 5)?;
        p.signaling_type = h[0];
        p.signaling_ext = ((h[1] as u16) << 8) | h[2] as u16;
        p.signaling_version = h[3];
        p.signaling_format = h[4] >> 6;
        p.signaling_encoding = (h[4] >> 4) & 3;
        pos += 5;
    }
    if ty == ALP_TYPE_EXT && first {
        let h = b.get(pos..pos + 2)?;
        p.extended_type = ((h[0] as u16) << 8) | h[1] as u16;
        pos += 2;
    }
    if sif {
        p.sid = Some(*b.get(pos)?);
        pos += 1;
    }
    if hef {
        let l = *b.get(pos + 1)? as usize;
        pos += 2 + l + 1;
    }
    if pos > n {
        return None;
    }
    let payload = &b[pos..];
    if pc == 1 && hm == 0 {
        p.data = payload.to_vec();
        return Some(Parsed {
            packets: vec![p],
            segment: Some((sn, lsi)),
        });
    }
    if pc == 1 && hm == 1 {
        let mut comp = Vec::new();
        let mut bit = 24usize;
        for _ in 0..=count {
            let by = bit >> 3;
            let v = if bit & 7 == 0 {
                ((b[by] as usize) << 4) | (b[by + 1] as usize >> 4)
            } else {
                (((b[by] & 0xF) as usize) << 8) | b[by + 1] as usize
            };
            comp.push(v);
            bit += 12;
        }
        let mut out = Vec::new();
        let mut at = 0usize;
        for i in 0..=comp.len() {
            let l = if i < comp.len() {
                comp[i]
            } else {
                payload.len().checked_sub(at)?
            };
            if l == 0 || at + l > payload.len() {
                return None;
            }
            let mut q = p.clone();
            q.data = payload[at..at + l].to_vec();
            out.push(q);
            at += l;
        }
        return Some(Parsed {
            packets: out,
            segment: None,
        });
    }
    p.data = payload.to_vec();
    Some(Parsed {
        packets: vec![p],
        segment: None,
    })
}
