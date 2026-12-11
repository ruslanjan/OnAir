// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A burst is 24 sync bits (15 bit-sync ones, 9 frame-sync bits) and a 112 bit (short) or 144 bit (long) message. Bits are numbered
// from 1 as in the specification; the arrays hold bit n at index n-1. Bits 25-85 are protected by the 21 bit BCH(82,61) check in
// 86-106; a long message has a second field of bits 107-132 with the 12 bit BCH(38,26) check in 133-144.

use super::*;

/// ELT(DT) location protocol, C/S T.001 Issue 4 Rev. 7 A3.3.8.
pub(super) fn decode_elt_dt(bits: &[u8], o: &mut Beacon) {
    let id_type = get(bits, 41, 42);
    let idv = get(bits, 43, 66) as u32;
    let cancel = get(bits, 67, 75) == 0x1FA
        && get(bits, 76, 85) == 0x3FA
        && (!o.long_msg || (get(bits, 107, 114) == 0x3C && get(bits, 115, 132) == 0x1E0F0));
    o.id_text = if idv == 0 || idv == 0xFF_FFFF {
        format!(
            "ELT(DT) location test (bits 43-66 all {})",
            if idv != 0 { 1 } else { 0 }
        )
    } else {
        match id_type {
            0 => format!("aircraft address {idv:06X}"),
            1 => format!(
                "aircraft operator {}, serial {} (bits 43-66 {idv:06X})",
                baudot5_unpack((idv >> 9) as u64, 3),
                idv & 0x1FF
            ),
            2 => format!(
                "certificate {}, serial {} (bits 43-66 {idv:06X})",
                idv >> 14,
                idv & 0x3FFF
            ),
            _ => format!("identity type 11 (reserved), bits 43-66 {idv:06X}"),
        }
    };
    if idv == 0 || idv == 0xFF_FFFF {
        o.beacon_type = "Test".into();
    }
    if cancel {
        o.id_text
            .push_str(", cancellation message (alert cancelled)");
        return;
    }
    let lat_u = get(bits, 68, 75);
    let lon_u = get(bits, 77, 85);
    let have_pos = lat_u <= 180 && lon_u <= 360;
    if have_pos {
        o.has_pos = true;
        o.lat = if bits[66] != 0 { -1.0 } else { 1.0 } * lat_u as f64 * 0.5;
        o.lon = if bits[75] != 0 { -1.0 } else { 1.0 } * lon_u as f64 * 0.5;
        o.pos_precision_deg = 0.25;
    }
    if o.long_msg && o.bch2_ok {
        const ACT: [&str; 4] = [
            "manual activation",
            "automatic activation by the beacon",
            "automatic activation by external means",
            "activation code 11 (spare)",
        ];
        const ALT: [&str; 16] = [
            "<=400 m",
            ">400 m",
            ">800 m",
            ">1200 m",
            ">1600 m",
            ">2200 m",
            ">2800 m",
            ">3400 m",
            ">4000 m",
            ">4800 m",
            ">5600 m",
            ">6600 m",
            ">7600 m",
            ">8800 m",
            ">10000 m",
            "not available",
        ];
        const FRESH: [&str; 4] = [
            "",
            "location more than 60 s old or default",
            "location 2-60 s old",
            "location current (<=2 s)",
        ];
        let fr = get(bits, 113, 114) as usize;
        let mut extra = format!(
            ", {}, altitude {}",
            ACT[get(bits, 107, 108) as usize & 3],
            ALT[get(bits, 109, 112) as usize & 15]
        );
        if fr == 0 {
            if get(bits, 115, 117) == 0 {
                extra += &format!(
                    ", aircraft operator {}",
                    baudot5_unpack(get(bits, 118, 132), 3)
                );
            } else {
                extra += &format!(", rotating field type {}", get(bits, 115, 117));
            }
        } else {
            extra += &format!(", {}", FRESH[fr & 3]);
            let (lm, ls) = (get(bits, 116, 119), get(bits, 120, 123));
            let (om, os) = (get(bits, 125, 128), get(bits, 129, 132));
            if have_pos && ls <= 14 && os <= 14 {
                let dl = lm as f64 / 60.0 + ls as f64 * 4.0 / 3600.0;
                let dn = om as f64 / 60.0 + os as f64 * 4.0 / 3600.0;
                o.lat += if bits[114] != 0 { dl } else { -dl };
                o.lon += if bits[123] != 0 { dn } else { -dn };
                o.fine = true;
                o.pos_precision_deg = 2.0 / 3600.0;
            }
        }
        o.id_text += &extra;
    }
}

impl Default for Spec {
    fn default() -> Self {
        Spec {
            long_msg: true,
            self_test: false,
            user_proto: false,
            mid: 245,
            proto_code: 2,
            ident: 0,
            user_bits: 0,
            has_pos: true,
            lat: 0.0,
            lon: 0.0,
            fine: true,
            homing: false,
        }
    }
}

/// The whole burst message: sync bits, data, both BCH checks.
pub fn encode(s: &Spec) -> Vec<u8> {
    let mut b = vec![0u8; if s.long_msg { LONG_BITS } else { SHORT_BITS }];
    b[..SYNC_BITS].copy_from_slice(&sync_bits(s.self_test));
    b[24] = s.long_msg as u8;
    b[25] = s.user_proto as u8;
    put(&mut b, 27, 36, s.mid as u64);
    if s.user_proto {
        put(&mut b, 37, 39, s.proto_code as u64);
        put(&mut b, 40, 85, s.user_bits);
    } else {
        put(&mut b, 37, 40, s.proto_code as u64);
        put(&mut b, 41, 64, s.ident as u64);
        put(&mut b, 65, 85, 0);
        put(&mut b, 66, 74, 511);
        put(&mut b, 76, 85, 1023);
        if s.has_pos && standard_location(s.proto_code as u64) {
            let la = s.lat.clamp(-90.0, 90.0);
            let lo = s.lon.clamp(-180.0, 180.0);
            let cu = (la.abs() / 0.25).round() as u64;
            let ou = (lo.abs() / 0.25).round() as u64;
            let cl = if la < 0.0 { -1.0 } else { 1.0 } * cu as f64 * 0.25;
            let co = if lo < 0.0 { -1.0 } else { 1.0 } * ou as f64 * 0.25;
            b[64] = (la < 0.0) as u8;
            put(&mut b, 66, 74, cu);
            b[74] = (lo < 0.0) as u8;
            put(&mut b, 76, 85, ou);
            if s.long_msg && s.fine {
                let (dl, dn) = (la - cl, lo - co);
                let tl = (dl.abs() * 3600.0 / 4.0).round() as u64;
                let tn = (dn.abs() * 3600.0 / 4.0).round() as u64;
                b[112] = (dl >= 0.0) as u8;
                put(&mut b, 114, 118, tl / 15);
                put(&mut b, 119, 122, tl % 15);
                b[122] = (dn >= 0.0) as u8;
                put(&mut b, 124, 128, tn / 15);
                put(&mut b, 129, 132, tn % 15);
            } else if s.long_msg {
                put(&mut b, 113, 122, 0x20F);
                put(&mut b, 123, 132, 0x20F);
            }
        } else if s.long_msg {
            put(&mut b, 113, 122, 0x20F);
            put(&mut b, 123, 132, 0x20F);
        }
        if s.long_msg && s.proto_code != 9 && s.proto_code != 13 {
            put(&mut b, 107, 110, 0xD);
            b[110] = 1;
            b[111] = s.homing as u8;
        }
    }
    {
        let mut w = b[..85].to_vec();
        w.resize(106, 0);
        let r = bch_remainder(&w, 25, 106, GEN1, 21);
        put(&mut b, 86, 106, r as u64);
    }
    if s.long_msg {
        if s.user_proto {
            put(&mut b, 113, 132, 0);
        }
        let mut w = b[..132].to_vec();
        w.resize(144, 0);
        let r = bch_remainder(&w, 107, 144, GEN2, 12);
        put(&mut b, 133, 144, r as u64);
    }
    b
}

/// The messages of the test signal, in the order it plays them (made-up beacons).
pub fn test_beacons() -> Vec<Spec> {
    vec![
        // EPIRB with an MMSI, long message with the fine position: off the Lithuanian coast
        Spec {
            proto_code: 2,
            mid: 277,
            ident: 123_456 << 4 | 3,
            lat: 55.7041,
            lon: 20.9873,
            fine: true,
            homing: true,
            ..Spec::default()
        },
        // PLB with a serial number, short message
        Spec {
            long_msg: false,
            proto_code: 7,
            mid: 366,
            ident: 0x1A5 << 14 | 4021,
            lat: 37.7749,
            lon: -122.4194,
            ..Spec::default()
        },
        // ELT with a 24 bit aircraft address, long: over the Baltic Sea
        Spec {
            proto_code: 3,
            mid: 211,
            ident: 0x3C_6444,
            lat: 54.1310,
            lon: 12.0950,
            fine: true,
            homing: true,
            ..Spec::default()
        },
        // a maritime user protocol beacon (no position), short
        Spec {
            long_msg: false,
            user_proto: true,
            proto_code: 2,
            mid: 219,
            user_bits: baudot_pack("OXTEST", 6) << 10 | baudot_pack("1", 1) << 4,
            has_pos: false,
            ..Spec::default()
        },
        // an EPIRB in the southern hemisphere, long
        Spec {
            proto_code: 6,
            mid: 512,
            ident: 0x2B7 << 14 | 777,
            lat: -36.8485,
            lon: 174.7633,
            fine: true,
            ..Spec::default()
        },
    ]
}
