// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DNP3 object sizes and values.

use super::*;

pub(super) fn dnp_broadcast(a: i32) -> bool {
    a >= 0xFFFD
}

pub(super) fn req_carries_data(fc: i32) -> bool {
    matches!(fc, 2..=6 | 11 | 12 | 24 | 31)
}

/// Value layout of the DNP3 point objects.
#[derive(Clone, Copy, Default)]
pub(super) struct ObjVal {
    pub(super) table: i32,
    pub(super) flag: usize,
    /// 1 u32, 2 u16, 3 i32, 4 i16, 5 float, 6 double, 7 bit in the flag octet, 8 double-bit, 9 CROB.
    pub(super) ty: i32,
}

pub(super) fn obj_val(g: i32, v: i32) -> ObjVal {
    let mut o = ObjVal {
        table: -1,
        flag: 0,
        ty: 0,
    };
    let cnt = |o: &mut ObjVal, tab: i32| {
        o.table = tab;
        o.ty = if v % 2 == 1 { 1 } else { 2 };
        o.flag = 1;
    };
    match g {
        1 if v == 2 => (o.table, o.ty) = (10, 7),
        2 => (o.table, o.ty) = (10, 7),
        3 if v == 2 => (o.table, o.ty) = (16, 8),
        4 => (o.table, o.ty) = (16, 8),
        10 if v == 2 => (o.table, o.ty) = (11, 7),
        11 => (o.table, o.ty) = (11, 7),
        12 if v == 1 => (o.table, o.ty) = (11, 9),
        20 => {
            cnt(&mut o, 12);
            if v >= 5 {
                o.flag = 0;
            }
        }
        21 => {
            cnt(&mut o, 13);
            if v >= 9 {
                o.flag = 0;
            }
        }
        22 | 23 => cnt(&mut o, 12),
        30 => {
            o.table = 14;
            match v {
                1 => (o.flag, o.ty) = (1, 3),
                2 => (o.flag, o.ty) = (1, 4),
                3 => o.ty = 3,
                4 => o.ty = 4,
                5 => (o.flag, o.ty) = (1, 5),
                6 => (o.flag, o.ty) = (1, 6),
                _ => o.table = -1,
            }
        }
        32 | 42 => {
            o.table = if g == 32 { 14 } else { 15 };
            o.flag = 1;
            match v {
                1 | 3 => o.ty = 3,
                2 | 4 => o.ty = 4,
                5 | 7 => o.ty = 5,
                6 | 8 => o.ty = 6,
                _ => o.table = -1,
            }
        }
        40 | 41 => {
            o.table = 15;
            o.flag = (g == 40) as usize;
            match v {
                1 => o.ty = 3,
                2 => o.ty = 4,
                3 => o.ty = 5,
                4 => o.ty = 6,
                _ => o.table = -1,
            }
        }
        _ => {}
    }
    o
}

/// Size of one object (octets) and the bits of packed objects; None when not known.
pub(super) fn obj_size(g: i32, v: i32) -> (Option<usize>, usize) {
    const K20: [usize; 9] = [0, 5, 3, 5, 3, 4, 2, 4, 2];
    const K21: [usize; 13] = [0, 5, 3, 5, 3, 11, 9, 11, 9, 4, 2, 4, 2];
    const K22: [usize; 9] = [0, 5, 3, 5, 3, 11, 9, 11, 9];
    const K30: [usize; 7] = [0, 5, 3, 4, 2, 5, 9];
    const K31: [usize; 9] = [0, 5, 3, 11, 9, 4, 2, 5, 9];
    const K32: [usize; 9] = [0, 5, 3, 11, 9, 5, 9, 11, 15];
    const K43: [usize; 9] = [0, 6, 4, 12, 10, 6, 10, 12, 16];
    let tab = |k: &[usize]| {
        if v >= 1 && (v as usize) < k.len() {
            Some(k[v as usize])
        } else {
            None
        }
    };
    let s = match g {
        1 | 10 if v == 1 => return (Some(0), 1),
        1 | 10 => (v == 2).then_some(1),
        2 | 4 => match v {
            1 => Some(1),
            2 => Some(7),
            3 => Some(3),
            _ => None,
        },
        3 if v == 1 => return (Some(0), 2),
        3 => (v == 2).then_some(1),
        11 | 13 => match v {
            1 => Some(1),
            2 => Some(7),
            _ => None,
        },
        12 if v == 3 => return (Some(0), 1),
        12 => (v == 1 || v == 2).then_some(11),
        20 => tab(&K20),
        21 => tab(&K21),
        22 | 23 => tab(&K22),
        30 => tab(&K30),
        31 => tab(&K31),
        32 | 33 | 42 => tab(&K32),
        34 => match v {
            1 => Some(2),
            2 | 3 => Some(4),
            _ => None,
        },
        40 | 41 => match v {
            1 | 3 => Some(5),
            2 => Some(3),
            4 => Some(9),
            _ => None,
        },
        43 => tab(&K43),
        50 => match v {
            1 | 3 => Some(6),
            2 => Some(10),
            4 => Some(11),
            _ => None,
        },
        51 => (v == 1 || v == 2).then_some(6),
        52 => (v == 1 || v == 2).then_some(2),
        80 if v == 1 => return (Some(0), 1),
        110..=113 => (v > 0).then_some(v as usize),
        _ => None,
    };
    (s, 0)
}

pub(super) fn decode_val(o: &ObjVal, d: &[u8]) -> String {
    let p = &d[o.flag..];
    let need = |k: usize| p.len() >= k;
    let mut s = match o.ty {
        1 if need(4) => le32(p).to_string(),
        2 if need(2) => (le16(p) as u16).to_string(),
        3 if need(4) => (le32(p) as i32).to_string(),
        4 if need(2) => (le16(p) as i16).to_string(),
        5 if need(4) => g6(f32::from_bits(le32(p)) as f64),
        6 if need(8) => g6(f64::from_bits(
            le32(p) as u64 | (le32(&p[4..]) as u64) << 32,
        )),
        7 => return if d[0] & 0x80 != 0 { "1" } else { "0" }.into(),
        8 => {
            return ["intermediate", "off", "on", "indeterminate"][((d[0] >> 6) & 3) as usize]
                .into();
        }
        9 if d.len() >= 10 => {
            const OP: [&str; 5] = ["null", "pulse on", "pulse off", "latch on", "latch off"];
            let (code, tc) = ((d[0] & 0x0F) as usize, d[0] >> 6);
            return format!(
                "{}{}, count {}, on {} ms, off {} ms",
                if code <= 4 { OP[code] } else { "operation ?" },
                match tc {
                    1 => " close",
                    2 => " trip",
                    _ => "",
                },
                d[1],
                le32(&d[2..]),
                le32(&d[6..])
            );
        }
        _ => return String::new(),
    };
    if o.flag > 0 && d[0] & 0x01 == 0 {
        s += " (offline)";
    }
    s
}
