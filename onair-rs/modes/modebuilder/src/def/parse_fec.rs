// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Parsing of the FEC and the CRC.

use super::*;

pub(super) fn parse_fec(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(f) = c.obj(root, "", "fec") else {
        return;
    };
    let pp = "fec";
    c.keys(
        f,
        pp,
        &[
            "type",
            "n",
            "k",
            "code",
            "polys",
            "tail",
            "symbol_bits",
            "poly",
            "fcr",
            "prim",
        ],
    );
    match c.str(f, pp, "type", "none").to_lowercase().as_str() {
        "none" => d.fec = Fec::None,
        "repetition" => {
            d.fec = Fec::Repetition;
            d.rep_n = c.inum(f, pp, "n", 3, 2, 15, false) as usize;
        }
        "hamming" => {
            d.fec = Fec::Hamming;
            let code: String = c
                .str(f, pp, "code", "7,4")
                .chars()
                .filter(|ch| *ch != ' ')
                .collect();
            let codes: [(&str, usize, usize, bool); 5] = [
                ("7,4", 7, 4, false),
                ("15,11", 15, 11, false),
                ("31,26", 31, 26, false),
                ("8,4", 8, 4, true),
                ("16,11", 16, 11, true),
            ];
            match codes.iter().find(|h| h.0 == code) {
                Some(h) => {
                    d.ham_n = h.1;
                    d.ham_k = h.2;
                    d.ham_extended = h.3;
                }
                None => c.err(
                    "fec.code",
                    format!("\"{code}\" is not one of 7,4 15,11 31,26 8,4 16,11"),
                ),
            }
        }
        "convolutional" => {
            d.fec = Fec::Convolutional;
            d.conv_k = c.inum(f, pp, "k", 7, 3, 9, false) as u32;
            if let Some(pv) = f.get("polys") {
                d.conv_polys.clear();
                match pv {
                    Value::Array(a) => {
                        for e in a {
                            match read_uint(e) {
                                Some(g) if g != 0 && g < (1u64 << d.conv_k) => {
                                    d.conv_polys.push(g as u32)
                                }
                                _ => {
                                    c.err("fec.polys", "each polynomial is a number below 2^k (\"0x79\", \"0o171\")");
                                    break;
                                }
                            }
                        }
                    }
                    _ => c.err("fec.polys", "a list of 2 or 3 generator polynomials"),
                }
                if d.conv_polys.len() != 2 && d.conv_polys.len() != 3 {
                    c.err("fec.polys", "2 (rate 1/2) or 3 (rate 1/3) polynomials");
                    d.conv_polys = vec![0x79, 0x5B];
                }
            } else if d.conv_k != 7 {
                c.err("fec.polys", "required when k is not 7");
            }
            d.conv_tail = c.flag(f, pp, "tail", true);
        }
        "reed_solomon" | "rs" | "reed-solomon" => {
            d.fec = Fec::ReedSolomon;
            d.rs_m = c.inum(f, pp, "symbol_bits", 8, 3, 8, false) as u32;
            d.rs_n = c.inum(f, pp, "n", 255, 3, 255, true) as usize;
            d.rs_k = c.inum(f, pp, "k", 223, 1, 254, true) as usize;
            d.rs_poly = c.u32(f, pp, "poly", if d.rs_m == 8 { 0x11D } else { 0 });
            d.rs_fcr = c.inum(f, pp, "fcr", 0, 0, 255, false) as u32;
            d.rs_prim = c.inum(f, pp, "prim", 1, 1, 255, false) as u32;
            let nn = (1usize << d.rs_m) - 1;
            if d.rs_n > nn {
                c.err("fec.n", format!("at most 2^symbol_bits - 1 = {nn}"));
            }
            if d.rs_k >= d.rs_n {
                c.err("fec.k", "must be less than n");
            }
            if d.rs_poly < (1u32 << d.rs_m) || d.rs_poly >= (2u32 << d.rs_m) {
                c.err(
                    "fec.poly",
                    "the field polynomial of degree symbol_bits (0x11D for 8 bits)",
                );
            } else if !crate::fec::ReedSolomon::new(
                d.rs_m,
                d.rs_poly,
                d.rs_n.min(nn),
                d.rs_k.min(d.rs_n.min(nn) - 1),
                d.rs_fcr,
                d.rs_prim,
            )
            .valid()
            {
                c.err(
                    "fec.poly",
                    "not a primitive polynomial (or prim is not coprime with 2^m - 1)",
                );
            }
        }
        _ => c.err(
            "fec.type",
            "none, repetition, hamming, convolutional or reed_solomon",
        ),
    }
}

pub(super) fn parse_crc(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(cr) = c.obj(root, "", "crc") else {
        return;
    };
    let pp = "crc";
    c.keys(
        cr,
        pp,
        &[
            "preset",
            "width",
            "poly",
            "init",
            "xorout",
            "reflect_in",
            "reflect_out",
            "from_byte",
            "to_byte",
            "position",
            "byte_order",
        ],
    );
    let pre = c.str(cr, pp, "preset", "");
    let pu = pre.to_lowercase();
    d.crc_kind = CrcKind::Crc;
    if pu == "none" {
        d.crc_kind = CrcKind::None;
    } else if pu == "sum8" {
        d.crc_kind = CrcKind::Sum8;
    } else if pu == "xor8" {
        d.crc_kind = CrcKind::Xor8;
    } else if !pre.is_empty() {
        match crc_preset(&pre) {
            Some(m) => d.crc = m,
            None => c.err(
                "crc.preset",
                format!(
                    "\"{pre}\" is not a known model (CRC-16/CCITT-FALSE, CRC-16/IBM, CRC-32, ...)"
                ),
            ),
        }
    } else if !cr.contains_key("width") || !cr.contains_key("poly") {
        c.err(pp, "a \"preset\", or \"width\" and \"poly\"");
    }
    if d.crc_kind == CrcKind::Crc {
        let custom = [
            "width",
            "poly",
            "init",
            "xorout",
            "reflect_in",
            "reflect_out",
        ]
        .iter()
        .any(|k| cr.contains_key(*k));
        d.crc.width = c.inum(cr, pp, "width", i64::from(d.crc.width), 1, 32, false) as u32;
        let mask = if d.crc.width >= 32 {
            0xFFFF_FFFF
        } else {
            (1u32 << d.crc.width) - 1
        };
        d.crc.poly = c.u32(cr, pp, "poly", d.crc.poly) & mask;
        let init_def = if pre.is_empty() { 0 } else { d.crc.init };
        d.crc.init = c.u32(cr, pp, "init", init_def) & mask;
        let xo_def = if pre.is_empty() { 0 } else { d.crc.xorout };
        d.crc.xorout = c.u32(cr, pp, "xorout", xo_def) & mask;
        d.crc.refin = c.flag(cr, pp, "reflect_in", d.crc.refin);
        d.crc.refout = c.flag(cr, pp, "reflect_out", d.crc.refout);
        if custom && !pre.is_empty() {
            d.crc.name = format!("{pre} (changed)");
        }
        if d.crc.poly == 0 {
            c.err("crc.poly", "must not be 0");
        }
    }
    d.crc_from = c.inum(cr, pp, "from_byte", 0, 0, 4096, false) as usize;
    if cr.contains_key("to_byte") {
        d.crc_to = c.inum(cr, pp, "to_byte", 0, -4096, 4096, false) as i32;
        d.crc_to_set = true;
    }
    if let Some(pv) = cr.get("position") {
        if pv.as_str().is_some_and(|s| s.eq_ignore_ascii_case("end")) {
            d.crc_position = -1;
        } else {
            d.crc_position = c.inum(cr, pp, "position", -1, 0, 4096, false) as i32;
        }
    }
    match c.str(cr, pp, "byte_order", "big").to_lowercase().as_str() {
        "big" => d.crc_little = false,
        "little" => d.crc_little = true,
        _ => c.err("crc.byte_order", "big or little"),
    }
}
