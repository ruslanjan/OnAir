// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The 546 bits after the FSD: UDT (5), SDF (71), 5 RDF (94 each).
pub fn line625_encode(s: &Sdf, rdf: &[Rdf; 5], udt5: u8) -> Vec<u8> {
    let mut out = Vec::with_capacity(546);
    put_bits(&mut out, udt5 as u32, 5);
    let mut m = Vec::new();
    put_bits(&mut m, s.chid as u32, 16);
    put_bits(&mut m, s.sdfscr as u32, 8);
    put_bits(&mut m, s.mvscg as u32, 8);
    put_bits(&mut m, s.cafcnt, 20);
    put_bits(&mut m, 1, 1);
    put_bits(&mut m, 1, 1);
    put_bits(&mut m, 3, 2);
    put_bits(&mut m, s.sift as u32, 1);
    out.extend(bch_encode(&m));
    for r in rdf {
        let mut m = Vec::new();
        put_bits(&mut m, r.tdmcid.max(0) as u32, 8);
        put_bits(&mut m, r.fcnt, 8);
        put_bits(&mut m, r.udf as u32, 1);
        for v in [r.fln1, r.lln1, r.fln2, r.lln2] {
            put_bits(&mut m, v, 10);
        }
        put_bits(&mut m, r.fcp, 11);
        put_bits(&mut m, r.lcp, 11);
        put_bits(&mut m, r.links as u32, 1);
        out.extend(bch_encode(&m));
    }
    out
}

/// Returns the SDF when it passed its BCH check, and the good RDF count.
pub fn line625_decode(inp: &[u8]) -> (Option<Sdf>, usize) {
    if inp.len() < 546 {
        return (None, 0);
    }
    let mut cw = inp[5..76].to_vec();
    let sdf = (bch_decode(&mut cw) >= 0).then(|| {
        let mut at = 0;
        let chid = get_bits(&cw, &mut at, 16) as u16;
        let sdfscr = get_bits(&cw, &mut at, 8) as u8;
        let mvscg = get_bits(&cw, &mut at, 8) as u8;
        let cafcnt = get_bits(&cw, &mut at, 20);
        get_bits(&cw, &mut at, 4);
        let sift = get_bits(&cw, &mut at, 1) != 0;
        Sdf {
            chid,
            sdfscr,
            mvscg,
            cafcnt,
            sift,
        }
    });
    let mut good = 0;
    for k in 0..5 {
        let mut cw = inp[76 + 94 * k..170 + 94 * k].to_vec();
        if bch_decode(&mut cw) >= 0 {
            good += 1;
        }
    }
    (sdf, good)
}
