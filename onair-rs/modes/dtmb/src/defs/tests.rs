// SPDX-License-Identifier: GPL-3.0-or-later AND MIT
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Copyright (c) ningzichun and dtmb-sdr contributors (https://github.com/ningzichun/dtmb-sdr), MIT licence: the PN generators, the
// system information words, the carrier interleaver, the constellations and the Nordstrom-Robinson table below.
// Where the numbers come from:
// - frame geometry, PN generators and the PN phase schedule: GB 20600-2006 clause 4.6 and appendices D / E. The three generators
// (seed and recurrence) and the phase schedule were taken from the dtmb-sdr project (MIT licence). PN595 starts one chip earlier
// than in that project, as on the air (two recordings of single carrier transmitters).
// - system information: the 32 bit codewords of the 11 profiles, the four leading zero chips and the complement for interleaver
// mode 2 (dtmb-sdr c1.cpp); the positions of the 36 symbols in a C=3780 body and the carrier interleaver (c3780.cpp, standard
// appendix F).
// - constellations: 4/16/64QAM reflected Gray labels per axis, the 32QAM cross constellation (dtmb-sdr core.cpp).
// - 4QAM-NR: the Nordstrom-Robinson table of appendix C (via dtmb-sdr).

use super::*;

#[test]
fn tables() {
    // phases: 0, 1, core-1, 2, core-2 ...
    assert_eq!(pn_phase(Header::Pn945, 0), 0);
    assert_eq!(pn_phase(Header::Pn945, 1), 1);
    assert_eq!(pn_phase(Header::Pn945, 2), 510);
    assert_eq!(pn_phase(Header::Pn595, 7), 0);
    // the m-sequences are balanced over a period
    for h in [Header::Pn420, Header::Pn945] {
        let c = pn_chips(h);
        let core = h.info().core;
        let s: i32 = c[..core].iter().map(|&v| v as i32).sum();
        assert_eq!(s.abs(), 1);
        // periodic continuation
        for i in core..c.len() {
            assert_eq!(c[i], c[i - core]);
        }
    }
    // the carrier map is a permutation
    let mut seen = vec![false; BODY];
    for &p in carrier_map() {
        assert!(!seen[p as usize]);
        seen[p as usize] = true;
    }
    // system information words: distance 16 except complementary pairs
    for a in 3..=24 {
        assert_eq!(profile_from_si(a).and_then(|p| si_index(&p)), Some(a));
        for b in a + 1..=24 {
            let (ca, cb) = (si_chips(a), si_chips(b));
            let d = ca.iter().zip(cb.iter()).filter(|(x, y)| x != y).count();
            assert!(d == 16 || d == 32, "{a} {b} {d}");
        }
    }
    // NR: minimum distance 6
    for x in 0..256u32 {
        for y in x + 1..256 {
            let w = ((x ^ y).count_ones())
                + ((nr_parity(x as u8) ^ nr_parity(y as u8)) as u32).count_ones();
            assert!(w >= 6);
        }
    }
    // unit power constellations
    for m in [
        Mapping::Qam4,
        Mapping::Qam16,
        Mapping::Qam32,
        Mapping::Qam64,
    ] {
        let p = qam_points(m);
        let e: f32 = p.iter().map(|v| v.norm_sqr()).sum::<f32>() / p.len() as f32;
        assert!((e - 1.0).abs() < 1e-3, "{m:?} {e}");
    }
    assert_eq!(packets_per_frame(&Profile::default()), 9);
}
