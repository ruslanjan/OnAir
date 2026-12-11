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

pub(super) static HEADERS: [HeaderInfo; 3] = [
    HeaderInfo {
        length: 420,
        core: 255,
        prefix: 82,
        suffix: 83,
        frames_per_super: 225,
        power_ratio: 2.0,
        name: "PN420",
    },
    HeaderInfo {
        length: 595,
        core: 595,
        prefix: 0,
        suffix: 0,
        frames_per_super: 216,
        power_ratio: 1.0,
        name: "PN595",
    },
    HeaderInfo {
        length: 945,
        core: 511,
        prefix: 217,
        suffix: 217,
        frames_per_super: 200,
        power_ratio: 2.0,
        name: "PN945",
    },
];

/// PN chips (+1 / -1) of the header of the first frame of a super-frame, length = header length. For PN420 and PN945 the
/// sequence is the m-sequence continued periodically.
pub fn pn_chips(h: Header) -> &'static [i8] {
    static T: OnceLock<[Vec<i8>; 3]> = OnceLock::new();
    let t = T.get_or_init(|| {
        let mk = |k: usize| {
            let g = &PN_GEN[k];
            let n = HEADERS[k].length;
            let mut b = vec![0u8; n];
            for (i, c) in g.seed.bytes().enumerate() {
                b[i] = c - b'0';
            }
            for i in g.len..n {
                let mut v = 0u8;
                for &t in g.taps {
                    v ^= b[i - g.len + t];
                }
                b[i] = v;
            }
            b.iter()
                .map(|&v| if v != 0 { -1 } else { 1 })
                .collect::<Vec<i8>>()
        };
        [mk(0), mk(1), mk(2)]
    });
    &t[h as usize]
}

/// Constellation points of a mapping with unit mean power, indexed by the label whose bit 0 is the first transmitted bit.
/// 4QAM (and 4QAM-NR): bit 0 -> I, bit 1 -> Q. 16QAM / 64QAM: the I label bits first (least significant first), then the Q label
/// bits; each axis uses the reflected Gray code of the level number. 32QAM: the cross constellation of the standard.
pub fn qam_points(m: Mapping) -> &'static [Complex32] {
    static T: OnceLock<[Vec<Complex32>; 4]> = OnceLock::new();
    let t = T.get_or_init(|| {
        let square = |axis_bits: usize, levels: &[f64], norm: f64| {
            let l = 1usize << axis_bits;
            let mut v = vec![Complex32::new(0.0, 0.0); l * l];
            for i in 0..l {
                for q in 0..l {
                    let li = i ^ (i >> 1);
                    let lq = q ^ (q >> 1);
                    v[li | (lq << axis_bits)] =
                        Complex32::new((levels[i] / norm) as f32, (levels[q] / norm) as f32);
                }
            }
            v
        };
        const P32: [[f64; 2]; 32] = [
            [-1.5, -1.5],
            [-7.5, -4.5],
            [1.5, -1.5],
            [7.5, -4.5],
            [-4.5, -1.5],
            [-7.5, -1.5],
            [4.5, -1.5],
            [7.5, -1.5],
            [-1.5, 1.5],
            [-7.5, 4.5],
            [1.5, 1.5],
            [7.5, 4.5],
            [-4.5, 1.5],
            [-7.5, 1.5],
            [4.5, 1.5],
            [7.5, 1.5],
            [-1.5, -4.5],
            [-1.5, -7.5],
            [1.5, -4.5],
            [1.5, -7.5],
            [-4.5, -4.5],
            [-4.5, -7.5],
            [4.5, -4.5],
            [4.5, -7.5],
            [-1.5, 4.5],
            [-1.5, 7.5],
            [1.5, 4.5],
            [1.5, 7.5],
            [-4.5, 4.5],
            [-4.5, 7.5],
            [4.5, 4.5],
            [4.5, 7.5],
        ];
        let n32 = 45f64.sqrt();
        [
            square(1, &[-4.5, 4.5], 40.5f64.sqrt()),
            square(2, &[-6.0, -2.0, 2.0, 6.0], 40f64.sqrt()),
            P32.iter()
                .map(|p| Complex32::new((p[0] / n32) as f32, (p[1] / n32) as f32))
                .collect(),
            square(
                3,
                &[-7.0, -5.0, -3.0, -1.0, 1.0, 3.0, 5.0, 7.0],
                42f64.sqrt(),
            ),
        ]
    });
    match m {
        Mapping::Qam4Nr | Mapping::Qam4 => &t[0],
        Mapping::Qam16 => &t[1],
        Mapping::Qam32 => &t[2],
        Mapping::Qam64 => &t[3],
    }
}
