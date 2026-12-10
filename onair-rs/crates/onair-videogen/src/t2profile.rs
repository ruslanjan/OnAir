// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-T2 configuration rules that the mode selector needs, from ETSI EN 302 755 V1.4.1 (tables 58, 59, I.1,
//! I.5, I.6). The same rules as `core/src/t2/t2profile.cpp` of the C++ app.

/// The most a T2-Lite PLP may carry (annex I.10), bit/s.
pub const T2_LITE_MAX_PLP_BPS: f64 = 4e6;

const fn pp(l: &[u8]) -> u8 {
    let mut m = 0u8;
    let mut i = 0;
    while i < l.len() {
        m |= 1 << (l[i] - 1);
        i += 1;
    }
    m
}

/// [FFT row][guard interval in L1 order: 1/32 1/16 1/8 1/4 1/128 19/128 19/256]; rows 1K 2K 4K 8K 16K 32K.
type Table = [[u8; 7]; 6];

/// Table 58: SISO.
const BASE_SISO: Table = [
    [0, pp(&[4, 5]), pp(&[2, 3]), pp(&[1]), 0, 0, 0],
    [pp(&[7, 4]), pp(&[4, 5]), pp(&[2, 3]), pp(&[1]), 0, 0, 0],
    [pp(&[7, 4]), pp(&[4, 5]), pp(&[2, 3]), pp(&[1]), 0, 0, 0],
    [
        pp(&[7, 4]),
        pp(&[8, 4, 5]),
        pp(&[2, 3, 8]),
        pp(&[1, 8]),
        pp(&[7]),
        pp(&[2, 3, 8]),
        pp(&[8, 4, 5]),
    ],
    [
        pp(&[7, 4, 6]),
        pp(&[2, 8, 4, 5]),
        pp(&[2, 3, 8]),
        pp(&[1, 8]),
        pp(&[7]),
        pp(&[2, 3, 8]),
        pp(&[2, 8, 4, 5]),
    ],
    [
        pp(&[4, 6]),
        pp(&[2, 8, 4]),
        pp(&[2, 8]),
        0,
        pp(&[7]),
        pp(&[2, 8]),
        pp(&[2, 8, 4]),
    ],
];
/// Table 59: MISO.
const BASE_MISO: Table = [
    [0, pp(&[3]), pp(&[1]), 0, 0, 0, 0],
    [pp(&[4, 5]), pp(&[3]), pp(&[1]), 0, 0, 0, 0],
    [pp(&[4, 5]), pp(&[3]), pp(&[1]), 0, 0, 0, 0],
    [
        pp(&[8, 4, 5]),
        pp(&[3, 8]),
        pp(&[1, 8]),
        0,
        pp(&[8, 4, 5]),
        pp(&[1, 8]),
        pp(&[3, 8]),
    ],
    [
        pp(&[8, 4, 5]),
        pp(&[3, 8]),
        pp(&[1, 8]),
        0,
        pp(&[8, 4, 5]),
        pp(&[1, 8]),
        pp(&[3, 8]),
    ],
    [
        pp(&[8, 4]),
        pp(&[2, 8]),
        0,
        0,
        pp(&[8, 4, 6]),
        0,
        pp(&[2, 8]),
    ],
];
/// Table I.5: T2-Lite SISO (no 1K, no 32K).
const LITE_SISO: Table = [
    [0; 7],
    [pp(&[7, 4]), pp(&[4, 5]), pp(&[2, 3]), pp(&[1]), 0, 0, 0],
    [pp(&[7, 4]), pp(&[4, 5]), pp(&[2, 3]), pp(&[1]), 0, 0, 0],
    [
        pp(&[7, 4]),
        pp(&[4, 5]),
        pp(&[2, 3]),
        pp(&[1]),
        pp(&[7]),
        pp(&[2, 3]),
        pp(&[4, 5]),
    ],
    [
        pp(&[7, 6]),
        pp(&[4, 5]),
        pp(&[2, 3]),
        pp(&[1]),
        pp(&[7]),
        pp(&[2, 3]),
        pp(&[2, 4, 5]),
    ],
    [0; 7],
];
/// Table I.6: T2-Lite MISO.
const LITE_MISO: Table = [
    [0; 7],
    [pp(&[4, 5]), pp(&[3]), pp(&[1]), 0, 0, 0, 0],
    [pp(&[4, 5]), pp(&[3]), pp(&[1]), 0, 0, 0, 0],
    [
        pp(&[4, 5]),
        pp(&[3]),
        pp(&[1]),
        0,
        pp(&[4, 5]),
        pp(&[1]),
        pp(&[3]),
    ],
    [
        pp(&[4]),
        pp(&[3]),
        pp(&[1]),
        0,
        pp(&[4, 5]),
        pp(&[1]),
        pp(&[3]),
    ],
    [0; 7],
];

/// The pilot patterns allowed for an FFT size and guard interval (L1 index 0..6): bit n-1 set = PPn allowed.
pub fn t2_pilot_mask(fft_n: i32, gi_idx: usize, miso: bool, lite: bool) -> u8 {
    let r = match fft_n {
        1024 => 0,
        2048 => 1,
        4096 => 2,
        8192 => 3,
        16384 => 4,
        32768 => 5,
        _ => return 0,
    };
    if gi_idx > 6 {
        return 0;
    }
    let t = match (lite, miso) {
        (true, true) => &LITE_MISO,
        (true, false) => &LITE_SISO,
        (false, true) => &BASE_MISO,
        (false, false) => &BASE_SISO,
    };
    t[r][gi_idx]
}

/// T2-Lite has the FFT sizes 2K to 16K only (annex I.7.1).
pub fn t2_lite_fft(fft_n: i32) -> bool {
    matches!(fft_n, 2048 | 4096 | 8192 | 16384)
}

/// Code rate index as PLP_COD (0..7: 1/2 3/5 2/3 3/4 4/5 5/6 1/3 2/5).
pub fn t2_code_rate_allowed(cod: usize, lite: bool) -> bool {
    if cod > 7 {
        return false;
    }
    if lite { cod != 4 && cod != 5 } else { cod <= 5 }
}

/// Modulation index 0..3 (QPSK .. 256-QAM) with a code rate: T2-Lite has no 256-QAM with 2/3 or 3/4 (annex I.5).
pub fn t2_mod_cod_allowed(modulation: usize, cod: usize, lite: bool) -> bool {
    if modulation > 3 || !t2_code_rate_allowed(cod, lite) {
        return false;
    }
    !(lite && modulation == 3 && (cod == 2 || cod == 3))
}
