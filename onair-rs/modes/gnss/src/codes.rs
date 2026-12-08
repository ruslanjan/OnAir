// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GPS L1 C/A spreading codes (IS-GPS-200 section 3.3.2.3, Table 3-I).

/// Chips in one C/A code period (1 ms).
pub const CA_LEN: usize = 1023;

/// G2 output stages (1 based) per PRN 1..=32, the "code phase selection" of Table 3-I.
const CA_TAPS: [(usize, usize); 32] = [
    (2, 6),
    (3, 7),
    (4, 8),
    (5, 9),
    (1, 9),
    (2, 10),
    (1, 8),
    (2, 9),
    (3, 10),
    (2, 3),
    (3, 4),
    (5, 6),
    (6, 7),
    (7, 8),
    (8, 9),
    (9, 10),
    (1, 4),
    (2, 5),
    (3, 6),
    (4, 7),
    (5, 8),
    (6, 9),
    (1, 3),
    (4, 6),
    (5, 7),
    (6, 8),
    (7, 9),
    (8, 10),
    (1, 6),
    (2, 7),
    (3, 8),
    (4, 9),
];

/// The C/A code of a GPS PRN (1..=32) as chips 0 / 1, or None for another PRN.
///
/// G1 = 1 + x^3 + x^10, G2 = 1 + x^2 + x^3 + x^6 + x^8 + x^9 + x^10, both start
/// all ones; the output is G1 stage 10 xor the two chosen G2 stages.
pub fn ca_code(prn: u8) -> Option<[u8; CA_LEN]> {
    let (a, b) = *CA_TAPS.get(usize::from(prn).checked_sub(1)?)?;
    let mut g1 = [1u8; 11];
    let mut g2 = [1u8; 11];
    let mut out = [0u8; CA_LEN];
    for c in out.iter_mut() {
        *c = g1[10] ^ g2[a] ^ g2[b];
        let f1 = g1[3] ^ g1[10];
        let f2 = g2[2] ^ g2[3] ^ g2[6] ^ g2[8] ^ g2[9] ^ g2[10];
        for i in (2..=10).rev() {
            g1[i] = g1[i - 1];
            g2[i] = g2[i - 1];
        }
        g1[1] = f1;
        g2[1] = f2;
    }
    Some(out)
}

/// The code as +1.0 / -1.0 (chip 0 is +1).
pub fn ca_code_f32(prn: u8) -> Option<[f32; CA_LEN]> {
    let c = ca_code(prn)?;
    let mut out = [0f32; CA_LEN];
    for (o, &b) in out.iter_mut().zip(c.iter()) {
        *o = if b == 0 { 1.0 } else { -1.0 };
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn first10_octal(prn: u8) -> u32 {
        let c = ca_code(prn).unwrap();
        c[..10].iter().fold(0u32, |v, &b| (v << 1) | u32::from(b))
    }

    #[test]
    fn first_chips_match_table_3_i() {
        // "First 10 chips octal" column of IS-GPS-200 Table 3-I
        let want = [
            (1, 0o1440),
            (2, 0o1620),
            (3, 0o1710),
            (4, 0o1744),
            (5, 0o1133),
            (6, 0o1455),
            (7, 0o1131),
            (10, 0o1504),
            (19, 0o1633),
            (32, 0o1712),
        ];
        for (prn, oct) in want {
            assert_eq!(first10_octal(prn), oct, "PRN {prn}");
        }
        assert!(ca_code(0).is_none() && ca_code(33).is_none());
        // balanced: 512 ones and 511 zeros
        let ones: u32 = ca_code(7).unwrap().iter().map(|&b| u32::from(b)).sum();
        assert_eq!(ones, 512);
    }
}
