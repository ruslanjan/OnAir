// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Copied from rust/rusty_air_sdr_kris/src/ldpc.rs (that crate installs a libc global allocator, so it cannot be linked into the app; see README).

use super::*;

fn all_codes() -> Vec<(usize, usize)> {
    let mut v = Vec::new();
    for &n in &BLOCK_LENGTHS {
        for r in 0..RATES.len() {
            if info_len(n, r).is_some() {
                v.push((n, r));
            }
        }
    }
    v
}

fn rand_bits(rng: &mut XorShift64, k: usize) -> Vec<u8> {
    (0..k).map(|_| (rng.next() >> 40) as u8 & 1).collect()
}

#[test]
fn dimensions() {
    assert_eq!(all_codes().len(), 20); // 2304 at 9/10 has no integer k
    assert!(info_len(2304, 6).is_none());
    assert_eq!(info_len(1920, 2), Some(960));
    assert_eq!(info_len(7680, 6), Some(6912));
    assert!(info_len(1000, 0).is_none());
    for (n, r) in all_codes() {
        let c = code(n, r).unwrap();
        assert_eq!(c.z * c.nb, n);
        assert_eq!(c.z * c.kb, c.k);
        assert!(c.mb >= 4, "n={n} r={r}");
    }
    assert_eq!(code(1920, 0).unwrap().z, 48);
    assert_eq!(code(2304, 5).unwrap().z, 48);
    assert_eq!(code(7680, 0).unwrap().z, 160);
}

#[test]
fn no_four_cycles() {
    for (n, r) in all_codes() {
        let c = code(n, r).unwrap();
        let (z, nb) = (c.z as i32, c.nb);
        for r1 in 0..c.mb {
            for r2 in r1 + 1..c.mb {
                let mut diffs: Vec<i32> = Vec::new();
                for col in 0..nb {
                    let (a, b) = (c.base[r1 * nb + col], c.base[r2 * nb + col]);
                    if a >= 0 && b >= 0 {
                        diffs.push((a - b).rem_euclid(z));
                    }
                }
                let mut s = diffs.clone();
                s.sort();
                s.dedup();
                assert_eq!(
                    s.len(),
                    diffs.len(),
                    "4-cycle in n={n} rate={r} rows {r1},{r2}"
                );
            }
        }
    }
}

#[test]
fn dual_diagonal_parity() {
    for (n, r) in all_codes() {
        let c = code(n, r).unwrap();
        for row in 0..c.mb {
            for j in 0..c.mb {
                let v = c.base[row * c.nb + c.kb + j];
                if j == row || j + 1 == row {
                    assert_eq!(v, 0, "n={n} r={r}");
                } else {
                    assert_eq!(v, -1, "n={n} r={r}");
                }
            }
        }
        // every information column has weight >= 1, none above 7
        for col in 0..c.kb {
            let w = (0..c.mb)
                .filter(|&row| c.base[row * c.nb + col] >= 0)
                .count();
            assert!((1..=7).contains(&w), "n={n} r={r} col {col} weight {w}");
        }
        assert!((0..c.mb).filter(|&row| c.base[row * c.nb] >= 0).count() >= 3.min(c.mb));
    }
}

#[test]
fn deterministic() {
    let a = Code::build(1920, 2).unwrap();
    let b = Code::build(1920, 2).unwrap();
    assert_eq!(a.base, b.base);
}

#[test]
fn encode_is_a_codeword() {
    let mut rng = XorShift64::new(1234);
    for (n, r) in all_codes() {
        let c = code(n, r).unwrap();
        for _ in 0..2 {
            let info = rand_bits(&mut rng, c.k);
            let mut cw = vec![0u8; n];
            assert!(c.encode(&info, &mut cw));
            assert_eq!(&cw[..c.k], &info[..]);
            assert!(c.check(&cw), "n={n} r={r}");
            cw[5] ^= 1;
            assert!(!c.check(&cw));
        }
    }
}

#[test]
fn decode_with_errors_every_code() {
    let mut rng = XorShift64::new(99);
    for (n, r) in all_codes() {
        let c = code(n, r).unwrap();
        let info = rand_bits(&mut rng, c.k);
        let mut cw = vec![0u8; n];
        assert!(c.encode(&info, &mut cw));
        let mut llr: Vec<f32> = cw
            .iter()
            .map(|&b| if b == 0 { 3.0 } else { -3.0 })
            .collect();
        let flips = if r >= 5 { n / 400 } else { n / 100 };
        for i in 0..flips {
            let p = (i * 997 + 13) % n;
            llr[p] = if cw[p] == 0 { -0.5 } else { 0.5 };
        }
        let mut out = vec![0u8; c.k];
        let it = c.decode(&llr, 50, &mut out);
        assert!(it > 0, "n={n} r={r}: decoder failed ({it})");
        assert_eq!(out, info, "n={n} r={r}");
        // clean input needs no iteration
        let clean: Vec<f32> = cw
            .iter()
            .map(|&b| if b == 0 { 4.0 } else { -4.0 })
            .collect();
        assert_eq!(c.decode(&clean, 50, &mut out), 0);
        assert_eq!(out, info);
    }
}

#[test]
fn awgn_half_rate() {
    let mut rng = XorShift64::new(7);
    let c = code(1920, 2).unwrap();
    let esn0 = 1.0f32; // dB, BPSK; the limit for rate 1/2 is about -2.8 dB
    let sigma = (1.0 / (2.0 * 10f32.powf(esn0 / 10.0))).sqrt();
    let mut good = 0;
    for _ in 0..20 {
        let info = rand_bits(&mut rng, c.k);
        let mut cw = vec![0u8; c.n];
        c.encode(&info, &mut cw);
        let llr: Vec<f32> = cw
            .iter()
            .map(|&b| {
                let u1 = ((rng.next() >> 11) as f64 + 1.0) / 9007199254740993.0;
                let u2 = (rng.next() >> 11) as f64 / 9007199254740992.0;
                let g = ((-2.0 * u1.ln()).sqrt() * (2.0 * core::f64::consts::PI * u2).cos()) as f32;
                let y = if b == 0 { 1.0 } else { -1.0 } + sigma * g;
                2.0 * y / (sigma * sigma)
            })
            .collect();
        let mut out = vec![0u8; c.k];
        if c.decode(&llr, 50, &mut out) >= 0 && out == info {
            good += 1;
        }
    }
    assert!(good >= 19, "only {good}/20 frames decoded");
}

#[test]
fn hopeless_input_fails() {
    let c = code(1920, 2).unwrap();
    let mut rng = XorShift64::new(5);
    let llr: Vec<f32> = (0..c.n)
        .map(|_| ((rng.next() >> 40) as f32 / 8388608.0 - 1.0) * 2.0)
        .collect();
    let mut out = vec![0u8; c.k];
    assert_eq!(c.decode(&llr, 10, &mut out), -1);
    let mut small = vec![0u8; 3];
    assert_eq!(c.decode(&llr, 10, &mut small), -1);
}
