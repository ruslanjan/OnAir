// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn tables_agree() {
    for p in 0..NUM_PATTERNS {
        assert_eq!(ntcb(p, TC_INPUT), RATES[p].ntcb, "pattern {p}");
        assert_eq!(nbil(p) % IU_BITS, 0);
        assert!(codewords_per_sh_frame(p) * nbil(p) <= SH_FRAME_CU * CU_BITS);
        assert_eq!(
            codewords_per_sh_frame(p) * nbil(p),
            data_cu(p) * CU_BITS,
            "pattern {p}"
        );
    }
    assert_eq!(turbo_interleaver(TC_INPUT).len(), TC_INPUT);
    assert_eq!(turbo_interleaver(SIG_INPUT).len(), SIG_INPUT);
    let mut a: Vec<u32> = turbo_interleaver(TC_INPUT).to_vec();
    a.sort();
    assert!(a.iter().enumerate().all(|(i, &v)| v as usize == i));
}

#[test]
fn turbo_roundtrip_with_noise() {
    let mut s: u32 = 12345;
    let mut rnd = || {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        s
    };
    let pk = [[0x47u8; 188]; PACKETS].map(|mut p| {
        for v in p[1..].iter_mut() {
            *v = rnd() as u8;
        }
        p
    });
    let mut ef = vec![0u8; TC_INPUT];
    build_eframe(&pk, 5, &mut ef);
    assert!(eframe_checks(&ef));
    for pat in [0usize, 4, 8, 10] {
        let mut cw = Vec::new();
        encode_codeword(&ef, pat, &mut cw);
        assert_eq!(cw.len(), nbil(pat));
        // BPSK at a moderate SNR
        let sigma = 0.6f32;
        let llr: Vec<f32> = cw
            .iter()
            .map(|&b| {
                let x = if b != 0 { -1.0 } else { 1.0 };
                let u1 = (rnd() as f32 + 1.0) / 4294967296.0;
                let u2 = rnd() as f32 / 4294967296.0;
                let n = (-2.0 * u1.ln()).sqrt() * (std::f32::consts::TAU * u2).cos();
                2.0 * (x + sigma * n) / (sigma * sigma)
            })
            .collect();
        let mut coded = Vec::new();
        bit_deinterleave(&llr, pat, &mut coded);
        let mut dec = TurboDecoder::default();
        let mut info = Vec::new();
        dec.decode(&coded, TC_INPUT, pat, 8, &mut info, &|b| eframe_checks(b));
        let mut out = [[0u8; 188]; PACKETS];
        let e = parse_eframe(&info, &mut out);
        assert!(e.header_ok && e.packets_ok == PACKETS, "pattern {pat}");
        assert_eq!(e.cbcounter, 5);
        assert_eq!(out, pk);
    }
}

#[test]
fn interleaver_delays() {
    let l = ti_delays(&TiConfig::default(), SH_FRAME_CU).unwrap();
    assert_eq!(l[47], 47);
    let c = TiConfig {
        common_multiplier: 2,
        late_taps: 24,
        slices: 3,
        slice_distance: 1,
        non_late_increment: 1,
    };
    let l = ti_delays(&c, SH_FRAME_CU).unwrap();
    assert_eq!(l[24], 272);
    assert!(ti_delays(&TiConfig { slices: 0, ..c }, SH_FRAME_CU).is_none());
    let mut tx = TimeInterleaver::<u8>::default();
    let mut rx = TimeInterleaver::<u8>::default();
    let l = ti_delays(
        &TiConfig {
            common_multiplier: 2,
            ..Default::default()
        },
        SH_FRAME_CU,
    )
    .unwrap();
    tx.configure(&l, false);
    rx.configure(&l, true);
    let total = 48 * tx.lmax();
    let mut a = [0u8; IU_BITS];
    let mut b = [0u8; IU_BITS];
    let mut c2 = [0u8; IU_BITS];
    for n in 0..total + 200 {
        a.fill((n % 251) as u8);
        tx.process(&a, &mut b);
        rx.process(&b, &mut c2);
        if n >= total {
            assert_eq!(c2[0] as usize, (n - total) % 251);
        }
    }
}
