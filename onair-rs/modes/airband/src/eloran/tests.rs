// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn gen_vec(c: LoranGenConfig, secs: f64) -> Vec<C32> {
    let mut g = LoranGen::new(c);
    let mut v = vec![C32::default(); (secs * RATE) as usize];
    g.generate(&mut v);
    v
}

#[test]
fn tables() {
    assert_eq!(chain_name(99_600), Some("Northeast U.S."));
    assert_eq!(chain_name(79_500), Some("Eastern Russia Chayka"));
    assert_eq!(chain_name(12_340), None);
    assert_eq!(ninth_pulse_delay_us(9), Some(50.625 + 1.25));
    assert_eq!(ninth_pulse_delay_us(32), None);
}

#[test]
fn detector_clean_toa() {
    let x = gen_vec(
        LoranGenConfig {
            snr_db: 99.0,
            ..LoranGenConfig::default()
        },
        2.0,
    );
    let r = analyze(&x, RATE, 0);
    assert!(r.found && r.gri_us == 99_600, "{r:?}");
    assert_eq!(r.stations.len(), 3);
    assert!(r.master_found && r.stations[0].master && r.stations[0].code_master);
    assert!(
        (r.stations[1].toa_us - 23_456.7).abs() < 0.3,
        "{}",
        r.stations[1].toa_us
    );
    assert!(
        (r.stations[2].toa_us - 41_234.5).abs() < 0.3,
        "{}",
        r.stations[2].toa_us
    );
    // the averaged pulse peaks about 65 us after its start
    let (mut bi, mut bv) = (0, f32::MIN);
    for (i, &v) in r.pulse_env.iter().enumerate() {
        if v > bv {
            bv = v;
            bi = i;
        }
    }
    let peak_us = r.env_start_us + bi as f64 * r.env_step_us;
    assert!((peak_us - 65.0).abs() < 12.0, "peak at {peak_us}");
}

fn rx_case(c: LoranGenConfig, secs: f64, tol_us: f64) {
    let want_gri = c.gri_us;
    let want: Vec<f64> = c.stations.iter().skip(1).map(|s| s.delay_us).collect();
    let mut g = LoranGen::new(c);
    let mut rx = LoranRx::new();
    let mut out = RxOutput::default();
    let mut buf = vec![C32::default(); 4096];
    let mut decs = Vec::new();
    for _ in 0..(secs * RATE / 4096.0) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        decs.append(&mut out.decodes);
    }
    let r = &rx.last;
    assert!(
        rx.locked && r.gri_us == want_gri,
        "gri {} locked {}",
        r.gri_us,
        rx.locked
    );
    assert_eq!(r.stations.len(), want.len() + 1);
    for (s, w) in r.stations.iter().skip(1).zip(want.iter()) {
        assert!((s.toa_us - w).abs() < tol_us, "toa {} want {w}", s.toa_us);
    }
    assert_eq!(
        decs.len(),
        1,
        "{:?}",
        decs.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
}

#[test]
fn receiver_noise_and_offsets() {
    // 3 stations at 10 dB, with a carrier offset of 80 Hz
    rx_case(
        LoranGenConfig {
            carrier_hz: 80.0,
            ..LoranGenConfig::default()
        },
        4.2,
        2.0,
    );
    // a Chayka-like GRI with two stations, 6 dB, clock off by 1 ppm
    rx_case(
        LoranGenConfig {
            gri_us: 79_500,
            snr_db: 6.0,
            clock_ppm: 1.0,
            seed: 4,
            stations: vec![
                GenStation {
                    master: true,
                    delay_us: 0.0,
                    amp: 0.3,
                },
                GenStation {
                    master: false,
                    delay_us: 31_000.0,
                    amp: 0.3,
                },
            ],
            ..LoranGenConfig::default()
        },
        4.2,
        3.0,
    );
}

#[test]
fn noise_only_and_bad_input() {
    let mut n = Noise::new(9);
    let x: Vec<C32> = (0..(2.0 * RATE) as usize)
        .map(|_| C32::new(n.gauss() as f32, n.gauss() as f32))
        .collect();
    let r = analyze(&x, RATE, 0);
    assert!(!r.found, "noise: GRI {}", r.gri_us);
    let mut rx = LoranRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 1000], &mut out);
    assert!(analyze(&[], RATE, 0).stations.is_empty());
    assert!(!analyze(&vec![C32::new(f32::NAN, 0.0); 300_000], RATE, 99_600).found);
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut g = test_gen();
        let mut rx = LoranRx::new();
        let mut out = RxOutput::default();
        let mut buf = vec![C32::default(); b];
        let mut v = Vec::new();
        let mut done = 0;
        while done < (3.1 * RATE) as usize {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            v.extend(out.decodes.iter().map(|d| d.summary.clone()));
            done += b;
        }
        res.push(v);
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}
