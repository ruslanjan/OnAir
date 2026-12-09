// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn run(rx: &mut VorRx, g: &mut VorGen, secs: f64, block: usize) -> Vec<Decode> {
    let mut out = RxOutput::default();
    let mut v = Vec::new();
    let mut buf = vec![C32::default(); block];
    let mut done = 0usize;
    while done < (secs * RATE) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        v.append(&mut out.decodes);
        done += block;
    }
    v
}

fn vor_case(kind: u8, radial: f64, snr: f64, cfo: f64, sub_hz: f64) -> VorRx {
    let mut g = VorGen::new(
        VOR_ID,
        VorGenConfig {
            kind,
            radial_deg: radial,
            snr_db: snr,
            cfo_hz: cfo,
            sub_hz,
            tone30_hz: 30.0 * sub_hz / 9960.0,
            ..VorGenConfig::default()
        },
    );
    let mut rx = VorRx::new(false);
    let d = run(&mut rx, &mut g, 24.0, 4096);
    assert!(rx.st.vor_valid, "no radial");
    let err = ang_diff(rx.st.radial_deg, radial).abs();
    assert!(
        err < 1.5,
        "radial {} vs {radial} (snr {snr}, cfo {cfo})",
        rx.st.radial_deg
    );
    assert!(
        d.iter()
            .any(|x| x.fields.iter().any(|(k, v)| k == "ident" && v == "DXB")),
        "no ident: {d:?}"
    );
    rx
}

#[test]
fn vor_radials() {
    for (r, snr) in [(0.0, 30.0), (135.0, 20.0), (271.5, 20.0)] {
        vor_case(0, r, snr, 0.0, 9960.0);
    }
}

#[test]
fn vor_offset_doppler_and_clock() {
    // 3 kHz carrier offset, a Doppler VOR, and a 0.5 % fast clock of the 30 Hz and the subcarrier
    vor_case(0, 200.0, 20.0, 3000.0, 9960.0);
    vor_case(1, 45.0, 20.0, -1500.0, 9960.0);
    vor_case(0, 300.0, 20.0, 500.0, 9960.0 * 1.005);
}

#[test]
fn localizer_and_glideslope() {
    let mut g = ils_test_gen();
    let mut rx = VorRx::new(true);
    rx.set_tuning(110.3e6, 0.0);
    let d = run(&mut rx, &mut g, 24.0, 4096);
    assert_eq!(rx.func(), NavFunction::Localizer);
    assert!(
        rx.st.ils_valid && (rx.st.ddm - 0.05).abs() < 0.004,
        "ddm {}",
        rx.st.ddm
    );
    assert!(d.iter().any(|x| x.summary.contains("IDXB")), "{d:?}");

    let mut g = VorGen::new(
        ILS_ID,
        VorGenConfig {
            kind: 3,
            ddm: -0.08,
            ident: String::new(),
            snr_db: 20.0,
            cfo_hz: -2000.0,
            ..VorGenConfig::default()
        },
    );
    let mut rx = VorRx::new(true);
    rx.set_tuning(332.0e6, 0.0);
    run(&mut rx, &mut g, 5.0, 4096);
    assert_eq!(rx.func(), NavFunction::Glideslope);
    assert!((rx.st.ddm + 0.08).abs() < 0.005, "ddm {}", rx.st.ddm);
}

#[test]
fn markers() {
    for (kind, want) in [(4u8, 1usize), (5, 2), (6, 3)] {
        let mut g = VorGen::new(
            ILS_ID,
            VorGenConfig {
                kind,
                ident: String::new(),
                snr_db: 25.0,
                ..VorGenConfig::default()
            },
        );
        let mut rx = VorRx::new(true);
        rx.set_tuning(75.0e6, 0.0);
        let d = run(&mut rx, &mut g, 5.0, 4096);
        assert_eq!(rx.st.marker, want);
        assert!(rx.st.marker_keying_ok, "kind {kind}");
        assert!(!d.is_empty());
    }
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut g = vor_test_gen();
        let mut rx = VorRx::new(false);
        let d = run(&mut rx, &mut g, 18.0, b);
        res.push((
            d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>(),
            (rx.st.radial_deg * 1e6).round(),
        ));
    }
    assert!(!res[0].0.is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn bad_input() {
    for ils in [false, true] {
        let mut rx = VorRx::new(ils);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 20000], &mut out);
        let mut n = Noise::new(3);
        let v: Vec<C32> = (0..60000)
            .map(|_| C32::new(n.gauss() as f32 * 1e6, n.gauss() as f32))
            .collect();
        rx.process(&v, &mut out);
        let _ = rx.status();
    }
    assert!(ils_is_localizer(110.3) && ils_is_localizer(108.15) && !ils_is_localizer(108.2));
    assert!(!ils_is_localizer(113.1));
}
