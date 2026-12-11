// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

#[test]
fn pass_fit() {
    let o = Orbit {
        h_km: 550.0,
        beta_deg: 12.0,
        f0: 437.5e6,
        tca: 300.0,
    };
    let mut ts = 300.0;
    while o.elevation_deg(ts) > 3.0 {
        ts -= 1.0;
    }
    let mut te = 300.0;
    while o.elevation_deg(te) > 3.0 {
        te += 1.0;
    }
    assert!(ts > 0.0);
    // beacon amplitude 0.1 against noise fs / 10^4.5: C/N0 25 dB-Hz
    let x = pass_signal(&o, RATE, te + 40.0, 300.0, RATE / 10f64.powf(4.5), 7);
    let mut rx = receiver();
    rx.set_tuning(437.5e6, 0.0);
    let out = run(rx.as_mut(), &x, 4096);
    let mut steep: f64 = 0.0;
    let mut tt = ts;
    while tt < te {
        steep = steep.max((o.doppler(tt + 0.25) - o.doppler(tt)).abs() / 0.25);
        tt += 0.25;
    }
    let ev = last_table(&out, "-events").unwrap();
    let pass = ev
        .rows
        .iter()
        .find(|r| r[1] == "Pass" && r[2].starts_with("TCA"))
        .expect("pass");
    let tca: f64 = pass[2][4..].trim_end_matches(" s").parse().unwrap();
    assert!((tca - 300.0).abs() < 3.0, "tca {tca}");
    let txt = &pass[3];
    let fc: f64 = txt
        .split("carrier ")
        .nth(1)
        .unwrap()
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!((fc - 300.0).abs() < 40.0, "fc {fc}");
    let sl: f64 = txt
        .split("steepest ")
        .nth(1)
        .unwrap()
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!((sl - steep).abs() < 0.15 * steep, "slope {sl} want {steep}");
}

#[test]
fn short_pass_noise_blocks() {
    let mut r = Rng::new(3);
    let sg = (RATE / 10f64.powf(6.0) / 2.0).sqrt();
    let mut ph = 0f64;
    let x: Vec<C32> = (0..(RATE * 60.0) as usize)
        .map(|i| {
            let t = i as f64 / RATE;
            ph += 2.0 * PI * 2000.0 / RATE;
            let v = if (10.0..24.0).contains(&t) {
                C32::new(ph.cos() as f32, ph.sin() as f32) * 0.1
            } else {
                C32::default()
            };
            v + r.cnoise(sg)
        })
        .collect();
    let o = run(receiver().as_mut(), &x, 4096);
    let n = o.text.iter().filter(|t| t.text.contains(" Pass ")).count();
    assert_eq!(n, 2, "{:?}", o.text);
    let b = run(receiver().as_mut(), &x, 37);
    assert_eq!(events(&o), events(&b));
    let mut z = vec![C32::default(); (RATE * 120.0) as usize];
    add_noise(&mut z, 1.0, 3);
    assert!(run(receiver().as_mut(), &z, 4096).text.is_empty());
    robustness(receiver(), RATE);
}
