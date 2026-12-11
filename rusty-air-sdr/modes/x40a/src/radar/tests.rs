// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn run_plan(plan: RadarPlan, sec: f64, block: usize) -> rusty_air_sdr_core::RxOutput {
    let mut g = RadarGen::new(plan, RATE, 5);
    let mut rx = receiver();
    let mut all = rusty_air_sdr_core::RxOutput::default();
    let n = (RATE * sec) as usize;
    let mut done = 0;
    let mut buf = vec![C32::default(); block];
    while done < n {
        let m = block.min(n - done);
        for v in buf[..m].iter_mut() {
            *v = g.sample();
        }
        let mut o = rusty_air_sdr_core::RxOutput::default();
        rx.process(&buf[..m], &mut o);
        all.tables.append(&mut o.tables);
        all.text.append(&mut o.text);
        done += m;
    }
    all
}

#[test]
fn constant_and_stagger() {
    let o = run_plan(
        RadarPlan {
            offset_hz: 120e3,
            pw: 3e-6,
            ..RadarPlan::default()
        },
        5.0,
        8192,
    );
    assert_eq!(fact(&o, "PRI type"), "constant PRI");
    let pri = fact_num(&o, "PRI");
    assert!((pri - 1000.0).abs() < 2.0, "{pri}");
    let pw = fact_num(&o, "pulse width (half power)");
    assert!((pw - 3.0).abs() < 0.4, "{pw}");
    let f = fact_num(&o, "frequency inside the pulse");
    assert!((f - 120.0).abs() < 15.0, "{f}");
    let o = run_plan(
        RadarPlan {
            pri: vec![900e-6, 1000e-6, 1150e-6],
            ..RadarPlan::default()
        },
        5.0,
        8192,
    );
    assert_eq!(fact(&o, "PRI type"), "staggered PRI, 3 positions");
    let o = run_plan(
        RadarPlan {
            jitter: 0.08,
            ..RadarPlan::default()
        },
        5.0,
        8192,
    );
    assert_eq!(fact(&o, "PRI type"), "jittered PRI");
}

#[test]
fn scan_period() {
    let o = run_plan(
        RadarPlan {
            pri: vec![500e-6],
            scan_sec: 2.4,
            lobe_sec: 0.05,
            snr_db: 30.0,
            ..RadarPlan::default()
        },
        16.0,
        8192,
    );
    let s = fact_num(&o, "antenna scan");
    assert!((s - 2.4).abs() < 0.1, "{s}: {}", fact(&o, "antenna scan"));
}

#[test]
fn blocks_noise_robust() {
    let a = run_plan(RadarPlan::default(), 4.0, 37);
    let b = run_plan(RadarPlan::default(), 4.0, 4096);
    assert_eq!(fact(&a, "PRI"), fact(&b, "PRI"));
    assert_eq!(events(&a), events(&b));
    let o = run_plan(
        RadarPlan {
            snr_db: -100.0,
            ..RadarPlan::default()
        },
        6.0,
        8192,
    );
    assert!(o.text.is_empty(), "{:?}", o.text);
    robustness(receiver(), RATE);
}
