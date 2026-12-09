// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn run(rx: &mut AirbandRx, g: &mut AirbandGen, secs: f64, block: usize) -> (Vec<Decode>, usize) {
    let mut out = RxOutput::default();
    let mut v = Vec::new();
    let mut buf = vec![C32::default(); block];
    let mut done = 0;
    let mut audio = 0;
    while done < (secs * RATE) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        v.append(&mut out.decodes);
        if let Some(a) = &out.audio {
            audio += a.samples.len();
        }
        done += block;
    }
    (v, audio)
}

#[test]
fn names_and_parsing() {
    assert_eq!(channel_name(118.7e6, false), "118.700");
    assert_eq!(channel_name(118.7e6 + CH833, true), "118.710");
    assert_eq!(parse_channel("118.705"), Some((118.7e6, true)));
    assert_eq!(parse_channel("118.700"), Some((118.7e6, false)));
    assert_eq!(parse_channel("243.000"), Some((243e6, false)));
    assert_eq!(parse_channel("118.720"), None);
    assert_eq!(parse_channel("150.0"), None);
    assert_eq!(parse_channel("nan"), None);
    assert!(parse_channel("118.70833").is_some());
}

fn count(d: &[Decode], ch: &str) -> usize {
    d.iter()
        .filter(|x| x.fields.iter().any(|f| f.0 == "channel" && f.1 == ch))
        .count()
}

#[test]
fn listed_channels_open_and_close() {
    for (snr, cfo) in [(25.0, 0.0), (12.0, 2500.0)] {
        let layout = test_layout();
        let mut g = AirbandGen::new(layout.clone(), snr, cfo, 2);
        let mut rx = AirbandRx::new();
        rx.set_param("auto", "false").unwrap();
        rx.set_param("channels", &layout_channels(&layout, DEFAULT_DIAL))
            .unwrap();
        let (d, audio) = run(&mut rx, &mut g, 12.5, 8192);
        // tower: on at 0.5, 6.5 (ends 3.0, 9.0); approach 2.0, 7.0 (ends 3.8, 8.8); ground 4.0, 11.0 (ends 6.0);
        // tone 1.0, 5.0, 9.0 (ends 2, 6, 10)
        let s: Vec<&String> = d.iter().map(|x| &x.summary).collect();
        assert_eq!(count(&d, "118.700"), 2, "snr {snr} cfo {cfo}: {s:?}");
        assert_eq!(count(&d, "118.710"), 2, "snr {snr} cfo {cfo}: {s:?}");
        assert_eq!(count(&d, "118.950"), 1, "snr {snr} cfo {cfo}: {s:?}");
        assert_eq!(count(&d, "118.890"), 3, "snr {snr} cfo {cfo}: {s:?}");
        assert_eq!(count(&d, "118.400"), 0, "ATIS never closes: {s:?}");
        let tower = d.iter().find(|x| x.summary.starts_with("118.700")).unwrap();
        let dur: f64 = tower
            .fields
            .iter()
            .find(|f| f.0 == "duration_s")
            .unwrap()
            .1
            .parse()
            .unwrap();
        assert!((dur - 2.5).abs() < 0.3, "tower length {dur}");
        assert!(audio > (10.0 * 48_000.0) as usize, "audio {audio}");
    }
}

#[test]
fn band_watch_finds_carriers() {
    let mut g = AirbandGen::new(test_layout(), 25.0, 0.0, 3);
    let mut rx = AirbandRx::new();
    let (d, _) = run(&mut rx, &mut g, 12.5, 8192);
    let names: Vec<String> = rx.channels().into_iter().map(|c| c.0).collect();
    for want in ["118.400", "118.950"] {
        assert!(
            names.iter().any(|n| n == want),
            "{want} not found: {names:?}"
        );
    }
    assert!(
        count(&d, "118.950") >= 1,
        "{:?}",
        d.iter().map(|x| &x.summary).collect::<Vec<_>>()
    );
}

#[test]
fn two_carriers_flagged() {
    let layout = vec![
        GenChannel {
            period: 4.0,
            on: 2.0,
            phase: 0.3,
            ..Default::default()
        },
        GenChannel {
            cfo_hz: 1500.0,
            level_db: -3.0,
            period: 4.0,
            on: 1.5,
            phase: 0.6,
            ..Default::default()
        },
    ];
    let mut g = AirbandGen::new(layout, 25.0, 0.0, 5);
    let mut rx = AirbandRx::new();
    rx.set_param("auto", "false").unwrap();
    rx.set_param("channels", "118.700").unwrap();
    let (d, _) = run(&mut rx, &mut g, 3.0, 8192);
    assert_eq!(d.len(), 1);
    assert!(d[0].summary.contains("two carriers"), "{}", d[0].summary);
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let layout = vec![GenChannel {
            period: 2.0,
            on: 0.8,
            phase: 0.2,
            ..Default::default()
        }];
        let mut g = AirbandGen::new(layout.clone(), 25.0, 0.0, 1);
        let mut rx = AirbandRx::new();
        rx.set_param("auto", "false").unwrap();
        rx.set_param("channels", "118.700").unwrap();
        let (d, _) = run(&mut rx, &mut g, 2.5, b);
        res.push(d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>());
    }
    assert_eq!(res[0].len(), 1, "{:?}", res[0]);
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn noise_and_bad_input() {
    let mut rx = AirbandRx::new();
    rx.set_param("channels", "118.700, 118.725 Tower").unwrap();
    assert!(rx.set_param("channels", "99.1").is_err());
    assert!(rx.set_param("squelch", "100").is_err());
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 5000], &mut out);
    let mut n = Noise::new(4);
    let v: Vec<C32> = (0..(2.0 * RATE) as usize)
        .map(|_| C32::new(n.gauss() as f32 * 0.01, n.gauss() as f32 * 0.01))
        .collect();
    rx.process(&v, &mut out);
    assert!(out.decodes.is_empty());
    assert!(rx.channels().iter().all(|c| !c.1), "noise opened a channel");
}
