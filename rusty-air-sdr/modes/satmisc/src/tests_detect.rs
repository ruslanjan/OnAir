// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The detector modes against their own test signals (simulated only).

use crate::common::Rng;
use crate::detect::SatDetectRx;
use crate::detect_gen::{OrbitCarrier, SatDetectGen};
use crate::orbit::{Observer, Sat, look_at, parse_tles};
use crate::systems::{self, Method, SatSystem};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

fn run_with(rx: &mut SatDetectRx, g: &mut SatDetectGen, secs: f64, block: usize) -> Vec<Decode> {
    let total = (secs * g.rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        dec.append(&mut out.decodes);
        done += n;
    }
    dec
}

fn setup(sys: &'static SatSystem, snr: f64, on: bool) -> (SatDetectRx, SatDetectGen) {
    let mut rx = SatDetectRx::new(sys);
    rx.set_tuning(sys.def_mhz * 1e6, 0.0);
    let mut g = SatDetectGen::new(sys);
    g.snr_db = snr;
    g.on = on;
    (rx, g)
}

const CARRIERS: [&SatSystem; 6] = [
    &systems::ZOMBIE,
    &systems::WHATSAT,
    &systems::TDRS,
    &systems::CSS,
    &systems::TSIKADA,
    &systems::ISS,
];
const CHANNELS: [&SatSystem; 4] = [
    &systems::UHFSATCOM,
    &systems::GMR1,
    &systems::GONETS,
    &systems::TIANTONG,
];

#[test]
fn carriers_found_in_every_carrier_mode() {
    for sys in CARRIERS {
        let (mut rx, mut g) = setup(sys, 18.0, true);
        let d = run_with(&mut rx, &mut g, 7.0, 16384);
        let lines = rx.current_lines();
        assert!(!lines.is_empty(), "{}: no carrier", sys.id);
        let l = &lines[0];
        // the S curve is near +2960 Hz of the 20 kHz offset over the first seconds
        assert!(
            (l.offset_hz - 22960.0).abs() < 60.0,
            "{}: offset {}",
            sys.id,
            l.offset_hz
        );
        assert_eq!(
            d.iter()
                .filter(|d| d.summary.starts_with("Carrier at"))
                .count(),
            1,
            "{}: {:?}",
            sys.id,
            d
        );
    }
}

#[test]
fn carrier_named_from_its_channel_and_noise_gives_none() {
    let (mut rx, mut g) = setup(&systems::TSIKADA, 30.0, true);
    g.offset_hz = 1500.0;
    run_with(&mut rx, &mut g, 7.0, 16384);
    let l = rx.current_lines();
    assert!(
        !l.is_empty() && l[0].channel == "Tsikada / Parus 150 MHz",
        "{l:?}"
    );
    assert!(rx.status().locked);

    let (mut rx, mut g) = setup(&systems::TSIKADA, 30.0, false);
    let d = run_with(&mut rx, &mut g, 10.0, 16384);
    assert!(
        rx.current_lines().is_empty() && d.is_empty(),
        "false carriers {:?}",
        rx.current_lines()
    );
}

#[test]
fn carrier_snr_threshold() {
    // 12 dB in 1 kHz (about 41 dB-Hz) is still found; 6 dB is not required
    let (mut rx, mut g) = setup(&systems::ZOMBIE, 12.0, true);
    run_with(&mut rx, &mut g, 7.0, 16384);
    assert!(!rx.current_lines().is_empty(), "missed at 12 dB");
}

#[test]
fn channels_found_in_every_channel_mode() {
    for sys in CHANNELS {
        let (mut rx, mut g) = setup(sys, 30.0, true);
        let d = run_with(&mut rx, &mut g, 3.0, 65536);
        let c = rx.current_channels();
        assert!(
            c.len() >= 3 && c.len() < 12,
            "{}: {} channels {:?}",
            sys.id,
            c.len(),
            c
        );
        // the three generated channels sit at +3, -7 and +12 channel widths (the 800 Hz wobble keeps them inside)
        for k in [3.0, -7.0, 12.0] {
            let want = k * sys.channel_hz;
            assert!(
                c.iter()
                    .any(|x| (x.offset_hz - want).abs() <= sys.channel_hz),
                "{}: no channel near {want}: {c:?}",
                sys.id
            );
        }
        assert!(
            d.len() >= 3 && d.len() < 12,
            "{}: {} decodes",
            sys.id,
            d.len()
        );
        // a frequency offset moves them all
        let (mut rx, mut g) = setup(sys, 30.0, true);
        g.offset_hz = 2.0 * sys.channel_hz;
        run_with(&mut rx, &mut g, 2.0, 65536);
        let c = rx.current_channels();
        assert!(
            c.iter()
                .any(|x| (x.offset_hz - 5.0 * sys.channel_hz).abs() <= sys.channel_hz),
            "{}: offset {c:?}",
            sys.id
        );
    }
    let (mut rx, mut g) = setup(&systems::UHFSATCOM, 30.0, false);
    run_with(&mut rx, &mut g, 2.0, 65536);
    assert!(
        rx.current_channels().len() < 5,
        "false channels {:?}",
        rx.current_channels()
    );
}

#[test]
fn starlink_frame_gap() {
    let (mut rx, mut g) = setup(&systems::STARLINK, 3.0, true);
    let d = run_with(&mut rx, &mut g, 2.0, 65536);
    let f = rx.frame_state();
    assert!(f.detected, "not detected: level {}", f.level_db);
    assert!(
        (f.measured_hz - 750.0).abs() < 0.1,
        "rate {}",
        f.measured_hz
    );
    assert_eq!(d.len(), 1);
    // a 40 ppm sample clock error
    let (mut rx, mut g) = setup(&systems::STARLINK, 3.0, true);
    g.clock_ppm = 40.0;
    run_with(&mut rx, &mut g, 2.0, 65536);
    assert!(
        rx.frame_state().detected,
        "clock offset: level {}",
        rx.frame_state().level_db
    );
    let (mut rx, mut g) = setup(&systems::STARLINK, 3.0, false);
    let d = run_with(&mut rx, &mut g, 2.0, 65536);
    assert!(
        !rx.frame_state().detected && d.is_empty(),
        "noise: level {}",
        rx.frame_state().level_db
    );
}

#[test]
fn oneweb_repeated_sequence() {
    for snr in [0.0, -5.0] {
        let (mut rx, mut g) = setup(&systems::ONEWEB, snr, true);
        let d = run_with(&mut rx, &mut g, 1.0, 65536);
        assert!(
            rx.frame_state().detected,
            "{snr} dB: level {}",
            rx.frame_state().level_db
        );
        assert_eq!(d.len(), 1);
    }
    let (mut rx, mut g) = setup(&systems::ONEWEB, 0.0, true);
    g.clock_ppm = 50.0;
    run_with(&mut rx, &mut g, 1.0, 65536);
    assert!(
        rx.frame_state().detected,
        "clock offset: level {}",
        rx.frame_state().level_db
    );
    let (mut rx, mut g) = setup(&systems::ONEWEB, 0.0, false);
    run_with(&mut rx, &mut g, 1.0, 65536);
    assert!(
        !rx.frame_state().detected,
        "noise: level {}",
        rx.frame_state().level_db
    );
}

#[test]
fn block_sizes_give_the_same_decodes() {
    for (sys, secs) in [
        (&systems::TSIKADA, 6.0),
        (&systems::ONEWEB, 0.5),
        (&systems::GONETS, 1.2),
    ] {
        let mut all = Vec::new();
        for block in [1usize, 37, 4096] {
            let (mut rx, mut g) = setup(sys, 25.0, true);
            if sys.method == Method::RepeatSeq {
                g.snr_db = 0.0;
            }
            let d: Vec<String> = run_with(&mut rx, &mut g, secs, block)
                .into_iter()
                .map(|d| d.summary)
                .collect();
            all.push(d);
        }
        assert!(!all[0].is_empty(), "{}: nothing", sys.id);
        assert_eq!(all[0], all[1], "{}", sys.id);
        assert_eq!(all[0], all[2], "{}", sys.id);
    }
}

#[test]
fn bad_input_never_panics() {
    for m in crate::MODES {
        let mut rx = (m.receiver)();
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut r = Rng::new(5);
        let junk: Vec<Complex32> = (0..300_000)
            .map(|i| match i % 7 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
                2 => Complex32::new(1e30, -1e30),
                _ => r.cgauss(1.0),
            })
            .collect();
        rx.process(&junk, &mut out);
        rx.reset();
        rx.process(&junk[..1000], &mut out);
        let _ = rx.status();
        assert!(rx.set_param("threshold_db", "NaN").is_err());
        assert!(rx.set_param("nope", "1").is_err());
        rx.set_tuning(f64::NAN, 0.0);
        rx.process(&junk[..5000], &mut out);
        let _ = rx.params();
    }
}

#[test]
fn tle_text_parses() {
    let t = "ISS (ZARYA)\n\
1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927\n\
2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537\n\
garbage\n1 bad\n2 bad\n";
    let s = parse_tles(t);
    assert_eq!(s.len(), 1);
    assert_eq!(s[0].name, "ISS (ZARYA)");
    assert_eq!(s[0].norad, 25544);
    assert!(parse_tles("").is_empty());
}

/// A pass of one of a synthetic catalogue, its carrier generated from the predicted Doppler, named by the receiver.
#[test]
fn what_satellite_names_the_carrier() {
    let epoch = 1_796_000_000.0; // late 2026
    let obs = Observer {
        lat_deg: 54.7,
        lon_deg: 25.3,
        alt_km: 0.1,
    };
    let mut r = Rng::new(9);
    let cat: Vec<Sat> = (0..300)
        .filter_map(|i| {
            Sat::synthetic(
                &format!("SAT {}", 40000 + i),
                40000 + i,
                epoch,
                50.0 + 50.0 * r.uniform(),
                360.0 * r.uniform(),
                0.001,
                90.0,
                360.0 * r.uniform(),
                13.5 + 2.0 * r.uniform(),
            )
        })
        .collect();
    assert!(cat.len() > 250);
    // a satellite high in the sky within a day of the epoch, and the time of its closest approach
    let mut pick = None;
    'find: for s in cat.iter().step_by(7) {
        let mut t = epoch + 3600.0;
        while t < epoch + 86400.0 {
            if look_at(s, &obs, t).is_some_and(|l| l.el_deg > 45.0) {
                pick = Some((s.clone(), t));
                break 'find;
            }
            t += 20.0;
        }
    }
    let (sat, tca) = pick.expect("no pass");
    let sys = &systems::WHATSAT;
    let mut rx = SatDetectRx::new(sys);
    rx.set_tuning(437.5e6, 0.0);
    let start = tca - 25.0;
    rx.set_start_utc(start);
    rx.set_satellites(cat.clone(), obs);
    let mut g = SatDetectGen::new(sys);
    g.snr_db = 25.0;
    g.offset_hz = 1200.0; // transmitter and radio error, unknown to the receiver
    g.orbit = Some(OrbitCarrier {
        sat: sat.clone(),
        observer: obs,
        start_unix: start,
        ref_hz: 437.5e6,
    });
    let d = run_with(&mut rx, &mut g, 52.0, 65536);
    let id: Vec<&Decode> = d.iter().filter(|d| d.summary.contains(" is ")).collect();
    assert!(
        !id.is_empty(),
        "not identified: {:?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    assert!(
        id[0].summary.contains(&format!("NORAD {}", sat.norad)),
        "{} wanted {}",
        id[0].summary,
        sat.norad
    );
    let l = rx.current_lines();
    assert_eq!(l[0].norad, sat.norad);
}

#[test]
fn every_mode_generator_through_its_receiver() {
    for m in crate::MODES {
        let mut rx = (m.receiver)();
        let mut g = m.generator.expect("generator")();
        rx.set_tuning(m.info.default_frequency, 0.0);
        let n = (0.2 * m.info.sample_rate) as usize;
        let mut buf = vec![Complex32::new(0.0, 0.0); n];
        g.generate(&mut buf);
        let mut out = RxOutput::default();
        rx.process(&buf, &mut out);
        assert!(!out.tables.is_empty(), "{}", m.info.id);
        assert!(rusty_air_sdr_core::GROUPS.contains(&m.info.group));
    }
}
