// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Orbcomm receiver against the test transmitter (port of `tests/orbcomm/test_orbcomm_rx.cpp`).

use super::rx::{DecState, OrbcommRx};
use super::tx::{OrbcommGen, SignalConfig, gen_orbit};
use super::*;
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

struct Run {
    rx: OrbcommRx,
    g: OrbcommGen,
    decodes: Vec<Decode>,
    text: String,
}

fn run(c: SignalConfig, secs: f64, center: f64, max_ch: usize, block: usize) -> Run {
    let mut g = OrbcommGen::new(c.clone());
    let mut rx = OrbcommRx::new(c.sample_rate);
    rx.set_tuning(center, 0.0);
    rx.set_max_channels(max_ch);
    let total = (secs * c.sample_rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let (mut decodes, mut text) = (Vec::new(), String::new());
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.append(&mut out.decodes);
        for t in &out.text {
            text += &t.text;
        }
        done += n;
    }
    Run {
        rx,
        g,
        decodes,
        text,
    }
}

fn base(fs: f64) -> SignalConfig {
    let mut c = SignalConfig {
        sample_rate: fs,
        channels: 1,
        snr_db: 18.0,
        ..SignalConfig::default()
    };
    c.ch[0].doppler_hz = 1200.0;
    c.ch[1].doppler_hz = -2100.0;
    c
}

#[test]
fn format_helpers() {
    let mut p = [0u8; PKT_BYTES];
    p[0] = 0x1F;
    pack_ephemeris(&mut p, -4123.5, 5021.25, 2999.0, 1234);
    fletcher_set(&mut p);
    assert!(fletcher_ok(&p));
    p[5] ^= 4;
    assert!(!fletcher_ok(&p));
    p[5] ^= 4;
    let (x, y, z, s) = unpack_ephemeris(&p);
    assert!(
        (x + 4123.5).abs() < 0.02
            && (y - 5021.25).abs() < 0.02
            && (z - 2999.0).abs() < 0.02
            && s == 1234
    );
    let (la, lo, h) = ecef_to_geo(6378.137 + 775.0, 0.0, 0.0);
    assert!(la.abs() < 1e-6 && lo.abs() < 1e-6 && (h - 775.0).abs() < 1e-3);
    assert!((raster_hz(137.2881e6) - 137.2875e6).abs() < 1.0);
    assert_eq!(type_of(0x99), PktType::Other);
}

#[test]
fn clean_downlink_every_packet() {
    let c = base(250e3);
    let r = run(c.clone(), 8.0, 137.275e6, 2, 8192);
    let ch = r.rx.channels();
    let a = ch.iter().find(|x| x.sat == 23).expect("satellite 23");
    assert_eq!(a.state, DecState::Locked);
    assert!(
        (a.doppler_hz - 1200.0).abs() < 15.0,
        "Doppler {}",
        a.doppler_hz
    );
    assert!((a.freq_hz - (137.25e6 + 1200.0)).abs() < 15.0);
    let (ok, bad) = r.rx.blocks();
    assert!(
        ok + 200 >= r.g.packets_sent(0) && bad == 0,
        "{ok} of {} ({bad} bad)",
        r.g.packets_sent(0)
    );
    let s = &r.rx.sats()[&23];
    assert!(s.has_pos && s.has_elements);
    let (x, y, z, _) = gen_orbit(&c.ch[0], c.start_sec + s.pos_time);
    let (la, lo, h) = ecef_to_geo(x, y, z);
    assert!(
        (la - s.lat).abs() < 0.2
            && ((lo - s.lon + 540.0) % 360.0 - 180.0).abs() < 0.2
            && (h - s.alt_km).abs() < 2.0
    );
    assert!((s.incl_deg - 45.0).abs() < 0.01 && s.period_min > 99.0 && s.period_min < 102.0);
    assert!(!s.downlinks_mhz.is_empty() && !s.uplinks_mhz.is_empty());
    for t in [
        PktType::Message,
        PktType::Uplink,
        PktType::Downlink,
        PktType::Ephemeris,
        PktType::Elements,
        PktType::Network,
        PktType::Fill,
        PktType::Sync,
    ] {
        assert!(r.rx.type_count(t) > 0, "{t:?}");
    }
    assert!(r.rx.messages() >= 5);
    assert!(
        r.decodes
            .iter()
            .any(|d| d.summary.contains("FROM SAT 23 HELLO"))
    );
    assert!(r.decodes.iter().any(|d| d.position.is_some()));
    assert!(r.text.contains("complete: TEST"));
}

#[test]
fn two_downlinks_with_doppler_ramp_at_1_msps() {
    let mut c = base(1e6);
    c.channels = 2;
    c.ch[0].doppler_hz = -4000.0;
    c.ch[0].doppler_end_hz = 4000.0;
    c.ch[0].ramp_sec = 20.0;
    c.ch[1].doppler_hz = 3000.0;
    c.ch[1].doppler_end_hz = -3000.0;
    c.ch[1].ramp_sec = 20.0;
    let secs = 12.0;
    let r = run(c, secs, 137.275e6, 2, 8192);
    let ch = r.rx.channels();
    for (k, sat) in [(0usize, 23), (1, 41)] {
        let a = ch
            .iter()
            .find(|x| x.sat == sat)
            .unwrap_or_else(|| panic!("sat {sat}: {ch:?}"));
        assert_eq!(a.state, DecState::Locked);
        let want = r.g.doppler_at(k, secs);
        assert!(
            (a.doppler_hz - want).abs() < 40.0,
            "sat {sat}: {} vs {want}",
            a.doppler_hz
        );
        let s = &r.rx.sats()[&sat];
        assert!(
            s.packets + 200 > r.g.packets_sent(k),
            "sat {sat}: {} of {}",
            s.packets,
            r.g.packets_sent(k)
        );
    }
    assert!(r.rx.blocks().1 < 20);
}

#[test]
fn one_decoder_takes_one_of_two() {
    let mut c = base(250e3);
    c.channels = 2;
    c.ch[1].offset_hz = -25e3 + 37.5e3;
    let r = run(c, 6.0, 137.275e6, 1, 8192);
    let active =
        r.rx.channels()
            .iter()
            .filter(|c| c.state != DecState::Free)
            .count();
    assert!(
        active == 1 && r.rx.blocks().0 > 150,
        "{active} active, {:?}",
        r.rx.blocks()
    );
}

#[test]
fn noise_near_threshold() {
    let mut c = base(250e3);
    c.snr_db = 10.0;
    let r = run(c, 12.0, 137.275e6, 2, 8192);
    let share = r.rx.blocks().0 as f64 / r.g.packets_sent(0).max(1) as f64;
    assert!(share > 0.7, "{share}");
}

#[test]
fn clock_offset_and_carrier_offset() {
    let mut c = base(250e3);
    c.clock_ppm = 150.0;
    c.ch[0].doppler_hz = -3700.0;
    let r = run(c, 10.0, 137.275e6, 2, 8192);
    let ch = r.rx.channels();
    let a = ch.iter().find(|x| x.sat == 23).expect("sat 23");
    assert_eq!(a.state, DecState::Locked);
    let (ok, bad) = r.rx.blocks();
    assert!(ok + 200 >= r.g.packets_sent(0) && bad == 0);
    assert!((a.clock_ppm - 150.0).abs() < 60.0, "clock {}", a.clock_ppm);
}

#[test]
fn broken_checksums_counted_never_decoded() {
    let mut c = base(250e3);
    c.bad_fraction = 0.10;
    let r = run(c, 12.0, 137.275e6, 2, 8192);
    let (ok, bad) = r.rx.blocks();
    let seen = (ok + bad) as f64 / (r.g.packets_sent(0) - 150) as f64;
    let bad_share = bad as f64 / (ok + bad).max(1) as f64;
    assert!(
        seen > 0.85 && (bad_share - 0.10).abs() < 0.03,
        "seen {seen} bad {bad_share}"
    );
    assert!(
        r.rx.channels()
            .iter()
            .any(|x| x.sat == 23 && x.state == DecState::Locked)
    );
    for d in &r.decodes {
        if d.summary.contains("message") {
            assert!(d.summary.contains("FROM SAT 23 HELLO"), "{}", d.summary);
        }
    }
}

#[test]
fn noise_only_claims_nothing() {
    let mut c = base(250e3);
    c.snr_db = -40.0;
    let r = run(c, 5.0, 137.275e6, 2, 8192);
    assert!(r.rx.blocks().0 == 0 && r.rx.sats().is_empty() && r.decodes.is_empty());
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let mut all = Vec::new();
    for block in [1usize, 37, 4096] {
        let r = run(base(250e3), 4.0, 137.275e6, 2, block);
        all.push(r.decodes.into_iter().map(|d| d.summary).collect::<Vec<_>>());
    }
    assert!(all[0].len() >= 3, "{:?}", all[0]);
    assert_eq!(all[0], all[1]);
    assert_eq!(all[0], all[2]);
}

#[test]
fn bad_input_never_panics() {
    let mut rx = OrbcommRx::new(1e6);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = crate::common::Rng::new(3);
    let x: Vec<Complex32> = (0..1_200_000)
        .map(|i| match i % 11 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(1e38, -1e38),
            _ => r.cgauss(1.0),
        })
        .collect();
    rx.process(&x, &mut out);
    assert!(rx.set_param("max_channels", "3").is_err());
    rx.set_tuning(f64::INFINITY, 0.0);
    rx.reset();
    rx.process(&x[..10000], &mut out);
    let _ = OrbcommRx::new(f64::NAN);
}

#[test]
fn mode_test_signal_decodes() {
    let m = crate::MODES
        .iter()
        .find(|m| m.info.id.0 == "orbcomm")
        .expect("mode");
    let mut rx = (m.receiver)();
    let mut g = (m.generator.expect("gen"))();
    rx.set_tuning(m.info.default_frequency, 0.0);
    let mut buf = vec![Complex32::new(0.0, 0.0); 65536];
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    for _ in 0..(4.0 * m.info.sample_rate / 65536.0) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        d.append(&mut out.decodes);
    }
    for sat in [23, 41] {
        assert!(
            d.iter()
                .any(|x| x.summary.contains(&format!("{sat} message"))),
            "sat {sat}: {:?}",
            d
        );
    }
}
