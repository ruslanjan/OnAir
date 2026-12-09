// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the meteor scatter mode, after core tests/mscatter/test_mscatter_dsp.cpp: pings of the test signal against its own
//! list (start, Doppler, peak, duration, type), bursts rejected, no pings in noise or without a beacon, a beacon off the centre,
//! other rates, block sizes, bad input, counts, showers and the CSV line.

use super::*;

const T0: i64 = 1_767_225_600; // 2026-01-01 00:00:00 UTC

fn base(rate: f64) -> GenConfig {
    GenConfig {
        rate,
        snr_db: Some(40.0),
        carrier_hz: 420.0,
        amp: 0.15,
        mean_gap_s: 0.0,
        ..GenConfig::default()
    }
}

fn tp(start_s: f64, dur_s: f64, doppler_hz: f64, peak_snr_db: f64, overdense: bool) -> TruePing {
    TruePing {
        start_s,
        dur_s,
        doppler_hz,
        peak_snr_db,
        overdense,
    }
}

/// Feeds secs of the generator (its frequency moved by mix_hz) to a receiver at the generator's rate; the decodes and the receiver.
fn run(c: GenConfig, secs: f64, block: usize, mix_hz: f64) -> (Vec<Decode>, MscatterRx) {
    let rate = c.rate;
    let mut g = MscatterGen::new(c);
    let mut rx = MscatterRx::new(rate);
    rx.start_utc = Some(T0);
    let total = (secs * rate) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut done = 0;
    let w = 2.0 * PI * mix_hz / rate;
    let mut ph = 0.0f64;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        if mix_hz != 0.0 {
            for v in buf[..n].iter_mut() {
                *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
                ph = (ph + w) % (2.0 * PI);
            }
        }
        out.clear();
        rx.process(&buf[..n], &mut out);
        for i in &out.images {
            assert!(i.is_valid());
        }
        dec.append(&mut out.decodes);
        done += n;
    }
    (dec, rx)
}

fn pings(rx: &MscatterRx) -> Vec<RawPing> {
    rx.pings().iter().rev().map(|p| p.raw.clone()).collect()
}

#[test]
fn helpers() {
    assert_eq!(dsp::decimation(240_000.0, 12_000.0), 20);
    assert_eq!(dsp::decimation(2e6, 12_000.0), 167);
    assert_eq!(dsp::decimation(12_000.0, 12_000.0), 1);
    assert_eq!(dsp::decimation(240_000.0, 6000.0), 40);
    assert_eq!(dsp::decimation(24_000.0, 48_000.0), 1);
    assert!((dsp::cic_noise_gain(1) - 1.0).abs() < 1e-9);
    let g = dsp::cic_noise_gain(20);
    assert!(g > 0.02 && g < 0.06, "{g}");
    assert_eq!(dsp::clamp_fft(2048), 2048);
    assert_eq!(dsp::clamp_fft(100), 1024);
    assert_eq!(dsp::clamp_fft(5000), 4096);
    assert_eq!(dsp::clamp_fft(99_999), 8192);
    assert_eq!(dsp::hop_for(2048), dsp::HOP);
    assert_eq!(dsp::hop_for(1024), 128);
    assert_eq!(dsp::hop_for(8192), 1024);
    assert_eq!(dsp::clamp_bandwidth_hz(1.0), 3000.0);
    assert_eq!(dsp::clamp_bandwidth_hz(12_000.0), 12_000.0);
    assert_eq!(dsp::clamp_bandwidth_hz(1e6), 48_000.0);
    assert_eq!(dsp::wf_half_bins(2048), 85);
    assert_eq!(dsp::wf_half_bins(4096), 170);
    assert_eq!(dsp::wf_bins_per_column(2048), 2.0);
    assert_eq!(dsp::guard_bins(2048), dsp::GUARD_BINS);
    assert_eq!(dsp::guard_bins(8192), 12);
    assert_eq!(dsp::guard_bins(1024), 2);
}

#[test]
fn known_pings_with_bursts() {
    // the C++ scenario at 240 ksps; the beacon 40 dB over the noise in 100 Hz, moved 37.5 Hz by a mixer
    let mut c = base(240_000.0);
    let fixed = vec![
        tp(8.0, 0.6, 120.0, 25.0, false),
        tp(14.0, 1.0, -60.0, 20.0, false),
        tp(20.0, 3.0, 200.0, 30.0, true),
        tp(28.0, 0.4, -220.0, 18.0, false),
    ];
    c.fixed = Some(fixed.clone());
    c.interference = true;
    let (dec, rx) = run(c, 40.0, 65_536, 37.5);
    let d = rx.detector();
    assert!(
        d.beacon_found() && (d.beacon_hz() - 457.5).abs() < 8.0,
        "beacon {}",
        d.beacon_hz()
    );
    assert!(
        (d.beacon_snr_db() - 52.3).abs() < 3.5,
        "beacon snr {}",
        d.beacon_snr_db()
    );
    let p = pings(&rx);
    assert_eq!(p.len(), 4, "{p:?}");
    assert_eq!(dec.len(), 4);
    assert!(d.rejected() >= 2, "rejected {}", d.rejected());
    for (p, t) in p.iter().zip(&fixed) {
        assert!(
            p.start_s > t.start_s - 0.35 && p.start_s < t.start_s + 0.25,
            "{p:?} {t:?}"
        );
        assert!((p.doppler_hz - t.doppler_hz).abs() < 9.0, "{p:?} {t:?}");
        assert!(
            p.peak_snr_db > t.peak_snr_db - 7.0 && p.peak_snr_db < t.peak_snr_db + 4.0,
            "{p:?} {t:?}"
        );
        assert!(
            p.dur_s > 0.6 * t.dur_s && p.dur_s < 1.8 * t.dur_s + 0.4,
            "{p:?} {t:?}"
        );
        assert_eq!(p.kind, t.overdense as i32, "{p:?}");
        assert!(!p.profile.is_empty() && p.profile.len() <= dsp::PROFILE);
    }
    assert_eq!(
        dec[0]
            .fields
            .iter()
            .find(|f| f.0 == "utc")
            .map(|f| f.1.as_str()),
        Some(crate::util::utc_text(T0 + p[0].start_s.floor() as i64).as_str())
    );
    assert!(rx.csv().lines().count() == 5);
}

#[test]
fn receiver_rate_and_threshold() {
    // the mode's own 48 ksps input; pings 18 .. 26 dB over the bin background (the beacon at 30 dB in 100 Hz)
    let mut c = base(RATE);
    c.snr_db = Some(30.0);
    c.carrier_hz = -1234.0;
    let fixed = vec![
        tp(7.0, 0.7, -140.0, 26.0, false),
        tp(12.0, 0.5, 80.0, 18.0, false),
    ];
    c.fixed = Some(fixed.clone());
    let (_, rx) = run(c, 16.0, 4096, 0.0);
    let p = pings(&rx);
    assert!(rx.detector().beacon_found() && (rx.detector().beacon_hz() + 1234.0).abs() < 8.0);
    assert_eq!(p.len(), 2, "{p:?}");
    for (p, t) in p.iter().zip(&fixed) {
        assert!((p.doppler_hz - t.doppler_hz).abs() < 9.0, "{p:?}");
    }
    assert!(rx.status().locked);
}

#[test]
fn noise_and_beacon_only() {
    let c = base(RATE);
    let (dec, rx) = run(c, 150.0, 8192, 0.0);
    assert!(dec.is_empty(), "{} false pings", dec.len());
    assert!(rx.detector().beacon_found());
}

#[test]
fn no_beacon() {
    let mut c = base(RATE);
    c.carrier_on = false;
    let (dec, rx) = run(c, 40.0, 8192, 0.0);
    assert!(!rx.detector().beacon_found());
    assert!(dec.is_empty());
    assert!(!rx.status().locked);
}

#[test]
fn beacon_off_centre() {
    let mut c = base(240_000.0);
    c.carrier_hz = -3200.0;
    c.fixed = Some(vec![tp(8.0, 0.8, 90.0, 26.0, false)]);
    let (_, rx) = run(c, 14.0, 65_536, 0.0);
    assert!((rx.detector().beacon_hz() + 3200.0).abs() < 8.0);
    let p = pings(&rx);
    assert_eq!(p.len(), 1);
    assert!((p[0].doppler_hz - 90.0).abs() < 9.0);
}

#[test]
fn radio_rate() {
    let mut c = base(2e6);
    c.fixed = Some(vec![tp(7.0, 0.7, -140.0, 28.0, false)]);
    let (_, rx) = run(c, 11.0, 65_536, 0.0);
    let p = pings(&rx);
    assert!(
        rx.detector().beacon_found() && p.len() == 1 && (p[0].doppler_hz + 140.0).abs() < 9.0,
        "{p:?}"
    );
}

#[test]
fn random_pings_of_the_default_signal() {
    let c = GenConfig::default();
    let mut g = MscatterGen::new(c.clone());
    let mut rx = MscatterRx::new(RATE);
    rx.start_utc = Some(T0);
    let mut buf = vec![Complex32::default(); 4800];
    let mut out = RxOutput::default();
    for _ in 0..(60.0 * RATE / 4800.0) as usize {
        g.generate(&mut buf);
        rx.process(&buf, &mut out);
    }
    let truth = g
        .scheduled
        .iter()
        .filter(|p| p.start_s + p.dur_s < 59.0)
        .count();
    let found = rx.pings().len();
    assert!(truth >= 5, "{truth}");
    assert!(
        found as f64 >= 0.8 * truth as f64 && found <= truth + 1,
        "{found} of {truth}"
    );
}

#[test]
fn block_sizes_agree() {
    let mut c = base(RATE);
    c.fixed = Some(vec![
        tp(6.0, 0.6, 120.0, 25.0, false),
        tp(9.0, 2.5, -90.0, 28.0, true),
    ]);
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let (_, rx) = run(c.clone(), 13.0, b, 0.0);
        let p: Vec<String> = pings(&rx)
            .iter()
            .map(|p| {
                format!(
                    "{:.4} {:.4} {:.3} {:.3} {}",
                    p.start_s, p.dur_s, p.peak_snr_db, p.doppler_hz, p.kind
                )
            })
            .collect();
        res.push((p, format!("{:.4}", rx.detector().beacon_hz())));
    }
    assert_eq!(res[0].0.len(), 2, "{:?}", res[0]);
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn bad_input() {
    let mut rx = MscatterRx::new(RATE);
    rx.start_utc = Some(T0);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(9);
    let mut v: Vec<Complex32> = (0..200_000).map(|_| r.cgauss(1e3)).collect();
    for i in (0..v.len()).step_by(7) {
        v[i] = Complex32::new(f32::NAN, f32::INFINITY);
    }
    v[5] = Complex32::new(f32::MAX, -f32::MAX);
    for ch in v.chunks(3001) {
        rx.process(ch, &mut out);
    }
    let _ = rx.status();
    for i in &out.images {
        assert!(i.is_valid());
    }
    assert!(
        rx.set_param("threshold_db", "nan").is_err() || rx.detector().threshold_db().is_finite()
    );
    assert!(rx.set_param("nope", "1").is_err());
    rx.set_param("fft", "8192").unwrap();
    rx.set_param("bandwidth_hz", "6000").unwrap();
    rx.set_param("clear", "true").unwrap();
    assert_eq!(rx.detector().fft_size(), 8192);
    rx.process(&v[..1000], &mut out);
    let mut bad = MscatterRx::new(f64::NAN);
    bad.process(&v[..100], &mut out);
    let mut g = MscatterGen::new(GenConfig {
        rate: -5.0,
        ..GenConfig::default()
    });
    let mut b = vec![Complex32::default(); 100];
    g.generate(&mut b);
    assert!(b.iter().all(|x| x.re.is_finite()));
    rx.reset();
}

#[test]
fn counts_showers_csv() {
    let t0 = 1_786_800_000i64;
    let h0 = t0 / 3600 * 3600;
    let mut k = Counts::default();
    for t in [
        h0 + 10,
        h0 + 20,
        h0 - 100,
        h0 - 3 * 3600 - 5,
        h0 - 26 * 3600,
        h0 - 40 * 86400,
    ] {
        k.add(t);
    }
    let (hourly, daily, hour_start, _) = k.fill(h0 + 30);
    assert_eq!(hourly.len(), 24);
    assert_eq!((hourly[23], hourly[22], hourly[19]), (2, 1, 1));
    assert_eq!(hourly.iter().sum::<u32>(), 4);
    assert_eq!(daily.len(), 30);
    assert_eq!(daily.iter().sum::<u32>(), 5);
    assert_eq!(hour_start, h0 - 23 * 3600);

    let s = dsp::showers(t0 - t0 % 86400);
    assert!(
        s.iter()
            .any(|x| x.name == "Perseids" && x.active && x.peak_day_delta.abs() < 5)
    );
    let s = dsp::showers(T0 + 3600);
    assert!(
        s.iter()
            .any(|x| x.name == "Quadrantids" && x.active && x.peak_day_delta == 3)
    );
    let s = dsp::showers(T0 + 347 * 86400);
    assert_eq!(s[0].name, "Geminids");
    assert_eq!(dsp::day_of_year(T0), 1);
    assert_eq!(dsp::day_of_year(T0 + 86400 * 59), 60);

    let p = RawPing {
        dur_s: 0.75,
        peak_snr_db: 21.3,
        doppler_hz: -88.2,
        drift_hz_per_s: 3.4,
        kind: 1,
        ..RawPing::default()
    };
    assert_eq!(
        dsp::csv_line(7, T0 + 3661, &p, 143_050_420.0),
        "7,2026-01-01T01:01:01Z,0.75,21.3,-88.2,+3.4,overdense,143050420\n"
    );
    assert!(dsp::csv_header().contains("utc,duration_s"));
}
