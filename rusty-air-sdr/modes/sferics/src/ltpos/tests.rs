// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the lightning position mode: the test signal through the receiver, the solver, the packets and a
//! simulated network of stations with GPS-disciplined clocks.

use super::core::{ServerCore, StationCfg, StationCore};
use super::net::{
    DetRec, Packet, PktErr, PktType, StationHdr, decode_packet, encode_packet, network_key,
    station_id_of,
};
use super::sim::{
    GenConfig, LtposGen, MskState, SimScene, SimStation, SimStrike, sim_render, sim_sample_time,
};
use super::solve::{
    MatchOpts, Obs, PropModel, SolveOpts, geodesic_direct, geodesic_m, propagation_s, solve_tdoa,
};
use super::time::{MskRefTimer, RefTx, TimeMark, TimeSrc, wrap_period};
use super::*;
use crate::util::Rng;
use rusty_air_sdr_core::Generator;

fn fixed_clock() -> i64 {
    1_700_000_000_000_000_000
}

/// The sample times of the sferics the receiver reports.
fn run(c: GenConfig, secs: f64, block: usize) -> (Vec<f64>, Vec<(f64, f64)>) {
    let mut g = LtposGen::new(RATE, c);
    let mut rx = LtposRx::new(RATE);
    rx.clock = Some(fixed_clock);
    let total = (secs * RATE) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut times = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        for d in &out.decodes {
            let t = d.fields.iter().find(|f| f.0 == "time_s").unwrap();
            times.push(t.1.parse::<f64>().unwrap());
        }
        done += n;
    }
    (times, g.truth.clone())
}

/// Strikes of the truth above min_db found with the expected leading-edge time (half of the 12 us rise), false ones.
fn score(times: &[f64], truth: &[(f64, f64)], min_db: f64, until: f64) -> (usize, usize, usize) {
    let tr: Vec<&(f64, f64)> = truth
        .iter()
        .filter(|t| t.0 > 0.7 && t.0 < until - 0.1)
        .collect();
    let strong: Vec<&&(f64, f64)> = tr.iter().filter(|t| t.1 >= min_db).collect();
    let found = strong
        .iter()
        .filter(|t| times.iter().any(|&g| (g - t.0 - 6e-6).abs() < 3e-6))
        .count();
    let false_ = times
        .iter()
        .filter(|&&g| g > 0.7 && g < until - 0.1)
        .filter(|&&g| !tr.iter().any(|t| (g - t.0).abs() < 50e-6))
        .count();
    (strong.len(), found, false_)
}

#[test]
fn times_sferics_at_30_db() {
    let (times, truth) = run(GenConfig::default(), 6.0, 4096);
    let (n, found, false_) = score(&times, &truth, 0.0, 6.0);
    assert!(n >= 6, "{n}");
    assert_eq!(found, n, "{times:?} {truth:?}");
    assert_eq!(false_, 0);
}

#[test]
fn times_sferics_at_20_db_with_clock_and_carrier_offset() {
    let c = GenConfig {
        snr_db: 20.0,
        ppm: 40.0,
        cfo_hz: 3000.0,
        seed: 5,
        ..GenConfig::default()
    };
    let (times, truth) = run(c, 8.0, 4096);
    // the strikes 18 dB or more over the noise at their peak: all timed to 3 us
    let (n, found, false_) = score(&times, &truth, 18.0, 8.0);
    assert!(n >= 5, "{n}");
    assert_eq!(found, n, "{times:?} {truth:?}");
    assert_eq!(false_, 0);
}

#[test]
fn block_sizes_give_the_same_sferics() {
    let a = run(GenConfig::default(), 2.5, 4096).0;
    let b = run(GenConfig::default(), 2.5, 37).0;
    let c = run(GenConfig::default(), 1.2, 1).0;
    assert!(!a.is_empty());
    assert_eq!(a, b);
    assert_eq!(&a[..c.len()], &c[..]);
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = LtposRx::new(RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.set_param("reference", "8 DHO38 23.4 kHz (Rhauderfehn, DE)")
        .unwrap();
    rx.set_tuning(30_000.0, 0.0);
    let mut r = Rng::new(4);
    let v: Vec<Complex32> = (0..400_000)
        .map(|i| match i % 9 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, -1e30),
            _ => Complex32::new((r.gauss() * 1e5) as f32, 0.0),
        })
        .collect();
    rx.process(&v, &mut out);
    let _ = rx.status();
    assert!(rx.set_param("threshold_db", "99").is_err());
    assert!(rx.set_param("nope", "1").is_err());
    rx.reset();
    // junk packets and a solver with junk
    let key = network_key("a key of some length");
    for len in [0usize, 10, 40, 60, 2000] {
        let junk: Vec<u8> = (0..len).map(|_| r.next_u64() as u8).collect();
        assert!(decode_packet(&junk, &key).is_err());
    }
    let obs = vec![
        Obs {
            t_s: f64::NAN,
            sigma_s: 1e-6,
            ..Default::default()
        };
        5
    ];
    assert!(!solve_tdoa(&obs, &PropModel::default(), &SolveOpts::default()).ok);
}

fn ring(lat: f64, lon: f64, n: usize, km: f64) -> Vec<(f64, f64)> {
    (0..n)
        .map(|k| geodesic_direct(lat, lon, 360.0 * k as f64 / n as f64 + 10.0, km * 1e3))
        .collect()
}

#[test]
fn solver_finds_the_strike_and_drops_an_outlier() {
    let pm = PropModel::default();
    let sts = ring(50.0, 10.0, 6, 300.0);
    let (slat, slon) = (50.4, 10.9);
    let mut obs: Vec<Obs> = sts
        .iter()
        .enumerate()
        .map(|(i, &(la, lo))| Obs {
            station: i as u32 + 1,
            lat: la,
            lon: lo,
            t_s: 0.0123 + propagation_s(&pm, geodesic_m(slat, slon, la, lo).0),
            sigma_s: 1e-6,
            ..Default::default()
        })
        .collect();
    let f = solve_tdoa(&obs, &pm, &SolveOpts::default());
    assert!(f.ok, "{}", f.why);
    assert!(geodesic_m(f.lat, f.lon, slat, slon).0 < 50.0);
    assert!((f.t0_s - 0.0123).abs() < 1e-8);
    assert!(f.semi_major_m > 0.0 && f.semi_major_m < 5000.0);
    obs[2].t_s += 200e-6;
    let f = solve_tdoa(&obs, &pm, &SolveOpts::default());
    assert!(f.ok, "{}", f.why);
    assert_eq!(f.dropped, vec![3]);
    assert!(geodesic_m(f.lat, f.lon, slat, slon).0 < 100.0);
}

#[test]
fn geodesy() {
    // Vincenty's own test line (Flinders Peak to Buninyong)
    let (lat1, lon1) = (
        -(37.0 + 57.0 / 60.0 + 3.72030 / 3600.0),
        144.0 + 25.0 / 60.0 + 29.52440 / 3600.0,
    );
    let (lat2, lon2) = (
        -(37.0 + 39.0 / 60.0 + 10.15610 / 3600.0),
        143.0 + 55.0 / 60.0 + 35.38390 / 3600.0,
    );
    let (d, az) = geodesic_m(lat1, lon1, lat2, lon2);
    assert!((d - 54_972.271).abs() < 0.01, "{d}");
    assert!((az - 306.868_16).abs() < 1e-3, "{az}");
    let (la, lo) = geodesic_direct(lat1, lon1, az, d);
    assert!((la - lat2).abs() < 1e-8 && (lo - lon2).abs() < 1e-8);
}

#[test]
fn packets_round_trip_and_authenticate() {
    let key = network_key("network key 123");
    let p = Packet {
        kind: PktType::Detections,
        station: station_id_of("alpha"),
        seq: 77,
        send_ns: 1_700_000_000_123_456_789,
        hdr: StationHdr {
            lat: 52.1234567,
            lon: -3.25,
            alt_m: 120.0,
            src: TimeSrc::GpsHw,
            flags: 1,
            clock_sigma_ns: 150.0,
        },
        dets: vec![DetRec {
            utc_ns: 1_700_000_000_000_000_001,
            sigma_ns: 230.0,
            peak_db: 21.5,
            amp: 0.25,
            width_us: 41.2,
            rise_us: 6.3,
            freq_hz: 25_000.0,
        }],
        ..Default::default()
    };
    let b = encode_packet(&p, &key);
    let q = decode_packet(&b, &key).unwrap();
    assert_eq!(q.dets, p.dets);
    assert_eq!(q.seq, 77);
    assert!((q.hdr.lat - p.hdr.lat).abs() < 1e-7);
    assert_eq!(
        decode_packet(&b, &network_key("another key 12")),
        Err(PktErr::Auth)
    );
    let mut t = b.clone();
    t[30] ^= 1;
    assert_eq!(decode_packet(&t, &key), Err(PktErr::Auth));
    let h = Packet {
        kind: PktType::Hello,
        station: 9,
        name: "station nine".into(),
        ..Default::default()
    };
    assert_eq!(
        decode_packet(&encode_packet(&h, &key), &key).unwrap().name,
        "station nine"
    );
}

/// Six stations 250 - 400 km around the storm, GPS-disciplined radios with different clock errors, three strikes:
/// each station's IQ is rendered, timed, packed, authenticated and matched on the server.
#[test]
fn network_of_stations_locates_strikes() {
    let rate = 250_000.0;
    let pm = PropModel::default();
    let centre = (51.0, 12.0);
    let strikes = [(51.3, 12.5, 0.41), (50.7, 11.4, 0.93), (51.05, 12.1, 1.52)];
    let mut sc = SimScene {
        osc_hz: 25e3,
        ..Default::default()
    };
    for &(la, lo, t) in &strikes {
        sc.strikes.push(SimStrike {
            lat: la,
            lon: lo,
            t_s: t,
            amp_at_100km: 0.5,
        });
    }
    let base_ns: i64 = 1_800_000_000_000_000_000;
    let key = "shared network key";
    let mut server = ServerCore::new(key, MatchOpts::default(), pm);
    let kb = network_key(key);
    let mut rng = Rng::new(99);
    let secs = 2.0;
    for (i, &(la, lo)) in ring(centre.0, centre.1, 6, 320.0).iter().enumerate() {
        let st = SimStation {
            lat: la,
            lon: lo,
            start_s: 0.0137 * i as f64,
            ppm: [12.0, -25.0, 3.0, 40.0, -8.0, 0.0][i],
            noise_rms: 0.005,
            ..Default::default()
        };
        let mut core = StationCore::new(rate, StationCfg::default());
        let mut msk = MskState::default();
        let block = 25_000usize;
        let mut buf = vec![Complex32::default(); block];
        let mut first = 0u64;
        let mut seq = 1;
        let name = format!("st{i}");
        while (first as f64) < secs * rate {
            sim_render(&sc, &st, rate, first, &mut buf, &mut msk, &mut rng);
            // a GPS mark every 0.1 s of true time: the hardware time stamp of the radio
            let t_true = st.start_s + 0.1 * (first / block as u64) as f64;
            core.add_mark(&TimeMark {
                src: TimeSrc::GpsHw,
                sample_s: sim_sample_time(&st, t_true),
                utc_ns: base_ns + (t_true * 1e9).round() as i64,
                sigma_ns: 20.0,
                bias_ns: 50.0,
            });
            core.feed(&buf, 0);
            first += block as u64;
            let (dets, src, sg) = core.take_detections();
            if dets.is_empty() {
                continue;
            }
            let p = Packet {
                kind: PktType::Detections,
                station: station_id_of(&name),
                seq,
                send_ns: base_ns,
                hdr: StationHdr {
                    lat: la,
                    lon: lo,
                    src,
                    flags: 1,
                    clock_sigma_ns: sg,
                    ..Default::default()
                },
                dets,
                ..Default::default()
            };
            seq += 1;
            assert_eq!(
                server.ingest(&encode_packet(&p, &kb), base_ns),
                super::core::In::Ok
            );
            // a replay is refused
            assert_eq!(
                server.ingest(&encode_packet(&p, &kb), base_ns),
                super::core::In::Replay
            );
        }
    }
    // a packet with another key is refused
    let bad = Packet {
        station: 5,
        ..Default::default()
    };
    assert_eq!(
        server.ingest(
            &encode_packet(&bad, &network_key("wrong key here")),
            base_ns
        ),
        super::core::In::Auth
    );
    let found = server.process(base_ns + 10_000_000_000);
    assert_eq!(found.len(), 3, "{:?}", server.stats());
    for (k, &(la, lo, t)) in found.iter().zip(&strikes) {
        let err = geodesic_m(k.fix.lat, k.fix.lon, la, lo).0;
        assert!(err < 1500.0, "{err} m");
        assert!(k.fix.semi_major_m < 10_000.0);
        assert!(k.stations.len() >= 5);
        assert!(k.utc);
        let dt = (k.time_ns - base_ns) as f64 * 1e-9 - t;
        // the leading edge (half of a 12 us rise) and the filters: a few microseconds late
        assert!(dt > 0.0 && dt < 15e-6, "{dt}");
    }
}

/// The MSK reference (31 dB in 200 Hz): its symbol boundaries found to a few microseconds with a carrier offset and a
/// slow clock (the C++ test's figures).
#[test]
fn msk_reference_timing() {
    let rate = 250_000.0;
    let sc = SimScene {
        reference: RefTx {
            id: 1,
            name: "test".into(),
            freq_hz: 0.0,
            baud: 200.0,
            lat: 52.0,
            lon: 10.0,
        },
        ..Default::default()
    };
    let st = SimStation {
        lat: 50.0,
        lon: 8.0,
        ref_amp: 0.02,
        ref_offset_hz: 40_000.0,
        cfo_hz: 1.2,
        ppm: -17.0,
        start_s: 0.37,
        noise_rms: 0.02,
    };
    let mut t = MskRefTimer::new(rate, 40_000.0, 200.0, 1, 1.0);
    let mut msk = MskState::default();
    let mut rng = Rng::new(3);
    let mut buf = vec![Complex32::default(); 25_000];
    let mut obs = Vec::new();
    for i in 0..160u64 {
        sim_render(&sc, &st, rate, i * 25_000, &mut buf, &mut msk, &mut rng);
        t.feed(&buf, &mut obs);
    }
    assert!(t.locked());
    assert!(obs.len() >= 6, "{}", obs.len());
    let delay = propagation_s(&sc.pm, geodesic_m(52.0, 10.0, 50.0, 8.0).0);
    let tsym = 1.0 / 200.0;
    // the boundary nearest each observation, as true time
    let e: Vec<f64> = obs[2..]
        .iter()
        .map(|o| {
            wrap_period(
                super::sim::sim_true_time(&st, o.sample_s) - sc.ref_epoch_s - delay,
                tsym,
            )
        })
        .collect();
    let mean = e.iter().sum::<f64>() / e.len() as f64;
    let rms = (e.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / e.len() as f64).sqrt();
    assert!(mean.abs() < 3e-6 && rms < 5e-6, "{mean} {rms}");
    assert!((t.freq_err_hz() - 1.88).abs() < 0.1, "{}", t.freq_err_hz());
    assert!(obs.iter().all(|o| o.sigma_s < 10e-6));
}
