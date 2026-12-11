// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests: generator -> noise -> receiver; frequency and clock offsets; bad input; block-size independence;
//! CPR accuracy; frames with a bad CRC are not output.

use super::AdsbReceiver;
use super::signal::{self, AdsbGen, GenOptions, Rng};
use super::track::Tracker;
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

/// White Gaussian noise of complex variance `var`.
struct Noise {
    rng: Rng,
}
impl Noise {
    fn new(seed: u64) -> Self {
        Noise {
            rng: Rng::new(seed),
        }
    }
    fn gauss(&mut self) -> f32 {
        let u = self.rng.uni().max(1e-300);
        let v = self.rng.uni();
        ((-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()) as f32
    }
    fn add(&mut self, x: &mut [Complex32], var: f32) {
        let s = (var / 2.0).sqrt();
        for v in x {
            *v += Complex32::new(self.gauss() * s, self.gauss() * s);
        }
    }
}

/// Runs `seconds` of the generator with noise at `snr_db` (pulse power over noise power per sample)
/// through the receiver in blocks of `block`.
fn run(
    opt: GenOptions,
    seconds: f64,
    snr_db: f32,
    block: usize,
) -> (Vec<Decode>, AdsbGen, AdsbReceiver) {
    let amp = opt.amp;
    let mut g = AdsbGen::new(opt);
    g.keep_sent = true;
    let mut rx = AdsbReceiver::new();
    let mut noise = Noise::new(99);
    let var = amp * amp / 10f32.powf(snr_db / 10.0);
    let total = (seconds * 2e6) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        noise.add(&mut buf[..n], var);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.append(&mut out.decodes);
        done += n;
    }
    (decodes, g, rx)
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

/// Enough decodes, none more than sent, every one from an aircraft of the fleet with its own callsign.
fn check_ratio(decodes: &[Decode], g: &AdsbGen, min_ratio: f64) {
    let sent = g.sent.len();
    assert!(sent > 0);
    let ratio = decodes.len() as f64 / sent as f64;
    assert!(
        ratio >= min_ratio,
        "decoded {} of {} frames",
        decodes.len(),
        sent
    );
    assert!(
        decodes.len() <= sent,
        "more decodes ({}) than frames sent ({})",
        decodes.len(),
        sent
    );
    for d in decodes {
        let a = signal::fleet()
            .into_iter()
            .find(|a| Some(format!("{:06X}", a.icao).as_str()) == field(d, "icao"));
        let a = a.unwrap_or_else(|| panic!("unknown aircraft: {}", d.summary));
        if let Some(cs) = field(d, "callsign") {
            assert_eq!(cs, a.callsign, "{}", d.summary);
        }
    }
}

/// Checks the decodes against what was sent: every aircraft with its callsign and a position near its track.
fn check(decodes: &[Decode], g: &AdsbGen, min_ratio: f64) {
    check_ratio(decodes, g, min_ratio);
    for a in signal::fleet() {
        let icao = format!("{:06X}", a.icao);
        let mine: Vec<&Decode> = decodes
            .iter()
            .filter(|d| field(d, "icao") == Some(icao.as_str()))
            .collect();
        assert!(!mine.is_empty(), "nothing from {icao}");
        assert!(
            mine.iter()
                .any(|d| field(d, "callsign") == Some(a.callsign)),
            "no callsign for {icao}"
        );
        let pos: Vec<(f64, f64)> = mine.iter().filter_map(|d| d.position).collect();
        assert!(!pos.is_empty(), "no position for {icao}");
        for (lat, lon) in pos {
            let d = rusty_air_sdr_adsb::geo::distance_nm(lat, lon, a.lat, a.lon);
            assert!(
                d < 5.0,
                "{icao}: position {lat} {lon} is {d} NM from the start"
            );
        }
    }
    // the summary has the whole picture
    assert!(
        decodes
            .iter()
            .any(|d| d.summary.starts_with("4CA1FA RYR12AB FL370 52.1")
                && d.summary.ends_with("450 kt")),
        "{:?}",
        decodes.last().map(|d| &d.summary)
    );
}

#[test]
fn decodes_generator_at_20_db() {
    let (d, g, rx) = run(GenOptions::default(), 6.0, 20.0, 4096);
    check(&d, &g, 0.9);
    let st = rx.status();
    assert!(st.locked && st.decodes == d.len() as u64);
    assert!(st.snr_db.unwrap_or(0.0) > 10.0, "{st:?}");
}

#[test]
fn decodes_generator_at_14_db() {
    // at 2 Msps a frame whose pulses fall half-way between the samples needs about 6 dB more than one on the samples
    let (d, g, _) = run(GenOptions::default(), 6.0, 14.0, 4096);
    check_ratio(&d, &g, 0.4);
}

#[test]
fn frequency_and_clock_offsets() {
    for (f, ppm) in [(1000.0, 50.0), (-1000.0, -50.0), (150e3, 0.0)] {
        let (d, g, _) = run(
            GenOptions {
                freq_hz: f,
                sro_ppm: ppm,
                ..Default::default()
            },
            6.0,
            20.0,
            4096,
        );
        check(&d, &g, 0.9);
    }
}

#[test]
fn block_size_independence() {
    let summaries = |block| {
        run(GenOptions::default(), 1.5, 15.0, block)
            .0
            .iter()
            .map(|d| (d.summary.clone(), d.fields.clone()))
            .collect::<Vec<_>>()
    };
    let a = summaries(4096);
    assert!(a.len() > 10);
    assert_eq!(a, summaries(37));
    assert_eq!(a, summaries(1));
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = AdsbReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(5);
    let junk: Vec<Complex32> = (0..300_000)
        .map(|_| Complex32::new(r.range(-1.0, 1.0) as f32, r.range(-1.0, 1.0) as f32))
        .collect();
    rx.process(&junk, &mut out);
    let nan = vec![Complex32::new(f32::NAN, f32::INFINITY); 50_000];
    rx.process(&nan, &mut out);
    let huge = vec![Complex32::new(1e30, -1e30); 50_000];
    rx.process(&huge, &mut out);
    assert!(out.decodes.is_empty());
    rx.process(&junk[..1000], &mut out);
    let _ = rx.status();
    rx.reset();
    assert_eq!(rx.status().decodes, 0);
}

#[test]
fn noise_alone_gives_nothing() {
    let mut rx = AdsbReceiver::new();
    let mut out = RxOutput::default();
    let mut n = Noise::new(3);
    let mut buf = vec![Complex32::default(); 1 << 16];
    for _ in 0..60 {
        buf.fill(Complex32::default());
        n.add(&mut buf, 0.01);
        rx.process(&buf, &mut out);
    }
    assert!(out.decodes.is_empty());
}

/// Feeds one frame (with noise before it so the noise floor is known).
fn feed_frame(frame: &[u8; 14]) -> Vec<Decode> {
    let mut rx = AdsbReceiver::new();
    let mut out = RxOutput::default();
    let mut n = Noise::new(8);
    let mut sig = signal::frame_signal(frame, 112, 0.5, 20_000.0, 50_000);
    n.add(&mut sig, 0.5 * 0.5 / 100.0);
    rx.process(&sig, &mut out);
    out.decodes
}

#[test]
fn bad_crc_is_not_output_and_one_bit_is_repaired() {
    let good = signal::encode_ident(0x4CA1FA, "RYR12AB");
    let d = feed_frame(&good);
    assert_eq!(d.len(), 1);
    assert_eq!(field(&d[0], "callsign"), Some("RYR12AB"));
    let hex: String = good.iter().map(|b| format!("{b:02X}")).collect();
    assert_eq!(field(&d[0], "hex"), Some(hex.as_str()));
    // one wrong bit: repaired (the raw frame is the repaired one)
    let mut one = good;
    one[6] ^= 0x10;
    let d = feed_frame(&one);
    assert_eq!(d.len(), 1);
    assert_eq!(field(&d[0], "crc_fixed_bits"), Some("1"));
    assert_eq!(field(&d[0], "callsign"), Some("RYR12AB"));
    assert_eq!(field(&d[0], "hex"), Some(hex.as_str()));
    // two wrong bits: dropped
    let mut two = good;
    two[6] ^= 0x10;
    two[9] ^= 0x01;
    assert!(feed_frame(&two).is_empty());
    // an address / parity reply from an unknown aircraft: dropped
    let mut df4 = [0u8; 14];
    rusty_air_sdr_adsb::bits::set(&mut df4, 1, 5, 4);
    rusty_air_sdr_adsb::bits::set(&mut df4, 20, 13, 0x0C38);
    let p = rusty_air_sdr_adsb::crc::parity(&df4, 56) ^ 0x4CA1FA;
    rusty_air_sdr_adsb::bits::set(&mut df4, 33, 24, p);
    assert!(feed_frame(&df4).is_empty());
}

#[test]
fn cpr_global_decode_within_100_m() {
    for &(lat, lon) in &[
        (52.1234, 4.3321),
        (-33.95, 151.18),
        (64.1, -21.9),
        (0.01, -0.01),
        (40.64, -73.78),
    ] {
        let mut t = Tracker::default();
        let e = signal::encode_position(0xABCDEF, lat, lon, 35000.0, false);
        let o = signal::encode_position(0xABCDEF, lat, lon, 35000.0, true);
        assert!(t.accept(&e, 112, 1.0, 0, 20.0).unwrap().position.is_none());
        let d = t.accept(&o, 112, 1.4, 0, 20.0).unwrap();
        let (la, lo) = d.position.expect("global position");
        let m = rusty_air_sdr_adsb::geo::distance_nm(la, lo, lat, lon) * 1852.0;
        assert!(m < 100.0, "{lat} {lon}: {la} {lo} is {m} m off");
        assert_eq!(field(&d, "altitude_ft"), Some("35000"));
        // the next even frame decodes too (global again)
        let d = t.accept(&e, 112, 1.9, 0, 20.0).unwrap();
        let (la, lo) = d.position.expect("position");
        assert!(rusty_air_sdr_adsb::geo::distance_nm(la, lo, lat, lon) * 1852.0 < 100.0);
    }
}

#[test]
fn aircraft_expire_after_60_s() {
    let mut t = Tracker::default();
    let id = signal::encode_ident(0x4CA1FA, "RYR12AB");
    t.accept(&id, 112, 0.0, 0, 20.0);
    assert_eq!(t.count_alive(30.0), 1);
    let v = signal::encode_velocity(0x484506, 300.0, 90.0, 0.0);
    t.accept(&v, 112, 61.0, 0, 20.0);
    assert_eq!(t.aircraft.len(), 1);
}

/// Prints the decode ratio against the SNR and the pulse timing: `cargo test adsb::tests::sweep -- --ignored --nocapture`.
#[test]
#[ignore]
fn sweep() {
    for snr in [8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 25.0, 40.0] {
        let (d, g, rx) = run(GenOptions::default(), 4.0, snr, 4096);
        eprintln!(
            "snr {snr}: {} of {} pre {}",
            d.len(),
            g.sent.len(),
            rx.demod.preambles
        );
    }
    for off in 0..8 {
        let good = signal::encode_ident(0x4CA1FA, "RYR12AB");
        let mut ok = 0;
        for seed in 0..20 {
            let mut rx = AdsbReceiver::new();
            let mut out = RxOutput::default();
            let mut n = Noise::new(seed);
            let mut sig =
                signal::frame_signal(&good, 112, 0.5, 3_000.0 + off as f64 * 0.0625, 8_000);
            n.add(&mut sig, 0.5 * 0.5 / 10f32.powf(1.4));
            rx.process(&sig, &mut out);
            ok += out.decodes.len();
        }
        eprintln!("offset {off}/16 us at 14 dB: {ok}/20");
    }
}
