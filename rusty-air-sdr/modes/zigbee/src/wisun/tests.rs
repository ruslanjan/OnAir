// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::*;
use super::rx::WisunReceiver;
use super::testsig::{GenConfig, GenFrame, WisunGen, test_schedule};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

const ID: rusty_air_sdr_core::ModeId = crate::WISUN;
const CENTRE_MHZ: f64 = 921.5;

fn cfg(rate: f64, snr: f64) -> GenConfig {
    let span = (0.4 * rate / 1e6).min(6.0);
    let mut c = GenConfig::new(rate, CENTRE_MHZ, test_schedule(CENTRE_MHZ, span));
    c.snr_db = snr;
    c.looping = false;
    c
}

fn run(c: &GenConfig, secs: f64, block: usize) -> (Vec<Decode>, RxOutput, WisunReceiver) {
    let mut g = WisunGen::new(ID, c.clone());
    let mut rx = WisunReceiver::new(ID, c.rate, CENTRE_MHZ * 1e6);
    let n = (secs * c.rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut done = 0;
    while done < n {
        let k = block.min(n - done);
        g.fill(&mut buf[..k]);
        out = RxOutput::default();
        rx.process(&buf[..k], &mut out);
        decodes.append(&mut out.decodes);
        done += k;
    }
    (decodes, out, rx)
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map_or("", |(_, v)| v.as_str())
}

/// The schedule's length in seconds (frames and gaps).
fn schedule_sec(c: &GenConfig) -> f64 {
    c.frames
        .iter()
        .map(|f| (super::testsig::ppdu_bits(f).len() + 1) as f64 / f.bit_rate as f64 + f.gap_sec)
        .sum::<f64>()
        + c.lead_sec
        + 0.01
}

#[test]
fn builder_round_trip() {
    let c = cfg(4e6, 99.0);
    for f in &c.frames {
        let p = rusty_air_sdr_wisun::mac::parse(&f.mpdu);
        assert_eq!(p.ok, 1);
    }
    let pa = rusty_air_sdr_wisun::mac::parse(&c.frames[0].mpdu);
    assert_eq!(pa.net_name.as_bytes(), b"RustyAirSDR-Test-FAN");
    assert_eq!(pa.utt, UTT_PA);
    assert_eq!(
        schedule_text(&pa.us),
        "Australia / NZ class 2, DH1CF, dwell 255 ms"
    );
    let plans = plans_of("ANZ");
    assert_eq!(channel_of(&plans[1], 921.4), 15);
    assert_eq!(channel_of(&plans[1], 914.0), -1);
    assert_eq!(band_plan_for(905.0).id, "NA");
}

#[test]
fn decodes_the_network_at_4msps() {
    let c = cfg(4e6, 20.0);
    let (d, out, rx) = run(&c, schedule_sec(&c), 4096);
    let types: Vec<&str> = d.iter().map(|x| field(x, "type")).collect();
    assert_eq!(d.len(), c.frames.len(), "{types:?}");
    assert_eq!(types[0], "PAN Advert");
    assert_eq!(field(&d[0], "network_name"), "RustyAirSDR-Test-FAN");
    assert_eq!(field(&d[0], "src"), "00:12:4B:FF:FE:1A:2B:3C");
    assert_eq!(field(&d[0], "vendor"), "Texas Instruments");
    assert!(d.iter().any(|x| field(x, "rsl_dbm") == "-87"));
    assert!(d.iter().any(|x| field(x, "bit_rate") == "50000"));
    assert_eq!(
        d.iter().filter(|x| field(x, "encrypted") == "true").count(),
        6
    );
    let _ = out;
    let st = rx.status();
    assert!(st.text.contains("1 PANs"), "{}", st.text);
}

#[test]
fn decodes_at_20msps_with_noise_and_offset() {
    // the whole ANZ band; SNR 16 dB in 400 kHz for the strongest node (the weakest is 8 dB lower), +4 kHz, 30 ppm
    let mut c = cfg(20e6, 16.0);
    c.cfo_hz = 4e3;
    c.clock_ppm = 30.0;
    c.seed = 7;
    let (d, out, _) = run(&c, schedule_sec(&c), 65536);
    assert_eq!(
        d.len(),
        c.frames.len(),
        "{:?}",
        d.iter().map(|x| field(x, "type")).collect::<Vec<_>>()
    );
    let _ = out;
}

#[test]
fn weak_frames() {
    // SNR in 400 kHz for a full-amplitude node; the meter is 8 dB and the router 4.4 dB weaker. At 18 dB every frame decodes
    // (the meter's at 10 dB, some only after the CRC-32 syndrome search); at 12 dB at least the two routers' frames.
    for seed in [3u64, 4] {
        let mut c = cfg(4e6, 18.0);
        c.seed = seed;
        let (d, _, _) = run(&c, schedule_sec(&c), 4096);
        assert_eq!(d.len(), c.frames.len(), "seed {seed}");
    }
    let mut c = cfg(4e6, 12.0);
    c.seed = 5;
    let (d, _, _) = run(&c, schedule_sec(&c), 4096);
    assert!(d.len() >= 9, "{}", d.len());
}

#[test]
fn bad_fcs_gives_nothing() {
    let mut f = GenFrame::new(
        build_mpdu(&Build {
            utt: UTT_PCS,
            src: 0x1122_3344_5566_7788,
            ..Build::default()
        }),
        921.4,
        150_000,
    );
    f.bad_fcs = true;
    let mut c = GenConfig::new(4e6, CENTRE_MHZ, vec![f]);
    c.snr_db = 99.0;
    c.looping = false;
    let (d, _, _) = run(&c, 0.02, 4096);
    assert!(d.is_empty());
}

#[test]
fn block_sizes_give_same_decodes() {
    let c = cfg(4e6, 25.0);
    let secs = schedule_sec(&c);
    let r: Vec<Vec<String>> = [1usize, 37, 4096]
        .iter()
        .map(|&b| {
            run(&c, secs, b)
                .0
                .iter()
                .map(|d| format!("{} {:?}", d.summary, d.fields))
                .collect()
        })
        .collect();
    assert_eq!(r[0].len(), c.frames.len());
    assert_eq!(r[0], r[1]);
    assert_eq!(r[0], r[2]);
}

#[test]
fn garbage_does_not_panic() {
    let mut rx = WisunReceiver::new(ID, 4e6, CENTRE_MHZ * 1e6);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut rng = Rng::new(9);
    let mut v: Vec<Complex32> = (0..300_000).map(|_| rng.noise(0.1)).collect();
    for i in (0..v.len()).step_by(997) {
        v[i] = Complex32::new(f32::NAN, f32::NEG_INFINITY);
    }
    for x in v.iter_mut().skip(100_000).take(30_000) {
        *x = Complex32::new(1e30, 1e30);
    }
    rx.process(&v, &mut out);
    for _ in 0..2000 {
        let n = (rng.next_u32() % 200) as usize;
        let d: Vec<u8> = (0..n).map(|_| rng.next_u32() as u8).collect();
        let _ = rusty_air_sdr_wisun::mac::parse(&d);
    }
    assert!(rx.set_param("region", "NA").is_ok());
    assert!(rx.set_param("region", "XX").is_err());
    rx.set_tuning(f64::NAN, 0.0);
    rx.process(&v[..1000], &mut out);
    let mut slow = WisunReceiver::new(ID, 1e6, CENTRE_MHZ * 1e6);
    slow.process(&v, &mut out);
    assert!(!slow.status().text.is_empty());
}
