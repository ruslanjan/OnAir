// SPDX-License-Identifier: GPL-3.0-or-later
//! AIS tests: generator -> noise -> receiver.

use super::rx::{AisReceiver, to_nmea};
use super::tx::{AisGenerator, CYCLE_BURSTS, burst_line_bits, put_u};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};
use rusty_air_sdr_proto::nmea;

/// xorshift64* and Box-Muller: deterministic white Gaussian noise.
struct Rng(u64);
impl Rng {
    fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uniform(), self.uniform());
        (-2.0 * u.ln()).sqrt() * (2.0 * std::f64::consts::PI * v).cos()
    }
}

/// Signal power of the bursts is 0.25 (amplitude 0.5). `ebn0_db` is the
/// energy per bit over the noise density: noise power in 9.6 kHz.
fn add_noise(x: &mut [Complex32], ebn0_db: f64, seed: u64) {
    let pn_96k = 0.25 / 10f64.powf(ebn0_db / 10.0) * (96_000.0 / 9_600.0);
    let sigma = (pn_96k / 2.0).sqrt();
    let mut r = Rng(seed);
    for v in x.iter_mut() {
        *v += Complex32::new((sigma * r.gauss()) as f32, (sigma * r.gauss()) as f32);
    }
}

fn signal(g: &mut AisGenerator, cycles: usize) -> Vec<Complex32> {
    let n = g.cycle_len() * cycles + 9600;
    let mut x = vec![Complex32::default(); n];
    g.generate(&mut x);
    x
}

fn run(x: &[Complex32], block: usize) -> Vec<Decode> {
    let mut rx = AisReceiver::new();
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(block) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
    }
    let st = rx.status();
    assert_eq!(st.decodes as usize, all.len());
    all
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

fn check_cycle(d: &[Decode], cycles: usize) {
    assert_eq!(
        d.len(),
        CYCLE_BURSTS * cycles,
        "{:#?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    let first = &d[..CYCLE_BURSTS];
    let s: Vec<&str> = first.iter().map(|d| d.summary.as_str()).collect();
    assert!(
        s[0].starts_with("MMSI 244123456 pos 52.3700N 4.9000E 12.3 kn 245 deg"),
        "{}",
        s[0]
    );
    assert_eq!(field(&first[0], "channel"), Some("A"));
    assert!(first[0].position.is_some());
    assert!(s[1].starts_with("MMSI 211234560 pos"), "{}", s[1]);
    assert_eq!(field(&first[1], "channel"), Some("B"));
    assert!(
        s[2].contains("static: name ELBE TRADER call DABC type 79 (cargo) to HAMBURG"),
        "{}",
        s[2]
    );
    assert!(
        s[3].starts_with("MMSI 235009870 pos 50.8000N 1.1000W 5.5 kn"),
        "{}",
        s[3]
    );
    assert_eq!(field(&first[3], "type"), Some("18"));
    assert!(s[4].contains("static A: name SEA BREEZE"), "{}", s[4]);
    assert!(s[5].contains("static B: call MXYZ7 type 37"), "{}", s[5]);
    assert!(
        s[6].starts_with("MMSI 366999001 pos 37.8000N 122.4000W 0.0 kn"),
        "{}",
        s[6]
    );
    assert!(s[6].contains("at anchor"));
    assert!(s[7].contains("name ZEELANDIA"), "{}", s[7]);
    // NMEA sentences: checksum good, type 5 in two fragments
    for d in first {
        let ns: Vec<&str> = d
            .fields
            .iter()
            .filter(|(k, _)| k == "nmea")
            .map(|(_, v)| v.as_str())
            .collect();
        assert!(!ns.is_empty());
        for s in &ns {
            assert!(s.starts_with("!AIVDM,"));
            assert_eq!(nmea::parse(s.as_bytes()).state, 2, "{s}");
        }
        if field(d, "type") == Some("5") {
            assert_eq!(ns.len(), 2);
        }
    }
}

#[test]
fn clean_signal_decodes_every_burst() {
    let mut g = AisGenerator::new();
    assert_eq!(g.mode(), crate::ais::ID);
    let x = signal(&mut g, 2);
    let peak = x.iter().map(|v| v.norm()).fold(0.0f32, f32::max);
    assert!(peak > 0.45 && peak < 0.55, "{peak}");
    check_cycle(&run(&x, 4096), 2);
}

#[test]
fn noisy_signal() {
    // Eb/N0 12 dB: all bursts
    let mut g = AisGenerator::new();
    let mut x = signal(&mut g, 2);
    add_noise(&mut x, 12.0, 1);
    check_cycle(&run(&x, 4096), 2);
    // Eb/N0 10 dB: most bursts (about 80 % over many seeds)
    let mut g = AisGenerator::new();
    let mut x = signal(&mut g, 2);
    add_noise(&mut x, 10.0, 2);
    let n = run(&x, 4096).len();
    assert!(n >= 11, "{n} of 16 at 10 dB");
}

#[test]
fn frequency_and_rate_offset() {
    for (cfo, ppm) in [(1000.0, 0.0), (-1000.0, 0.0), (0.0, 50.0), (600.0, -50.0)] {
        let mut g = AisGenerator::with_offsets(cfo, ppm);
        let mut x = signal(&mut g, 1);
        add_noise(&mut x, 14.0, 3);
        let d = run(&x, 4096);
        assert_eq!(d.len(), CYCLE_BURSTS, "cfo {cfo} ppm {ppm}");
        let c: f64 = field(&d[0], "cfo_hz").unwrap().parse().unwrap();
        assert!((c - cfo).abs() < 300.0, "measured {c} for {cfo}");
    }
}

#[test]
fn block_size_independent() {
    let mut g = AisGenerator::new();
    let mut x = signal(&mut g, 1);
    add_noise(&mut x, 11.0, 4);
    let a: Vec<String> = run(&x, 4096).into_iter().map(|d| d.summary).collect();
    let b: Vec<String> = run(&x, 37).into_iter().map(|d| d.summary).collect();
    let c: Vec<String> = run(&x, 1).into_iter().map(|d| d.summary).collect();
    assert!(!a.is_empty());
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = AisReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng(9);
    let junk: Vec<Complex32> = (0..50_000)
        .map(|i| match i % 97 {
            0 => Complex32::new(f32::NAN, 1.0),
            1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
            2 => Complex32::new(1e30, -1e30),
            _ => Complex32::new(r.gauss() as f32, r.gauss() as f32),
        })
        .collect();
    rx.process(&junk, &mut out);
    let random: Vec<Complex32> = (0..100_000)
        .map(|_| Complex32::new(r.gauss() as f32, r.gauss() as f32))
        .collect();
    rx.process(&random, &mut out);
    assert!(out.decodes.is_empty());
    let st = rx.status();
    assert!(st.level_db.is_finite());
    rx.reset();
    assert_eq!(rx.status().decodes, 0);
    // works after the junk and a reset
    let mut g = AisGenerator::new();
    let x = signal(&mut g, 1);
    rx.process(&x, &mut out);
    assert_eq!(out.decodes.len(), CYCLE_BURSTS);
    assert!(rx.status().locked);
}

#[test]
fn crc_failure_is_not_output() {
    // a burst with one payload bit flipped after the FCS was computed
    let mut b = Vec::new();
    put_u(&mut b, 0, 6, 1);
    put_u(&mut b, 8, 30, 244_123_456);
    b.resize(168, 0);
    let line = burst_line_bits(&b);
    // flip a line bit in the middle of the frame (two decoded bits change)
    let mut bad = line.clone();
    bad[100] ^= 1;
    let good_frames = super::phy::frames_of(&line).0;
    assert_eq!(good_frames.len(), 1);
    assert!(super::phy::frames_of(&bad).0.is_empty());
    // and through the radio: the generator's signal with a burst corrupted
    let mut g = AisGenerator::new();
    let mut x = signal(&mut g, 1);
    // turn the phase by 180 degrees for 3 ms in the middle of the first burst (A, starts at 150 ms)
    let s = (0.150 * 96_000.0) as usize + 1200;
    for v in &mut x[s..s + 300] {
        *v = -*v;
    }
    let d = run(&x, 4096);
    assert_eq!(d.len(), CYCLE_BURSTS - 1);
    assert!(!d[0].summary.starts_with("MMSI 244123456 pos"));
}

#[test]
fn nmea_format() {
    let mut b = Vec::new();
    put_u(&mut b, 0, 6, 1);
    put_u(&mut b, 8, 30, 244_123_456);
    b.resize(168, 0);
    let s = to_nmea(&b, 'A', 0);
    assert_eq!(s.len(), 1);
    assert!(s[0].starts_with("!AIVDM,1,1,,A,1"), "{}", s[0]);
    assert!(s[0].contains(",0*"));
    assert_eq!(nmea::parse(s[0].as_bytes()).state, 2);
}

#[test]
#[ignore]
fn sweep() {
    for db in [6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0] {
        let mut tot = 0;
        for seed in 0..4 {
            let mut g = AisGenerator::new();
            let mut x = signal(&mut g, 2);
            add_noise(&mut x, db, 100 + seed);
            tot += run(&x, 4096).len();
        }
        println!("Eb/N0 {db}: {tot} of {}", 4 * 2 * CYCLE_BURSTS);
    }
}
