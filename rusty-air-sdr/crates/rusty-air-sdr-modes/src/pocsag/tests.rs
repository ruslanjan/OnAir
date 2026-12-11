// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests: generator -> noise -> receiver at the three baud rates; offsets; bad input; block sizes; a page
//! with a code word damaged past repair is not output.

use super::PocsagReceiver;
use super::signal::{self, GenOptions, PageKind, PocsagGen, Rng};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

struct Noise(Rng);
impl Noise {
    fn gauss(&mut self) -> f32 {
        let u = self.0.uni().max(1e-300);
        let v = self.0.uni();
        ((-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()) as f32
    }
    fn add(&mut self, x: &mut [Complex32], var: f32) {
        let s = (var / 2.0).sqrt();
        for v in x {
            *v += Complex32::new(self.gauss() * s, self.gauss() * s);
        }
    }
}

/// SNR: carrier power over the noise power in the 48 kHz band.
fn run(
    opt: GenOptions,
    seconds: f64,
    snr_db: f32,
    block: usize,
) -> (Vec<Decode>, PocsagGen, PocsagReceiver) {
    let amp = opt.amp;
    let mut g = PocsagGen::new(opt);
    let mut rx = PocsagReceiver::new();
    let mut noise = Noise(Rng::new(77));
    let var = amp * amp / 10f32.powf(snr_db / 10.0);
    let total = (seconds * 48_000.0) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        noise.add(&mut buf[..n], var);
        out.clear();
        Receiver::process(&mut rx, &buf[..n], &mut out);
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

fn expected(p: &signal::Page) -> String {
    match p.kind {
        PageKind::Tone => format!("RIC {}/{} tone", p.ric, p.func),
        PageKind::Numeric => format!("RIC {}/{} numeric: {}", p.ric, p.func, p.text),
        PageKind::Alpha => format!("RIC {}/{} alpha: {}", p.ric, p.func, p.text),
    }
}

/// Every page sent (that had time to end) decoded once, in order, at the right baud rate; nothing else.
fn check_all(d: &[Decode], g: &PocsagGen, seconds: f64) {
    let sent: Vec<&(f64, u32, signal::Page)> = g
        .sent
        .iter()
        .filter(|(t, _, _)| *t + 1.6 < seconds)
        .collect();
    assert!(sent.len() >= 7, "only {} pages sent", sent.len());
    let got: Vec<String> = d.iter().map(|d| d.summary.clone()).collect();
    let want: Vec<String> = sent.iter().map(|(_, _, p)| expected(p)).collect();
    assert_eq!(got[..want.len().min(got.len())], want[..], "got {got:#?}");
    assert!(got.len() <= g.sent.len());
    for (d, (_, baud, _)) in d.iter().zip(&sent) {
        assert_eq!(field(d, "baud"), Some(baud.to_string().as_str()));
    }
    for b in ["512", "1200", "2400"] {
        assert!(d.iter().any(|x| field(x, "baud") == Some(b)));
    }
}

#[test]
fn decodes_all_rates_at_15_db() {
    let (d, g, rx) = run(GenOptions::default(), 8.0, 15.0, 4096);
    check_all(&d, &g, 8.0);
    assert_eq!(rx.status().decodes, d.len() as u64);
    assert!(
        d.iter()
            .any(|d| d.summary == "RIC 1234563/3 alpha: HELLO WORLD")
    );
    assert!(
        d.iter()
            .any(|d| d.summary == "RIC 1234561/0 numeric: 555-0123")
    );
}

#[test]
fn decodes_at_0_db() {
    // (SNR in the 48 kHz band: about 7 dB more in the 12 kHz the signal takes)
    let (d, g, _) = run(GenOptions::default(), 8.0, 0.0, 4096);
    check_all(&d, &g, 8.0);
}

#[test]
fn low_snr_gives_no_wrong_pages() {
    let (d, g, _) = run(GenOptions::default(), 8.0, -6.0, 4096);
    let want: Vec<String> = g.sent.iter().map(|(_, _, p)| expected(p)).collect();
    for x in &d {
        assert!(want.contains(&x.summary), "wrong page: {}", x.summary);
    }
}

#[test]
fn frequency_and_clock_offsets() {
    for (f, ppm) in [(1000.0, 50.0), (-1000.0, -50.0)] {
        let (d, g, _) = run(
            GenOptions {
                freq_hz: f,
                sro_ppm: ppm,
                ..Default::default()
            },
            8.0,
            15.0,
            4096,
        );
        check_all(&d, &g, 8.0);
    }
}

#[test]
fn inverted_polarity() {
    // a receiver with the spectrum the other way round (I and Q swapped)
    let mut g = PocsagGen::new(GenOptions::default());
    let mut rx = PocsagReceiver::new();
    let mut buf = vec![Complex32::default(); 48_000 * 3];
    g.generate(&mut buf);
    for v in &mut buf {
        *v = Complex32::new(v.im, v.re);
    }
    let mut out = RxOutput::default();
    Receiver::process(&mut rx, &buf, &mut out);
    assert!(
        out.decodes
            .iter()
            .any(|d| d.summary == "RIC 1234563/3 alpha: HELLO WORLD"),
        "{:?}",
        out.decodes
    );
}

#[test]
fn block_size_independence() {
    let s = |block| {
        run(GenOptions::default(), 5.0, 12.0, block)
            .0
            .iter()
            .map(|d| (d.summary.clone(), d.fields.clone()))
            .collect::<Vec<_>>()
    };
    let a = s(4096);
    assert!(a.len() >= 4, "{a:?}");
    assert_eq!(a, s(37));
    assert_eq!(a, s(1));
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = PocsagReceiver::new();
    let mut out = RxOutput::default();
    Receiver::process(&mut rx, &[], &mut out);
    let mut r = Rng::new(5);
    let junk: Vec<Complex32> = (0..200_000)
        .map(|_| Complex32::new(r.uni() as f32 - 0.5, r.uni() as f32 - 0.5))
        .collect();
    Receiver::process(&mut rx, &junk, &mut out);
    Receiver::process(
        &mut rx,
        &vec![Complex32::new(f32::NAN, f32::NEG_INFINITY); 20_000],
        &mut out,
    );
    Receiver::process(&mut rx, &vec![Complex32::new(1e38, 1e38); 20_000], &mut out);
    Receiver::process(&mut rx, &junk[..5000], &mut out);
    assert!(out.decodes.is_empty());
    let _ = Receiver::status(&rx);
    Receiver::reset(&mut rx);
    assert_eq!(Receiver::status(&rx).decodes, 0);
}

/// Bits of a transmission -> FSK samples (no shaping), for hand-made transmissions.
fn fsk(bits: &[u8], baud: f64) -> Vec<Complex32> {
    let sps = 48_000.0 / baud;
    let n = (bits.len() as f64 * sps) as usize + 2000;
    let mut ph = 0.0f64;
    let mut out = vec![Complex32::default(); 2000];
    for i in 0..n - 2000 {
        let b = bits[((i as f64) / sps) as usize];
        ph += std::f64::consts::TAU * if b != 0 { -4500.0 } else { 4500.0 } / 48_000.0;
        out.push(Complex32::new(0.5 * ph.cos() as f32, 0.5 * ph.sin() as f32));
    }
    out.extend(std::iter::repeat_n(Complex32::default(), 2000));
    out
}

#[test]
fn damaged_page_is_not_output() {
    let pages = [
        signal::page(1234563, 3, PageKind::Alpha, "HELLO WORLD"),
        signal::page(1234560, 0, PageKind::Numeric, "911"),
    ];
    let good = signal::pocsag_bits(&pages);
    let decode = |bits: &[u8]| {
        let mut rx = PocsagReceiver::new();
        let mut out = RxOutput::default();
        Receiver::process(&mut rx, &fsk(bits, 1200.0), &mut out);
        out.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    assert_eq!(
        decode(&good),
        [
            "RIC 1234563/3 alpha: HELLO WORLD",
            "RIC 1234560/0 numeric: 911"
        ]
    );
    // two wrong bits in one word: repaired
    let mut two = good.clone();
    let w = 576 + 32 + 32 * 7; // the first data word of the alpha page (address in frame 3: word 6)
    two[w + 3] ^= 1;
    two[w + 17] ^= 1;
    assert_eq!(
        decode(&two),
        [
            "RIC 1234563/3 alpha: HELLO WORLD",
            "RIC 1234560/0 numeric: 911"
        ]
    );
    // three wrong bits (always detected: the code has distance 6): that page is dropped, the other one stays
    let mut three = two.clone();
    three[w + 9] ^= 1;
    assert_eq!(decode(&three), ["RIC 1234560/0 numeric: 911"]);
}

/// Prints pages decoded against the SNR: `cargo test pocsag::tests::sweep -- --ignored --nocapture`.
#[test]
#[ignore]
fn sweep() {
    for snr in [-6.0, -4.0, -2.0, 0.0, 2.0] {
        let (d, g, _) = run(GenOptions::default(), 16.0, snr, 4096);
        let sent = g.sent.iter().filter(|(t, _, _)| *t + 1.6 < 16.0).count();
        let by = |b: &str| d.iter().filter(|x| field(x, "baud") == Some(b)).count();
        eprintln!(
            "snr {snr}: {} of {sent} (512: {}, 1200: {}, 2400: {})",
            d.len(),
            by("512"),
            by("1200"),
            by("2400")
        );
    }
}

#[test]
fn noise_alone_gives_nothing() {
    let mut rx = PocsagReceiver::new();
    let mut out = RxOutput::default();
    let mut n = Noise(Rng::new(31));
    let mut buf = vec![Complex32::default(); 48_000];
    for _ in 0..30 {
        buf.fill(Complex32::default());
        n.add(&mut buf, 0.1);
        Receiver::process(&mut rx, &buf, &mut out);
    }
    assert!(out.decodes.is_empty(), "{:?}", out.decodes);
}
