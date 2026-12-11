// SPDX-License-Identifier: GPL-3.0-or-later
//! APRS tests: generator -> noise -> receiver.

use super::rx::{AprsReceiver, describe};
use super::tx::{AprsGenerator, FRAMES, build_frame};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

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

/// Carrier power is 0.25 (amplitude 0.5). `cnr_db` is the carrier-to-noise
/// ratio in a 12.5 kHz channel.
fn add_noise(x: &mut [Complex32], cnr_db: f64, seed: u64) {
    let pn_48k = 0.25 / 10f64.powf(cnr_db / 10.0) * (48_000.0 / 12_500.0);
    let sigma = (pn_48k / 2.0).sqrt();
    let mut r = Rng(seed);
    for v in x.iter_mut() {
        *v += Complex32::new((sigma * r.gauss()) as f32, (sigma * r.gauss()) as f32);
    }
}

fn signal(g: &mut AprsGenerator, cycles: usize) -> Vec<Complex32> {
    let mut x = vec![Complex32::default(); g.cycle_len() * cycles + 4800];
    g.generate(&mut x);
    x
}

fn run(x: &[Complex32], block: usize) -> Vec<Decode> {
    let mut rx = AprsReceiver::new();
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(block) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
    }
    assert_eq!(rx.status().decodes as usize, all.len());
    all
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

fn summaries(d: &[Decode]) -> Vec<&str> {
    d.iter().map(|d| d.summary.as_str()).collect()
}

fn check(d: &[Decode], cycles: usize) {
    assert_eq!(d.len(), FRAMES.len() * cycles, "{:#?}", summaries(d));
    let s = summaries(d);
    assert_eq!(
        s[0],
        "N0CALL-9>APRS,WIDE1-1,WIDE2-1:!4903.50N/07201.75W>088/036/A=001234 Mobile on I-89"
    );
    let (lat, lon) = d[0].position.unwrap();
    assert!(
        (lat - 49.058_333).abs() < 1e-4 && (lon + 72.029_166).abs() < 1e-4,
        "{lat} {lon}"
    );
    assert_eq!(field(&d[0], "type"), Some("Position"));
    assert_eq!(field(&d[0], "from"), Some("N0CALL-9"));
    assert_eq!(field(&d[0], "course_deg"), Some("88"));
    assert!(
        s[1].starts_with("KD0WX>APN383,WIDE2-1:@092345z4901.00N/07205.00W_220/004"),
        "{}",
        s[1]
    );
    assert!(
        field(&d[1], "aprs").unwrap().contains("77 F"),
        "{:?}",
        d[1].fields
    );
    assert!(d[1].position.is_some());
    assert_eq!(
        s[2],
        "W1AW>APRS,K1RPT-1*,WIDE2-1::N0CALL-9 :Hello from Newington{17"
    );
    assert_eq!(field(&d[2], "type"), Some("Message"));
    assert_eq!(
        field(&d[2], "aprs"),
        Some("Message to N0CALL-9: Hello from Newington {17}")
    );
    assert_eq!(s[3], "K1ABC-2>APRS:>Net tonight 2100 on 146.520");
    assert_eq!(field(&d[3], "type"), Some("Status"));
    assert!(d[3].position.is_none());
    assert!(s[4].starts_with("W1ARC>APRS,WIDE2-2:;LEAGUE"), "{}", s[4]);
    assert_eq!(field(&d[4], "type"), Some("Object"));
    assert!(d[4].position.is_some());
}

#[test]
fn clean_signal() {
    let mut g = AprsGenerator::new();
    assert_eq!(g.mode(), crate::aprs::ID);
    let x = signal(&mut g, 2);
    let peak = x.iter().map(|v| v.norm()).fold(0.0f32, f32::max);
    assert!((peak - 0.5).abs() < 0.01);
    check(&run(&x, 4096), 2);
}

#[test]
fn noisy_signal() {
    let mut g = AprsGenerator::new();
    let mut x = signal(&mut g, 1);
    add_noise(&mut x, 12.0, 1);
    check(&run(&x, 4096), 1);
    // 9 dB: most frames (about 90 % over many seeds)
    let mut g = AprsGenerator::new();
    let mut x = signal(&mut g, 1);
    add_noise(&mut x, 9.0, 7);
    let n = run(&x, 4096).len();
    assert!(n >= 3, "{n} of {} at 9 dB", FRAMES.len());
}

#[test]
fn offsets_and_twist() {
    for (cfo, ppm, twist) in [
        (1000.0, 0.0, 0.0),
        (-1000.0, 50.0, 0.0),
        (0.0, -50.0, -6.0),
        (300.0, 0.0, 6.0),
    ] {
        let mut g = AprsGenerator::with_options(cfo, ppm, twist);
        let mut x = signal(&mut g, 1);
        add_noise(&mut x, 15.0, 2);
        let d = run(&x, 4096);
        assert_eq!(
            d.len(),
            FRAMES.len(),
            "cfo {cfo} ppm {ppm} twist {twist}: {:#?}",
            summaries(&d)
        );
    }
}

#[test]
fn weak_signal() {
    // 6 dB in 12.5 kHz, below the threshold of a plain discriminator (which got 1 frame in 300 here):
    // the weighted discriminator behind the narrow filter gets nearly all (99.7 % over many frames)
    let mut n = 0;
    for seed in 0..4 {
        let mut g = AprsGenerator::new();
        let mut x = signal(&mut g, 1);
        add_noise(&mut x, 6.0, 40 + seed);
        n += run(&x, 4096).len();
    }
    assert!(
        n >= 4 * FRAMES.len() - 2,
        "{n} of {} at 6 dB",
        4 * FRAMES.len()
    );
}

#[test]
fn carrier_offset_is_followed() {
    // 3 kHz off (20 ppm at 145 MHz): the offset is found in the preamble of the first frame
    for cfo in [3000.0, -2500.0] {
        let mut g = AprsGenerator::with_options(cfo, 0.0, 0.0);
        let mut x = signal(&mut g, 1);
        add_noise(&mut x, 8.0, 5);
        let mut rx = AprsReceiver::new();
        let mut out = RxOutput::default();
        for c in x.chunks(4096) {
            rx.process(c, &mut out);
        }
        assert_eq!(
            out.decodes.len(),
            FRAMES.len(),
            "cfo {cfo}: {:#?}",
            summaries(&out.decodes)
        );
        let text = rx.status().text;
        let hz: f64 = text
            .rsplit("offset ")
            .next()
            .and_then(|t| t.trim_end_matches(" Hz").parse().ok())
            .unwrap_or_else(|| panic!("{text}"));
        assert!((hz - cfo).abs() < 150.0, "cfo {cfo}: {text}");
    }
}

#[test]
fn a_frame_at_the_end_of_the_input_comes_with_the_flush() {
    // the input stops with the last flag of the last frame (a file, a transmit loop-back)
    let mut g = AprsGenerator::new();
    let x = signal(&mut g, 1);
    let end = x.iter().rposition(|v| v.norm() > 0.1).unwrap() + 1;
    let mut rx = AprsReceiver::new();
    let mut out = RxOutput::default();
    for c in x[..end].chunks(4096) {
        rx.process(c, &mut out);
    }
    assert_eq!(out.decodes.len(), FRAMES.len() - 1);
    let last = rx.flush();
    assert_eq!(last.decodes.len(), 1, "{:#?}", summaries(&last.decodes));
    assert!(
        last.decodes[0]
            .summary
            .starts_with(FRAMES[FRAMES.len() - 1].from)
    );
}

#[test]
fn block_size_independent() {
    let mut g = AprsGenerator::new();
    let mut x = signal(&mut g, 1);
    add_noise(&mut x, 11.0, 3);
    let a: Vec<String> = run(&x, 4096).into_iter().map(|d| d.summary).collect();
    let b: Vec<String> = run(&x, 37).into_iter().map(|d| d.summary).collect();
    let c: Vec<String> = run(&x, 1).into_iter().map(|d| d.summary).collect();
    assert!(!a.is_empty());
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = AprsReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng(5);
    let junk: Vec<Complex32> = (0..48_000)
        .map(|i| match i % 89 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, 1.0),
            2 => Complex32::new(-1e35, 1e35),
            _ => Complex32::new(r.gauss() as f32, r.gauss() as f32),
        })
        .collect();
    rx.process(&junk, &mut out);
    assert!(out.decodes.is_empty());
    assert!(rx.status().level_db.is_finite());
    rx.reset();
    assert_eq!(rx.status().decodes, 0);
    let mut g = AprsGenerator::new();
    let x = signal(&mut g, 1);
    rx.process(&x, &mut out);
    assert_eq!(out.decodes.len(), FRAMES.len());
    assert!(rx.status().locked);
}

#[test]
fn crc_failure_is_not_output() {
    // a corrupted stretch inside the first frame: that frame is lost, the others decode
    let mut g = AprsGenerator::new();
    let mut x = signal(&mut g, 1);
    let s = (0.4 * 48_000.0) as usize + (32 * 8 * 40) + 4000; // after the lead and the preamble
    for v in &mut x[s..s + 200] {
        *v = Complex32::new(0.5, 0.0);
    }
    let d = run(&x, 4096);
    assert_eq!(d.len(), FRAMES.len() - 1, "{:#?}", summaries(&d));
    assert!(!d[0].summary.starts_with("N0CALL-9"));
    // the frame layer refuses malformed addresses
    let mut f = build_frame(&FRAMES[0]);
    f.truncate(f.len() - 2);
    assert!(describe(&f).is_some());
    f[0] = 0x01;
    assert!(describe(&f).is_none());
}

#[test]
fn a_poor_slicer_alone_is_not_believed() {
    // a good FCS from a slicer that had many weak decisions in the frame is most likely a damaged frame
    // that passed by chance: it counts only when a second slicer gives the same frame
    let frame = |i: usize| {
        let mut f = build_frame(&FRAMES[i]);
        f.truncate(f.len() - 2);
        f
    };
    let mut rx = AprsReceiver::new();
    let mut out = RxOutput::default();
    let s = 48_000; // a second between the transmissions
    rx.offer(&frame(0), false, s, &mut out);
    rx.offer(&frame(1), true, 2 * s, &mut out);
    assert!(out.decodes.is_empty(), "one slicer that was not sure");
    rx.offer(&frame(0), false, 3 * s, &mut out);
    assert_eq!(out.decodes.len(), 1, "a sure slicer is believed alone");
    rx.offer(&frame(0), false, 3 * s + 20, &mut out);
    rx.offer(&frame(2), true, 4 * s, &mut out);
    assert_eq!(out.decodes.len(), 2, "two slicers with the same frame");
    // one transmission is one frame: the one that the most slicers give
    rx.offer(&frame(3), true, 4 * s + 10, &mut out);
    rx.offer(&frame(3), false, 4 * s + 30, &mut out);
    rx.offer(&frame(4), true, 5 * s, &mut out);
    assert_eq!(out.decodes.len(), 3);
    assert!(
        out.decodes[2].summary.starts_with(FRAMES[3].from),
        "{}",
        out.decodes[2].summary
    );
    assert_eq!(rx.status().decodes, 3);
}

#[test]
#[ignore]
fn sweep() {
    for db in [4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 12.0] {
        let mut tot = 0;
        for seed in 0..4 {
            let mut g = AprsGenerator::new();
            let mut x = signal(&mut g, 1);
            add_noise(&mut x, db, 100 + seed);
            tot += run(&x, 4096).len();
        }
        println!("CNR {db}: {tot} of {}", 4 * FRAMES.len());
    }
}

#[test]
fn a_carrier_without_frames_is_not_a_lock() {
    // quiet first (the noise floor is learnt), then a bare FM carrier: seen, but nothing decodes
    let mut x = vec![Complex32::default(); 48_000 * 4];
    for v in x[48_000 * 2..].iter_mut() {
        *v = Complex32::new(0.5, 0.0);
    }
    add_noise(&mut x, 30.0, 9);
    let mut rx = AprsReceiver::new();
    let mut out = RxOutput::default();
    for c in x.chunks(4096) {
        rx.process(c, &mut out);
    }
    let st = rx.status();
    assert!(out.decodes.is_empty());
    assert!(st.text.starts_with("carrier"), "{}", st.text);
    assert!(!st.locked, "{}", st.text);
}
