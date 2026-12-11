// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests: generator -> noise -> receiver; offsets; bad input; block sizes; blocks with a bad check sequence
//! are not output.

use super::AcarsReceiver;
use super::signal::{self, AcarsGen, BlockSpec, GenOptions, Rng};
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
) -> (Vec<Decode>, AcarsGen, AcarsReceiver) {
    run_rx(opt, seconds, snr_db, block, AcarsReceiver::new())
}

/// `run` with a receiver of the caller.
pub(super) fn run_rx(
    opt: GenOptions,
    seconds: f64,
    snr_db: f32,
    block: usize,
    mut rx: AcarsReceiver,
) -> (Vec<Decode>, AcarsGen, AcarsReceiver) {
    let amp = opt.amp;
    let mut g = AcarsGen::new(opt);
    let mut noise = Noise(Rng::new(41));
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

pub(super) fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

/// The fields a block that was sent should decode to: (reg, label, text without the message number and flight).
fn want(s: &BlockSpec) -> (String, String, String) {
    let reg = s.reg.trim_start_matches('.').to_string();
    let text = s.text.clone().unwrap_or_default();
    (
        reg,
        String::from_utf8_lossy(&s.label).into_owned(),
        text.get(10..).unwrap_or("").to_string(),
    )
}

fn got(d: &Decode) -> (String, String, String) {
    (
        field(d, "reg").unwrap_or("").into(),
        field(d, "label").unwrap_or("").into(),
        field(d, "text").unwrap_or("").into(),
    )
}

/// The messages sent: (time of the last block, what the joined message decodes to, what each block alone decodes to).
pub(super) type SentMsg = (f64, (String, String, String), Vec<(String, String, String)>);

pub(super) fn messages(g: &AcarsGen) -> Vec<SentMsg> {
    let mut v: Vec<SentMsg> = Vec::new();
    let mut open = false;
    for (t, s) in &g.sent {
        let w = want(s);
        match v.last_mut() {
            Some(m) if open => {
                m.0 = *t;
                m.1.2.push_str(&w.2);
                m.2.push(w);
            }
            _ => v.push((*t, w.clone(), vec![w])),
        }
        open = !s.last;
    }
    v
}

/// Each decode is a message (or a block of one) that was sent, in order; at least `min` of the finished messages are there.
fn check(d: &[Decode], g: &AcarsGen, seconds: f64, min: f64) {
    let all = messages(g);
    let sent = all.iter().filter(|(t, _, _)| *t + 0.7 < seconds).count();
    assert!(sent >= 5, "only {sent} messages sent");
    let mut j = 0;
    for x in d {
        let gx = got(x);
        let k = all[j..]
            .iter()
            .position(|(_, whole, parts)| *whole == gx || parts.contains(&gx))
            .unwrap_or_else(|| panic!("not sent (or out of order): {}", x.summary));
        j += k + 1;
    }
    assert!(
        d.len() as f64 >= min * sent as f64,
        "decoded {} of {}: {:#?}",
        d.len(),
        sent,
        d.iter().map(|x| &x.summary).collect::<Vec<_>>()
    );
}

#[test]
fn decodes_generator_at_20_db() {
    let (d, g, rx) = run(GenOptions::default(), 10.0, 20.0, 4096);
    check(&d, &g, 10.0, 1.0);
    let labels: std::collections::HashSet<&str> =
        d.iter().filter_map(|x| field(x, "label")).collect();
    assert!(labels.len() >= 5, "{labels:?}");
    let first = &g.sent[0].1;
    let s = &d[0].summary;
    assert!(
        s.starts_with(&format!(
            "MODE 2 {:.>7} label {}",
            first.reg,
            String::from_utf8_lossy(&first.label)
        )),
        "{s}"
    );
    assert!(
        d.iter()
            .any(|x| x.summary.starts_with("MODE 2 .N123AB label")
                && x.summary.contains(" flight BA0123: ")),
        "{:?}",
        d.iter().map(|x| &x.summary).collect::<Vec<_>>()
    );
    let st = Receiver::status(&rx);
    assert_eq!(st.decodes, d.len() as u64);
    assert!(st.snr_db.unwrap_or(0.0) > 10.0, "{st:?}");
}

#[test]
fn decodes_at_4_db() {
    let (d, g, _) = run(GenOptions::default(), 10.0, 4.0, 4096);
    check(&d, &g, 10.0, 0.9);
}

/// The carrier 1.5 dB under the noise of the whole 48 kHz: 7 dB in 8 kHz by the count of docs/PERFORMANCE.md
/// (the receiver before the soft decoder needed 12 dB there for nine blocks in ten).
#[test]
fn decodes_a_weak_signal() {
    let (d, g, _) = run(GenOptions::default(), 40.0, -1.5, 4096);
    check(&d, &g, 40.0, 0.8);
}

#[test]
fn low_snr_gives_no_wrong_blocks() {
    // about half the blocks fail at -2.5 dB: the corrections are tried on all of them
    for snr in [-4.0, -2.5, -1.0] {
        let (d, g, _) = run(GenOptions::default(), 20.0, snr, 4096);
        check(&d, &g, 20.0, 0.0);
    }
}

#[test]
fn frequency_and_clock_offsets() {
    for (f, ppm) in [
        (1000.0, 50.0),
        (-1000.0, -50.0),
        (2000.0, 100.0),
        (-2000.0, -100.0),
    ] {
        let (d, g, _) = run(
            GenOptions {
                freq_hz: f,
                sro_ppm: ppm,
                ..Default::default()
            },
            10.0,
            20.0,
            4096,
        );
        check(&d, &g, 10.0, 1.0);
    }
}

/// Transmitters on the air may key off right after the DEL: the carrier is seen to go before the last
/// bytes of the block have come out of the demodulator (the off-air recording of the Signal
/// Identification Wiki gave no block at all before this was handled).
#[test]
fn carrier_off_right_after_del() {
    for (snr, min) in [(20.0, 1.0), (10.0, 0.9)] {
        let (d, g, _) = run(
            GenOptions {
                tail_s: 0.0,
                ..Default::default()
            },
            10.0,
            snr,
            4096,
        );
        check(&d, &g, 10.0, min);
    }
}

#[test]
fn block_size_independence() {
    let s = |block| {
        run(GenOptions::default(), 4.0, 14.0, block)
            .0
            .iter()
            .map(|d| (d.summary.clone(), d.fields.clone()))
            .collect::<Vec<_>>()
    };
    let a = s(4096);
    assert!(a.len() >= 3, "{a:?}");
    assert_eq!(a, s(37));
    assert_eq!(a, s(1));
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = AcarsReceiver::new();
    let mut out = RxOutput::default();
    Receiver::process(&mut rx, &[], &mut out);
    let mut r = Rng::new(5);
    let junk: Vec<Complex32> = (0..200_000)
        .map(|_| Complex32::new(r.uni() as f32 - 0.5, r.uni() as f32 - 0.5))
        .collect();
    Receiver::process(&mut rx, &junk, &mut out);
    Receiver::process(
        &mut rx,
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 20_000],
        &mut out,
    );
    Receiver::process(
        &mut rx,
        &vec![Complex32::new(3e38, -3e38); 20_000],
        &mut out,
    );
    Receiver::process(&mut rx, &junk[..5000], &mut out);
    assert!(out.decodes.is_empty());
    let _ = Receiver::status(&rx);
    Receiver::reset(&mut rx);
    assert_eq!(Receiver::status(&rx).decodes, 0);
}

/// A burst of the given bytes as the generator makes it (AM 60 %, MSK audio), with silence around it.
fn burst(bytes: &[u8]) -> Vec<Complex32> {
    let bits = signal::frame_bits(bytes);
    let mut out = vec![Complex32::default(); 4800];
    let mut ph = 0.0f64;
    let spb = 48_000.0 / signal::BAUD;
    for _ in 0..300 {
        out.push(Complex32::new(0.3, 0.0));
    }
    let n = (bits.len() as f64 * spb) as usize;
    for k in 0..n {
        let i = (k as f64 / spb) as usize;
        let prev = if i == 0 { 1 } else { bits[i - 1] };
        ph += std::f64::consts::TAU * if bits[i] == prev { 2400.0 } else { 1200.0 } / 48_000.0;
        out.push(Complex32::new(0.3 * (1.0 + 0.6 * ph.cos() as f32), 0.0));
    }
    out.extend(std::iter::repeat_n(Complex32::new(0.3, 0.0), 300));
    out.extend(std::iter::repeat_n(Complex32::default(), 4800));
    out
}

#[test]
fn bad_check_sequence_is_not_output() {
    let spec = BlockSpec {
        mode: b'2',
        reg: ".N123AB".into(),
        ack: 0x15,
        label: *b"H1",
        block_id: b'3',
        text: Some("M01ABA0123#M1B/PS POS N52123 E004321".into()),
        last: true,
    };
    let frame = signal::build_frame(&spec);
    let decode = |bytes: &[u8]| {
        let mut rx = AcarsReceiver::new();
        let mut out = RxOutput::default();
        Receiver::process(&mut rx, &burst(bytes), &mut out);
        out.decodes
    };
    let d = decode(&frame);
    assert_eq!(d.len(), 1);
    assert_eq!(
        d[0].summary,
        "MODE 2 .N123AB label H1 flight BA0123: #M1B/PS POS N52123 E004321"
    );
    assert_eq!(field(&d[0], "msg_num"), Some("M01A"));
    // the start of the block: 16 pre-key, '+', '*', SYN, SYN, SOH
    let body = 21;
    // one flipped bit: the parity points at it and the check sequence confirms the repair
    let mut one = frame.clone();
    one[body + 20] ^= 0x04;
    let d = decode(&one);
    assert_eq!(d.len(), 1);
    assert_eq!(field(&d[0], "repaired_bits"), Some("1"));
    // a wrong check byte together with a parity error elsewhere: not repairable, not output
    let mut bad = frame.clone();
    let n = bad.len();
    bad[n - 3] ^= 0x21;
    bad[body + 25] ^= 0x10;
    assert!(decode(&bad).is_empty());
    // two characters swapped (parity right, check sequence wrong): not output
    let mut swap = frame.clone();
    swap.swap(body + 22, body + 23);
    assert!(decode(&swap).is_empty());
}

#[test]
fn noise_alone_gives_nothing() {
    let mut rx = AcarsReceiver::new();
    let mut out = RxOutput::default();
    let mut n = Noise(Rng::new(13));
    let mut buf = vec![Complex32::default(); 48_000];
    for _ in 0..20 {
        buf.fill(Complex32::default());
        n.add(&mut buf, 0.05);
        Receiver::process(&mut rx, &buf, &mut out);
    }
    assert!(out.decodes.is_empty());
}

/// Prints blocks decoded against the SNR: `cargo test acars::tests::sweep -- --ignored --nocapture`.
#[test]
#[ignore]
fn sweep() {
    for snr in [-4.0, -2.0, 0.0, 2.0, 4.0] {
        let (d, g, _) = run(GenOptions::default(), 20.0, snr, 4096);
        let sent = g.sent.iter().filter(|(t, _)| *t + 0.7 < 20.0).count();
        eprintln!("snr {snr}: {} of {sent}", d.len());
    }
}

/// Many low-SNR runs, release build: `cargo test --release acars::tests::stress -- --ignored --nocapture`.
#[test]
#[ignore]
fn stress_wrong() {
    for seed in 1..6 {
        for snr in [-1.0, 0.0, 1.0] {
            let (d, g, rx) = run(
                GenOptions {
                    seed,
                    ..Default::default()
                },
                30.0,
                snr,
                4096,
            );
            eprintln!(
                "seed {seed} snr {snr}: {} {}",
                d.len(),
                Receiver::status(&rx).text
            );
            check(&d, &g, 30.0, 0.0);
        }
    }
}
