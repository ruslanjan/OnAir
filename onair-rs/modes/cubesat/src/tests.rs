// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator -> noise -> receiver tests, and the gr-satellites qa vectors through the stream hunter.

use crate::framing::*;
use crate::hunter::{MoreConfig, MoreFrame, MoreHunter};
use crate::rx::CubesatReceiver;
use crate::tx::{CubesatGen, GenFrame, cycle};
use onair_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput};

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

/// Carrier power 0.25 (amplitude 0.5); `cnr_db` carrier to noise in 25 kHz (as the C++ test signal).
fn add_noise(x: &mut [Complex32], cnr_db: f64, seed: u64) {
    let pn = 0.25 / 10f64.powf(cnr_db / 10.0) * (crate::RATE / 25_000.0);
    let sigma = (pn / 2.0).sqrt();
    let mut r = Rng(seed);
    for v in x.iter_mut() {
        *v += Complex32::new((sigma * r.gauss()) as f32, (sigma * r.gauss()) as f32);
    }
}

const ALL: ModeId = ModeId("cubesat_telemetry");

fn signal(only: Option<Framing>, cfo: f64, drift: f64, ppm: f64) -> Vec<Complex32> {
    let mut g = CubesatGen::with_options(ALL, only, cfo, drift, ppm);
    let mut x = vec![Complex32::default(); g.cycle_len() + 9600];
    g.generate(&mut x);
    // a quiet tail so the last frame leaves the duplicate window
    let n = x.len();
    x[n - 9600..].fill(Complex32::default());
    x
}

fn run_rx(rx: &mut CubesatReceiver, x: &[Complex32], block: usize) -> Vec<Decode> {
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
    }
    all
}

fn run(x: &[Complex32], block: usize) -> Vec<Decode> {
    run_rx(&mut CubesatReceiver::new(ALL, 0), x, block)
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

fn hexs(d: &[u8]) -> String {
    d.iter().map(|b| format!("{b:02x}")).collect()
}

/// How many of the sent frames came out (framing, baud and bytes equal), and the decodes that match none.
fn score(sent: &[GenFrame], got: &[Decode]) -> (usize, usize) {
    let mut found = 0;
    for s in sent {
        if got.iter().any(|d| {
            field(d, "framing") == Some(s.framing.name())
                && field(d, "baud") == Some(&s.baud.to_string())
                && field(d, "hex") == Some(&hexs(&s.data))
        }) {
            found += 1;
        }
    }
    let wrong = got
        .iter()
        .filter(|d| !sent.iter().any(|s| field(d, "hex") == Some(&hexs(&s.data))))
        .count();
    (found, wrong)
}

fn summaries(d: &[Decode]) -> Vec<&str> {
    d.iter().map(|d| d.summary.as_str()).collect()
}

#[test]
fn clean_cycle_every_framing() {
    let (sent, _) = cycle(None);
    let x = signal(None, 0.0, 0.0, 0.0);
    let d = run(&x, 4096);
    let (found, wrong) = score(&sent, &d);
    assert_eq!(found, sent.len(), "{:#?}", summaries(&d));
    assert_eq!(wrong, 0, "{:#?}", summaries(&d));
    assert_eq!(d.len(), sent.len(), "{:#?}", summaries(&d));
    // AX.25 named from the satellite table by its callsign
    let iss = d
        .iter()
        .find(|d| field(d, "from") == Some("RS0ISS"))
        .unwrap();
    assert_eq!(field(iss, "satellite"), Some("ISS (ARISS packet)"));
    assert!(iss.summary.contains("RS0ISS>CQ"), "{}", iss.summary);
    let m5 = d
        .iter()
        .find(|d| field(d, "framing") == Some(Framing::Ax100Mode5.name()))
        .unwrap();
    assert!(
        field(m5, "csp").unwrap().contains("1 -> 10"),
        "{:?}",
        m5.fields
    );
    let mob = d
        .iter()
        .find(|d| field(d, "framing") == Some(Framing::Mobitex.name()))
        .unwrap();
    assert_eq!(field(mob, "from"), Some("DP0TST"));
}

#[test]
fn noisy_cycle() {
    let (sent, _) = cycle(None);
    let mut x = signal(None, 0.0, 0.0, 0.0);
    add_noise(&mut x, 20.0, 1);
    let d = run(&x, 4096);
    let (found, wrong) = score(&sent, &d);
    assert_eq!(found, sent.len(), "{:#?}", summaries(&d));
    assert_eq!(wrong, 0, "{:#?}", summaries(&d));
}

#[test]
#[ignore]
fn sweep() {
    for only in [None]
        .into_iter()
        .chain(ALL_FRAMINGS.iter().map(|&f| Some(f)))
    {
        let (sent, _) = cycle(only);
        if sent.is_empty() {
            continue;
        }
        let mut line = format!("{:<36}", only.map_or("all", |f| f.name()));
        for db in [6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0] {
            let (mut f, mut w) = (0, 0);
            for seed in 0..3 {
                let mut x = signal(only, 0.0, 0.0, 0.0);
                add_noise(&mut x, db, 100 + seed);
                let (a, b) = score(&sent, &run(&x, 4096));
                f += a;
                w += b;
            }
            line += &format!(" {db}dB {f}/{} ({w})", 3 * sent.len());
        }
        println!("{line}");
    }
}

#[test]
fn frequency_doppler_and_clock_offsets() {
    let (sent, _) = cycle(None);
    // a static carrier error (the AFC mixes it out), a pass's Doppler ramp, a transmitter clock error
    for (cfo, drift, ppm) in [
        (6000.0, 0.0, 0.0),
        (-9000.0, 0.0, 0.0),
        (-6000.0, 400.0, 0.0),
        (1200.0, 0.0, 150.0),
        (-800.0, -150.0, -150.0),
    ] {
        let mut x = signal(None, cfo, drift, ppm);
        add_noise(&mut x, 16.0, 2);
        let d = run(&x, 4096);
        let (found, wrong) = score(&sent, &d);
        assert_eq!(
            (found, wrong),
            (sent.len(), 0),
            "cfo {cfo} drift {drift} ppm {ppm}: {:#?}",
            summaries(&d)
        );
    }
}

#[test]
fn block_size_independent() {
    let mut x = signal(None, 2500.0, 100.0, 50.0);
    add_noise(&mut x, 13.0, 3);
    let a: Vec<String> = run(&x, 4096).into_iter().map(|d| d.summary).collect();
    let b: Vec<String> = run(&x, 37).into_iter().map(|d| d.summary).collect();
    let c: Vec<String> = run(&x, 1).into_iter().map(|d| d.summary).collect();
    assert!(a.len() >= 8, "{a:#?}");
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = CubesatReceiver::new(ALL, 0);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng(5);
    let junk: Vec<Complex32> = (0..300_000)
        .map(|i| match i % 97 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, 1.0),
            2 => Complex32::new(-1e35, 1e35),
            _ => Complex32::new(r.gauss() as f32, r.gauss() as f32),
        })
        .collect();
    rx.process(&junk, &mut out);
    assert!(out.decodes.is_empty(), "{:#?}", summaries(&out.decodes));
    assert!(rx.status().level_db.is_finite());
    // random bits on the air (FSK of noise data) make no frames either
    let mut m = Vec::new();
    let mut th = 0.0f64;
    for i in 0..400_000 {
        if i % 10 == 0 {
            th += 0.0;
        }
        let dev = if (r.next_u64() >> 7) & 1 == 1 {
            3000.0
        } else {
            -3000.0
        };
        for _ in 0..1 {
            th += 2.0 * std::f64::consts::PI * dev / crate::RATE;
            m.push(Complex32::new(th.cos() as f32, th.sin() as f32) * 0.5);
        }
    }
    let d = run(&m, 4096);
    assert!(d.is_empty(), "{:#?}", summaries(&d));
    rx.reset();
    assert_eq!(rx.status().decodes, 0);
    let x = signal(None, 0.0, 0.0, 0.0);
    let d = run_rx(&mut rx, &x, 4096);
    let (sent, _) = cycle(None);
    assert_eq!(score(&sent, &d), (sent.len(), 0));
    assert!(rx.status().locked);
}

#[test]
fn views_report_their_framing_only() {
    for def in &crate::MODES[1..] {
        let mut g = (def.generator.unwrap())();
        assert_eq!(g.mode(), def.info.id);
        let mut x = vec![Complex32::default(); 6 * 96_000];
        g.generate(&mut x);
        add_noise(&mut x, 18.0, 4);
        let mut rx = (def.receiver)();
        assert_eq!(rx.mode(), def.info.id);
        let mut out = RxOutput::default();
        let mut all = Vec::new();
        for c in x.chunks(4096) {
            out.clear();
            rx.process(c, &mut out);
            all.append(&mut out.decodes);
        }
        assert!(!all.is_empty(), "{}", def.info.id);
        let fr = all[0]
            .fields
            .iter()
            .find(|(k, _)| k == "framing")
            .unwrap()
            .1
            .clone();
        assert!(
            all.iter()
                .all(|d| d.fields.iter().any(|(k, v)| k == "framing" && *v == fr))
        );
        assert!(all.iter().all(|d| d.mode == def.info.id));
    }
    // the whole cycle through the AX100 Mode 5 view: only its two frames
    let x = signal(None, 0.0, 0.0, 0.0);
    let mut rx = CubesatReceiver::new(ModeId("ax100_mode_5"), 1 << Framing::Ax100Mode5 as u32);
    let d = run_rx(&mut rx, &x, 4096);
    assert_eq!(d.len(), 2, "{:#?}", summaries(&d));
}

#[test]
fn params_and_naming() {
    let mut rx = CubesatReceiver::new(ALL, 0);
    for p in rx.params() {
        assert!(p.kind.check(&p.value).is_ok(), "{p:?}");
        rx.set_param(&p.key, &p.value).unwrap();
    }
    assert!(rx.set_param("nope", "1").is_err());
    assert!(rx.set_param("ccsds_len", "20").is_err());
    assert!(rx.set_param("concat_interleave", "3").is_err());
    rx.set_param(
        "satellites",
        "Test Sat|99001|437.5|8|4800|;Other|1|145.8|0|1200|TSTSAT",
    )
    .unwrap();
    rx.set_tuning(437.49e6, 0.0);
    let x = signal(None, 0.0, 0.0, 0.0);
    let d = run_rx(&mut rx, &x, 4096);
    let ng = d
        .iter()
        .find(|d| field(d, "framing") == Some(Framing::Ngham.name()))
        .unwrap();
    assert_eq!(field(ng, "satellite"), Some("Test Sat"));
    assert_eq!(field(ng, "norad"), Some("99001"));
    let g3 = d
        .iter()
        .find(|d| field(d, "from") == Some("TSTSAT-1"))
        .unwrap();
    assert_eq!(field(g3, "satellite"), Some("Other"));
    // the extra demodulator at another baud rate decodes nothing wrong on the cycle
    rx.set_param("extra_baud", "2400").unwrap();
    let d = run_rx(&mut rx, &x, 4096);
    let (sent, _) = cycle(None);
    assert_eq!(score(&sent, &d), (sent.len(), 0));
}

fn soft_of(bits: &[u8]) -> Vec<f32> {
    bits.iter()
        .map(|&b| if b != 0 { 1.0 } else { -1.0 })
        .collect()
}

fn hunt(s: &[f32], c: MoreConfig) -> Vec<MoreFrame> {
    let mut h = MoreHunter::new(c);
    let mut out = Vec::new();
    for &v in s {
        h.push(v, &mut out);
    }
    out
}

fn from_hex(h: &str) -> Vec<u8> {
    (0..h.len() / 2)
        .filter_map(|i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).ok())
        .collect()
}

fn repo_file(rel: &str) -> Option<Vec<u8>> {
    std::fs::read(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../..")
            .join(rel),
    )
    .ok()
}

#[test]
fn gr_satellites_usp_vectors() {
    // qa_usp_deframer.py: sync + coded frame + zeros as +-1 symbols -> the AX.25 frames
    let Some(txt) = repo_file("tests/data/usp/usp_qa_vectors.txt") else {
        eprintln!("USP qa vectors not found, skipped");
        return;
    };
    let txt = String::from_utf8_lossy(&txt);
    let (mut sync, mut ins, mut outs) = (Vec::new(), Vec::new(), Vec::new());
    let mut it = txt.split_whitespace();
    while let (Some(k), Some(h)) = (it.next(), it.next()) {
        match k {
            "sync" => sync = from_hex(h),
            "in" => ins.push(from_hex(h)),
            _ => outs.push(from_hex(h)),
        }
    }
    assert_eq!((ins.len(), outs.len(), sync.len()), (2, 2, 8));
    let mut s = Vec::new();
    for i in &ins {
        let mut all = sync.clone();
        all.extend_from_slice(i);
        all.extend(std::iter::repeat_n(0u8, 1500));
        s.extend(soft_of(&crate::fec::bits_of(&all)));
    }
    let v = hunt(&s, MoreConfig::default());
    for o in &outs {
        assert_eq!(
            v.iter()
                .filter(|f| f.framing == Some(Framing::Usp) && f.data == *o)
                .count(),
            1,
            "{} byte frame",
            o.len()
        );
    }
}

#[test]
fn gr_satellites_mobitex_vector() {
    // a real BEESAT-9 Mobitex-NX packet (callsign DP0BEM): soft symbols -> the frame mobitex_deframer outputs
    let (Some(sym), Some(want)) = (
        repo_file("tests/data/mobitex/qa_mobitex_deframer_symbols.f32"),
        repo_file("tests/data/mobitex/qa_mobitex_deframer_frame.bin"),
    ) else {
        eprintln!("Mobitex qa vectors not found, skipped");
        return;
    };
    let mut s: Vec<f32> = sym
        .chunks_exact(4)
        .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect();
    let mut r = Rng(9);
    s.extend((0..9000).map(|_| if r.next_u64() & 1 == 1 { 1.0 } else { -1.0 }));
    let v = hunt(&s, MoreConfig::default());
    let m: Vec<&MoreFrame> = v
        .iter()
        .filter(|f| f.framing == Some(Framing::Mobitex))
        .collect();
    assert!(m.iter().any(|f| f.data == want), "{m:#?}");
    assert!(m.iter().any(|f| f.callsign == "DP0BEM"));
}

#[test]
fn stream_hunter_both_polarities_with_bit_errors() {
    let mut r = Rng(11);
    let p: Vec<u8> = (0..80).map(|_| r.next_u64() as u8).collect();
    let concat = ConcatParams {
        frame_size: 223,
        conv: crate::fec::ConvKind::NasaDsn,
        differential: true,
        ..ConcatParams::default()
    };
    let cfg = MoreConfig {
        concat_params: concat,
        ..MoreConfig::default()
    };
    for inv in [false, true] {
        let mut bits = crate::fec::bits_of(&[0x55u8; 30]);
        bits.extend(crate::fec::bits_of(&u482c_encode(
            &p,
            U482C_CONV | U482C_RS | U482C_SCRAMBLER,
        )));
        bits.extend(crate::fec::bits_of(&[0x55u8; 30]));
        bits.extend(crate::fec::bits_of(&ngham_encode(&p, 2, true)));
        bits.extend(crate::fec::bits_of(&[0x55u8; 30]));
        bits.extend(ccsds_concat_encode(&p, &concat));
        bits.extend(crate::fec::bits_of(&[0x55u8; 300]));
        let mut s = soft_of(&bits);
        // scattered bit errors
        for i in (17..s.len()).step_by(211) {
            s[i] = -s[i];
        }
        if inv {
            s.iter_mut().for_each(|v| *v = -*v);
        }
        let v = hunt(&s, cfg);
        let mut want = p.clone();
        want.resize(223, 0);
        for (fr, d) in [
            (Framing::U482c, &p),
            (Framing::Ngham, &p),
            (Framing::CcsdsConcat, &want),
        ] {
            assert_eq!(
                v.iter()
                    .filter(|f| f.framing == Some(fr) && f.data == *d)
                    .count(),
                1,
                "{fr:?} inv {inv}: {v:#?}"
            );
        }
    }
}
