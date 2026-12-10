// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-S: test signal -> noise, carrier and clock offsets -> receiver; the packets of the chosen stream bit-exact.

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_isdbt::isdbs::core::*;
use rusty_air_sdr_mode_isdbt::isdbs::rx::IsdbsRx;
use rusty_air_sdr_mode_isdbt::isdbs::tx::{GenConfig, Generator, StreamSource};

fn source(id: u8, seed: u32) -> StreamSource {
    let mut c = 0u32;
    Box::new(move |p: &mut [u8; 188]| {
        p[1] = 0x01;
        p[2] = id;
        p[3] = 0x10 | (c & 15) as u8;
        let mut x = c.wrapping_mul(0x9E37_79B9) ^ seed ^ ((id as u32) << 24);
        p[4..8].copy_from_slice(&c.to_be_bytes());
        for b in p[8..].iter_mut() {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            *b = x as u8;
        }
        c += 1;
    })
}

fn expected(p: &[u8; 188], seed: u32) -> Option<(u8, u32)> {
    let id = p[2];
    let c = u32::from_be_bytes([p[4], p[5], p[6], p[7]]);
    let mut q = [0u8; 188];
    source_at(id, seed, c, &mut q);
    (q == *p).then_some((id, c))
}

fn source_at(id: u8, seed: u32, c: u32, p: &mut [u8; 188]) {
    p[0] = 0x47;
    p[1] = 0x01;
    p[2] = id;
    p[3] = 0x10 | (c & 15) as u8;
    let mut x = c.wrapping_mul(0x9E37_79B9) ^ seed ^ ((id as u32) << 24);
    p[4..8].copy_from_slice(&c.to_be_bytes());
    for b in p[8..].iter_mut() {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        *b = x as u8;
    }
}

struct Case {
    snr: f64,
    cfo: f64,
    ppm: f64,
    secs: f64,
    block: usize,
    select: Option<u8>,
    rate: f64,
}

impl Default for Case {
    fn default() -> Self {
        Case {
            snr: 200.0,
            cfo: 0.0,
            ppm: 0.0,
            secs: 0.12,
            block: 65536,
            select: None,
            rate: 2.0 * SYMBOL_RATE,
        }
    }
}

/// (good packets in order, bad packets after the first good one, stream ids seen)
fn run(c: Case) -> (usize, usize, Vec<u8>, IsdbsRx) {
    let seed = 77;
    let cfg = GenConfig {
        sample_rate: c.rate,
        snr_db: c.snr,
        cfo_hz: c.cfo,
        clock_ppm: c.ppm,
        seed: 5,
        streams: vec![
            StreamCfg {
                modulation: TC8PSK23,
                slots: 36,
                ts_id: 0x4010,
            },
            StreamCfg {
                modulation: QPSK34,
                slots: 8,
                ts_id: 0x4011,
            },
            StreamCfg {
                modulation: BPSK12,
                slots: 4,
                ts_id: 0x4012,
            },
        ],
        sources: vec![source(1, seed), source(2, seed), source(3, seed)],
        ..Default::default()
    };
    let mut g = Generator::new(cfg).unwrap();
    let mut rx = IsdbsRx::new(c.rate);
    rx.select = c.select;
    let n = (c.secs * c.rate) as usize;
    let mut buf = vec![Complex32::default(); c.block];
    let mut done = 0;
    let (mut good, mut bad, mut ids) = (0, 0, Vec::new());
    let mut last: Option<(u8, u32)> = None;
    while done < n {
        let k = c.block.min(n - done);
        g.generate(&mut buf[..k]);
        rx.feed(&buf[..k]);
        done += k;
        for p in rx.packets.drain(..) {
            match expected(&p.data, seed) {
                Some((id, cnt)) => {
                    if !ids.contains(&id) {
                        ids.push(id);
                    }
                    if let Some((lid, lc)) = last
                        && lid == id
                        && cnt != lc + 1
                    {
                        bad += 1;
                    }
                    last = Some((id, cnt));
                    good += 1;
                }
                None if good > 0 => bad += 1,
                None => {}
            }
        }
    }
    (good, bad, ids, rx)
}

#[test]
fn clean_tc8psk() {
    let (good, bad, ids, rx) = run(Case::default());
    eprintln!(
        "good {good} bad {bad} ids {ids:?} tmcc {} sf {} snr {:.1}",
        rx.tmcc_good,
        rx.super_frames,
        rx.snr_db()
    );
    assert!(good > 1000);
    assert_eq!(bad, 0);
    assert_eq!(ids, vec![1]);
}

fn expect_all(c: Case, min_good: usize, stream: u8) {
    let label = format!(
        "snr {} cfo {} ppm {} block {} rate {}",
        c.snr, c.cfo, c.ppm, c.block, c.rate
    );
    let (good, bad, ids, rx) = run(c);
    eprintln!(
        "{label}: good {good} bad {bad} rs {}/{} tmcc {}/{} est snr {:.1} dB cfo {:.0} Hz",
        rx.rs_ok,
        rx.rs_failed,
        rx.tmcc_good,
        rx.tmcc_bad,
        rx.snr_db(),
        rx.cfo_hz()
    );
    assert!(good >= min_good, "{label}: {good} good packets");
    assert_eq!(bad, 0, "{label}");
    assert_eq!(ids, vec![stream], "{label}");
}

#[test]
fn tc8psk_noise_positive_offsets_other_rate() {
    // 10 dB Es/N0, +1.5 MHz, clock +20 ppm, 50 Msps
    let c = Case {
        snr: 10.0,
        cfo: 1.5e6,
        ppm: 20.0,
        block: 4096,
        rate: 50.0e6,
        ..Default::default()
    };
    expect_all(c, 2500, 1);
}

#[test]
fn tc8psk_noise_negative_offsets_block_37() {
    // -3 MHz is beyond the 8th power's +-1.8 MHz: found on the folded neighbour
    let c = Case {
        snr: 11.0,
        cfo: -3.0e6,
        ppm: -30.0,
        block: 37,
        ..Default::default()
    };
    expect_all(c, 2500, 1);
}

#[test]
fn qpsk34_stream_selected() {
    let c = Case {
        snr: 6.5,
        cfo: 0.4e6,
        ppm: 5.0,
        select: Some(1),
        ..Default::default()
    };
    expect_all(c, 400, 2);
}

#[test]
fn bpsk12_stream_selected() {
    let c = Case {
        snr: 4.0,
        cfo: -0.2e6,
        select: Some(2),
        secs: 0.15,
        ..Default::default()
    };
    expect_all(c, 64, 3);
}

#[test]
fn block_sizes_give_the_same_packets() {
    let mut got = Vec::new();
    for block in [1, 37, 4096] {
        let cfg = GenConfig {
            snr_db: 12.0,
            cfo_hz: 0.3e6,
            streams: vec![StreamCfg {
                modulation: TC8PSK23,
                slots: 48,
                ts_id: 1,
            }],
            sources: vec![source(1, 9)],
            ..Default::default()
        };
        let mut g = Generator::new(cfg).unwrap();
        let mut x = vec![Complex32::default(); (0.07 * 2.0 * SYMBOL_RATE) as usize];
        g.generate(&mut x);
        let mut rx = IsdbsRx::new(2.0 * SYMBOL_RATE);
        let mut pk = Vec::new();
        for c in x.chunks(block) {
            rx.feed(c);
            pk.extend(rx.packets.drain(..).map(|p| (p.ok, p.data)));
        }
        got.push(pk);
    }
    assert!(got[0].len() >= 1000, "{} packets", got[0].len());
    assert!(got[0].iter().all(|p| p.0));
    assert!(got[0] == got[1] && got[1] == got[2]);
}

#[test]
fn junk_does_not_panic() {
    let mut rx = IsdbsRx::new(2.0 * SYMBOL_RATE);
    let mut s = 1u64;
    let mut v: Vec<Complex32> = (0..3_000_000)
        .map(|_| {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            Complex32::new(
                (s as u32 as f32 / 4e9) - 0.5,
                ((s >> 32) as u32 as f32 / 4e9) - 0.5,
            )
        })
        .collect();
    rx.feed(&v);
    rx.feed(&[]);
    for (i, x) in v.iter_mut().enumerate() {
        if i % 3 == 0 {
            *x = Complex32::new(f32::NAN, f32::INFINITY);
        } else if i % 3 == 1 {
            *x = Complex32::new(1e30, -1e30);
        }
    }
    rx.feed(&v);
    rx.feed(&vec![Complex32::default(); 500_000]);
    assert!(rx.packets.iter().all(|p| !p.ok) || rx.packets.is_empty());
    // too low a rate for the 28.86 Msym/s signal: nothing done
    let mut low = IsdbsRx::new(2.0e6);
    low.feed(&v[..100_000]);
    assert!(low.packets.is_empty());
}

/// Lowest Es/N0 (0.5 dB steps) with every packet of 0.12 s right, per modulation.
#[test]
#[ignore]
fn snr_sweep() {
    for (sel, name, from) in [
        (None, "TC8PSK 2/3", 7.0),
        (Some(1), "QPSK 3/4", 4.0),
        (Some(2), "BPSK 1/2", 0.0),
    ] {
        let mut snr = from;
        loop {
            let (good, bad, _, rx) = run(Case {
                snr,
                select: sel,
                secs: 0.12,
                ..Default::default()
            });
            eprintln!(
                "{name} {snr} dB: good {good} bad {bad} rs fail {}",
                rx.rs_failed
            );
            if good > 0 && bad == 0 && rx.rs_failed == 0 {
                eprintln!("{name}: threshold {snr} dB");
                break;
            }
            snr += 0.5;
        }
    }
}

#[test]
#[ignore]
fn bench_split() {
    let rate = 2.0 * SYMBOL_RATE;
    let cfg = GenConfig {
        sample_rate: rate,
        snr_db: 15.0,
        streams: vec![StreamCfg {
            modulation: TC8PSK23,
            slots: 48,
            ts_id: 1,
        }],
        sources: vec![source(1, 1)],
        ..Default::default()
    };
    let mut g = Generator::new(cfg).unwrap();
    let mut x = vec![Complex32::default(); (0.12 * rate) as usize];
    let t = std::time::Instant::now();
    g.generate(&mut x);
    eprintln!("gen {:?}", t.elapsed());
    let mut rx = IsdbsRx::new(rate);
    let t = std::time::Instant::now();
    for c in x.chunks(65536) {
        rx.feed(c);
    }
    eprintln!("rx {:?} packets {}", t.elapsed(), rx.packets.len());
}

#[test]
#[ignore]
fn bench_viterbi() {
    let n = 40000;
    let b: Vec<Branch> = (0..n)
        .map(|i| Branch {
            m: [(i % 7) as f32, 1.0, -0.5, (i % 3) as f32],
        })
        .collect();
    let forced = vec![-1i8; n];
    let mut bits = vec![0u8; n];
    let mut st = vec![0u8; n + 1];
    let t = std::time::Instant::now();
    for _ in 0..10 {
        viterbi(&b, Some(0), None, &forced, &mut bits, Some(&mut st));
    }
    eprintln!("viterbi 40k steps x10: {:?}", t.elapsed());
}
