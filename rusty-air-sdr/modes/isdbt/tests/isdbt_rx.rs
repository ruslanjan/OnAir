// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-T and ISDB-TSB: generator -> offsets and noise -> receiver, bit-exact transport packets per layer.

mod common;

use common::*;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_isdbt::isdbt::core::*;
use rusty_air_sdr_mode_isdbt::isdbt::rx::IsdbtRx;
use rusty_air_sdr_mode_isdbt::isdbt::tx::{Generator, counting_source};

struct Case {
    p: Params,
    frames: usize,
    snr: f64,
    cfo: f64,
    ppm: f64,
    block: usize,
}

fn run(c: &Case) -> ([Check; 3], IsdbtRx) {
    let seed = 7;
    let mut g = Generator::new(c.p, counting_source(seed)).expect("valid params");
    let fs = g.sample_rate();
    let mut rx = IsdbtRx::new(fs, c.p.bw_mhz, c.p.tsb);
    let mut noise = Noise::new(11);
    let mut ph = 0.0;
    let mut clk = (c.ppm != 0.0).then(|| clock(fs, c.ppm));
    let mut frame = Vec::new();
    let mut out = Vec::new();
    for _ in 0..c.frames {
        frame.clear();
        g.next_frame(&mut frame);
        let x: &mut Vec<Complex32> = if let Some(r) = clk.as_mut() {
            out.clear();
            r.process(&frame, &mut out);
            &mut out
        } else {
            &mut frame
        };
        impair(x, fs, c.snr, c.cfo, &mut noise, &mut ph);
        for blk in x.chunks(c.block) {
            rx.feed(blk);
        }
    }
    let pk = std::mem::take(&mut rx.packets);
    (check(&pk, seed), rx)
}

fn default_params() -> Params {
    Params {
        mode: 3,
        guard: GI8,
        partial: true,
        layer: [
            Layer::new(1, QPSK, R23, 2),
            Layer::new(12, QAM64, R34, 1),
            Layer::default(),
        ],
        ..Params::default()
    }
}

#[allow(clippy::needless_range_loop)]
fn expect(c: &[Check; 3], p: &Params, min_frames: usize) {
    for l in 0..3 {
        if !p.layer[l].used() {
            continue;
        }
        let k = packets_per_frame(p.mode, &p.layer[l]);
        assert!(c[l].exact, "layer {l}: {:?}", c[l]);
        assert_eq!(c[l].bad_after, 0, "layer {l}: {:?}", c[l]);
        assert!(
            c[l].good >= k * min_frames,
            "layer {l}: {:?}, {} per frame",
            c[l],
            k
        );
    }
}

#[test]
fn mode3_partial_64qam_clean() {
    let p = default_params();
    let (c, rx) = run(&Case {
        p,
        frames: 9,
        snr: 30.0,
        cfo: 0.0,
        ppm: 0.0,
        block: 4096,
    });
    eprintln!("{c:?} snr {:.1} {:?}", rx.snr_db(), rx.params());
    expect(&c, &p, 2);
}

#[test]
fn mode3_offsets_cfo_plus_clock() {
    let p = default_params();
    let (c, rx) = run(&Case {
        p,
        frames: 10,
        snr: 24.0,
        cfo: 31_300.0,
        ppm: 5.0,
        block: 4096,
    });
    eprintln!(
        "{c:?} cfo {:.0} sro {:.1} snr {:.1}",
        rx.cfo_hz(),
        rx.sro_ppm(),
        rx.snr_db()
    );
    expect(&c, &p, 2);
}

#[test]
fn mode2_three_layers_dqpsk_negative_offsets() {
    let p = Params {
        mode: 2,
        guard: GI16,
        partial: false,
        layer: [
            Layer::new(2, DQPSK, R12, 1),
            Layer::new(8, QAM16, R23, 1),
            Layer::new(3, QPSK, R34, 0),
        ],
        ..Params::default()
    };
    let (c, rx) = run(&Case {
        p,
        frames: 9,
        snr: 20.0,
        cfo: -12_300.0,
        ppm: -4.0,
        block: 37,
    });
    eprintln!("{c:?} cfo {:.0} sro {:.1}", rx.cfo_hz(), rx.sro_ppm());
    expect(&c, &p, 2);
}

#[test]
fn mode1_gi4_qpsk_low_snr() {
    let p = Params {
        mode: 1,
        guard: GI4,
        partial: false,
        layer: [
            Layer::new(13, QPSK, R12, 1),
            Layer::default(),
            Layer::default(),
        ],
        ..Params::default()
    };
    let (c, rx) = run(&Case {
        p,
        frames: 12,
        snr: 5.0,
        cfo: 2_000.0,
        ppm: 0.0,
        block: 4096,
    });
    eprintln!("{c:?} snr {:.1}", rx.snr_db());
    expect(&c, &p, 2);
}

#[test]
#[ignore]
fn bench_split() {
    let p = default_params();
    let mut g = Generator::new(p, counting_source(1)).unwrap();
    let t = std::time::Instant::now();
    let mut f = Vec::new();
    for _ in 0..8 {
        g.next_frame(&mut f);
    }
    eprintln!("gen 8 frames {:?}", t.elapsed());
    let mut rx = IsdbtRx::new(g.sample_rate(), 6, 0);
    let t = std::time::Instant::now();
    rx.feed(&f);
    eprintln!("rx 8 frames {:?} packets {}", t.elapsed(), rx.packets.len());
}

#[test]
fn bit_delay_two_symbols_model_and_8mhz() {
    let p = Params {
        mode: 2,
        guard: GI8,
        partial: false,
        layer: [
            Layer::new(13, QAM16, R12, 1),
            Layer::default(),
            Layer::default(),
        ],
        bit_delay_two_symbols: true,
        bw_mhz: 8,
        ..Params::default()
    };
    let (c, rx) = run(&Case {
        p,
        frames: 13,
        snr: 20.0,
        cfo: 5_000.0,
        ppm: 0.0,
        block: 4096,
    });
    eprintln!("{c:?} width {}", rx.channel_width());
    assert_eq!(rx.channel_width(), 8);
    expect(&c, &p, 2);
}

#[test]
fn tsb_one_segment() {
    let p = Params {
        mode: 3,
        guard: GI8,
        partial: true,
        layer: [
            Layer::new(1, QPSK, R12, 2),
            Layer::default(),
            Layer::default(),
        ],
        tsb: 1,
        ..Params::default()
    };
    let (c, rx) = run(&Case {
        p,
        frames: 9,
        snr: 12.0,
        cfo: 1_500.0,
        ppm: 3.0,
        block: 1000,
    });
    eprintln!("{c:?} snr {:.1}", rx.snr_db());
    expect(&c, &p, 2);
}

#[test]
fn tsb_three_segments_with_dqpsk() {
    let p = Params {
        mode: 3,
        guard: GI16,
        partial: true,
        layer: [
            Layer::new(1, DQPSK, R12, 1),
            Layer::new(2, QAM16, R12, 1),
            Layer::default(),
        ],
        tsb: 3,
        ..Params::default()
    };
    let (c, rx) = run(&Case {
        p,
        frames: 9,
        snr: 20.0,
        cfo: -2_500.0,
        ppm: 0.0,
        block: 4096,
    });
    eprintln!("{c:?} snr {:.1}", rx.snr_db());
    expect(&c, &p, 2);
}

#[test]
fn block_sizes_give_the_same_packets() {
    let p = Params {
        mode: 2,
        guard: GI8,
        partial: true,
        layer: [
            Layer::new(1, QAM16, R12, 1),
            Layer::default(),
            Layer::default(),
        ],
        tsb: 1,
        ..Params::default()
    };
    let mut g = Generator::new(p, counting_source(3)).unwrap();
    let fs = g.sample_rate();
    let mut sig = Vec::new();
    for _ in 0..8 {
        g.next_frame(&mut sig);
    }
    let mut noise = Noise::new(5);
    let mut ph = 0.0;
    impair(&mut sig, fs, 18.0, 700.0, &mut noise, &mut ph);
    let mut results = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut rx = IsdbtRx::new(fs, 6, 1);
        for blk in sig.chunks(b) {
            rx.feed(blk);
        }
        let pk: Vec<(usize, bool, [u8; 188])> =
            rx.packets.iter().map(|p| (p.layer, p.ok, p.data)).collect();
        results.push(pk);
    }
    assert!(
        results[0].iter().filter(|p| p.1).count() >= 96,
        "{}",
        results[0].len()
    );
    assert!(results[0] == results[1] && results[1] == results[2]);
}

#[test]
fn one_seg_receiver_takes_layer_a_out_of_isdbt() {
    let p = default_params();
    let mut g = Generator::new(p, counting_source(7)).unwrap();
    let fs = g.sample_rate();
    let rate = 2.048e6;
    let mut down = rusty_air_sdr_mode_isdbt::isdbt::resample::TrackingResampler::default();
    down.configure(fs, rate);
    let mut rx = IsdbtRx::new(rate, 6, 1);
    let mut f = Vec::new();
    let mut o = Vec::new();
    let mut noise = Noise::new(9);
    let mut ph = 0.0;
    for _ in 0..8 {
        f.clear();
        o.clear();
        g.next_frame(&mut f);
        impair(&mut f, fs, 25.0, 0.0, &mut noise, &mut ph);
        down.process(&f, &mut o);
        rx.feed(&o);
    }
    let c = check(&rx.packets, 7);
    eprintln!("{c:?} {:?}", rx.params());
    assert_eq!(rx.params().tsb, 1);
    assert!(
        c[0].exact && c[0].bad_after == 0 && c[0].good >= 2 * 31,
        "{c:?}"
    );
}

/// The first SNR (0.5 dB steps) at which every packet after the first good one is correct, over 8 frames.
#[test]
#[ignore]
fn snr_sweep() {
    let cases: Vec<(&str, Layer)> = vec![
        ("QPSK 1/2", Layer::new(13, QPSK, R12, 1)),
        ("QPSK 2/3", Layer::new(13, QPSK, R23, 1)),
        ("16QAM 1/2", Layer::new(13, QAM16, R12, 1)),
        ("16QAM 3/4", Layer::new(13, QAM16, R34, 1)),
        ("64QAM 3/4", Layer::new(13, QAM64, R34, 1)),
        ("64QAM 7/8", Layer::new(13, QAM64, R78, 1)),
        ("DQPSK 1/2", Layer::new(13, DQPSK, R12, 1)),
    ];
    for (name, l) in cases {
        let p = Params {
            mode: 3,
            guard: GI8,
            layer: [l, Layer::default(), Layer::default()],
            ..Params::default()
        };
        let mut snr = 1.0;
        loop {
            let (c, _) = run(&Case {
                p,
                frames: 8,
                snr,
                cfo: 0.0,
                ppm: 0.0,
                block: 65536,
            });
            if c[0].exact && c[0].bad_after == 0 && c[0].good > 0 {
                eprintln!("{name}: {snr} dB");
                break;
            }
            snr += 0.5;
            if snr > 30.0 {
                eprintln!("{name}: > 30 dB");
                break;
            }
        }
    }
}
