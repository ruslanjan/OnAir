// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T2 end to end: the modulator, a channel, the demodulator; the transport stream must come out bit-exact.

mod common;

use common::*;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_dvbt::dvbt::fec::FecOut;
use rusty_air_sdr_mode_dvbt::t2::fec::PlpFec;
use rusty_air_sdr_mode_dvbt::t2::modulator::{T2Modulator, T2TxParams};
use rusty_air_sdr_mode_dvbt::t2::rx::T2Demod;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};
use std::sync::{Arc, Mutex};

const FS: f64 = 64e6 / 7.0;

pub fn signal(p: T2TxParams, frames: usize) -> (Vec<Complex32>, Sent) {
    let sent: Sent = Arc::new(Mutex::new(Vec::new()));
    let s2 = sent.clone();
    let mut ts = TsGen::new(TsGenConfig::default());
    let mut m = T2Modulator::new(
        p,
        Box::new(move || {
            let pk = ts.next_packet();
            s2.lock().unwrap().push(pk);
            pk
        }),
    )
    .expect("valid parameters");
    let mut x = vec![Complex32::new(0.0, 0.0); 5000];
    for _ in 0..frames {
        m.next_frame(&mut x);
    }
    x.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), 5000));
    (x, sent)
}

fn measure(
    p: T2TxParams,
    frames: usize,
    snr: f64,
    cfo: f64,
    ppm: f64,
    block: usize,
) -> (usize, usize) {
    let (mut x, sent) = signal(p, frames);
    if ppm != 0.0 {
        x = resample_ppm(&x, ppm);
    }
    if cfo != 0.0 {
        shift(&mut x, cfo, FS);
    }
    add_noise(&mut x, snr, 11);
    let t = std::time::Instant::now();
    let mut d = T2Demod::new(FS);
    let mut out = Vec::new();
    for c in x.chunks(block) {
        d.feed(c, &mut out);
    }
    let el = t.elapsed().as_secs_f64();
    let got: Vec<[u8; 188]> = out
        .iter()
        .filter_map(|o| {
            if let FecOut::Packet(p) = o {
                Some(*p)
            } else {
                None
            }
        })
        .collect();
    let sent = sent.lock().unwrap();
    let (ok, all) = check_stream(&sent, &got);
    let st = d.status();
    eprintln!(
        "{:?} snr {snr} cfo {cfo} ppm {ppm}: {ok}/{all} in order of {} sent; level {} snr {:.1} cfo {:.1} ppm {:.2} blocks {}/{} note '{}' {:.2} s for {:.2} s",
        p.plp,
        sent.len(),
        st.level,
        st.snr_db,
        st.cfo_hz,
        st.clock_ppm,
        st.blocks_ok,
        st.blocks_failed,
        st.note,
        el,
        x.len() as f64 / FS
    );
    (ok, all)
}

fn expect(
    p: T2TxParams,
    frames: usize,
    snr: f64,
    cfo: f64,
    ppm: f64,
    block: usize,
    min_packets: usize,
) {
    let (ok, all) = measure(p, frames, snr, cfo, ppm, block);
    assert!(ok == all && ok >= min_packets, "{ok}/{all}");
}

#[test]
fn t2_8k_64qam_clean() {
    expect(T2TxParams::default(), 3, 30.0, 0.0, 0.0, 4096, 1000);
}

/// Where decoding stops (run by hand: `cargo test --release --test t2_rx -- --ignored --nocapture`).
#[test]
#[ignore]
fn t2_snr_sweep() {
    let mut qpsk = T2TxParams::default();
    qpsk.plp.modulation = 0;
    let mut q16 = T2TxParams::default();
    q16.plp.modulation = 1;
    for (p, snrs) in [
        (T2TxParams::default(), [12.5, 13.0, 13.5, 14.0]),
        (q16, [8.5, 9.0, 9.5, 10.0]),
        (qpsk, [2.0, 2.5, 3.0, 3.5]),
    ] {
        for snr in snrs {
            measure(p, 2, snr, 0.0, 0.0, 65536);
        }
    }
}

/// The receiver's own error floor, unrotated 64-QAM without noise to speak of.
#[test]
#[ignore]
fn t2_evm_plain() {
    let mut p = T2TxParams::default();
    p.plp.rotation = false;
    expect(p, 2, 60.0, 0.0, 0.0, 65536, 0);
}

#[test]
fn t2_cfo_and_clock_offset() {
    // 40 kHz off (more than one carrier spacing) and the receiver's clock 5 ppm fast
    expect(T2TxParams::default(), 3, 22.0, 40_000.0, 5.0, 4096, 1000);
}

#[test]
fn t2_negative_cfo_slow_clock() {
    expect(T2TxParams::default(), 3, 22.0, -23_456.0, -4.0, 1000, 1000);
}

#[allow(clippy::too_many_arguments)]
fn tx(
    fft: u8,
    gi: u8,
    ext: bool,
    pp: u8,
    l1_mod: u32,
    short: bool,
    rate: u8,
    modulation: u8,
    rotation: bool,
) -> T2TxParams {
    T2TxParams {
        fft,
        gi,
        ext,
        pp,
        l1_mod,
        plp: PlpFec {
            short,
            rate,
            modulation,
            rotation,
        },
        ..Default::default()
    }
}

#[test]
fn t2_32k_256qam_extended() {
    // 32K, GI 19/256, PP4, extended carriers, 256-QAM 3/5, L1 in 64-QAM
    expect(
        tx(5, 6, true, 3, 3, false, 1, 3, true),
        2,
        30.0,
        3_000.0,
        1.0,
        4096,
        1000,
    );
}

#[test]
fn t2_16k_16qam() {
    expect(
        tx(4, 3, false, 0, 2, false, 3, 1, true),
        3,
        20.0,
        -7_000.0,
        0.0,
        4096,
        500,
    );
}

#[test]
fn t2_2k_qpsk_short_frames() {
    // 2K, GI 1/32, PP7, QPSK 1/2 16K blocks, L1 in BPSK
    expect(
        tx(0, 0, false, 6, 0, true, 0, 0, false),
        4,
        6.0,
        1_000.0,
        0.0,
        4096,
        200,
    );
}

#[test]
fn t2_1k_and_4k() {
    expect(
        tx(3, 1, false, 1, 1, true, 2, 1, true),
        4,
        20.0,
        0.0,
        0.0,
        4096,
        100,
    );
    expect(
        tx(2, 2, false, 1, 1, false, 4, 1, false),
        3,
        20.0,
        0.0,
        0.0,
        4096,
        300,
    );
}

#[test]
fn t2_block_sizes_agree() {
    let p = tx(0, 2, false, 1, 1, true, 2, 1, true);
    let (mut x, sent) = signal(p, 3);
    add_noise(&mut x, 25.0, 3);
    let run = |block: usize| -> Vec<[u8; 188]> {
        let mut d = T2Demod::new(FS);
        let mut out = Vec::new();
        for c in x.chunks(block) {
            d.feed(c, &mut out);
        }
        out.iter()
            .filter_map(|o| {
                if let FecOut::Packet(p) = o {
                    Some(*p)
                } else {
                    None
                }
            })
            .collect()
    };
    let (a, b, c) = (run(4096), run(37), run(1));
    let (ok, all) = check_stream(&sent.lock().unwrap(), &a);
    eprintln!(
        "block sizes: {} {} {} packets, {ok}/{all} in order",
        a.len(),
        b.len(),
        c.len()
    );
    assert!(ok == all && ok > 100);
    assert!(a == b && a == c);
}
