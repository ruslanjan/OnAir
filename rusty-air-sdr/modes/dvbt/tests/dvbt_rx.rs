// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T end to end: the modulator, a channel, the demodulator; the transport stream must come out bit-exact.

mod common;

use common::*;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_dvbt::dvbt::core::*;
use rusty_air_sdr_mode_dvbt::dvbt::fec::FecOut;
use rusty_air_sdr_mode_dvbt::dvbt::modulator::DvbtModulator;
use rusty_air_sdr_mode_dvbt::dvbt::rx::DvbtDemod;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};
use std::sync::{Arc, Mutex};

const FS: f64 = 64e6 / 7.0;

fn signal(p: Params, seconds: f64) -> (Vec<Complex32>, Sent) {
    let sent: Sent = Arc::new(Mutex::new(Vec::new()));
    let s2 = sent.clone();
    let mut ts = TsGen::new(TsGenConfig::default());
    let mut m = DvbtModulator::new(
        p,
        Box::new(move || {
            let pk = ts.next_packet();
            s2.lock().unwrap().push(pk);
            pk
        }),
    );
    let mut x = Vec::new();
    // a little silence first, so the receiver starts in the middle of nothing
    x.resize(3000, Complex32::new(0.0, 0.0));
    let n = (seconds * FS) as usize;
    while x.len() < n {
        m.next_symbol(&mut x);
    }
    (x, sent)
}

fn run(x: &[Complex32], block: usize) -> (Vec<[u8; 188]>, usize, DvbtDemod) {
    let mut d = DvbtDemod::new(FS);
    let mut out = Vec::new();
    for c in x.chunks(block) {
        d.feed(c, &mut out);
    }
    let mut pk = Vec::new();
    let mut losses = 0;
    for o in out {
        match o {
            FecOut::Packet(p) => pk.push(p),
            FecOut::Loss => losses += 1,
        }
    }
    (pk, losses, d)
}

fn params(mode: u8, guard: u8, modulation: u8, cr: u8) -> Params {
    Params {
        mode,
        guard,
        modulation,
        cr_hp: cr,
        cr_lp: cr,
        ..Default::default()
    }
}

fn expect(p: Params, seconds: f64, snr: f64, cfo: f64, ppm: f64, min_packets: usize) {
    let (mut x, sent) = signal(p, seconds);
    if ppm != 0.0 {
        x = resample_ppm(&x, ppm);
    }
    if cfo != 0.0 {
        shift(&mut x, cfo, FS);
    }
    add_noise(&mut x, snr, 7);
    let t = std::time::Instant::now();
    let (got, losses, d) = run(&x, 4096);
    let el = t.elapsed().as_secs_f64();
    let sent = sent.lock().unwrap();
    let (ok, all) = check_stream(&sent, &got);
    let st = d.status();
    eprintln!(
        "{p:?} snr {snr} cfo {cfo} ppm {ppm}: {ok}/{all} packets in order, {losses} losses, sent {}, status {st:?}, {:.2} s for {seconds} s",
        sent.len(),
        el
    );
    assert_eq!(st.params.map(|q| q.same_layout(&p)), Some(true));
    assert!(ok == all && ok >= min_packets, "{ok}/{all}");
}

#[test]
fn dvbt_8k_64qam_clean() {
    expect(params(MODE_8K, 2, 2, 1), 0.6, 30.0, 0.0, 0.0, 2000);
}

#[test]
fn dvbt_2k_qpsk() {
    expect(params(MODE_2K, 0, 0, 0), 0.5, 8.0, 0.0, 0.0, 500);
}

#[test]
fn dvbt_cfo_and_clock_offset() {
    expect(params(MODE_8K, 2, 1, 1), 0.5, 20.0, 31_000.0, 4.0, 1000);
}

#[test]
fn dvbt_2k_negative_cfo_slow_clock() {
    expect(params(MODE_2K, 3, 1, 2), 0.4, 20.0, -12_345.0, -5.0, 800);
}

#[test]
fn dvbt_block_sizes_agree() {
    let p = params(MODE_2K, 2, 1, 1);
    let (mut x, sent) = signal(p, 0.2);
    add_noise(&mut x, 25.0, 3);
    let (a, _, _) = run(&x, 4096);
    let (b, _, _) = run(&x, 37);
    let (c, _, _) = run(&x, 1);
    let sent = sent.lock().unwrap();
    let (ok, all) = check_stream(&sent, &a);
    eprintln!(
        "block sizes: {} {} {} packets, {ok}/{all} in order",
        a.len(),
        b.len(),
        c.len()
    );
    assert!(ok == all && ok > 300);
    assert!(a == b && a == c);
}

/// Where decoding stops (run by hand: `cargo test --release --test dvbt_rx -- --ignored --nocapture`).
#[test]
#[ignore]
fn dvbt_snr_sweep() {
    for (p, snrs) in [
        (params(MODE_8K, 2, 2, 1), [14.0, 15.0, 15.5, 16.0]),
        (params(MODE_8K, 2, 1, 1), [9.5, 10.0, 10.5, 11.0]),
        (params(MODE_2K, 2, 0, 0), [2.5, 3.0, 3.5, 4.0]),
    ] {
        for snr in snrs {
            let (mut x, sent) = signal(p, 0.4);
            add_noise(&mut x, snr, 5);
            let (got, losses, d) = run(&x, 4096);
            let (ok, all) = check_stream(&sent.lock().unwrap(), &got);
            eprintln!(
                "mod {} cr {} snr {snr}: {ok}/{all} ok, {losses} losses, est {:.1} dB, rs_failed {}",
                p.modulation,
                p.cr_hp,
                d.status().snr_db,
                d.status().rs_failed
            );
        }
    }
}

#[test]
fn dvbt_hierarchical_both_streams() {
    // 8K 64-QAM alpha 2, HP 1/2 and LP 3/4 carrying different streams
    let p = Params {
        mode: MODE_8K,
        guard: 1,
        modulation: 2,
        hier: 2,
        cr_hp: 0,
        cr_lp: 2,
        ..Default::default()
    };
    let sent_hp: Sent = Arc::new(Mutex::new(Vec::new()));
    let sent_lp: Sent = Arc::new(Mutex::new(Vec::new()));
    let (a, b) = (sent_hp.clone(), sent_lp.clone());
    let mut ts = TsGen::new(TsGenConfig::default());
    let mut ts2 = TsGen::new(TsGenConfig::default());
    let mut m = DvbtModulator::new(
        p,
        Box::new(move || {
            let pk = ts.next_packet();
            a.lock().unwrap().push(pk);
            pk
        }),
    );
    m.set_lp_source(Box::new(move || {
        let mut pk = ts2.next_packet();
        pk[187] ^= 0x5A; // a different stream
        b.lock().unwrap().push(pk);
        pk
    }));
    let mut x = vec![Complex32::new(0.0, 0.0); 3000];
    while x.len() < (0.4 * FS) as usize {
        m.next_symbol(&mut x);
    }
    add_noise(&mut x, 26.0, 9);
    for (lp, sent) in [(false, &sent_hp), (true, &sent_lp)] {
        let mut d = DvbtDemod::new(FS);
        d.set_low_priority(lp);
        let mut out = Vec::new();
        for c in x.chunks(4096) {
            d.feed(c, &mut out);
        }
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
        let (ok, all) = check_stream(&sent.lock().unwrap(), &got);
        eprintln!("hierarchical lp {lp}: {ok}/{all}");
        assert!(ok == all && ok > 300, "lp {lp}: {ok}/{all}");
    }
}

#[test]
fn dvbt_4k_indepth() {
    let p = Params {
        mode: MODE_4K,
        guard: 2,
        modulation: 1,
        cr_hp: 1,
        cr_lp: 1,
        indepth: true,
        ..Default::default()
    };
    expect(p, 0.4, 22.0, 5_000.0, 0.0, 800);
}
