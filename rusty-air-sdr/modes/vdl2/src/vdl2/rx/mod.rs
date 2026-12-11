// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The VDL Mode 2 receiver: every 25 kHz channel of a list at once. Each channel is mixed to 0 Hz and decimated to 105 kHz (10
//! samples per symbol); a training-sequence detector runs on a burst-search filter, a found burst is demodulated (fine timing on the
//! training symbols, a decision-directed phase loop and a Gardner timing loop over the burst), the header is decoded (single error
//! correction), then the body (Reed-Solomon, HDLC, FCS) and the frames (AVLC, X.25 / CLNP, XID, ACARS, ADS-C). The C++ `vdl2_rx.cpp`.

use super::acars::{Fed, Msg, Reassembler, parse_frame};
use super::frame::{HEADER_BITS, PREAMBLE};
use crate::common::{Channelizer, channels_text, dist_nm, parse_channels, pos_plausible_within};
use crate::d8psk::{GRAY_BITS, SYMBOL_RATE};
use rusty_air_sdr_core::{Complex32, Decode, Hz, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::fir::{Window, lowpass_taps_with};
use rusty_air_sdr_vdl2::bits::{header_decode, layout, scramble};
use std::f64::consts::PI;

mod demod;
mod finish;
mod world;

pub use world::*;

/// Input rate: 525 kHz holds the European channels (136.675 to 136.975 MHz around 136.825).
pub const RATE: f64 = 525_000.0;
/// Channel rate: 10 samples per symbol.
const FS1: f64 = 105_000.0;
const T: f64 = FS1 / SYMBOL_RATE;
const RING: usize = 1 << 16;
const MASK: u64 = (RING - 1) as u64;
const PRE: usize = 16;
/// Default tuning: between two channels, so the DC spike of a radio falls on none.
pub const DEFAULT_CENTER: f64 = 136.85e6;

#[derive(Clone, Default)]
struct ChanInfo {
    bursts: u64,
    good: u64,
    bad: u64,
    frames: u64,
    last_heard: f64,
    level_db: f32,
    snr_db: f32,
    cfo_hz: f32,
}

struct Chan {
    freq: f64,
    off: f64,
    in_band: bool,
    cz: Channelizer,
    x1: Vec<Complex32>,
    x2: Vec<Complex32>,
    n1: u64,
    n2: u64,
    floor: f32,
    blk: f64,
    blk_n: u32,
    search_at: u64,
    peak_on: bool,
    peak_m: f32,
    peak_at: u64,
    peak_end: u64,
    peak_d: (f64, f64),
    /// The training sequence of the find fits the mirrored spectrum (I and Q swapped).
    peak_mirror: bool,
    state: u8,
    b_at: u64,
    b_cfo: f64,
    /// The burst is read mirrored.
    b_mirror: bool,
    b_need: u64,
    b_syms: usize,
    info: ChanInfo,
}

/// How well the 16 samples `s` (mean power `e`) fit the training sequence, as it is and mirrored (I and Q swapped:
/// every phase step turned round): the better fit, the sum of its phase steps and whether it is the mirrored one.
fn preamble_fit(s: &[Complex32; PRE], e: f64) -> (f32, (f64, f64), bool) {
    let mut best = (0.0f32, (0.0, 0.0), false);
    for flip in [false, true] {
        let mut d = Complex32::default();
        for q in 0..PRE - 1 {
            let dp = (PREAMBLE[q + 1] as f32 - PREAMBLE[q] as f32) * std::f32::consts::FRAC_PI_4;
            let p = s[q + 1] * s[q].conj() * Complex32::new(dp.cos(), -dp.sin());
            d += if flip { p.conj() * Complex32::new(dp.cos(), -dp.sin()).powi(2) } else { p };
        }
        let m = (f64::from(d.norm()) / (e * (PRE - 1) as f64)) as f32;
        if m > best.0 {
            best = (m, (f64::from(d.re), f64::from(d.im)), flip);
        }
    }
    best
}

struct DemodOut {
    bits: Vec<u8>,
    snr_db: f32,
    level_db: f32,
    cfo_hz: f64,
}

#[derive(Clone, Default)]
struct Aircraft {
    icao: u32,
    reg: String,
    flight: String,
    messages: u32,
    freq: f64,
    last: f64,
    level_db: f32,
    on_ground: bool,
    station: u32,
    pos: Option<(f64, f64, f64)>,
    alt_ft: Option<i32>,
    pos_kind: String,
    rejects: u32,
    pos_coarse: bool,
    kin: Option<(f64, f64)>,
    kin_adsc: bool,
    track_pts: Vec<(f64, f64, f64)>,
}

#[derive(Clone, Default)]
struct Station {
    addr: u32,
    kind: i32,
    messages: u32,
    freq: f64,
    last: f64,
    level_db: f32,
    pos: Option<(f64, f64)>,
    airports: String,
}

const MAX_AIRCRAFT: usize = 500;
const MAX_STATIONS: usize = 200;
const STALE_SEC: f64 = 600.0;

/// The receiver.
pub struct Vdl2Rx {
    center: f64,
    offset: f64,
    tune_err: f64,
    pending_tune: Option<f64>,
    track: bool,
    want: Vec<f64>,
    rebuild: bool,
    ch: Vec<Chan>,
    h2: Vec<f32>,
    h3: Vec<f32>,
    dec_taps: Vec<f32>,
    n_in: u64,
    scratch: Vec<Complex32>,
    reasm: Reassembler,
    aircraft: Vec<Aircraft>,
    stations: Vec<Station>,
    decodes: u64,
    fcs_bad: u64,
    rs_fixed: u64,
    last_good: f64,
    last_snr: f32,
    next_table: f64,
    dirty: bool,
}

#[cfg(test)]
mod exp {
    use super::*;
    use crate::common::{Rng, add_noise};
    use crate::d8psk::{PulseTable, Wave};

    #[test]
    #[ignore]
    fn ser() {
        let table = PulseTable::new();
        for snr in [20.0, 15.0, 12.0, 10.0] {
            let mut errs = 0;
            let mut tot = 0;
            let mut hdr_ok = 0;
            let mut rng = Rng::new(9);
            for trial in 0..40 {
                let bits: Vec<u8> = (0..600).map(|_| rng.below(2) as u8).collect();
                let mut w = Wave::new(&PREAMBLE, &bits);
                w.start = 23000.0 + rng.uni() * 10.0;
                w.amp = 0.08;
                w.car_hz = 200.0 * (rng.uni() - 0.5) + 0.0;
                w.phase = rng.uni() * 6.0;
                let mut x = vec![Complex32::default(); 50000];
                let sigma = (0.08f64 * 0.08 * 0.85 / 10f64.powf(snr / 10.0) * (RATE / SYMBOL_RATE)
                    / 2.0)
                    .sqrt() as f32;
                add_noise(&mut x, sigma, &mut rng);
                w.render(&table, &mut x, 0, RATE);
                let mut rx = Vdl2Rx::new();
                rx.set_tuning(DEFAULT_CENTER, 0.0);
                rx.want = vec![DEFAULT_CENTER];
                rx.setup();
                let k = &mut rx.ch[0];
                let mut buf = Vec::new();
                k.cz.process(&x, &mut buf);
                for &v in &buf {
                    Vdl2Rx::push(k, &rx.h2, v);
                }
                Vdl2Rx::search(k, rx.h3.len());
                if k.state != 1 {
                    eprintln!("trial {trial}: no detect");
                    continue;
                }
                let exp_at = (w.start / 5.0) as i64;
                let o = Vdl2Rx::demod(k, &rx.h3, 200);
                let Some(o) = o else {
                    eprintln!("demod none at {} vs {}", k.b_at, exp_at);
                    continue;
                };
                if (k.b_at as i64 - exp_at).abs() > 3 {
                    eprintln!("at {} vs {}", k.b_at, exp_at);
                }
                for (a, b) in o.bits.iter().zip(&bits) {
                    tot += 1;
                    if a != b {
                        errs += 1;
                    }
                }
                let _ = trial;
                if o.bits[..25] == bits[..25] {
                    hdr_ok += 1;
                }
            }
            eprintln!(
                "snr {snr}: BER {:.4} hdr exact {hdr_ok}/40",
                errs as f64 / tot.max(1) as f64
            );
        }
    }
}
