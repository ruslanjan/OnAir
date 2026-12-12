// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Partial band: the channel seen through a radio slower than the channel (an RTL-SDR at 2.4 Msps), as the engine
//! feeds it (the radio's samples resampled up to 64/7 Msps). The signalling must still be read, wherever the slice is
//! in the channel, and nothing may be reported from noise or narrow carriers.

mod common;

use common::*;
use rusty_air_sdr_core::{Complex32, Decode, RxOutput};
use rusty_air_sdr_dsp::Channelizer;
use rusty_air_sdr_mode_dvbt::MODES;
use rusty_air_sdr_mode_dvbt::dvbt::core::Params;
use rusty_air_sdr_mode_dvbt::dvbt::modulator::DvbtModulator;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

const FS: f64 = 64e6 / 7.0;
const RTL: f64 = 2.4e6;

/// The channel through a radio of rate `radio` tuned `offset` Hz above the channel centre, with white noise for
/// `snr` dB over the radio's band, then resampled up to the mode's rate like the engine does.
fn through_radio(x: &[Complex32], radio: f64, offset: f64, snr: f64) -> Vec<Complex32> {
    let mut down = Channelizer::new(FS, radio, -offset);
    let mut y = Vec::new();
    down.process(x, &mut y);
    add_noise(&mut y, snr, 5);
    let mut up = Channelizer::new(radio, FS, 0.0);
    let mut z = Vec::new();
    up.process(&y, &mut z);
    z
}

fn receive(id: &str, x: &[Complex32]) -> (Vec<Decode>, String) {
    let m = MODES.iter().find(|m| m.info.id.0 == id).expect("mode");
    let mut rx = (m.receiver)();
    let mut out = RxOutput::default();
    for c in x.chunks(48_000) {
        rx.process(c, &mut out);
    }
    (out.decodes, rx.status().text)
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
}

fn signals(d: &[Decode]) -> Vec<&Decode> {
    d.iter()
        .filter(|d| d.summary.starts_with("Signal: "))
        .collect()
}

fn dvbt(p: Params, seconds: f64) -> Vec<Complex32> {
    let mut ts = TsGen::new(TsGenConfig::default());
    let mut m = DvbtModulator::new(p, Box::new(move || ts.next_packet()));
    let mut x = Vec::new();
    while x.len() < (seconds * FS) as usize {
        m.next_symbol(&mut x);
    }
    x
}

fn generated(id: &str, seconds: f64) -> Vec<Complex32> {
    let m = MODES.iter().find(|m| m.info.id.0 == id).expect("mode");
    let mut g = (m.generator.expect("generator"))();
    let mut x = vec![Complex32::new(0.0, 0.0); (seconds * FS) as usize];
    g.generate(&mut x);
    x
}

/// Checks one "Signal" decode: its summary, partial band, and the channel centre found within 5 kHz.
fn expect_signal(d: &[Decode], summary: &str, offset: f64) {
    let s = signals(d);
    assert!(
        !s.is_empty(),
        "no Signal decode: {:?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    let d = s.last().unwrap();
    assert!(d.summary.starts_with(summary), "{}", d.summary);
    assert_eq!(field(d, "partial_band"), Some("true"), "{:?}", d.fields);
    let off: f64 = field(d, "channel_offset_hz")
        .expect("offset")
        .parse()
        .unwrap();
    // the radio is tuned `offset` above the centre: the centre is `offset` below the tuned frequency
    assert!(
        (off + offset).abs() < 5e3,
        "centre {off} for tuning {offset}"
    );
}

#[test]
fn dvbt_2k_tps_from_a_slice_anywhere_in_the_channel() {
    let x = generated("tv_auto", 0.9);
    for off in [0.0, 1.5e6, -2.9e6] {
        let (d, text) = receive("dvb", &through_radio(&x, RTL, off, 20.0));
        eprintln!("{off}: {text}");
        expect_signal(&d, "Signal: DVB-T 2K GI 1/8 16-QAM 2/3", off);
        assert!(text.contains("partial band"), "{text}");
    }
}

#[test]
fn dvbt_8k_pilots_repeat_but_the_slice_is_placed_right() {
    // 8K continual pilots repeat every 1704 carriers: a slice must still find the one right shift (TPS and the cell
    // id decode only there)
    let p = Params {
        mode: 1,
        guard: 3,
        modulation: 2,
        cr_hp: 1,
        cr_lp: 1,
        cell_id: 0x2B5,
        cell_id_length: true,
        ..Default::default()
    };
    let x = dvbt(p, 1.0);
    for off in [1.5e6, -1.9e6] {
        let (d, text) = receive("dvb", &through_radio(&x, RTL, off, 10.0));
        eprintln!("{off}: {text}");
        expect_signal(&d, "Signal: DVB-T 8K GI 1/4 64-QAM 2/3, cell id 693", off);
    }
}

#[test]
fn dvbt2_p1_and_l1_from_a_slice() {
    let x = generated("dvb", 1.2);
    for off in [0.0, -1.5e6] {
        let (d, text) = receive("dvb", &through_radio(&x, RTL, off, 25.0));
        eprintln!("{off}: {text}");
        expect_signal(&d, "Signal: DVB-T2 8K GI 1/8", off);
    }
}

#[test]
fn a_clean_whole_channel_is_not_a_partial_band() {
    // a synthetic signal has nothing outside the channel either; it is still the whole channel
    let x = generated("tv_auto", 0.7);
    let (d, text) = receive("dvb", &x);
    let s = signals(&d);
    assert!(!s.is_empty(), "{text}");
    assert!(
        s.iter().all(|d| field(d, "partial_band").is_none()),
        "{:?}",
        s[0].fields
    );
    assert!(!text.contains("partial band"), "{text}");
}

/// Narrow FSK carriers (like DMR or NFM data), 4.8 kBd, at a few offsets.
fn fsk_carriers(seconds: f64, rate: f64) -> Vec<Complex32> {
    let n = (seconds * rate) as usize;
    let mut noise = Noise::new(9);
    let offs = [-610e3, -320e3, 101e3, 251e3, 480e3];
    let mut ph = [0f64; 5];
    let sps = (rate / 4800.0) as usize;
    let mut sym = [0f64; 5];
    (0..n)
        .map(|i| {
            let mut v = Complex32::new(0.0, 0.0);
            for c in 0..offs.len() {
                if i % sps == 0 {
                    sym[c] = [-1944.0, -648.0, 648.0, 1944.0][(noise.uniform() * 4.0) as usize % 4];
                }
                ph[c] += std::f64::consts::TAU * (offs[c] + sym[c]) / rate;
                v += Complex32::new(ph[c].cos() as f32, ph[c].sin() as f32);
            }
            v
        })
        .collect()
}

#[test]
fn noise_and_narrow_carriers_give_no_signal() {
    // TV (auto) tries 8, 7 and 6 MHz for 2 s each on a partial band
    let mut y = fsk_carriers(6.6, RTL);
    add_noise(&mut y, 25.0, 3);
    let mut up = Channelizer::new(RTL, FS, 0.0);
    let mut z = Vec::new();
    up.process(&y, &mut z);
    let (d, text) = receive("dvb", &z);
    assert!(
        signals(&d).is_empty(),
        "{:?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    assert!(text.starts_with("searching"), "{text}");
    // TV (auto) says it was not found, and that the radio saw only part of a channel
    let (d, _) = receive("tv_auto", &z);
    assert!(signals(&d).is_empty());
    let nr: Vec<_> = d
        .iter()
        .filter(|d| d.summary.starts_with("Not recognised"))
        .collect();
    assert_eq!(
        nr.len(),
        1,
        "{:?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    assert!(
        nr[0].summary.contains("the radio passes only"),
        "{}",
        nr[0].summary
    );
}
