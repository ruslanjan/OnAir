// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `tetra_sens`: the share of TETRA signalling blocks that the receiver decodes (CRC good) against the signal-to-noise
//! ratio, on the test signal sent through a channel: white noise alone, a carrier offset with a sample clock error, or
//! Rayleigh fading (one path: "TU", two paths 15 us apart, the second 8.6 dB down: "HT", after the propagation models
//! of ETSI EN 300 392-2 clause 6.8.3).
//!
//! Every block counts here, not only the first of each kind of message as in `perf_curves`: the cell repeats its
//! broadcast messages, so a count of different messages says little about a receiver that loses most blocks.
//!
//! ```text
//! cargo run --profile ci -p rusty-air-sdr-mode-dmr --example tetra_sens -- [--secs 60] [--from -2] [--to 12] [--step 1]
//!     [--channels awgn,offset,tu50,ht200] [--tsv FILE]
//! ```
//!
//! The SNR is the signal power over the noise power in 25 kHz, as in docs/PERFORMANCE.md. With fading it is the mean.

use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};
use rusty_air_sdr_mode_dmr::common::{Rng, add_noise};
use rusty_air_sdr_mode_dmr::tetra::phy::RATE;
use rusty_air_sdr_mode_dmr::tetra::signal::TRAFFIC_TS;
use rusty_air_sdr_mode_dmr::tetra::{GenOptions, TetraGen, TetraReceiver};
use std::f64::consts::PI;
use std::io::Write;

/// A channel between the generator and the receiver.
#[derive(Clone, Copy)]
struct Channel {
    name: &'static str,
    what: &'static str,
    offset_hz: f64,
    ppm: f64,
    /// Doppler spread in Hz (0: no fading).
    doppler_hz: f64,
    /// A second path one sample (13.9 us) late and 8.6 dB down.
    two_paths: bool,
}

const CHANNELS: &[Channel] = &[
    Channel {
        name: "awgn",
        what: "white noise only",
        offset_hz: 0.0,
        ppm: 0.0,
        doppler_hz: 0.0,
        two_paths: false,
    },
    Channel {
        name: "offset",
        what: "carrier 1.5 kHz off, sample clock 30 ppm off",
        offset_hz: 1500.0,
        ppm: 30.0,
        doppler_hz: 0.0,
        two_paths: false,
    },
    Channel {
        name: "tu50",
        what: "Rayleigh fading, one path, 50 km/h at 400 MHz (18.5 Hz)",
        offset_hz: 300.0,
        ppm: 0.0,
        doppler_hz: 18.5,
        two_paths: false,
    },
    Channel {
        name: "ht200",
        what: "Rayleigh fading, two paths, 200 km/h at 400 MHz (74 Hz)",
        offset_hz: 300.0,
        ppm: 0.0,
        doppler_hz: 74.0,
        two_paths: true,
    },
    Channel {
        name: "tu5",
        what: "Rayleigh fading, one path, walking speed (2 Hz)",
        offset_hz: 300.0,
        ppm: 0.0,
        doppler_hz: 2.0,
        two_paths: false,
    },
];

/// Rayleigh fading of one path: a sum of sinusoids with random arrival angles and phases (unit mean power).
struct Fader {
    w: Vec<f64>,
    ph: Vec<f64>,
}

impl Fader {
    fn new(doppler_hz: f64, rng: &mut Rng) -> Fader {
        const N: usize = 32;
        let mut f = Fader {
            w: Vec::new(),
            ph: Vec::new(),
        };
        for _ in 0..N {
            let angle = 2.0 * PI * rng.uni();
            f.w.push(2.0 * PI * doppler_hz * angle.cos() / RATE);
            f.ph.push(2.0 * PI * rng.uni());
        }
        f
    }
    fn at(&self, i: usize) -> Complex32 {
        let mut s = (0.0f64, 0.0f64);
        for (w, ph) in self.w.iter().zip(&self.ph) {
            let a = w * i as f64 + ph;
            s.0 += a.cos();
            s.1 += a.sin();
        }
        let g = 1.0 / (self.w.len() as f64).sqrt();
        Complex32::new((s.0 * g) as f32, (s.1 * g) as f32)
    }
}

/// The test signal after the channel, without noise, at unit mean power.
fn signal(ch: &Channel, secs: f64) -> Vec<Complex32> {
    let mut g = TetraGen::new(GenOptions {
        amp: 1.0,
        offset_hz: ch.offset_hz,
        ppm: ch.ppm,
        seed: 11,
    });
    let mut x = vec![Complex32::default(); (secs * RATE) as usize];
    g.generate(&mut x);
    if ch.doppler_hz > 0.0 {
        let mut rng = Rng::new(77);
        let a = Fader::new(ch.doppler_hz, &mut rng);
        let b = Fader::new(ch.doppler_hz, &mut rng);
        // 0 dB and -8.6 dB, together unit power
        let (ga, gb) = if ch.two_paths {
            (0.937f32, 0.348f32)
        } else {
            (1.0, 0.0)
        };
        let mut prev = Complex32::default();
        for (i, v) in x.iter_mut().enumerate() {
            let cur = *v;
            *v = cur * a.at(i) * ga + prev * b.at(i) * gb;
            prev = cur;
        }
    }
    x
}

/// Signalling blocks with a good CRC, the access assignments of the traffic timeslot read as traffic, those of
/// the other timeslots read as traffic (wrong) and the receiver's own SNR reading at the end, of one run.
fn run(x: &[Complex32], snr_db: Option<f64>, seed: u64) -> (u64, u64, u64, Option<f32>) {
    let mut rx = TetraReceiver::new();
    let mut rng = Rng::new(seed);
    let var = snr_db.map_or(0.0, |s| (10f64.powf(-s / 10.0) * RATE / 25_000.0) as f32);
    let mut out = RxOutput::default();
    let mut buf = Vec::new();
    for c in x.chunks(4096) {
        buf.clear();
        buf.extend_from_slice(c);
        add_noise(&mut rng, &mut buf, var);
        out.clear();
        Receiver::process(&mut rx, &buf, &mut out);
    }
    let (ok, _bad, _enc, traffic) = rx.counts();
    (
        ok,
        traffic[TRAFFIC_TS - 1],
        traffic.iter().sum::<u64>() - traffic[TRAFFIC_TS - 1],
        Receiver::status(&rx).snr_db,
    )
}

fn main() {
    let (mut secs, mut from, mut to, mut step) = (60.0f64, -2.0f64, 12.0f64, 1.0f64);
    let mut names: Vec<String> = ["awgn", "offset", "tu50", "ht200"]
        .iter()
        .map(|s| s.to_string())
        .collect();
    let mut tsv: Option<String> = None;
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let v = it.next().unwrap_or_default();
        let num = || {
            v.parse::<f64>()
                .unwrap_or_else(|_| panic!("bad value for {a}"))
        };
        match a.as_str() {
            "--secs" => secs = num(),
            "--from" => from = num(),
            "--to" => to = num(),
            "--step" => step = num(),
            "--channels" => names = v.split(',').map(|s| s.trim().to_string()).collect(),
            "--tsv" => tsv = Some(v),
            _ => panic!("unknown option {a}"),
        }
    }
    let mut table = String::from("channel\tsnr_db\tblocks\taach\n");
    for name in &names {
        let ch = CHANNELS
            .iter()
            .find(|c| c.name == name)
            .unwrap_or_else(|| panic!("no channel {name}"));
        let x = signal(ch, secs);
        let (clean, clean_aach, ..) = run(&x, None, 1);
        println!(
            "{}: {} ({} blocks, {} traffic slots without noise)",
            ch.name, ch.what, clean, clean_aach
        );
        let mut half: Option<f64> = None;
        let mut last: Option<(f64, f64)> = None;
        let mut snr = from;
        while snr <= to + 1e-9 {
            let (ok, aach, wrong, reads) = run(&x, Some(snr), 1000 + (snr * 8.0) as i64 as u64);
            let frac = ok as f64 / clean.max(1) as f64;
            let fa = aach as f64 / clean_aach.max(1) as f64;
            println!(
                "  {snr:5.1} dB  blocks {:5.1} %   access assignment {:5.1} %, {wrong} read wrong   receiver reads {}",
                100.0 * frac,
                100.0 * fa,
                reads.map_or("no SNR".into(), |v| format!("{v:.1} dB"))
            );
            table.push_str(&format!("{}\t{snr:.1}\t{frac:.4}\t{fa:.4}\n", ch.name));
            if let (None, Some((s0, f0))) = (half, last)
                && f0 < 0.5
                && frac >= 0.5
            {
                half = Some(s0 + (0.5 - f0) / (frac - f0) * (snr - s0));
            }
            last = Some((snr, frac));
            snr += step;
        }
        match half {
            Some(h) => println!("  half of the blocks at {h:.1} dB"),
            None => println!("  half of the blocks: outside the sweep"),
        }
    }
    if let Some(p) = tsv {
        std::fs::File::create(&p)
            .and_then(|mut f| f.write_all(table.as_bytes()))
            .expect("write the table");
    }
}
