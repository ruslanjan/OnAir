// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `wsjt_sens`: the share of single transmissions that a slot decoder of this crate decodes, against the SNR in
//! 2500 Hz (the bandwidth in which WSJT-X states SNR). One station per slot, white Gaussian noise, a new message
//! frequency and start offset in every trial. No fading, no drift, no other stations.
//!
//! ```text
//! cargo run --profile ci -p rusty-air-sdr-mode-wsjt --example wsjt_sens -- --modes jt65,jt9,wspr --snr -30:-18:1 --trials 20
//! cargo run --profile ci -p rusty-air-sdr-mode-wsjt --example wsjt_sens -- --modes q65 --period 30 --sub 0
//! cargo run --profile ci -p rusty-air-sdr-mode-wsjt --example wsjt_sens -- --modes jt9 --noise-only 1 --trials 200
//! cargo run --profile ci -p rusty-air-sdr-mode-wsjt --example wsjt_sens -- --modes jt9 --wav 130418_1742.wav
//! ```
//!
//! `--wav` decodes a recording instead: a mono 16-bit .wav that starts at the start of a slot, as WSJT-X saves them
//! and as its sample files are (<https://sourceforge.net/projects/wsjt/files/samples/>).

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_wsjt::common::{AUDIO_RATE, DecState, Slot, decode_slot};
use rusty_air_sdr_mode_wsjt::signal::add_transmission;
use rusty_air_sdr_mode_wsjt::wave::{Mode, dt_low, dt_range, spec_cfg};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

struct Rng(u64);
impl Rng {
    fn uni(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 + 0.5) / 9_007_199_254_740_992.0
    }
    fn gauss(&mut self) -> f64 {
        let (u, v) = (self.uni(), self.uni());
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
}

const MSGS: [&str; 4] = [
    "CQ K1ABC FN42",
    "K1ABC W9XYZ -12",
    "W9XYZ K1ABC RRR",
    "CQ DX G4ABC IO91",
];
const WSPR_MSGS: [&str; 4] = [
    "K1ABC FN42 37",
    "G4XYZ IO91 23",
    "W9XYZ EN37 30",
    "DL1XYZ JO62 10",
];

fn mode_of(s: &str) -> Option<Mode> {
    Some(match s {
        "ft8" => Mode::Ft8,
        "ft4" => Mode::Ft4,
        "ft2" => Mode::Ft2,
        "wspr" => Mode::Wspr,
        "jt65" => Mode::Jt65,
        "jt9" => Mode::Jt9,
        "jt4" => Mode::Jt4,
        "q65" => Mode::Q65,
        "fst4" => Mode::Fst4,
        "fst4w" => Mode::Fst4w,
        "msk144" => Mode::Msk144,
        _ => return None,
    })
}

struct Opts {
    modes: Vec<String>,
    snr: (f64, f64, f64),
    trials: usize,
    sub: usize,
    period: f64,
    noise_only: bool,
    verbose: bool,
    wav: Option<String>,
    jobs: usize,
}

fn usage() -> ! {
    eprintln!(
        "wsjt_sens [--modes a,b] [--snr FROM:TO:STEP] [--trials N] [--sub N] [--period S] [--noise-only 1] [--verbose 1] [--jobs N]\n\
         wsjt_sens --modes a [--sub N] [--period S] --wav FILE\n{}",
        rusty_air_sdr_core::ATTRIBUTION
    );
    std::process::exit(2)
}

fn parse() -> Opts {
    let mut o = Opts {
        modes: vec![
            "jt65".into(),
            "jt9".into(),
            "wspr".into(),
            "q65".into(),
            "fst4".into(),
        ],
        snr: (-32.0, -14.0, 2.0),
        trials: 12,
        sub: 0,
        period: 0.0,
        noise_only: false,
        verbose: false,
        wav: None,
        jobs: std::thread::available_parallelism().map_or(1, |n| n.get()),
    };
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let v = it.next().unwrap_or_else(|| usage());
        match a.as_str() {
            "--modes" => o.modes = v.split(',').map(str::to_owned).collect(),
            "--snr" => {
                let p: Vec<f64> = v.split(':').filter_map(|x| x.parse().ok()).collect();
                if p.len() != 3 || p[2].is_nan() || p[2] <= 0.0 {
                    usage();
                }
                o.snr = (p[0], p[1], p[2]);
            }
            "--trials" => o.trials = v.parse().unwrap_or_else(|_| usage()),
            "--sub" => o.sub = v.parse().unwrap_or_else(|_| usage()),
            "--period" => o.period = v.parse().unwrap_or_else(|_| usage()),
            "--noise-only" => o.noise_only = v == "1",
            "--verbose" => o.verbose = v == "1",
            "--wav" => o.wav = Some(v),
            "--jobs" => o.jobs = v.parse::<usize>().unwrap_or_else(|_| usage()).max(1),
            _ => usage(),
        }
    }
    o
}

/// One trial: (the message was decoded, messages decoded that were not sent).
fn trial(mode: Mode, o: &Opts, snr: f64, seed: u64) -> (bool, usize) {
    let sp = spec_cfg(mode, o.sub, o.period);
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    for _ in 0..8 {
        rng.uni();
    }
    let pre = 3.0f64.min(0.2 * sp.period);
    let n = ((sp.period + 2.0 * pre) * AUDIO_RATE) as usize;
    let mut c = vec![Complex32::default(); n];
    let set = if matches!(mode, Mode::Wspr | Mode::Fst4w) {
        WSPR_MSGS
    } else {
        MSGS
    };
    let msg = set[(rng.uni() * 4.0) as usize % 4];
    let hz = match mode {
        Mode::Wspr => 1420.0 + 150.0 * rng.uni(),
        Mode::Fst4w => 1420.0 + 150.0 * rng.uni(),
        Mode::Msk144 => 1500.0,
        _ => 500.0 + 1500.0 * rng.uni(),
    };
    let dt = if mode == Mode::Msk144 {
        0.0
    } else {
        (rng.uni() - 0.5) * 1.0f64.min(dt_range(mode, sp.period))
    };
    let amp = 0.5;
    if !o.noise_only {
        let start = if mode == Mode::Msk144 {
            pre
        } else {
            pre + sp.t0 + dt
        };
        assert!(
            add_transmission(
                mode, msg, hz, amp, AUDIO_RATE, start, o.sub, sp.period, &mut c
            ),
            "{msg} cannot be sent"
        );
    }
    let sigma = (amp * amp / 2.0 / 10f64.powf(snr / 10.0) / (2500.0 / 6000.0)).sqrt();
    let x: Vec<f32> = c
        .iter()
        .map(|v| v.re + (sigma * rng.gauss()) as f32)
        .collect();
    let mut sl = Slot::new(mode, x, -pre);
    sl.sub = o.sub;
    sl.period = sp.period;
    sl.dt_min = -dt_low(mode, sp.period);
    sl.dt_max = dt_range(mode, sp.period);
    let d = decode_slot(&sl, &mut DecState::default());
    let ok = !o.noise_only && d.iter().any(|x| x.msg == msg);
    if o.verbose && !ok && !o.noise_only {
        eprintln!("  missed: seed {seed} \"{msg}\" at {hz:.1} Hz, {dt:+.2} s");
    }
    let wrong = d.iter().filter(|x| o.noise_only || x.msg != msg).count();
    if wrong > 0 {
        for x in d.iter().filter(|x| o.noise_only || x.msg != msg) {
            eprintln!(
                "  false decode: {:?} \"{}\" {} dB {:.1} Hz",
                mode, x.msg, x.snr_db, x.hz
            );
        }
    }
    (ok, wrong)
}

/// The samples of a mono 16-bit .wav file and its rate.
fn read_wav(path: &str) -> Result<(Vec<f32>, f64), String> {
    let b = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    if b.len() < 12 || &b[..4] != b"RIFF" || &b[8..12] != b"WAVE" {
        return Err(format!("{path}: not a .wav file"));
    }
    let u32_at = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]) as usize;
    let (mut at, mut rate, mut channels, mut bits) = (12usize, 0f64, 1usize, 16usize);
    while at + 8 <= b.len() {
        let (id, len) = (&b[at..at + 4], u32_at(at + 4));
        let body = at + 8;
        if id == b"fmt " && body + 16 <= b.len() {
            channels = usize::from(u16::from_le_bytes([b[body + 2], b[body + 3]]));
            rate = u32_at(body + 4) as f64;
            bits = usize::from(u16::from_le_bytes([b[body + 14], b[body + 15]]));
        } else if id == b"data" {
            if bits != 16 || channels == 0 || rate <= 0.0 {
                return Err(format!("{path}: only 16-bit PCM is read"));
            }
            let end = (body + len).min(b.len());
            let x = b[body..end]
                .chunks_exact(2 * channels)
                .map(|c| f32::from(i16::from_le_bytes([c[0], c[1]])) / 32768.0)
                .collect();
            return Ok((x, rate));
        }
        at = body + len + (len & 1);
    }
    Err(format!("{path}: no samples"))
}

/// Decodes a recording of one slot and prints what it holds.
fn decode_wav(mode: Mode, o: &Opts, path: &str) {
    let (x, rate) = match read_wav(path) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(1);
        }
    };
    let x = if (rate - AUDIO_RATE).abs() > 0.5 {
        rusty_air_sdr_mode_wsjt::dsp::resample(&x, rate, AUDIO_RATE)
    } else {
        x
    };
    let sp = spec_cfg(mode, o.sub, o.period);
    let mut sl = Slot::new(mode, x, 0.0);
    sl.sub = o.sub;
    sl.period = sp.period;
    sl.dt_min = -dt_low(mode, sp.period);
    sl.dt_max = dt_range(mode, sp.period);
    let t0 = std::time::Instant::now();
    let d = decode_slot(&sl, &mut DecState::default());
    println!(
        "# {path}: {} decodes in {:.1} s",
        d.len(),
        t0.elapsed().as_secs_f64()
    );
    for x in d {
        println!(
            "{:+4.0} dB {:+5.1} s {:7.1} Hz  {}",
            x.snr_db, x.dt, x.hz, x.msg
        );
    }
}

fn main() {
    let o = parse();
    for name in &o.modes {
        let Some(mode) = mode_of(name) else {
            eprintln!("unknown mode \"{name}\"");
            std::process::exit(2);
        };
        if let Some(path) = &o.wav {
            decode_wav(mode, &o, path);
            continue;
        }
        let sp = spec_cfg(mode, o.sub, o.period);
        println!(
            "# {name} sub {} period {} s, {} trials per point",
            o.sub, sp.period, o.trials
        );
        let mut snr = o.snr.1;
        let mut below = 0;
        while snr >= o.snr.0 - 1e-9 {
            let next = AtomicUsize::new(0);
            let res = Mutex::new((0usize, 0usize));
            let t0 = std::time::Instant::now();
            std::thread::scope(|s| {
                for _ in 0..o.jobs.min(o.trials) {
                    s.spawn(|| {
                        loop {
                            let t = next.fetch_add(1, Ordering::Relaxed);
                            if t >= o.trials {
                                break;
                            }
                            let seed = (t as u64 + 1) * 1000 + ((snr * 4.0) as i64 + 4000) as u64;
                            let (ok, wrong) = trial(mode, &o, snr, seed);
                            let mut g = res.lock().unwrap_or_else(|e| e.into_inner());
                            g.0 += usize::from(ok);
                            g.1 += wrong;
                        }
                    });
                }
            });
            let (ok, wrong) = *res.lock().unwrap_or_else(|e| e.into_inner());
            println!(
                "{name}\t{snr:+.1}\t{:.2}\t{ok}/{}\tfalse {wrong}\t{:.1} s",
                ok as f64 / o.trials as f64,
                o.trials,
                t0.elapsed().as_secs_f64()
            );
            if o.noise_only {
                break;
            }
            below = if ok == 0 { below + 1 } else { 0 };
            if below >= 2 {
                break;
            }
            snr -= o.snr.2;
        }
    }
}
