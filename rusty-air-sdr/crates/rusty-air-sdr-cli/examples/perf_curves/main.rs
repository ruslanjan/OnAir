// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `perf_curves`: how well each receiver decodes as its signal gets weaker.
//!
//! For each mode that has a test-signal generator, the tool makes the test
//! signal, adds white Gaussian noise at a series of signal-to-noise ratios and
//! counts how much of what the receiver decodes from the clean signal it still
//! decodes. The result is one JSON line per mode (a curve of decode fraction
//! against SNR); `tools/perf_curves/report.py` turns the lines into charts.
//!
//! The curves are measured on generated signals with added noise: no fading,
//! no frequency error, no interference, no radio. They show how the receivers
//! compare with each other and with theory, not what an antenna will give.
//!
//! ```text
//! cargo run --profile ci -p rusty-air-sdr-cli --example perf_curves -- --out curves.jsonl
//! cargo run --profile ci -p rusty-air-sdr-cli --example perf_curves -- --modes ais,adsb,pocsag
//! ```

mod recorded;
mod sweep;

use rusty_air_sdr_modes::registry;
use std::io::Write;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

/// The settings of a run (see `usage`).
#[derive(Debug, Clone)]
pub struct Opts {
    modes: Vec<String>,
    skip: Vec<String>,
    out: Option<String>,
    jobs: usize,
    /// Runs per point of the fine sweep, at least.
    pub trials: usize,
    /// Processor seconds that the clean run of one mode may take.
    pub cpu_budget: f64,
    /// Most seconds of test signal per run.
    pub max_secs: f64,
    /// Seconds after which the sweep of one mode starts no new point.
    pub mode_secs: f64,
    /// Only classify the modes (clean run), no sweep.
    pub probe_only: bool,
    /// A list of recordings to sweep instead of the test signals (see `recorded`).
    recordings: Option<String>,
}

fn usage() -> ! {
    eprintln!(
        "perf_curves [--modes a,b,..] [--skip a,b,..] [--out FILE] [--jobs N] [--trials N]\n\
         \x20           [--cpu-budget SECONDS] [--max-secs SECONDS] [--mode-secs SECONDS] [--probe]\n\
         \x20           [--recordings LIST]\n\
         Decode fraction against SNR for each mode with a test signal, as JSON lines.\n\
         --recordings: sweep recordings instead (lines of mode<TAB>file.cf32<TAB>label<TAB>power<TAB>SNR).\n\
         {}",
        rusty_air_sdr_core::ATTRIBUTION
    );
    std::process::exit(2)
}

fn parse_args() -> Opts {
    let mut o = Opts {
        modes: Vec::new(),
        skip: Vec::new(),
        out: None,
        jobs: std::thread::available_parallelism().map_or(1, |n| n.get()),
        trials: 3,
        cpu_budget: 6.0,
        max_secs: 240.0,
        mode_secs: 300.0,
        probe_only: false,
        recordings: None,
    };
    let list = |s: String| s.split(',').map(|x| x.trim().to_string()).filter(|x| !x.is_empty()).collect();
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| usage());
        match a.as_str() {
            "--modes" => o.modes = list(val()),
            "--skip" => o.skip = list(val()),
            "--out" => o.out = Some(val()),
            "--jobs" => o.jobs = val().parse().unwrap_or_else(|_| usage()),
            "--trials" => o.trials = val().parse().unwrap_or_else(|_| usage()),
            "--cpu-budget" => o.cpu_budget = val().parse().unwrap_or_else(|_| usage()),
            "--max-secs" => o.max_secs = val().parse().unwrap_or_else(|_| usage()),
            "--mode-secs" => o.mode_secs = val().parse().unwrap_or_else(|_| usage()),
            "--probe" => o.probe_only = true,
            "--recordings" => o.recordings = Some(val()),
            _ => usage(),
        }
    }
    o.jobs = o.jobs.max(1);
    o.trials = o.trials.max(1);
    o
}

fn main() {
    let opts = parse_args();
    // a receiver that panics is reported in its line; the message of the panic is not wanted on stderr
    std::panic::set_hook(Box::new(|_| {}));
    let mut defs: Vec<_> = registry::all().iter().filter(|d| !opts.skip.iter().any(|s| s == d.info.id.0)).collect();
    if !opts.modes.is_empty() {
        for m in &opts.modes {
            if registry::lookup(m).is_none() {
                eprintln!("unknown mode \"{m}\"");
                std::process::exit(2);
            }
        }
        // in the order asked for
        defs = opts.modes.iter().filter_map(|m| defs.iter().copied().find(|d| d.info.id.0 == m)).collect();
    }
    let sink: Mutex<Box<dyn Write + Send>> = Mutex::new(match &opts.out {
        Some(p) => match std::fs::OpenOptions::new().create(true).append(true).open(p) {
            Ok(f) => Box::new(f),
            Err(e) => {
                eprintln!("{p}: {e}");
                std::process::exit(1);
            }
        },
        None => Box::new(std::io::stdout()),
    });
    // the work: each mode with its test signal, or each recording with its mode
    let mut work: Vec<(&rusty_air_sdr_core::ModeDef, Option<recorded::Recording>)> = defs.iter().map(|d| (*d, None)).collect();
    if let Some(list) = &opts.recordings {
        let recs = recorded::read_list(list).unwrap_or_else(|e| {
            eprintln!("{e}");
            std::process::exit(1);
        });
        work.clear();
        for r in recs {
            match defs.iter().find(|d| d.info.id.0 == r.mode) {
                Some(d) => work.push((*d, Some(r))),
                None if registry::lookup(&r.mode).is_none() => eprintln!("unknown mode \"{}\" in {list}", r.mode),
                None => {}
            }
        }
    }
    let next = AtomicUsize::new(0);
    let done = AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..opts.jobs.min(work.len().max(1)) {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some((def, rec)) = work.get(i) else { break };
                    let line = sweep::measure(def, &opts, rec.as_ref());
                    let n = done.fetch_add(1, Ordering::Relaxed) + 1;
                    eprintln!("[{n}/{}] {} {}", work.len(), def.info.id.0, line["status"].as_str().unwrap_or(""));
                    if let Ok(mut w) = sink.lock() {
                        let _ = writeln!(w, "{line}");
                        let _ = w.flush();
                    }
                }
            });
        }
    });
}
