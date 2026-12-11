// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Measures the SNR that each mode needs to decode, for the margin readout
//! of the status bar (`rusty_air_sdr_modes::margin`, the table
//! `crates/rusty-air-sdr-modes/data/decode_thresholds.tsv`).
//!
//! For each mode of the registry that has a test-signal generator: the
//! generator's signal goes to a new receiver, first clean, then with white
//! noise only, then with white noise at a known SNR. A search finds the
//! lowest SNR (whole dB) at which the receiver still gives at least half of
//! what it gave for the clean signal. The SNR is the power of the signal
//! while it is on (the mean power of the short frames near the strongest, so
//! a signal of bursts counts its bursts) over the noise power in the mode's
//! bandwidth (`ModeInfo::bandwidth`).
//!
//! What counts as "gives" is the first of these that the clean signal
//! passes and the noise alone fails: the same decodes (by summary), the
//! number of decodes, the same text, the lock. A mode with none of them (a
//! receiver that only makes sound) gets no row, and neither do the meters
//! and analysers. The search stops each run after some seconds of computer
//! time, so a slower computer measures a shorter signal: the numbers can
//! move by a dB or two between runs.
//!
//!   cargo run --release -p rusty-air-sdr-cli --example decode_thresholds -- \
//!       crates/rusty-air-sdr-modes/data/decode_thresholds.tsv [mode ids...]
//!
//! With mode ids only those rows are measured and printed.

use rusty_air_sdr_core::{Complex32, ModeDef, RxOutput};
use rusty_air_sdr_modes::registry;
use std::collections::HashMap;
use std::io::Write;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

/// The search range, dB.
const LO_DB: i32 = -30;
const HI_DB: i32 = 40;
/// Longest test signal, seconds of signal.
const MAX_SIGNAL_S: f64 = 120.0;
/// Most samples of one run.
const MAX_SAMPLES: usize = 40_000_000;
/// The clean run stops after this much computer time.
const CLEAN_WALL: Duration = Duration::from_secs(5);
/// A run with noise stops after this much computer time (it then counts what it has).
const NOISY_WALL: Duration = Duration::from_secs(15);
/// A threshold this high by the "same decodes" rule is measured again by the number of decodes.
const RECOUNT_DB: i32 = 20;
/// A threshold this high is not kept.
const NO_THRESHOLD_DB: i32 = 30;
/// Frame of the power measurement, samples.
const FRAME: usize = 128;

/// What a receiver gave for one run.
#[derive(Default, Clone)]
struct Outcome {
    summaries: Vec<String>,
    text: String,
    polls: u32,
    locked: u32,
    /// The receiver's own SNR while it was locked.
    rx_snr: Vec<f32>,
    panicked: bool,
}

/// xorshift64* and Box-Muller: white complex noise, the same for each run.
struct Noise(u64);

impl Noise {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    /// A complex sample of power 1.
    fn sample(&mut self) -> (f32, f32) {
        let r = (-self.unit().ln()).sqrt();
        let a = std::f64::consts::TAU * self.unit();
        ((r * a.cos()) as f32, (r * a.sin()) as f32)
    }
}

fn take(o: &mut Outcome, out: &mut RxOutput) {
    o.summaries.extend(out.decodes.drain(..).map(|d| d.summary));
    for t in out.text.drain(..) {
        if o.text.len() < 200_000 {
            o.text.push_str(&t.text);
        }
    }
    *out = RxOutput::default();
}

/// One run: `samples` of the test signal times `gain`, plus noise of
/// amplitude `sigma`. `want` ends a clean run early, after that many decodes;
/// `wall` ends any run.
fn run(def: &ModeDef, samples: usize, gain: f32, sigma: f32, want: Option<usize>, wall: Duration) -> (Outcome, usize) {
    let mut o = Outcome::default();
    let Some(make) = def.generator else { return (o, 0) };
    let rate = def.info.sample_rate.max(1.0);
    let chunk = ((rate / 20.0) as usize).clamp(256, 65_536);
    let mut done = 0;
    let t0 = Instant::now();
    let r = catch_unwind(AssertUnwindSafe(|| {
        let mut generator = make();
        let mut rx = (def.receiver)();
        let mut noise = Noise(0x9E37_79B9_7F4A_7C15);
        let mut buf = vec![Complex32::new(0.0, 0.0); chunk];
        let mut out = RxOutput::default();
        let mut first_event = None;
        while done < samples {
            let n = chunk.min(samples - done);
            generator.generate(&mut buf[..n]);
            for s in &mut buf[..n] {
                let (a, b) = if sigma > 0.0 { noise.sample() } else { (0.0, 0.0) };
                *s = Complex32::new(s.re * gain + a * sigma, s.im * gain + b * sigma);
            }
            rx.process(&buf[..n], &mut out);
            take(&mut o, &mut out);
            done += n;
            let st = rx.status();
            o.polls += 1;
            if st.locked {
                o.locked += 1;
                o.rx_snr.extend(st.snr_db.filter(|s| s.is_finite()));
            }
            let events = o.summaries.len();
            if events > 0 && first_event.is_none() {
                first_event = Some(done);
            }
            // enough decodes, and the signal went on for a while after the first
            let enough = want.is_some_and(|w| events >= w) && first_event.is_some_and(|f| done >= f + f / 2);
            if enough || t0.elapsed() > wall {
                break;
            }
        }
        let mut last = rx.flush();
        take(&mut o, &mut last);
    }));
    o.panicked = r.is_err();
    (o, done)
}

/// The power of the test signal while it is on: the mean power of the
/// frames that are within 10 dB of the strongest ones (a continuous signal:
/// its mean power; bursts: the power of the bursts).
fn on_power(def: &ModeDef, samples: usize) -> f64 {
    let Some(make) = def.generator else { return 0.0 };
    catch_unwind(AssertUnwindSafe(|| {
        let mut generator = make();
        let mut buf = vec![Complex32::new(0.0, 0.0); FRAME];
        let mut p: Vec<f64> = Vec::new();
        for _ in 0..(samples / FRAME).clamp(1, 200_000) {
            generator.generate(&mut buf);
            p.push(buf.iter().map(|s| f64::from(s.norm_sqr())).sum::<f64>() / FRAME as f64);
        }
        p.sort_by(f64::total_cmp);
        let strong = p[(p.len() * 99 / 100).min(p.len() - 1)];
        let on: Vec<f64> = p.into_iter().filter(|v| *v >= strong * 0.1 && *v > 0.0).collect();
        on.iter().sum::<f64>() / on.len().max(1) as f64
    }))
    .unwrap_or(0.0)
}

fn grams(t: &str) -> Vec<&[u8]> {
    t.as_bytes().windows(6).collect()
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Rule {
    SameDecodes,
    DecodeCount,
    SameText,
    Lock,
}

impl Rule {
    fn name(self) -> &'static str {
        match self {
            Rule::SameDecodes => "decodes",
            Rule::DecodeCount => "count",
            Rule::SameText => "text",
            Rule::Lock => "lock",
        }
    }

    /// Did the run give at least half of the clean run?
    fn pass(self, clean: &Outcome, o: &Outcome) -> bool {
        if o.panicked {
            return false;
        }
        match self {
            Rule::SameDecodes => {
                let mut left: HashMap<&str, i32> = HashMap::new();
                for s in &clean.summaries {
                    *left.entry(s).or_default() += 1;
                }
                let mut same = 0;
                for s in &o.summaries {
                    if let Some(n) = left.get_mut(s.as_str()).filter(|n| **n > 0) {
                        *n -= 1;
                        same += 1;
                    }
                }
                !clean.summaries.is_empty() && same * 2 >= clean.summaries.len()
            }
            Rule::DecodeCount => !clean.summaries.is_empty() && o.summaries.len() * 2 >= clean.summaries.len(),
            Rule::SameText => {
                let want = grams(&clean.text);
                if want.len() < 20 {
                    return false;
                }
                let have: std::collections::HashSet<&[u8]> = grams(&o.text).into_iter().collect();
                want.iter().filter(|g| have.contains(*g)).count() * 2 >= want.len()
            }
            Rule::Lock => clean.locked * 10 >= clean.polls * 3 && clean.polls > 0 && o.locked * 2 >= clean.locked,
        }
    }
}

/// The receiver's own SNR estimate (`RxStatus::snr_db`).
enum RxSnr {
    /// What it read at the threshold.
    At(f32),
    /// The receiver gives none.
    None,
    /// It does not follow the SNR (a constant, or it comes and goes).
    Flat,
}

/// One row of the table.
struct Row {
    id: &'static str,
    required_db: i32,
    rx: RxSnr,
    rule: Rule,
    bw: f64,
    seconds: f64,
}

/// The groups and modes that measure or show a signal and decode nothing:
/// "dB to spare" has no meaning for them.
const NO_DECODE_GROUPS: &[&str] = &["Meters", "Interference Hunting"];
const NO_DECODE_MODES: &[&str] = &["signal_workbench", "spectrum_explorer", "spectrum_analyser"];

fn median(v: &[f32]) -> Option<f32> {
    let mut v = v.to_vec();
    v.sort_by(f32::total_cmp);
    (v.len() >= 3).then(|| v[v.len() / 2])
}

fn measure(def: &ModeDef) -> Result<Row, String> {
    let info = &def.info;
    if NO_DECODE_GROUPS.contains(&info.group) || NO_DECODE_MODES.contains(&info.id.0) {
        return Err("a meter or an analyser".into());
    }
    if def.generator.is_none() {
        return Err("no test signal".into());
    }
    let rate = info.sample_rate.max(1.0);
    let cap = ((MAX_SIGNAL_S * rate) as usize).min(MAX_SAMPLES);
    let (clean, used) = run(def, cap, 1.0, 0.0, Some(6), CLEAN_WALL);
    if clean.panicked {
        return Err("the receiver failed on the clean signal".into());
    }
    let samples = used.max(FRAME);
    let p_on = on_power(def, samples);
    if !(p_on.is_finite() && p_on > 1e-12) {
        return Err("the test signal is silent".into());
    }
    // the noise in the mode's bandwidth is this share of the white noise
    let share = (info.bandwidth / rate).clamp(1e-6, 1.0);
    // the sum keeps the power of the clean signal, so the receiver sees one level
    let at = |snr: i32| {
        let sigma2 = p_on / share / 10f64.powf(f64::from(snr) / 10.0);
        let scale = (p_on / (p_on + sigma2)).sqrt();
        (scale as f32, (sigma2.sqrt() * scale) as f32)
    };
    let noisy = |snr: i32| {
        let (g, s) = at(snr);
        run(def, samples, g, s, None, NOISY_WALL).0
    };
    // noise alone, at the power of the clean signal
    let noise_only = run(def, samples, 0.0, p_on.sqrt() as f32, None, NOISY_WALL).0;
    let top = noisy(HI_DB);
    let valid = |r: &Rule| r.pass(&clean, &clean) && r.pass(&clean, &top) && !r.pass(&clean, &noise_only);
    let rule = [Rule::SameDecodes, Rule::DecodeCount, Rule::SameText, Rule::Lock].into_iter().find(valid).ok_or_else(|| {
        format!(
            "nothing to count (clean: {} decodes, {} text, lock {}/{}; noise: {} decodes, lock {}/{})",
            clean.summaries.len(),
            clean.text.len(),
            clean.locked,
            clean.polls,
            noise_only.summaries.len(),
            noise_only.locked,
            noise_only.polls
        )
    })?;
    let search = |rule: Rule| -> Result<(i32, Outcome), String> {
        if rule.pass(&clean, &noisy(LO_DB)) {
            return Err(format!("still passes at {LO_DB} dB"));
        }
        let (mut lo, mut hi, mut at_hi) = (LO_DB, HI_DB, top.clone());
        while hi - lo > 1 {
            let mid = (lo + hi).div_euclid(2);
            let o = noisy(mid);
            if rule.pass(&clean, &o) {
                hi = mid;
                at_hi = o;
            } else {
                lo = mid;
            }
        }
        Ok((hi, at_hi))
    };
    let (mut rule, (mut hi, mut at_hi)) = (rule, search(rule)?);
    // Summaries that carry a measured number (a level, an error count)
    // change with any noise: then the number of decodes is the better rule.
    if rule == Rule::SameDecodes
        && hi >= RECOUNT_DB
        && valid(&Rule::DecodeCount)
        && let Ok((h, o)) = search(Rule::DecodeCount)
        && h < hi
    {
        (rule, hi, at_hi) = (Rule::DecodeCount, h, o);
    }
    // A receiver that passes only with next to no noise has no threshold
    // that the search can find (its decodes carry numbers that any noise changes).
    if hi >= NO_THRESHOLD_DB {
        return Err(format!("no threshold under {NO_THRESHOLD_DB} dB"));
    }
    // The receiver's own SNR is of use when it moves with the SNR: it must
    // read at least 3 dB more for the strongest signal than at the threshold.
    let rx = match (median(&at_hi.rx_snr), median(&top.rx_snr)) {
        (Some(at), Some(best)) if best - at >= 3.0 => RxSnr::At(at),
        (None, None) => RxSnr::None,
        _ => RxSnr::Flat,
    };
    Ok(Row { id: info.id.0, required_db: hi, rx, rule, bw: info.bandwidth, seconds: samples as f64 / rate })
}

fn line(r: &Row) -> String {
    let rx = match r.rx {
        RxSnr::At(v) => format!("{v:.1}"),
        RxSnr::None => "-".to_owned(),
        RxSnr::Flat => "x".to_owned(),
    };
    format!("{}\t{}\t{}\t{}\t{:.0}\t{:.1}", r.id, r.required_db, rx, r.rule.name(), r.bw, r.seconds)
}

fn main() {
    let mut args = std::env::args().skip(1);
    let Some(path) = args.next() else {
        eprintln!("usage: decode_thresholds <out.tsv> [mode ids...]");
        std::process::exit(2);
    };
    let only: Vec<String> = args.collect();
    // a receiver that panics is counted, not printed
    std::panic::set_hook(Box::new(|_| {}));
    let defs: Vec<&ModeDef> = registry::all().iter().filter(|d| only.is_empty() || only.iter().any(|o| o == d.info.id.0)).collect();
    let next = AtomicUsize::new(0);
    let rows: Mutex<Vec<Row>> = Mutex::new(Vec::new());
    let skipped: Mutex<Vec<String>> = Mutex::new(Vec::new());
    let threads = std::env::var("THREADS").ok().and_then(|t| t.parse().ok()).unwrap_or_else(|| std::thread::available_parallelism().map_or(2, |n| n.get()));
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(def) = defs.get(i) else { break };
                    let t0 = Instant::now();
                    match measure(def) {
                        Ok(r) => {
                            eprintln!("[{}/{}] {}  ({:.0} s)", i + 1, defs.len(), line(&r), t0.elapsed().as_secs_f64());
                            rows.lock().unwrap().push(r);
                        }
                        Err(why) => {
                            eprintln!("[{}/{}] {}\tskipped: {why}", i + 1, defs.len(), def.info.id.0);
                            skipped.lock().unwrap().push(format!("{}\t{why}", def.info.id.0));
                        }
                    }
                }
            });
        }
    });
    let mut rows = rows.into_inner().unwrap();
    rows.sort_by_key(|r| r.id);
    let mut text = String::from(
        "# The SNR that each mode needs to decode its test signal in white noise, in the mode's bandwidth.\n\
         # Made by: cargo run --release -p rusty-air-sdr-cli --example decode_thresholds (see that file). Do not edit by hand.\n\
         # receiver_snr_db: what the receiver's own SNR estimate read there; - it gives none; x it does not follow the SNR.\n\
         # id\trequired_db\treceiver_snr_db\trule\tbandwidth_hz\tsignal_s\n",
    );
    for r in &rows {
        text.push_str(&line(r));
        text.push('\n');
    }
    if only.is_empty() {
        std::fs::File::create(&path).and_then(|mut f| f.write_all(text.as_bytes())).expect("write the table");
        let mut s = skipped.into_inner().unwrap();
        s.sort();
        std::fs::write(format!("{path}.skipped"), s.join("\n") + "\n").expect("write the skipped list");
    } else {
        print!("{text}");
    }
    eprintln!("{} modes measured of {}", rows.len(), defs.len());
}
