// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The measurement of one mode: the clean run that says what the receiver
//! decodes, then the runs with noise.
//!
//! What counts as "decoded": each `Decode` of the receiver, by its summary
//! line without the measured values in it (see `key`). A mode that makes no
//! decodes but running text (RTTY, CW) is measured by the words of its text.
//! A run with noise scores the items that the clean run also has (`matched`),
//! so a false or garbled decode does not count; `count` is the number of
//! items of any content against the clean number. When the summaries differ
//! from run to run even without noise, the score is `count` (`basis`).
//!
//! SNR: the signal power is the mean power of the samples where the test
//! signal is on (a burst signal is not diluted by its pauses); the noise power
//! is taken in the mode's channel width (`ModeInfo::bandwidth`). `cn0_db`
//! (carrier to noise density, dB-Hz) does not depend on that width.

use crate::Opts;
use crate::recorded::{self, Recording};
use rusty_air_sdr_core::{Complex32, ModeDef, ParamKind, Receiver, RxOutput, Station};
use serde_json::{Value, json};
use std::collections::HashMap;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::time::{Duration, Instant};

/// Most samples of test signal kept for one mode.
const MAX_SAMPLES: usize = 40_000_000;
/// Items wanted from the clean run; fewer than `MIN_ITEMS` is "not measurable".
const WANT_ITEMS: usize = 24;
const MIN_ITEMS: usize = 4;
/// A clean run with at most this many distinct items gets a curve for each of them.
const MAX_NAMES: usize = 64;
/// Words wanted from a mode that is measured by its text.
const WANT_WORDS: usize = 40;
/// The coarse sweep: from `TOP_DB` down in steps of `COARSE_DB`.
const TOP_DB: f64 = 40.0;
const BOTTOM_DB: f64 = -44.0;
const COARSE_DB: f64 = 6.0;

/// xoshiro256++ and a Gaussian from it.
struct Rng([u64; 4]);
impl Rng {
    fn new(seed: u64) -> Self {
        let mut z = seed;
        let mut s = [0u64; 4];
        for v in &mut s {
            z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut x = z;
            x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            *v = x ^ (x >> 31);
        }
        Rng(s)
    }
    fn next(&mut self) -> u64 {
        let s = &mut self.0;
        let r = s[0].wrapping_add(s[3]).rotate_left(23).wrapping_add(s[0]);
        let t = s[1] << 17;
        s[2] ^= s[0];
        s[3] ^= s[1];
        s[1] ^= s[2];
        s[0] ^= s[3];
        s[2] ^= t;
        s[3] = s[3].rotate_left(45);
        r
    }
    /// A complex Gaussian sample of unit power (Box-Muller).
    fn gauss(&mut self) -> Complex32 {
        let u = ((self.next() >> 40) as f32 + 1.0) / 16_777_216.0;
        let v = (self.next() >> 40) as f32 / 16_777_216.0;
        let r = (-u.ln()).sqrt();
        let (s, c) = (std::f32::consts::TAU * v).sin_cos();
        Complex32::new(r * c, r * s)
    }
}

/// What one run gave: the decodes by summary, and the words of the text.
#[derive(Default)]
struct Items {
    decodes: HashMap<String, usize>,
    words: HashMap<String, usize>,
    /// For each decode: the sample at the end of the block in which it first came (`at`).
    first_at: HashMap<String, usize>,
    /// Samples fed so far.
    at: usize,
}

/// Units that mark the number before them as a measured value.
const UNITS: &[&str] = &["dB", "dBm", "dBFS", "Hz", "kHz", "MHz", "s", "ms", "ppm", "%", "Bd"];

/// A summary line without its measured values, which the noise changes while the decode is the same one: a
/// number with a sign, a decimal point or a unit ("-12 dB", "+0.3 s", "1500 Hz", "ber_pct=0.25"). Whole numbers
/// without a unit stay: they are addresses, codes and message digits.
fn key(summary: &str) -> String {
    let tokens: Vec<&str> = summary.split_whitespace().collect();
    let mut out = String::new();
    for (i, t) in tokens.iter().enumerate() {
        let (name, value) = t.rsplit_once('=').map_or(("", *t), |(n, v)| (n, v));
        let value = value.trim_end_matches([',', ';', ':', ')']).trim_start_matches('(');
        let unit = UNITS.iter().find(|u| value.len() > u.len() && value.ends_with(**u)).copied().unwrap_or("");
        let digits = &value[..value.len() - unit.len()];
        let number = digits.parse::<f64>().is_ok() && digits.bytes().any(|b| b.is_ascii_digit());
        let marked = !unit.is_empty() || digits.contains(['.', '+', '-']) || tokens.get(i + 1).is_some_and(|n| UNITS.contains(n));
        if number && marked {
            if !name.is_empty() {
                out.push_str(name);
                out.push_str("= ");
            }
            continue;
        }
        out.push_str(t);
        out.push(' ');
    }
    out
}

impl Items {
    fn add(&mut self, out: &RxOutput) {
        for d in &out.decodes {
            let k = key(&d.summary);
            self.first_at.entry(k.clone()).or_insert(self.at);
            *self.decodes.entry(k).or_default() += 1;
        }
        for t in &out.text {
            for w in t.text.split_whitespace().filter(|w| w.len() >= 2) {
                *self.words.entry(w.to_string()).or_default() += 1;
            }
        }
    }
    fn of(&self, text: bool) -> &HashMap<String, usize> {
        if text { &self.words } else { &self.decodes }
    }
}

fn total(m: &HashMap<String, usize>) -> usize {
    m.values().sum()
}

/// How many items of `got` the clean run also has.
fn matched(got: &HashMap<String, usize>, clean: &HashMap<String, usize>) -> usize {
    got.iter().map(|(k, n)| (*n).min(clean.get(k).copied().unwrap_or(0))).sum()
}

/// A receiver, and whether it decodes on a thread of its own.
struct Rx {
    rx: Box<dyn Receiver>,
    /// The FT8 family: the receiver follows a slot clock and decodes each slot on a worker thread.
    slots: bool,
}

impl Rx {
    /// `start_utc`: when sample 0 of the signal was made. The test signal of a slot mode starts where the
    /// computer's clock is in the slot, and the receiver must count its slots from the same time.
    fn new(def: &ModeDef, start_utc: f64) -> Rx {
        let mut rx = (def.receiver)();
        rx.set_station(&Station::default());
        rx.set_tuning(def.info.default_frequency, 0.0);
        // a receiver that follows the computer's clock must take the time from the samples instead: the runs
        // here are much faster than real time
        let stream_clock = |p: &rusty_air_sdr_core::Param| {
            p.key == "clock" && matches!(&p.kind, ParamKind::Choice(c) if c.iter().any(|v| v == "stream"))
        };
        let slots = rx.params().iter().any(stream_clock);
        if slots {
            let _ = rx.set_param("clock", "stream");
            let _ = rx.set_param("stream_utc", &format!("{start_utc:.6}"));
        }
        Rx { rx, slots }
    }

    /// One block in, its output into `items`. Waits for the worker thread of a slot receiver, so that no slot
    /// is dropped because the samples come faster than real time.
    fn feed(&mut self, iq: &[Complex32], items: &mut Items) {
        let mut out = RxOutput::default();
        self.rx.process(iq, &mut out);
        items.at += iq.len();
        items.add(&out);
        if self.slots {
            let start = Instant::now();
            while self.rx.status().text.contains("decoding") && start.elapsed() < Duration::from_secs(60) {
                std::thread::sleep(Duration::from_millis(2));
            }
        }
    }

    /// The end of the signal: what the receiver still holds.
    fn finish(&mut self, items: &mut Items) {
        if self.slots {
            self.feed(&[], items);
            self.feed(&[], items);
        }
        items.add(&self.rx.flush());
    }
}

/// Runs a new receiver over `signal` with noise of power `noise` per sample
/// (0 = none) and gives what it decoded, the output of `flush` included.
fn run(def: &ModeDef, signal: &[Complex32], start_utc: f64, noise: f32, seed: u64) -> Items {
    let mut rx = Rx::new(def, start_utc);
    let mut rng = Rng::new(seed);
    let amp = noise.sqrt();
    let block = block_len(def.info.sample_rate);
    let mut buf = vec![Complex32::default(); block];
    let mut items = Items::default();
    for chunk in signal.chunks(block) {
        let b = &mut buf[..chunk.len()];
        if noise > 0.0 {
            for (o, s) in b.iter_mut().zip(chunk) {
                *o = *s + rng.gauss() * amp;
            }
        } else {
            b.copy_from_slice(chunk);
        }
        rx.feed(b, &mut items);
    }
    rx.finish(&mut items);
    items
}

/// The block that the receivers get: 50 ms, as from the engine.
fn block_len(rate: f64) -> usize {
    ((rate * 0.05) as usize).clamp(1024, 1 << 18)
}

/// The clean test signal: long enough for `WANT_ITEMS` decodes (or
/// `WANT_WORDS` words), within the limits of time, memory and processor time.
/// Gives the samples, true when the processor budget ended the run, and the time (UTC seconds) at which the
/// generator was made, which is the time of sample 0.
fn clean_signal(def: &ModeDef, opts: &Opts) -> Option<(Vec<Complex32>, bool, f64)> {
    let start_utc = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
    let mut generator = (def.generator?)();
    let mut rx = Rx::new(def, start_utc);
    // a slot mode gives nothing until a whole slot of one or two minutes has passed, and then all its stations
    // at once: it gets twice the signal and ten times the processor time
    let (more_secs, more_cpu) = if rx.slots { (2.0, 10.0) } else { (1.0, 1.0) };
    let rate = def.info.sample_rate;
    let block = block_len(rate);
    let limit = ((opts.max_secs * more_secs * rate) as usize).min(MAX_SAMPLES);
    let mut signal: Vec<Complex32> = Vec::new();
    let mut items = Items::default();
    let mut enough_at: Option<usize> = None;
    let start = Instant::now();
    let mut out_of_time = false;
    while signal.len() < limit {
        let at = signal.len();
        signal.resize(at + block, Complex32::default());
        generator.generate(&mut signal[at..]);
        rx.feed(&signal[at..], &mut items);
        if enough_at.is_none() && (total(&items.decodes) >= WANT_ITEMS || (items.decodes.is_empty() && total(&items.words) >= WANT_WORDS)) {
            enough_at = Some(signal.len());
        }
        // a little more than needed, so that the last frame is whole in every run
        if enough_at.is_some_and(|n| signal.len() >= n + n / 8 + block) {
            break;
        }
        if start.elapsed().as_secs_f64() > opts.cpu_budget * more_cpu {
            out_of_time = true;
            break;
        }
    }
    Some((signal, out_of_time, start_utc))
}

/// The mean power of the samples where the signal is on, and the fraction of
/// the samples that are (on = within 20 dB of the strongest samples, the 99.95th
/// percentile of power, so that short pulses count and a noise-like signal is whole).
fn on_power(signal: &[Complex32]) -> (f64, f64) {
    let step = (signal.len() / 1_000_000).max(1);
    let mut p: Vec<f32> = signal.iter().step_by(step).map(|c| c.norm_sqr()).filter(|v| v.is_finite()).collect();
    if p.is_empty() {
        return (0.0, 0.0);
    }
    p.sort_by(f32::total_cmp);
    let gate = p[((p.len() - 1) as f64 * 0.9995) as usize] * 0.01;
    let (mut sum, mut n) = (0.0f64, 0usize);
    for c in signal {
        let v = c.norm_sqr();
        if v.is_finite() && v > gate {
            sum += f64::from(v);
            n += 1;
        }
    }
    if n == 0 { (0.0, 0.0) } else { (sum / n as f64, n as f64 / signal.len() as f64) }
}

/// One measured point.
struct Point {
    snr_db: f64,
    trials: usize,
    /// Mean fraction of the clean items that were decoded (0..1).
    matched: f64,
    /// Mean number of items against the clean number (may pass 1).
    count: f64,
    /// For each distinct item of the clean run (in the order of `Bench::names`): the fraction decoded.
    each: Vec<f64>,
}

/// All that the runs with noise need.
struct Bench<'a> {
    def: &'a ModeDef,
    signal: &'a [Complex32],
    /// The time of sample 0 (UTC seconds), for the receivers that count time slots.
    start_utc: f64,
    clean: &'a Items,
    text: bool,
    /// Noise power per sample for 0 dB SNR in the channel width.
    noise_0db: f64,
    /// The distinct items of the clean run, sorted; empty when there are more than `MAX_NAMES`.
    names: Vec<String>,
    /// No new point after this time: some receivers work many times longer on noise than on a signal.
    deadline: Instant,
}

impl Bench<'_> {
    fn late(&self) -> bool {
        Instant::now() > self.deadline
    }

    fn point(&self, snr_db: f64, trials: usize) -> Point {
        let clean = self.clean.of(self.text);
        let n = total(clean).max(1) as f64;
        let noise = (self.noise_0db / 10f64.powf(snr_db / 10.0)) as f32;
        let (mut m, mut c) = (0.0, 0.0);
        let mut each = vec![0.0; self.names.len()];
        for t in 0..trials {
            let seed = (snr_db * 16.0) as i64 as u64 ^ ((t as u64 + 1) << 32);
            let got = run(self.def, self.signal, self.start_utc, noise, seed);
            m += matched(got.of(self.text), clean) as f64 / n;
            c += total(got.of(self.text)) as f64 / n;
            for (e, name) in each.iter_mut().zip(&self.names) {
                let want = clean.get(name).copied().unwrap_or(1).max(1);
                *e += got.of(self.text).get(name).copied().unwrap_or(0).min(want) as f64 / want as f64 / trials as f64;
            }
        }
        Point { snr_db, trials, matched: m / trials as f64, count: c / trials as f64, each }
    }
}

/// Measures one mode and gives its JSON line. Never panics: a receiver or
/// generator that does is reported as `"status": "panic"`.
pub fn measure(def: &ModeDef, opts: &Opts, rec: Option<&Recording>) -> Value {
    let info = &def.info;
    let mut line = json!({
        "mode": info.id.0, "name": info.name, "group": info.group,
        "sample_rate": info.sample_rate, "bandwidth": info.bandwidth,
    });
    if let Some(r) = rec {
        line["recording"] = json!(r.label);
        line["recorded_snr_db"] = json!(r.snr_db);
        line["recording_note"] = json!(r.note);
    }
    let extra = catch_unwind(AssertUnwindSafe(|| measure_inner(def, opts, rec))).unwrap_or_else(|_| json!({"status": "panic"}));
    if let (Some(a), Some(b)) = (line.as_object_mut(), extra.as_object()) {
        a.extend(b.clone());
    }
    line
}

fn measure_inner(def: &ModeDef, opts: &Opts, rec: Option<&Recording>) -> Value {
    let info = &def.info;
    let started = Instant::now();
    let (signal, out_of_time, start_utc) = match rec {
        Some(r) => match recorded::load(r, ((opts.max_secs * info.sample_rate) as usize).min(MAX_SAMPLES)) {
            Ok(s) => (s, false, 0.0), // when it was recorded is not known
            Err(e) => return json!({"status": "no_file", "error": e}),
        },
        None => match clean_signal(def, opts) {
            Some(s) => s,
            None => return json!({"status": "no_generator"}),
        },
    };
    let secs = signal.len() as f64 / info.sample_rate;
    let t0 = Instant::now();
    let clean = run(def, &signal, start_utc, 0.0, 0);
    let run_cpu = t0.elapsed().as_secs_f64();
    let (n_dec, n_words) = (total(&clean.decodes), total(&clean.words));
    // a recording is short: one decode is enough to follow as noise is added
    let min_items = if rec.is_some() { 1 } else { MIN_ITEMS };
    let text = n_dec < min_items && n_words >= WANT_WORDS / 2;
    let (power, duty) = on_power(&signal);
    let power = rec.and_then(|r| r.power).unwrap_or(power);
    let base = json!({
        "signal_secs": secs, "run_cpu_secs": run_cpu, "clean_decodes": n_dec, "clean_words": n_words,
        "duty": duty, "metric": if text { "text" } else { "decodes" },
    });
    let with = |status: &str, more: Value| {
        let mut v = base.clone();
        if let (Some(a), Some(b)) = (v.as_object_mut(), more.as_object()) {
            a.insert("status".into(), json!(status));
            a.extend(b.clone());
        }
        v
    };
    if (n_dec < min_items && !text) || power <= 0.0 {
        // nothing to count: an analogue or measuring mode, or a receiver too slow for the budget
        return with(if out_of_time { "too_slow" } else { "no_decodes" }, json!({}));
    }
    if opts.probe_only {
        return with("probe", json!({}));
    }
    let width = if info.bandwidth > 0.0 && info.bandwidth < info.sample_rate { info.bandwidth } else { info.sample_rate };
    // a test signal of a few stations of different levels (the FT8 family): a curve for each of them too
    let mut names: Vec<String> = clean.of(text).keys().cloned().collect();
    names.sort();
    if text || names.len() > MAX_NAMES {
        names.clear();
    }
    let deadline = started + Duration::from_secs_f64(opts.mode_secs);
    let bench = Bench { def, signal: &signal, start_utc, clean: &clean, text, noise_0db: power * info.sample_rate / width, names, deadline };
    let n_clean = if text { n_words } else { n_dec };

    // coarse: one run each 6 dB from the top, until the receiver has been deaf for two points
    let mut coarse: Vec<Point> = Vec::new();
    let mut snr = TOP_DB;
    while snr >= BOTTOM_DB && !(bench.late() && coarse.len() >= 2) {
        coarse.push(bench.point(snr, 1));
        let k = coarse.len();
        if k >= 3 && coarse[k - 2..].iter().all(|p| p.matched < 0.02 && p.count < 0.02) {
            break;
        }
        snr -= COARSE_DB;
    }
    // summaries that differ from run to run (they carry a measured value): score by the number of decodes
    let by_count = coarse[0].matched < 0.8 && coarse[0].count >= 0.8;
    let score = |p: &Point| if by_count { p.count.min(1.0) } else { p.matched };
    // the transition: from the highest point that is still deaf to the lowest point above which all is decoded
    let mut hi = TOP_DB;
    for p in &coarse {
        if score(p) < 0.95 {
            break;
        }
        hi = p.snr_db;
    }
    let mut lo = coarse.last().map_or(BOTTOM_DB, |p| p.snr_db);
    for p in coarse.iter().rev() {
        if score(p) >= 0.05 {
            break;
        }
        lo = p.snr_db;
    }
    let step = if hi - lo > 24.0 { 2.0 } else { 1.0 };
    let trials = opts.trials.max(WANT_ITEMS.div_ceil(n_clean)).min(8);
    let mut fine: Vec<Point> = Vec::new();
    // from the top down, so that a sweep cut short by the time limit keeps the useful end
    let mut snr = lo + ((hi - lo) / step).ceil() * step;
    while snr >= lo - 0.01 && !bench.late() {
        fine.push(bench.point(snr, trials));
        snr -= step;
    }
    let cut_short = bench.late();
    fine.reverse();
    let rows = |ps: &[Point]| -> Vec<Value> {
        ps.iter()
            .map(|p| {
                json!({
                    "snr_db": p.snr_db,
                    "cn0_db": p.snr_db + 10.0 * width.log10(),
                    "trials": p.trials, "fraction": score(p), "matched": p.matched, "count": p.count, "each": p.each,
                })
            })
            .collect()
    };
    with(
        "ok",
        json!({
            "basis": if by_count { "count" } else { "matched" },
            "noise_width_hz": width, "cut_short": cut_short, "items": bench.names, "coarse": rows(&coarse), "points": rows(&fine),
            // where in the signal each item first decoded (samples), for the level of each message of a recording
            "item_at": bench.names.iter().map(|n| clean.first_at.get(n).copied()).collect::<Vec<_>>(),
            "total_cpu_secs": started.elapsed().as_secs_f64(),
        }),
    )
}
