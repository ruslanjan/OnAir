// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! An example RustyAirSDR plugin: a burst and tone finder speaking the JSON-lines protocol of the
//! `plugins` mode (README.md). With IQ input it reports each burst above the noise floor with
//! its length, level and frequency (the mean phase step); with FM audio input each tone with its
//! frequency (zero crossings). One decode per burst, a table of bursts, a status line, and one
//! setting (threshold_db).
//!
//! `--hang`, `--garbage`, `--exit` and `--slow` make it misbehave on purpose (the host's tests).

use std::io::{BufRead, Write};

use rusty_air_sdr_mode_plugins::wire;
use serde_json::{Value, json};

struct Finder {
    rate: f64,
    audio: bool,
    threshold_db: f64,
    // smoothed power and the noise floor
    pw: f64,
    noise: f64,
    warm: u64,
    // the burst in progress
    in_burst: bool,
    start: f64,
    len: u64,
    peak: f64,
    phase_sum: (f64, f64),
    prev: (f32, f32),
    crossings: u64,
    first_cross: u64,
    last_cross: u64,
    prev_sign: bool,
    t: f64,
    bursts: u64,
}

impl Finder {
    fn new() -> Self {
        Finder {
            rate: 48_000.0,
            audio: false,
            threshold_db: 10.0,
            pw: 0.0,
            noise: 0.0,
            warm: 0,
            in_burst: false,
            start: 0.0,
            len: 0,
            peak: 0.0,
            phase_sum: (0.0, 0.0),
            prev: (0.0, 0.0),
            crossings: 0,
            first_cross: 0,
            last_cross: 0,
            prev_sign: false,
            t: 0.0,
            bursts: 0,
        }
    }

    fn reset(&mut self) {
        let (rate, audio, thr) = (self.rate, self.audio, self.threshold_db);
        *self = Finder::new();
        self.rate = rate;
        self.audio = audio;
        self.threshold_db = thr;
    }

    /// One sample (audio: im = 0); returns a finished burst as JSON lines.
    fn sample(&mut self, re: f32, im: f32, out: &mut Vec<Value>) {
        let p = f64::from(re * re + im * im);
        self.pw += (p - self.pw) / 64.0;
        self.warm += 1;
        if self.warm < 256 {
            self.noise = self.pw.max(1e-12);
            self.prev = (re, im);
            return;
        }
        let thr = 10f64.powf(self.threshold_db / 10.0);
        if !self.in_burst {
            if self.pw < self.noise {
                self.noise = self.pw.max(1e-12);
            } else {
                self.noise *= 1.000_01;
            }
            if self.pw > self.noise * thr {
                self.in_burst = true;
                self.start = self.t;
                self.len = 0;
                self.peak = 0.0;
                self.phase_sum = (0.0, 0.0);
                self.crossings = 0;
            }
        }
        if self.in_burst {
            self.len += 1;
            self.peak = self.peak.max(self.pw);
            // z * conj(prev)
            let (pr, pi) = (f64::from(self.prev.0), f64::from(self.prev.1));
            let (zr, zi) = (f64::from(re), f64::from(im));
            self.phase_sum.0 += zr * pr + zi * pi;
            self.phase_sum.1 += zi * pr - zr * pi;
            let sign = re >= 0.0;
            if sign != self.prev_sign {
                if self.crossings == 0 {
                    self.first_cross = self.len;
                }
                self.last_cross = self.len;
                self.crossings += 1;
            }
            if self.pw < (self.noise * thr / 2.0).max(self.peak * 0.05) {
                self.in_burst = false;
                self.finish(out);
            }
        }
        self.prev_sign = re >= 0.0;
        self.prev = (re, im);
        self.t += 1.0 / self.rate;
    }

    fn finish(&mut self, out: &mut Vec<Value>) {
        let ms = self.len as f64 / self.rate * 1e3;
        if ms < 5.0 {
            return;
        }
        self.bursts += 1;
        let freq = if self.audio {
            // half periods between the first and the last zero crossing
            let span = (self.last_cross - self.first_cross).max(1) as f64 / self.rate;
            self.crossings.saturating_sub(1) as f64 / 2.0 / span
        } else {
            self.phase_sum.1.atan2(self.phase_sum.0) * self.rate / std::f64::consts::TAU
        };
        let snr = 10.0 * (self.peak / self.noise).log10();
        let what = if self.audio { "tone" } else { "burst" };
        out.push(json!({
            "type": "decode",
            "summary": format!("{what} {ms:.1} ms at {freq:+.0} Hz, {snr:.0} dB"),
            "fields": { "freq_hz": freq.round(), "length_ms": (ms * 10.0).round() / 10.0,
                        "snr_db": snr.round(), "start_s": (self.start * 1e3).round() / 1e3 },
        }));
        out.push(json!({
            "type": "row", "key": "bursts",
            "row": [format!("{:.3}", self.start), format!("{ms:.1}"), format!("{freq:+.0}"), format!("{snr:.0}")],
        }));
    }
}

fn main() {
    let arg = std::env::args().nth(1).unwrap_or_default();
    let stdout = std::io::stdout();
    let mut w = std::io::BufWriter::new(stdout.lock());
    let put = |v: &Value, w: &mut std::io::BufWriter<std::io::StdoutLock>| {
        writeln!(w, "{v}").is_ok() && w.flush().is_ok()
    };
    let hello = json!({
        "type": "hello", "protocol": wire::PROTOCOL, "name": "Burst finder", "version": "1.0",
        "settings": [ { "key": "threshold_db", "label": "Threshold (dB)", "kind": "float",
                        "min": 3, "max": 40, "value": 10 } ],
    });
    match arg.as_str() {
        "--hang" => loop {
            // never reads its input, never answers
            std::thread::sleep(std::time::Duration::from_secs(60));
        },
        "--exit" => {
            put(&hello, &mut w);
            eprintln!("example plugin: leaving on purpose");
            std::process::exit(3);
        }
        "--garbage" => {
            put(&hello, &mut w);
            let _ = writeln!(w, "this is not JSON");
            let _ = writeln!(w, "[1, 2, 3]");
            put(&json!({ "type": "no-such-message" }), &mut w);
            put(
                &json!({ "type": "table", "key": "x", "columns": ["a"], "rows": [[1, 2, 3]] }),
                &mut w,
            );
            put(
                &json!({ "type": "image", "key": "i", "width": 100000, "height": 1, "rgba": "" }),
                &mut w,
            );
            put(
                &json!({ "type": "decode", "summary": "x".repeat(5000), "lat": 99.0, "lon": 0.0 }),
                &mut w,
            );
            // a line without an end, longer than the host takes
            let chunk = "x".repeat(1 << 20);
            for _ in 0..10 {
                if write!(w, "{chunk}").is_err() {
                    break;
                }
            }
            let _ = w.flush();
            std::thread::sleep(std::time::Duration::from_secs(30));
            return;
        }
        _ => {}
    }
    put(&hello, &mut w);
    put(
        &json!({ "type": "table", "key": "bursts", "title": "Bursts",
                 "columns": ["start s", "length ms", "freq Hz", "snr dB"], "rows": [] }),
        &mut w,
    );
    let slow = arg == "--slow";
    let mut f = Finder::new();
    let stdin = std::io::stdin();
    let mut out = Vec::new();
    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        let Ok(Value::Object(m)) = serde_json::from_str::<Value>(&line) else {
            continue;
        };
        if slow {
            std::thread::sleep(std::time::Duration::from_millis(200));
        }
        match m.get("type").and_then(Value::as_str).unwrap_or("") {
            "init" => {
                f.rate = m
                    .get("sample_rate")
                    .and_then(Value::as_f64)
                    .unwrap_or(48_000.0);
                f.audio = m.get("input").and_then(Value::as_str) == Some("audio");
            }
            "iq" | "audio" => {
                let Some(x) = m
                    .get("data")
                    .and_then(Value::as_str)
                    .and_then(wire::unpack_f32)
                else {
                    continue;
                };
                if f.audio {
                    for &a in &x {
                        f.sample(a, 0.0, &mut out);
                    }
                } else {
                    for c in x.chunks_exact(2) {
                        f.sample(c[0], c[1], &mut out);
                    }
                }
                out.push(json!({ "type": "status", "locked": f.in_burst,
                                 "text": format!("{} bursts", f.bursts) }));
            }
            "setting" => {
                if m.get("key").and_then(Value::as_str) == Some("threshold_db")
                    && let Some(v) = m
                        .get("value")
                        .and_then(Value::as_str)
                        .and_then(|s| s.parse().ok())
                {
                    f.threshold_db = v;
                    out.push(json!({ "type": "log", "line": format!("threshold {v} dB") }));
                }
            }
            "reset" => f.reset(),
            "quit" => break,
            _ => {}
        }
        for v in out.drain(..) {
            if !put(&v, &mut w) {
                return;
            }
        }
    }
}
