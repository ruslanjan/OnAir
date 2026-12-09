// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for SpeechOptions {
    fn default() -> Self {
        SpeechOptions {
            language: "en".into(),
            prompt: String::new(),
            threads: 2,
        }
    }
}

impl ExternalEngine {
    pub fn new(program: impl Into<PathBuf>, args: &[&str]) -> ExternalEngine {
        ExternalEngine {
            program: program.into(),
            args: args.iter().map(|s| s.to_string()).collect(),
            timeout: Duration::from_secs(120),
        }
    }
}

/// Removes "[00:00:00.000 --> 00:00:02.000]" time stamps.
pub(super) fn strip_times(line: &str) -> &str {
    let t = line.trim();
    if t.starts_with('[')
        && let Some(e) = t.find(']')
        && t[..e].contains("-->")
    {
        return t[e + 1..].trim();
    }
    t
}

impl SpeechEngine for ExternalEngine {
    fn name(&self) -> &str {
        "external program"
    }
    fn transcribe(&self, pcm16k: &[f32], o: &SpeechOptions) -> Result<SpeechResult, String> {
        let wav = std::env::temp_dir().join(format!(
            "onair-stt-{}-{}.wav",
            std::process::id(),
            TMP_N.fetch_add(1, Ordering::Relaxed)
        ));
        let mut w = WavWriter::create(&wav, 16000, 1).map_err(|e| e.to_string())?;
        w.write_f32(pcm16k).map_err(|e| e.to_string())?;
        w.finish().map_err(|e| e.to_string())?;
        let args: Vec<String> = self
            .args
            .iter()
            .map(|a| {
                a.replace("{wav}", &wav.to_string_lossy())
                    .replace("{lang}", &o.language)
                    .replace("{prompt}", &o.prompt)
                    .replace("{threads}", &o.threads.to_string())
            })
            .collect();
        let child = Command::new(&self.program)
            .args(&args)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn();
        let mut child = match child {
            Ok(c) => c,
            Err(e) => {
                let _ = std::fs::remove_file(&wav);
                return Err(format!("cannot start {}: {e}", self.program.display()));
            }
        };
        let t0 = Instant::now();
        let status = loop {
            match child.try_wait() {
                Ok(Some(s)) => break Ok(s),
                Ok(None) if t0.elapsed() > self.timeout => {
                    let _ = child.kill();
                    let _ = child.wait();
                    break Err("the speech program took too long".to_owned());
                }
                Ok(None) => std::thread::sleep(Duration::from_millis(10)),
                Err(e) => break Err(e.to_string()),
            }
        };
        let mut out = String::new();
        if let Some(mut so) = child.stdout.take() {
            use std::io::Read;
            let _ = so.read_to_string(&mut out);
        }
        let _ = std::fs::remove_file(&wav);
        let status = status?;
        if !status.success() {
            return Err(format!("the speech program failed ({status})"));
        }
        let text = out
            .lines()
            .map(strip_times)
            .filter(|l| !l.is_empty())
            .collect::<Vec<_>>()
            .join(" ");
        Ok(SpeechResult {
            text,
            ..Default::default()
        })
    }
}

impl Default for FilterConfig {
    fn default() -> Self {
        FilterConfig {
            no_speech_max: 0.6,
            min_logprob: -1.0,
        }
    }
}

fn letters_only(s: &str) -> String {
    let mut o = String::new();
    for c in s.chars() {
        if c.is_alphanumeric() {
            o.extend(c.to_lowercase());
        } else if c.is_whitespace() && !o.is_empty() && !o.ends_with(' ') {
            o.push(' ');
        }
    }
    o.trim_end().to_owned()
}

/// Removes [BLANK_AUDIO], (music), *sigh* and music notes.
fn strip_sound_tags(s: &str) -> String {
    let (mut b, mut p, mut star) = (0, 0, false);
    let mut o = String::new();
    for c in s.chars() {
        match c {
            '[' => b += 1,
            ']' => b = 0.max(b - 1),
            '(' => p += 1,
            ')' => p = 0.max(p - 1),
            '*' => star = !star,
            '♪' | '♫' => {}
            _ if b > 0 || p > 0 || star => {}
            _ => o.push(c),
        }
    }
    o.trim().to_owned()
}

fn is_number_word(w: &str) -> bool {
    [
        "zero", "one", "two", "three", "tree", "four", "fower", "five", "fife", "six", "seven",
        "eight", "nine", "niner",
    ]
    .contains(&w)
        || (!w.is_empty() && w.bytes().all(|c| c.is_ascii_digit()))
}

/// A phrase (1..8 words) repeated back to back: marks the repeats; returns
/// how many words they cover.
fn mark_repeats(w: &[String], drop: &mut Vec<bool>) -> usize {
    let mut covered = 0;
    drop.clear();
    drop.resize(w.len(), false);
    for n in 1..=8 {
        let mut i = 0;
        while i + n * 2 <= w.len() {
            let mut k = 1;
            while i + (k + 1) * n <= w.len() && w[i..i + n] == w[i + k * n..i + (k + 1) * n] {
                k += 1;
            }
            let nums = w[i..i + n].iter().all(|x| is_number_word(x));
            let need = if n == 1 { 6 } else { 3 };
            if k >= need && !nums {
                for d in drop.iter_mut().take(i + k * n).skip(i + n) {
                    if !*d {
                        *d = true;
                        covered += 1;
                    }
                }
                i += k * n;
            } else {
                i += 1;
            }
        }
    }
    covered
}

/// None keeps the text (it may be shortened: a loop is cut to one phrase);
/// Some(reason) drops it ("empty", "junk", "no speech", "repeat", "too
/// fast", "low confidence").
pub fn filter_hallucination(
    text: &mut String,
    r: &SpeechResult,
    dur_sec: f64,
    c: &FilterConfig,
) -> Option<&'static str> {
    let mut t = strip_sound_tags(text.trim());
    if t.is_empty() {
        return Some(if text.trim().is_empty() {
            "empty"
        } else {
            "junk"
        });
    }
    let norm = letters_only(&t);
    if norm.is_empty() || JUNK.contains(&norm.as_str()) {
        return Some("junk");
    }
    if r.avg_logprob < -1.5 && r.avg_logprob != 0.0 {
        return Some("low confidence");
    }
    if r.no_speech_prob > c.no_speech_max && r.avg_logprob < c.min_logprob {
        return Some("no speech");
    }
    let w: Vec<&str> = t.split_whitespace().collect();
    let wl: Vec<String> = w.iter().map(|x| letters_only(x)).collect();
    let mut drop = Vec::new();
    let covered = mark_repeats(&wl, &mut drop);
    if covered > 0 {
        if covered * 10 >= wl.len() * 6 || wl.len() - covered <= 2 {
            return Some("repeat");
        }
        t = w
            .iter()
            .zip(&drop)
            .filter(|(_, d)| !**d)
            .map(|(x, _)| *x)
            .collect::<Vec<_>>()
            .join(" ");
    }
    if dur_sec > 0.0 && norm.len() as f64 / dur_sec > 30.0 && norm.len() > 40 {
        return Some("too fast");
    }
    *text = t;
    None
}

impl Default for TranscribeConfig {
    fn default() -> Self {
        TranscribeConfig {
            enabled: false,
            queue_max: 6,
            speech: SpeechOptions::default(),
            filter: FilterConfig::default(),
            segmenter: SegmenterOptions::default(),
            keep: 500,
        }
    }
}

impl Shared {
    pub(super) fn send(&self, tx: &Sender<AudioMsg>, m: AudioMsg) {
        self.in_flight.fetch_add(1, Ordering::AcqRel);
        if tx.try_send(m).is_err() {
            self.in_flight.fetch_sub(1, Ordering::AcqRel);
            self.audio_dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

pub(super) fn wall_ms() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_millis() as i64)
}
