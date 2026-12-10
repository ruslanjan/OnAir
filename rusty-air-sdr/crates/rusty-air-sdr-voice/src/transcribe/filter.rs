// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The hallucination filters: a speech engine writes words for noise and
//! silence, and loops. These rules drop that text.

use super::{FilterConfig, SpeechResult};

const JUNK: &[&str] = &[
    "thank you",
    "thanks",
    "thank you very much",
    "thanks for watching",
    "thank you for watching",
    "thank you so much",
    "you",
    "bye",
    "bye bye",
    "goodbye",
    "the end",
    "please subscribe",
    "like and subscribe",
    "subscribe",
    "see you next time",
    "see you in the next video",
    "i",
    "uh",
    "um",
    "hmm",
    "mm",
    "mmm",
    "oh",
    "ah",
    "so",
    "yeah",
    "you you",
    "thank you thank you",
    "subtitles by the amaraorg community",
    "transcribed by",
    "www",
    "music",
    "applause",
    "silence",
    "blank audio",
];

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
