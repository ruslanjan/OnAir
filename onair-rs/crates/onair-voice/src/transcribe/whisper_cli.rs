// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! whisper.cpp behind [`SpeechEngine`], through its command line program
//! (`whisper-cli`) with a ggml model file. It uses the same decoder
//! settings as the C++ back end (no context from the last transmission, no
//! time stamps, non-speech tokens suppressed) and reads the "full JSON"
//! output for the text, the language and the token probabilities.
//! The flags are those of whisper.cpp 1.7 and later (checked 2026-12).

use super::engine::{TempWav, run_program, strip_times};
use super::*;
use crate::models::english_only_file;

/// Runs `whisper-cli` with one model.
#[derive(Debug)]
pub struct WhisperCli {
    pub program: PathBuf,
    pub model: PathBuf,
    /// The longest a transcription may take.
    pub timeout: Duration,
    english_only: bool,
    abort: AtomicBool,
}

impl WhisperCli {
    pub fn new(program: impl Into<PathBuf>, model: impl Into<PathBuf>) -> WhisperCli {
        let model = model.into();
        let english_only = model
            .file_name()
            .is_some_and(|n| english_only_file(&n.to_string_lossy()));
        WhisperCli {
            program: program.into(),
            model,
            timeout: Duration::from_secs(120),
            english_only,
            abort: AtomicBool::new(false),
        }
    }

    fn args(&self, wav: &Path, out_base: &Path, o: &SpeechOptions) -> Vec<String> {
        let lang = if self.english_only {
            "en"
        } else {
            o.language.as_str()
        };
        let mut a: Vec<String> = vec![
            "-m".into(),
            self.model.to_string_lossy().into_owned(),
            "-f".into(),
            wav.to_string_lossy().into_owned(),
            "-l".into(),
            lang.into(),
            "-t".into(),
            o.threads.max(1).to_string(),
            "-mc".into(),
            "0".into(),
            "-np".into(),
            "-nt".into(),
            "-sns".into(),
            "-ojf".into(),
            "-of".into(),
            out_base.to_string_lossy().into_owned(),
        ];
        if o.translate && !self.english_only {
            a.push("-tr".into());
        }
        if !o.prompt.is_empty() {
            a.push("--prompt".into());
            a.push(o.prompt.clone());
        }
        a
    }
}

/// The result in the "full JSON" file of whisper-cli; None when the text
/// is not such a file.
pub(super) fn parse_full_json(json: &str) -> Option<SpeechResult> {
    let v: serde_json::Value = serde_json::from_str(json).ok()?;
    let segs = v.get("transcription")?.as_array()?;
    let mut r = SpeechResult {
        lang: v["result"]["language"]
            .as_str()
            .unwrap_or_default()
            .to_owned(),
        ..Default::default()
    };
    let (mut sum_p, mut sum_lp, mut n) = (0.0f64, 0.0f64, 0u32);
    for s in segs {
        r.text += s["text"].as_str().unwrap_or_default();
        for t in s["tokens"].as_array().into_iter().flatten() {
            // "[_BEG_]", "[_TT_50]" and the like are not words
            if t["text"].as_str().is_some_and(|x| x.starts_with("[_")) {
                continue;
            }
            if let Some(p) = t["p"].as_f64() {
                sum_p += p;
                sum_lp += p.max(1e-6).ln();
                n += 1;
            }
        }
    }
    if n > 0 {
        r.confidence = (sum_p / f64::from(n)) as f32;
        r.avg_logprob = (sum_lp / f64::from(n)) as f32;
        r.confidence_available = true;
    }
    r.text = r.text.trim().to_owned();
    Some(r)
}

impl SpeechEngine for WhisperCli {
    fn name(&self) -> &str {
        "whisper.cpp"
    }
    fn english_only(&self) -> bool {
        self.english_only
    }
    fn abort(&self) {
        self.abort.store(true, Ordering::Relaxed);
    }
    fn transcribe(&self, pcm16k: &[f32], o: &SpeechOptions) -> Result<SpeechResult, String> {
        if !self.model.is_file() {
            return Err(format!(
                "the speech model {} is not there",
                self.model.display()
            ));
        }
        let wav = TempWav::write(pcm16k)?;
        let base = wav.0.with_extension("out");
        let json = wav.0.with_extension("out.json");
        let run = run_program(
            &self.program,
            &self.args(&wav.0, &base, o),
            self.timeout,
            &self.abort,
        );
        let file = std::fs::read_to_string(&json);
        let _ = std::fs::remove_file(&json);
        let out = run?;
        if let Some(r) = file.ok().as_deref().and_then(parse_full_json) {
            return Ok(r);
        }
        // an older program without the JSON output: the text it printed
        let text = out
            .lines()
            .map(strip_times)
            .filter(|l| !l.is_empty())
            .collect::<Vec<_>>()
            .join(" ");
        Ok(SpeechResult {
            text,
            lang: if self.english_only {
                "en".into()
            } else {
                String::new()
            },
            ..Default::default()
        })
    }
}
