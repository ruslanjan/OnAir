// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A speech program behind [`SpeechEngine`], and what the two program
//! engines share: the temporary WAV file and the bounded run.

use super::*;

static TMP_N: AtomicU64 = AtomicU64::new(0);

impl Default for SpeechOptions {
    fn default() -> Self {
        SpeechOptions {
            language: "en".into(),
            translate: false,
            prompt: String::new(),
            threads: 2,
        }
    }
}

impl Default for TranscribeConfig {
    fn default() -> Self {
        TranscribeConfig {
            enabled: false,
            queue_max: 6,
            language: "en".into(),
            translate: false,
            translate_max_rtf: 0.8,
            threads: 2,
            extra_prompt: String::new(),
            filter: FilterConfig::default(),
            segmenter: SegmenterOptions::default(),
        }
    }
}

/// A temporary 16 kHz mono WAV file; it is removed when this value goes.
pub(super) struct TempWav(pub PathBuf);

impl TempWav {
    /// At least one second of audio: the engines write words for less.
    pub(super) fn write(pcm16k: &[f32]) -> Result<TempWav, String> {
        let t = TempWav(std::env::temp_dir().join(format!(
            "onair-stt-{}-{}.wav",
            std::process::id(),
            TMP_N.fetch_add(1, Ordering::Relaxed)
        )));
        let mut w = WavWriter::create(&t.0, 16000, 1).map_err(|e| e.to_string())?;
        w.write_f32(pcm16k).map_err(|e| e.to_string())?;
        if pcm16k.len() < 16000 {
            w.write_f32(&vec![0.0; 16000 - pcm16k.len()])
                .map_err(|e| e.to_string())?;
        }
        w.finish().map_err(|e| e.to_string())?;
        Ok(t)
    }
}

impl Drop for TempWav {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

/// How long the output of a stopped program is awaited.
const STOPPED_OUTPUT_WAIT: Duration = Duration::from_millis(200);

/// Runs a program and gives its standard output. The run ends with an error
/// after `timeout`, or when `abort` becomes true.
pub(super) fn run_program(
    program: &Path,
    args: &[String],
    timeout: Duration,
    abort: &AtomicBool,
) -> Result<String, String> {
    let mut cmd = Command::new(program);
    cmd.args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null());
    #[cfg(windows)]
    {
        // no console window for each transmission
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000);
    }
    let mut child = cmd
        .spawn()
        .map_err(|e| format!("cannot start {}: {e}", program.display()))?;
    // the output is read on its own thread, so a program that writes much
    // does not wait for a full pipe
    let (out_tx, out_rx) = std::sync::mpsc::channel::<String>();
    if let Some(mut so) = child.stdout.take() {
        let reader = std::thread::Builder::new()
            .name("onair-speech-out".into())
            .spawn(move || {
                use std::io::Read;
                let mut s = String::new();
                let _ = so.read_to_string(&mut s);
                let _ = out_tx.send(s);
            });
        if let Err(e) = reader {
            let _ = child.kill();
            let _ = child.wait();
            return Err(format!("cannot read the speech program: {e}"));
        }
    }
    let t0 = Instant::now();
    let status = loop {
        match child.try_wait() {
            Ok(Some(s)) => break Ok(s),
            Ok(None) if abort.load(Ordering::Relaxed) || t0.elapsed() > timeout => {
                let _ = child.kill();
                let _ = child.wait();
                break Err(if abort.load(Ordering::Relaxed) {
                    "the speech program was stopped".to_owned()
                } else {
                    "the speech program took too long".to_owned()
                });
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(10)),
            Err(e) => break Err(e.to_string()),
        }
    };
    // A process that the program started can keep the pipe open after the
    // program ended (a shell that was stopped leaves its command behind).
    // The reader then gets no end of file, so the wait for it has a limit:
    // short after a stop, the remaining time after a normal end.
    let wait = match &status {
        Ok(_) => timeout
            .saturating_sub(t0.elapsed())
            .max(STOPPED_OUTPUT_WAIT),
        Err(_) => STOPPED_OUTPUT_WAIT,
    };
    let text = out_rx.recv_timeout(wait).unwrap_or_default();
    let status = status?;
    if !status.success() {
        return Err(format!("the speech program failed ({status})"));
    }
    Ok(text)
}

impl ExternalEngine {
    pub fn new(program: impl Into<PathBuf>, args: &[&str]) -> ExternalEngine {
        ExternalEngine {
            program: program.into(),
            args: args.iter().map(|s| s.to_string()).collect(),
            timeout: Duration::from_secs(120),
            abort: AtomicBool::new(false),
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
    fn abort(&self) {
        self.abort.store(true, Ordering::Relaxed);
    }
    fn transcribe(&self, pcm16k: &[f32], o: &SpeechOptions) -> Result<SpeechResult, String> {
        let wav = TempWav::write(pcm16k)?;
        let args: Vec<String> = self
            .args
            .iter()
            .map(|a| {
                a.replace("{wav}", &wav.0.to_string_lossy())
                    .replace("{lang}", &o.language)
                    .replace("{prompt}", &o.prompt)
                    .replace("{threads}", &o.threads.to_string())
                    .replace(
                        "{task}",
                        if o.translate {
                            "translate"
                        } else {
                            "transcribe"
                        },
                    )
            })
            .collect();
        let out = run_program(&self.program, &args, self.timeout, &self.abort)?;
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
