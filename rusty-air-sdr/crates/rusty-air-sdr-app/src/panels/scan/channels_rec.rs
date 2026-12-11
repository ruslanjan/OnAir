// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The recording of one listening channel ("Rec" on its card): the engine
//! copies the channel's sound into a bounded queue
//! (`ListenSpec::audio_out`); a thread writes it to a 16-bit WAV file
//! `hit_<time>_<MHz>_<mode>.wav` in the scan recordings folder. The engine
//! never waits: a full queue drops blocks.

use crossbeam_channel::{Receiver, Sender, bounded};
use rusty_air_sdr_core::AudioBlock;
use rusty_air_sdr_scan::hitlog::hit_file_name;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

/// Blocks waiting for the writer (a few seconds of sound).
const QUEUE: usize = 256;

/// The folder of the scan recordings.
pub(super) fn scan_recordings_dir() -> PathBuf {
    rusty_air_sdr_store::default_root().join("scan-recordings")
}

pub(super) struct ChannelRecorder {
    tx: Option<Sender<AudioBlock>>,
    pub path: PathBuf,
    error: Arc<Mutex<String>>,
    thread: Option<JoinHandle<()>>,
}

impl ChannelRecorder {
    /// Start a recorder for the channel at `freq_hz` in `dir`.
    pub fn start(dir: &Path, freq_hz: f64, mode: &str) -> Result<ChannelRecorder, String> {
        let at_ms = (rusty_air_sdr_scan::util::wall_now() * 1000.0) as i64;
        let path = dir.join(hit_file_name(at_ms, freq_hz, mode));
        let (tx, rx) = bounded(QUEUE);
        let error = Arc::new(Mutex::new(String::new()));
        let (p, e) = (path.clone(), error.clone());
        let thread = std::thread::Builder::new().name("scan-channel-rec".into()).spawn(move || write(&p, &rx, &e)).map_err(|e| e.to_string())?;
        Ok(ChannelRecorder { tx: Some(tx), path, error, thread: Some(thread) })
    }

    /// The queue for the engine.
    pub fn sender(&self) -> Option<Sender<AudioBlock>> {
        self.tx.clone()
    }

    pub fn error(&self) -> String {
        self.error.lock().map(|e| e.clone()).unwrap_or_default()
    }

    /// Close the file (waits for the writer: the queue is short).
    pub fn finish(mut self) {
        self.tx = None;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for ChannelRecorder {
    fn drop(&mut self) {
        // the engine may still hold a sender: the thread ends when it lets go
        self.tx = None;
        drop(self.thread.take());
    }
}

fn write(path: &Path, rx: &Receiver<AudioBlock>, error: &Mutex<String>) {
    let mut w: Option<rusty_air_sdr_audio::wav::WavWriter> = None;
    let fail = |e: String| {
        if let Ok(mut x) = error.lock() {
            *x = e;
        }
    };
    while let Ok(b) = rx.recv() {
        if b.rate == 0 || !(1..=2).contains(&b.channels) {
            continue;
        }
        if w.is_none() {
            match rusty_air_sdr_audio::wav::WavWriter::create(path, b.rate, b.channels) {
                Ok(x) => w = Some(x),
                Err(e) => {
                    fail(format!("{}: {e}", path.display()));
                    return;
                }
            }
        }
        if let Some(x) = w.as_mut()
            && (x.rate() != b.rate || x.channels() != b.channels)
        {
            continue; // the mode changed its rate: the file keeps the first one
        }
        if let Some(Err(e)) = w.as_mut().map(|x| x.write_f32(&b.samples)) {
            fail(e.to_string());
            return;
        }
    }
    if let Some(Err(e)) = w.map(|x| x.finish()) {
        fail(e.to_string());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_the_blocks_to_a_wav_file() {
        let dir = std::env::temp_dir().join(format!("scan-rec-{}", std::process::id()));
        let r = ChannelRecorder::start(&dir, 446.00625e6, "nfm").unwrap();
        let tx = r.sender().unwrap();
        for _ in 0..3 {
            tx.send(AudioBlock { rate: 8000, channels: 1, samples: vec![0.25; 800] }).unwrap();
        }
        tx.send(AudioBlock { rate: 16000, channels: 1, samples: vec![0.25; 800] }).unwrap();
        drop(tx);
        let path = r.path.clone();
        assert!(path.file_name().unwrap().to_string_lossy().contains("446.006"));
        r.finish();
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(bytes.len(), 44 + 2400 * 2, "the block at another rate is left out");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
