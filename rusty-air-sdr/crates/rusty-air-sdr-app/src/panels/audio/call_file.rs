// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The file of one call (as the C++ voice monitor): a 16-bit mono WAV of the
//! receiver's sound while the call is on, and a JSON file of its details beside
//! it. The silence before the first word and after the last is cut, and a call
//! that had no sound (encrypted, no codec, a call with no voice) leaves no
//! file. Runs on the worker of [`super::call_rec::CallRecorder`]: no egui here.

use rusty_air_sdr_audio::wav::{pcm16_header, to_i16};
use std::collections::VecDeque;
use std::fs::File;
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

/// A sample above this (about -50 dBFS) is sound, not the silence of a decoder between frames.
const LOUD: i16 = 100;
/// Sound kept from before the call was known (its first decode comes a little after its first word), seconds.
const PRE_ROLL_S: f64 = 1.0;
/// Kept before the first and after the last loud sample, seconds.
const LEAD_S: f64 = 0.2;
const TAIL_S: f64 = 0.3;

struct Open {
    path: PathBuf,
    out: BufWriter<File>,
    rate: u32,
    /// Frames written.
    written: u64,
    /// Frames to keep: up to the last loud one and its tail. 0: no sound yet.
    keep: u64,
}

/// What a finished call left.
#[derive(Debug, PartialEq)]
pub(super) enum Done {
    /// The sound file and the length of its sound, seconds.
    Saved(PathBuf, f64),
    /// The call had no sound: no file.
    Silent,
    /// Nothing was open.
    Idle,
}

/// The writer: audio blocks and the start and end of calls, in the order they came.
#[derive(Default)]
pub(super) struct CallFile {
    open: Option<Open>,
    /// The last second of sound while no call is open, and its rate.
    pre: VecDeque<i16>,
    rate: u32,
}

fn mono(samples: &[f32], channels: u16) -> impl Iterator<Item = i16> + '_ {
    let ch = usize::from(channels.max(1));
    samples.chunks_exact(ch).map(move |f| to_i16(f.iter().sum::<f32>() / ch as f32))
}

impl CallFile {
    pub(super) fn is_open(&self) -> bool {
        self.open.is_some()
    }

    /// A block of the receiver's sound. True when it had sound in it.
    pub(super) fn audio(&mut self, samples: &[f32], channels: u16, rate: u32) -> std::io::Result<bool> {
        if rate == 0 || samples.is_empty() {
            return Ok(false);
        }
        if rate != self.rate {
            self.pre.clear();
            self.rate = rate;
        }
        let pcm: Vec<i16> = mono(samples, channels).collect();
        let loud = pcm.iter().rposition(|s| s.unsigned_abs() > LOUD as u16);
        match &mut self.open {
            Some(o) => {
                if o.rate == 0 {
                    o.rate = rate;
                }
                // the rate of a call does not change; a stray block of another rate is dropped
                if o.rate == rate {
                    if let Some(i) = loud {
                        o.keep = o.written + i as u64 + 1 + (TAIL_S * rate as f64) as u64;
                    }
                    write_pcm(&mut o.out, &pcm)?;
                    o.written += pcm.len() as u64;
                }
            }
            None => {
                self.pre.extend(pcm);
                let max = (PRE_ROLL_S * rate as f64) as usize;
                let extra = self.pre.len().saturating_sub(max);
                self.pre.drain(..extra);
            }
        }
        Ok(loud.is_some())
    }

    /// A call starts: its file opens, with the sound of the pre-roll from its first word.
    pub(super) fn start(&mut self, path: &Path) -> std::io::Result<()> {
        // a call still open (it never ended) keeps its own sound; the pre-roll is the new call's
        let pre: Vec<i16> = if self.open.is_some() {
            self.finish(None)?;
            Vec::new()
        } else {
            std::mem::take(&mut self.pre).into()
        };
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let mut out = BufWriter::new(File::create(path)?);
        out.write_all(&[0u8; 44])?;
        let mut o = Open { path: path.to_owned(), out, rate: self.rate, written: 0, keep: 0 };
        if let Some(first) = pre.iter().position(|s| s.unsigned_abs() > LOUD as u16) {
            let from = first.saturating_sub((LEAD_S * self.rate as f64) as usize);
            let last = pre.iter().rposition(|s| s.unsigned_abs() > LOUD as u16).unwrap_or(first);
            write_pcm(&mut o.out, &pre[from..])?;
            o.written = (pre.len() - from) as u64;
            o.keep = ((last - from) as u64 + 1 + (TAIL_S * self.rate as f64) as u64).min(o.written);
        }
        self.open = Some(o);
        Ok(())
    }

    /// The call ended: the silence after its last word is cut, the header is
    /// made true and `json` goes beside it (its `"file"` is filled in here).
    /// A call with no sound leaves nothing.
    pub(super) fn finish(&mut self, json: Option<&str>) -> std::io::Result<Done> {
        self.pre.clear();
        let Some(mut o) = self.open.take() else { return Ok(Done::Idle) };
        o.out.flush()?;
        let keep = o.keep.min(o.written);
        if keep == 0 || o.rate == 0 {
            drop(o.out);
            let _ = std::fs::remove_file(&o.path);
            return Ok(Done::Silent);
        }
        let bytes = (keep * 2).min(u64::from(u32::MAX) - 64) as u32;
        let f = o.out.get_mut();
        f.set_len(44 + u64::from(bytes))?;
        f.seek(SeekFrom::Start(0))?;
        f.write_all(&pcm16_header(o.rate, 1, bytes))?;
        f.flush()?;
        let secs = keep as f64 / f64::from(o.rate);
        if let Some(j) = json {
            let name = o.path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
            let j = j.replace("\"file\": \"\"", &format!("\"file\": {}", json_str(&name)));
            let j = j.replace("\"audio_s\": 0", &format!("\"audio_s\": {secs:.2}"));
            std::fs::write(o.path.with_extension("json"), j)?;
        }
        Ok(Done::Saved(o.path, secs))
    }

    /// The call is dropped (it turned out encrypted): its file goes.
    pub(super) fn discard(&mut self) {
        self.pre.clear();
        if let Some(o) = self.open.take() {
            drop(o.out);
            let _ = std::fs::remove_file(&o.path);
        }
    }
}

fn write_pcm(out: &mut impl Write, pcm: &[i16]) -> std::io::Result<()> {
    let b: Vec<u8> = pcm.iter().flat_map(|s| s.to_le_bytes()).collect();
    out.write_all(&b)
}

/// A JSON string.
pub(super) fn json_str(s: &str) -> String {
    let mut o = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_audio::wav::read_wav;

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("rusty-call-file-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    fn tone(n: usize) -> Vec<f32> {
        (0..n).map(|i| 0.5 * (i as f32 * 0.3).sin()).collect()
    }

    #[test]
    fn a_call_keeps_its_words_and_cuts_the_silence_around_them() {
        let dir = tmp("words");
        let p = dir.join("day").join("call.wav");
        let mut f = CallFile::default();
        // silence, then the first word before the call is known
        f.audio(&vec![0.0; 8000], 1, 8000).unwrap();
        assert!(f.audio(&tone(800), 1, 8000).unwrap());
        f.start(&p).unwrap();
        f.audio(&tone(8000), 1, 8000).unwrap();
        // three seconds of silence after the last word
        f.audio(&vec![0.0; 24000], 1, 8000).unwrap();
        let json = "{\n  \"audio_s\": 0,\n  \"file\": \"\"\n}\n";
        let Done::Saved(path, secs) = f.finish(Some(json)).unwrap() else { panic!("no file") };
        // 0.2 s lead (the pre-roll is silent before the word) + 0.1 + 1 s of words + 0.3 s tail
        let want = (1600 + 800 + 8000 + 2400) as f64 / 8000.0;
        assert!((secs - want).abs() < 0.01, "{secs} s");
        let w = read_wav(&path).unwrap();
        assert_eq!(w.rate, 8000);
        assert!(w.frames().abs_diff(12800) < 80, "{} frames", w.frames());
        let j = std::fs::read_to_string(path.with_extension("json")).unwrap();
        assert!(j.contains("\"file\": \"call.wav\"") && j.contains("\"audio_s\": 1."), "{j}");
        assert!(!f.is_open());
    }

    #[test]
    fn a_call_with_no_sound_leaves_no_file() {
        let dir = tmp("silent");
        let p = dir.join("silent.wav");
        let mut f = CallFile::default();
        f.start(&p).unwrap();
        f.audio(&vec![0.0; 16000], 2, 8000).unwrap();
        assert_eq!(f.finish(Some("{}")).unwrap(), Done::Silent);
        assert!(!p.exists() && !p.with_extension("json").exists());
        assert_eq!(f.finish(None).unwrap(), Done::Idle);
    }

    #[test]
    fn the_tail_of_a_call_is_not_the_start_of_the_next() {
        let dir = tmp("tail");
        let mut f = CallFile::default();
        f.start(&dir.join("a.wav")).unwrap();
        f.audio(&tone(4000), 1, 8000).unwrap();
        f.finish(None).unwrap();
        f.start(&dir.join("b.wav")).unwrap();
        f.audio(&vec![0.0; 800], 1, 8000).unwrap();
        assert_eq!(f.finish(None).unwrap(), Done::Silent, "the sound of call a stays in a");
    }

    #[test]
    fn an_encrypted_call_is_dropped() {
        let dir = tmp("enc");
        let p = dir.join("enc.wav");
        let mut f = CallFile::default();
        f.start(&p).unwrap();
        f.audio(&tone(4000), 1, 8000).unwrap();
        f.discard();
        assert!(!p.exists());
    }
}
