// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Recordings as the signal of a sweep (`--recordings LIST`).
//!
//! `LIST` is a text file of tab-separated lines, as written by
//! `tools/perf_curves/recordings.py`:
//!
//! ```text
//! mode <TAB> file.cf32 <TAB> label <TAB> power <TAB> recorded SNR in dB <TAB> note
//! ```
//!
//! The file holds the wanted channel at the centre, at the sample rate of the
//! mode (`ModeInfo::sample_rate`), as little-endian float32 I/Q pairs. `power`
//! is the power per sample of the signal inside the channel width while it is
//! on; the last field is the SNR that the recording already has in that width
//! (an estimate from its own noise floor), or empty when it cannot be told.
//! Both are optional: without `power` the power of the whole file is taken.
//! The note goes into the result as it is.

use rusty_air_sdr_core::Complex32;
use std::io::Read;

/// One line of the list.
#[derive(Debug, Clone)]
pub struct Recording {
    pub mode: String,
    pub path: String,
    pub label: String,
    pub power: Option<f64>,
    pub snr_db: Option<f64>,
    pub note: String,
}

/// Reads the list; lines that are empty or start with `#` are skipped.
pub fn read_list(path: &str) -> Result<Vec<Recording>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let dir = std::path::Path::new(path).parent().unwrap_or(std::path::Path::new("."));
    let mut out = Vec::new();
    for (n, line) in text.lines().enumerate() {
        if line.trim().is_empty() || line.starts_with('#') {
            continue;
        }
        let f: Vec<&str> = line.split('\t').map(str::trim).collect();
        if f.len() < 2 {
            return Err(format!("{path}:{}: want mode <TAB> file [<TAB> label <TAB> power <TAB> snr]", n + 1));
        }
        let num = |i: usize| f.get(i).and_then(|s| s.parse::<f64>().ok()).filter(|v| v.is_finite());
        let file = std::path::Path::new(f[1]);
        let file = if file.is_absolute() { file.to_path_buf() } else { dir.join(file) };
        out.push(Recording {
            mode: f[0].to_string(),
            path: file.to_string_lossy().into_owned(),
            label: f.get(2).filter(|s| !s.is_empty()).unwrap_or(&f[1]).to_string(),
            power: num(3).filter(|v| *v > 0.0),
            snr_db: num(4),
            note: f.get(5).unwrap_or(&"").to_string(),
        });
    }
    Ok(out)
}

/// The samples of a recording, at most `limit` of them.
pub fn load(rec: &Recording, limit: usize) -> Result<Vec<Complex32>, String> {
    let mut bytes = Vec::new();
    let file = std::fs::File::open(&rec.path).map_err(|e| format!("{}: {e}", rec.path))?;
    file.take(limit as u64 * 8).read_to_end(&mut bytes).map_err(|e| format!("{}: {e}", rec.path))?;
    let f = |b: &[u8]| f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    Ok(bytes.chunks_exact(8).map(|c| Complex32::new(f(&c[..4]), f(&c[4..]))).filter(|c| c.re.is_finite() && c.im.is_finite()).collect())
}
