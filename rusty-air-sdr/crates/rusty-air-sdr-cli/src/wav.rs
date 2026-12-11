// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `--save-audio`: an engine tap that writes the receiver's sound to a WAV
//! file (16-bit PCM, mono, at the rate of the first block). The header gets
//! the length when the tap is dropped (the engine stops).

use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask};
use std::fs::File;
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::path::Path;

pub struct WavTap {
    out: BufWriter<File>,
    rate: u32,
    samples: u64,
    failed: bool,
}

fn header(rate: u32, samples: u64) -> [u8; 44] {
    let data = u32::try_from(samples * 2).unwrap_or(u32::MAX - 36);
    let mut h = [0u8; 44];
    h[0..4].copy_from_slice(b"RIFF");
    h[4..8].copy_from_slice(&(36 + data).to_le_bytes());
    h[8..16].copy_from_slice(b"WAVEfmt ");
    h[16..20].copy_from_slice(&16u32.to_le_bytes());
    h[20..22].copy_from_slice(&1u16.to_le_bytes());
    h[22..24].copy_from_slice(&1u16.to_le_bytes());
    h[24..28].copy_from_slice(&rate.to_le_bytes());
    h[28..32].copy_from_slice(&(rate * 2).to_le_bytes());
    h[32..34].copy_from_slice(&2u16.to_le_bytes());
    h[34..36].copy_from_slice(&16u16.to_le_bytes());
    h[36..40].copy_from_slice(b"data");
    h[40..44].copy_from_slice(&data.to_le_bytes());
    h
}

impl WavTap {
    pub fn create(p: &Path) -> std::io::Result<WavTap> {
        let mut out = BufWriter::new(File::create(p)?);
        out.write_all(&header(8000, 0))?;
        Ok(WavTap {
            out,
            rate: 0,
            samples: 0,
            failed: false,
        })
    }
}

impl Tap for WavTap {
    fn name(&self) -> &str {
        "wav"
    }
    fn wants(&self) -> TapMask {
        TapMask::AUDIO
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        let TapEvent::Audio(a) = ev else { return };
        if self.failed || a.channels == 0 {
            return;
        }
        if self.rate == 0 {
            self.rate = a.rate;
        }
        // one rate per file: a block of another rate is left out
        if a.rate != self.rate {
            return;
        }
        let ch = usize::from(a.channels);
        for f in a.samples.chunks_exact(ch) {
            let v = (f.iter().sum::<f32>() / ch as f32).clamp(-1.0, 1.0);
            let s = (v * 32767.0) as i16;
            if self.out.write_all(&s.to_le_bytes()).is_err() {
                self.failed = true;
                return;
            }
            self.samples += 1;
        }
    }
}

impl Drop for WavTap {
    fn drop(&mut self) {
        let rate = if self.rate == 0 { 8000 } else { self.rate };
        let _ = self.out.flush();
        let f = self.out.get_mut();
        if f.seek(SeekFrom::Start(0)).is_ok() {
            let _ = f.write_all(&header(rate, self.samples));
        }
    }
}
