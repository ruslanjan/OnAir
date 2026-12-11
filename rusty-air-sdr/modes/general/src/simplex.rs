// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Simplex FM: the general receiver of the C++ app (`core/src/general/general_rx.cpp`) as it opens for the "Simplex FM" entry:
//! narrow FM, a 12.5 or 25 kHz channel filter, a 3 kHz speech low-pass, the squelch on. The automatic squelch compares the channel
//! power with the noise beside the channel (opens 6 dB over it, closes under 4 dB, 150 ms hang), or a fixed level in dBFS. The
//! CTCSS sub-tone of each transmission is read, and an optional tone gate keeps the squelch shut without the chosen tone.
//! One decode per transmission (length, sub-tone, SNR) when the squelch closes.

use crate::common::{FmFront, Level, Rng, noise_var, push_audio};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use rusty_air_sdr_dsp::fir::{complex_bandpass_taps, lowpass_taps};
use rusty_air_sdr_dsp::{ComplexTapFir, Goertzel, RealFir};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("simplex_fm");
pub const FS: f64 = 48_000.0;
/// Squelch decision blocks (10 ms).
const BLOCK: usize = 480;
const HANG_S: f64 = 0.15;
/// Audio level of a full 5 kHz deviation.
const OUT_LEVEL: f32 = 0.5;

/// The 50 standard CTCSS tones (EIA / TIA-603), Hz.
pub const CTCSS: [f32; 50] = [
    67.0, 69.3, 71.9, 74.4, 77.0, 79.7, 82.5, 85.4, 88.5, 91.5, 94.8, 97.4, 100.0, 103.5, 107.2,
    110.9, 114.8, 118.8, 123.0, 127.3, 131.8, 136.5, 141.3, 146.2, 150.0, 151.4, 156.7, 159.8,
    162.2, 165.5, 167.9, 171.3, 173.8, 177.3, 179.9, 183.5, 186.2, 189.9, 192.8, 196.6, 199.5,
    203.5, 206.5, 210.7, 218.1, 225.7, 229.1, 233.6, 241.8, 250.3,
];

mod tone;
use tone::*;

pub struct SimplexFmRx {
    width: f64,
    auto_sq: bool,
    sq_db: f32,
    gate: Option<usize>,
    deemph_us: f64,
    front: FmFront,
    noise_lo: ComplexTapFir,
    noise_hi: ComplexTapFir,
    audio_lp: RealFir,
    dc_x: f32,
    dc_y: f32,
    de_y: f32,
    de_a: f32,
    f: Vec<f32>,
    audio: Vec<f32>,
    // squelch
    blk_pow: f64,
    blk_noise_lo: f64,
    blk_noise_hi: f64,
    blk_n: usize,
    lvl: f64,
    noise_psd: f64,
    open: bool,
    hang: f64,
    ramp: f32,
    tones: ToneReader,
    level: Level,
    // the transmission
    tx_samples: u64,
    tx_last: u64,
    tx_snr: f32,
    tx_tone: Option<usize>,
    snr_db: Option<f32>,
    decodes: u64,
}

impl Default for SimplexFmRx {
    fn default() -> Self {
        SimplexFmRx::new()
    }
}

impl SimplexFmRx {
    pub fn new() -> SimplexFmRx {
        let mut r = SimplexFmRx {
            width: 12_500.0,
            auto_sq: true,
            sq_db: -60.0,
            gate: None,
            deemph_us: 0.0,
            front: FmFront::new(FS, 6_250.0, 2_000.0),
            noise_lo: ComplexTapFir::new(vec![Complex32::new(1.0, 0.0)]),
            noise_hi: ComplexTapFir::new(vec![Complex32::new(1.0, 0.0)]),
            // 3 kHz speech low-pass (4.0's choice: FM noise rises with the audio frequency)
            audio_lp: RealFir::new(lowpass_taps((3_300.0 / FS) as f32, (1_000.0 / FS) as f32)),
            dc_x: 0.0,
            dc_y: 0.0,
            de_y: 0.0,
            de_a: 1.0,
            f: Vec::new(),
            audio: Vec::new(),
            blk_pow: 0.0,
            blk_noise_lo: 0.0,
            blk_noise_hi: 0.0,
            blk_n: 0,
            lvl: -1.0,
            noise_psd: -1.0,
            open: false,
            hang: 0.0,
            ramp: 0.0,
            tones: ToneReader::new(),
            level: Level::default(),
            tx_samples: 0,
            tx_last: 0,
            tx_snr: -99.0,
            tx_tone: None,
            snr_db: None,
            decodes: 0,
        };
        r.design();
        r
    }

    fn design(&mut self) {
        let half = self.width / 2.0;
        self.front = FmFront::new(FS, half, (0.25 * self.width).min(4_000.0));
        // the noise reference: two bands beside the channel, out to 0.42 of the rate
        let lo = (half + 0.25 * self.width + 1_000.0).min(19_000.0);
        let hi = 0.42 * FS;
        let t = (1_500.0 / FS) as f32;
        self.noise_hi =
            ComplexTapFir::new(complex_bandpass_taps((lo / FS) as f32, (hi / FS) as f32, t));
        self.noise_lo = ComplexTapFir::new(complex_bandpass_taps(
            (-hi / FS) as f32,
            (-lo / FS) as f32,
            t,
        ));
        self.de_a = if self.deemph_us > 0.0 {
            (1.0 - (-1.0 / (FS * self.deemph_us * 1e-6)).exp()) as f32
        } else {
            1.0
        };
        self.clear();
    }

    fn noise_bw(&self) -> f64 {
        let half = self.width / 2.0;
        let lo = (half + 0.25 * self.width + 1_000.0).min(19_000.0);
        (0.42 * FS - lo).max(1_000.0)
    }

    fn clear(&mut self) {
        self.front.reset();
        self.noise_lo.reset();
        self.noise_hi.reset();
        self.audio_lp.reset();
        self.dc_x = 0.0;
        self.dc_y = 0.0;
        self.de_y = 0.0;
        self.blk_pow = 0.0;
        self.blk_noise_lo = 0.0;
        self.blk_noise_hi = 0.0;
        self.blk_n = 0;
        self.lvl = -1.0;
        self.noise_psd = -1.0;
        self.open = false;
        self.hang = 0.0;
        self.ramp = 0.0;
        self.tones.reset();
        self.tx_samples = 0;
        self.tx_snr = -99.0;
        self.tx_tone = None;
        self.snr_db = None;
    }

    fn squelch_block(&mut self, out: &mut RxOutput) {
        let n = self.blk_n.max(1) as f64;
        let p = self.blk_pow / n;
        // the quieter side: a neighbour on one side does not open the squelch of this channel
        let side = (self.blk_noise_lo / n).min(self.blk_noise_hi / n);
        self.blk_pow = 0.0;
        self.blk_noise_lo = 0.0;
        self.blk_noise_hi = 0.0;
        self.blk_n = 0;
        let b = 1.0 - (-(BLOCK as f64 / FS) / 0.02).exp();
        self.lvl = if self.lvl < 0.0 {
            p
        } else {
            self.lvl + b * (p - self.lvl)
        };
        let psd = side / (self.noise_bw() / 2.0);
        if psd.is_finite() {
            let k = 1.0 - (-(BLOCK as f64 / FS) / 0.3).exp();
            self.noise_psd = if self.noise_psd < 0.0 {
                psd
            } else {
                self.noise_psd + k * (psd - self.noise_psd)
            };
        }
        let noise_ch = self.noise_psd * self.width.min(0.84 * FS);
        let snr = if noise_ch > 0.0 && self.lvl > 0.0 {
            let s = ((self.lvl - noise_ch).max(1e-3 * noise_ch) / noise_ch).log10() * 10.0;
            Some(s as f32)
        } else {
            None
        };
        self.snr_db = snr;
        let mut want = if self.auto_sq {
            if noise_ch > 0.0 {
                self.lvl > noise_ch * if self.open { 2.5 } else { 4.0 }
            } else {
                self.lvl > 1e-12
            }
        } else {
            let thr = 10f64.powf(f64::from(self.sq_db) / 10.0);
            self.lvl >= if self.open { thr / 1.26 } else { thr }
        };
        if let Some(g) = self.gate {
            // the tone gate: the chosen sub-tone must be there (it takes a second to read)
            if self.tones.tone != Some(g) {
                want = false;
            }
        }
        let dt = BLOCK as f64 / FS;
        if want {
            if !self.open {
                self.tx_samples = 0;
                self.tx_last = 0;
                self.tx_snr = -99.0;
                self.tx_tone = None;
            }
            self.open = true;
            self.hang = HANG_S;
        } else if self.open {
            self.hang -= dt;
            if self.hang <= 0.0 {
                self.open = false;
                self.end_tx(out);
            }
        }
        if self.open {
            self.tx_samples += BLOCK as u64;
            if want {
                self.tx_last = self.tx_samples;
            }
            if let Some(s) = snr {
                self.tx_snr = self.tx_snr.max(s);
            }
            if self.tones.run >= 2 && self.tones.tone.is_some() {
                self.tx_tone = self.tones.tone;
            }
        }
    }

    fn end_tx(&mut self, out: &mut RxOutput) {
        // from the opening to the last block that wanted it open, (the level is smoothed over 20 ms)
        let secs = self.tx_last as f64 / FS;
        if secs < 0.2 {
            return;
        }
        let tone = match self.tx_tone {
            Some(k) => format!("CTCSS {:.1} Hz", CTCSS[k]),
            None => "no sub-tone".to_owned(),
        };
        let mut d = Decode::new(ID, format!("FM transmission {secs:.1} s, {tone}"))
            .field("duration_s", format!("{secs:.1}"))
            .field("subtone", &tone);
        if self.tx_snr > -90.0 {
            d = d.field("snr_db", format!("{:.1}", self.tx_snr));
        }
        out.decodes.push(d);
        self.decodes += 1;
    }
}

impl Receiver for SimplexFmRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.level.update(iq);
        let mut f = std::mem::take(&mut self.f);
        self.front.process(iq, &mut f);
        self.audio.clear();
        let ramp_step = 1.0 / (0.005 * FS) as f32;
        for (i, &x) in iq.iter().enumerate() {
            let x = if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                Complex32::default()
            };
            let a = self.noise_lo.process_sample(x).norm_sqr();
            let b = self.noise_hi.process_sample(x).norm_sqr();
            self.blk_noise_lo += if a.is_finite() { f64::from(a) } else { 0.0 };
            self.blk_noise_hi += if b.is_finite() { f64::from(b) } else { 0.0 };
            self.blk_pow += f64::from(self.front.pwr_inst(i));
            self.blk_n += 1;
            let hz = f.get(i).copied().unwrap_or(0.0);
            self.tones.push(hz);
            let s = self.audio_lp.process_sample(hz / 5_000.0 * OUT_LEVEL);
            // DC (a station off the channel), then the de-emphasis
            let hp = s - self.dc_x + (1.0 - 2.0 * PI as f32 * 20.0 / FS as f32) * self.dc_y;
            self.dc_x = s;
            self.dc_y = if hp.is_finite() { hp } else { 0.0 };
            self.de_y += self.de_a * (self.dc_y - self.de_y);
            if !self.de_y.is_finite() {
                self.de_y = 0.0;
            }
            self.ramp = if self.open {
                (self.ramp + ramp_step).min(1.0)
            } else {
                (self.ramp - ramp_step).max(0.0)
            };
            self.audio.push((self.de_y * self.ramp).clamp(-1.0, 1.0));
            if self.blk_n >= BLOCK {
                self.squelch_block(out);
            }
        }
        self.f = f;
        push_audio(out, &self.audio);
    }

    fn status(&self) -> RxStatus {
        let tone = match self.tones.tone {
            Some(k) if self.open => format!(", CTCSS {:.1} Hz", CTCSS[k]),
            _ => String::new(),
        };
        RxStatus {
            locked: self.open,
            level_db: self.level.db,
            snr_db: self.snr_db,
            text: format!(
                "NFM {:.1} kHz, squelch {}{}",
                self.width / 1e3,
                if self.open { "open" } else { "closed" },
                tone
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.clear();
    }

    fn params(&self) -> Vec<Param> {
        let mut tones: Vec<String> = vec!["off".to_owned()];
        tones.extend(CTCSS.iter().map(|t| format!("{t:.1}")));
        let tone_refs: Vec<&str> = tones.iter().map(|s| s.as_str()).collect();
        vec![
            Param::choice(
                "width",
                "Filter",
                if self.width < 20_000.0 {
                    "12.5 kHz"
                } else {
                    "25 kHz"
                },
                &["12.5 kHz", "25 kHz"],
            ),
            Param::choice(
                "squelch",
                "Squelch",
                if self.auto_sq { "auto" } else { "level" },
                &["auto", "level"],
            ),
            Param::float(
                "squelch_db",
                "Squelch level (dBFS)",
                f64::from(self.sq_db),
                -140.0,
                0.0,
            ),
            Param::choice(
                "tone",
                "Tone gate (CTCSS)",
                &self
                    .gate
                    .map_or("off".to_owned(), |k| format!("{:.1}", CTCSS[k])),
                &tone_refs,
            ),
            Param::choice(
                "deemphasis",
                "De-emphasis",
                if self.deemph_us > 0.0 {
                    "750 us"
                } else {
                    "off"
                },
                &["off", "750 us"],
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        match key {
            "width" => {
                self.width = if value == "25 kHz" {
                    25_000.0
                } else {
                    12_500.0
                };
                self.design();
            }
            "squelch" => self.auto_sq = value == "auto",
            "squelch_db" => self.sq_db = value.trim().parse::<f32>().unwrap_or(-60.0),
            "tone" => self.gate = CTCSS.iter().position(|t| format!("{t:.1}") == value),
            "deemphasis" => {
                self.deemph_us = if value == "off" { 0.0 } else { 750.0 };
                self.de_a = if self.deemph_us > 0.0 {
                    (1.0 - (-1.0 / (FS * self.deemph_us * 1e-6)).exp()) as f32
                } else {
                    1.0
                };
            }
            _ => {}
        }
        Ok(())
    }
}

mod generator;
pub use generator::*;

#[cfg(test)]
mod tests;
