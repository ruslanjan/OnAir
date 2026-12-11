// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! 5G NR test signal: cells (SSB bursts with the MIB on the PBCH, the other symbols filled with QPSK) each made at its
//! own 256 x SCS rate and resampled to the output rate, placed at a frequency offset and a time delay, with a common
//! carrier offset, a sample-clock error and white noise at a stated SNR inside the SSB band.

use super::NR;
use super::phy::{GenCell, generate};
use crate::dsp::Resampler;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// One cell of a test signal: the cell, its offset from the channel centre, its delay and its level.
#[derive(Clone, Debug)]
pub struct Placed {
    pub cell: GenCell,
    pub off_hz: f64,
    pub delay_sec: f64,
    pub gain_db: f64,
}

/// The default scene: two 30 kHz cells on the same sync raster point, eight beams each, the second 3 dB weaker,
/// 1.7 ms later and with its strongest beam at SSB 4.
pub fn default_scene() -> Vec<Placed> {
    let mut a = GenCell::new(501, 30, 8, 512);
    a.beam_db = (0..8).map(|i| -1.5 * (i as f32 - 2.0).abs()).collect();
    a.mib.coreset0 = 12;
    a.mib.ss0 = 2;
    a.mib.k_ssb = 4;
    let mut b = GenCell::new(1007, 30, 8, 33);
    b.beam_db = vec![-12.0, -9.0, -6.0, -3.0, 0.0, -3.0, -6.0, -9.0];
    b.mib.coreset0 = 6;
    b.mib.k_ssb = 18;
    vec![
        Placed {
            cell: a,
            off_hz: 0.0,
            delay_sec: 0.0,
            gain_db: 0.0,
        },
        Placed {
            cell: b,
            off_hz: 0.0,
            delay_sec: 0.0017,
            gain_db: -3.0,
        },
    ]
}

struct Src {
    cell: GenCell,
    off: f64,
    amp: f32,
    step: f64,
    pos: f64,
    ph: f64,
    half: usize,
    rs: Resampler,
    buf: Vec<Complex32>,
}

impl Src {
    fn more(&mut self) {
        let h = self.rs.half_len() as f64;
        let keep = (self.pos - h - 2.0).floor();
        if keep > 0.0 {
            let k = (keep as usize).min(self.buf.len());
            self.buf.drain(..k);
            self.pos -= k as f64;
        }
        let mut g = self.cell.clone();
        let hf0 = self.cell.mib.hrf as usize + self.half;
        g.mib.sfn = (self.cell.mib.sfn + hf0 / 2) & 1023;
        g.mib.hrf = hf0 & 1 != 0;
        g.seed = self.cell.seed.wrapping_add(self.half as u64);
        self.buf.extend(generate(&g, 4));
        self.half += 4;
    }
}

pub struct NrGen {
    src: Vec<Src>,
    out_rate: f64,
    cfo: f64,
    sigma: f64,
    rng: Rng,
    tmp: Vec<Complex32>,
}

impl NrGen {
    /// `snr_db` against a 0 dB cell inside its SSB band (>= 99: no noise); `cfo_hz` common to all cells;
    /// `clock_ppm`: the sample clock error.
    pub fn new(
        cells: Vec<Placed>,
        out_rate: f64,
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        seed: u64,
    ) -> NrGen {
        let src: Vec<Src> = cells
            .into_iter()
            .map(|p| {
                let native = 256e3 * p.cell.scs_khz as f64;
                let step = native / out_rate * (1.0 + clock_ppm * 1e-6);
                let cut = (0.5 * out_rate / native).min(0.5) * 0.97;
                Src {
                    off: p.off_hz,
                    amp: 10f64.powf(p.gain_db / 20.0) as f32,
                    step,
                    pos: -p.delay_sec * native,
                    ph: 0.0,
                    half: 0,
                    rs: Resampler::new(cut, 0),
                    buf: Vec::new(),
                    cell: p.cell,
                }
            })
            .collect();
        let nat = src
            .first()
            .map_or(out_rate, |s| 256e3 * s.cell.scs_khz as f64);
        let sigma = if snr_db < 99.0 {
            (0.04 * (out_rate / nat).max(1.0) / 10f64.powf(snr_db / 10.0) / 2.0).sqrt()
        } else {
            0.0
        };
        NrGen {
            src,
            out_rate,
            cfo: cfo_hz,
            sigma,
            rng: Rng::new(seed),
            tmp: Vec::new(),
        }
    }
}

impl Generator for NrGen {
    fn mode(&self) -> ModeId {
        NR
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let n = out.len();
        out.fill(Complex32::new(0.0, 0.0));
        self.tmp.resize(n, Complex32::new(0.0, 0.0));
        for s in &mut self.src {
            let h = s.rs.half_len() as f64;
            let mut done = 0;
            while done < n {
                if s.pos + h + 2.0 >= s.buf.len() as f64 {
                    s.more();
                    continue;
                }
                let fit = ((s.buf.len() as f64 - h - 2.0 - s.pos) / s.step).floor() as usize + 1;
                let m = (n - done).min(fit);
                let o = &mut self.tmp[done..done + m];
                if s.step == 1.0 && s.pos >= 0.0 && s.pos.fract() == 0.0 {
                    let p = s.pos as usize;
                    o.copy_from_slice(&s.buf[p..p + m]);
                } else {
                    s.rs.run(&s.buf, s.pos, s.step, o);
                }
                s.pos += s.step * m as f64;
                done += m;
            }
            let w = 2.0 * PI * (s.off + self.cfo) / self.out_rate;
            for (i0, chunk) in self.tmp.chunks(4096).enumerate() {
                let (mut rr, mut ri) = (s.ph.cos(), s.ph.sin());
                let (sr, si) = (w.cos(), w.sin());
                for (k, v) in chunk.iter().enumerate() {
                    let rot = Complex32::new(rr as f32, ri as f32);
                    out[i0 * 4096 + k] += v * rot * s.amp;
                    let nr = rr * sr - ri * si;
                    ri = rr * si + ri * sr;
                    rr = nr;
                }
                s.ph = (s.ph + w * chunk.len() as f64) % (2.0 * PI);
            }
        }
        if self.sigma > 0.0 {
            self.rng.add_noise(out, self.sigma);
        }
    }
}
