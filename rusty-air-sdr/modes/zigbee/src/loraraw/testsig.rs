// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRa (raw) test signal: frames with various spreading factors, bandwidths, coding rates and carrier offsets (text,
//! JSON, binary), one after the other, over white noise; the SNR is that of a 125 kHz frame in its bandwidth (wider frames at the
//! same amplitude have a lower SNR). Port of core/src/loraraw/loraraw_gen.cpp (explicit header only).

use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_mesh::phy::{Params, TxFrame, auto_ldro, encode};

#[derive(Clone, Debug)]
pub struct GenFrame {
    pub p: Params,
    pub payload: Vec<u8>,
    pub snr_off_db: f64,
    pub cfo_hz: f64,
    pub gap_sec: f64,
}

fn mk(
    sf: u32,
    bw: f64,
    cr: u32,
    crc: bool,
    text: &[u8],
    sync: u8,
    snr_off: f64,
    cfo: f64,
) -> GenFrame {
    GenFrame {
        p: Params {
            sf,
            bw_hz: bw,
            cr,
            preamble: 8,
            sync_word: sync,
            more_sync: Vec::new(),
            ldro: auto_ldro(sf, bw),
            crc,
            implicit_len: None,
        },
        payload: text.to_vec(),
        snr_off_db: snr_off,
        cfo_hz: cfo,
        gap_sec: 0.15,
    }
}

pub fn schedule(sync: u8) -> Vec<GenFrame> {
    vec![
        mk(
            7,
            125e3,
            5,
            true,
            b"RustyAirSDR LoRa raw SF7 125k",
            sync,
            0.0,
            1500.0,
        ),
        mk(
            8,
            125e3,
            6,
            true,
            b"RustyAirSDR LoRa raw SF8 125k cr4/6",
            sync,
            0.0,
            -2200.0,
        ),
        mk(9, 250e3, 5, true, b"RustyAirSDR raw SF9 250k", sync, 3.0, 3100.0),
        mk(
            10,
            500e3,
            8,
            false,
            b"RustyAirSDR raw SF10 500k cr4/8 no crc",
            sync,
            6.0,
            -800.0,
        ),
        mk(7, 500e3, 7, true, b"SF7 500k cr4/7", sync, 6.0, 400.0),
        mk(
            11,
            125e3,
            5,
            true,
            b"{\"t\":21.5,\"h\":48}",
            sync,
            0.0,
            1200.0,
        ),
        mk(12, 125e3, 5, true, b"Hello from SF12", sync, 0.0, -900.0),
        mk(9, 125e3, 5, true, b"node=7 bat=3.71V", sync, 0.0, 2500.0),
        mk(
            8,
            250e3,
            6,
            true,
            b"\x01\x02\x03 binary \xff\x10\x7f frame",
            sync,
            3.0,
            -3000.0,
        ),
    ]
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub amp: f64,
    pub lead_sec: f64,
    pub looping: bool,
    pub seed: u64,
    pub frames: Vec<GenFrame>,
}

impl GenConfig {
    pub fn new(rate: f64, frames: Vec<GenFrame>) -> Self {
        GenConfig {
            rate,
            snr_db: 20.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            amp: 0.3,
            lead_sec: 0.05,
            looping: true,
            seed: 1,
            frames,
        }
    }
}

pub struct LoraRawGen {
    id: ModeId,
    c: GenConfig,
    sigma: f64,
    noise: Rng,
    rng: Rng,
    pos: i64,
    next: usize,
    next_start: f64,
    active: Vec<TxFrame>,
    last_end: f64,
}

impl LoraRawGen {
    pub fn new(id: ModeId, c: GenConfig) -> Self {
        let mut c = c;
        if !(c.rate.is_finite() && c.rate > 0.0) {
            c.rate = 1e6;
        }
        let sigma = if c.snr_db.is_finite() && c.snr_db < 99.0 {
            c.amp / (10f64.powf(c.snr_db / 10.0) * 125e3 / c.rate).sqrt() / 2f64.sqrt()
        } else {
            0.0
        };
        LoraRawGen {
            id,
            sigma,
            noise: Rng::new(c.seed.wrapping_mul(7919).wrapping_add(3)),
            rng: Rng::new(c.seed.wrapping_mul(977).wrapping_add(5)),
            pos: 0,
            next: 0,
            next_start: c.lead_sec,
            active: Vec::new(),
            last_end: 0.0,
            c,
        }
    }

    /// When the last scheduled frame ends.
    pub fn end_sec(&self) -> f64 {
        self.last_end
    }

    /// Seconds of one pass of the schedule.
    pub fn pass_sec(c: &GenConfig) -> f64 {
        c.lead_sec
            + c.frames
                .iter()
                .map(|g| {
                    let f = TxFrame {
                        p: g.p.clone(),
                        data: encode(&g.p, &g.payload),
                        start_sec: 0.0,
                        freq_hz: 0.0,
                        sro_ppm: c.sro_ppm,
                        amp: 0.0,
                        phase0: 0.0,
                    };
                    f.end_sec() + g.gap_sec
                })
                .sum::<f64>()
    }

    fn schedule(&mut self, until: f64) {
        while !self.c.frames.is_empty() && self.next_start <= until {
            if self.next >= self.c.frames.len() {
                if !self.c.looping {
                    return;
                }
                self.next = 0;
            }
            let g = self.c.frames[self.next].clone();
            self.next += 1;
            let f = TxFrame {
                data: encode(&g.p, &g.payload),
                p: g.p,
                start_sec: self.next_start,
                freq_hz: self.c.cfo_hz + g.cfo_hz,
                sro_ppm: self.c.sro_ppm,
                amp: (self.c.amp * 10f64.powf(g.snr_off_db / 20.0)) as f32,
                phase0: self.rng.uniform(),
            };
            self.next_start = f.end_sec() + g.gap_sec;
            self.last_end = self.last_end.max(f.end_sec());
            self.active.push(f);
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let rate = self.c.rate;
        let t0 = self.pos as f64 / rate;
        let t1 = (self.pos + out.len() as i64) as f64 / rate;
        self.schedule(t1 + 1.0);
        out.fill(Complex32::new(0.0, 0.0));
        for f in &self.active {
            f.render(out, t0, rate);
        }
        if self.sigma > 0.0 {
            for o in out.iter_mut() {
                *o += self.noise.noise(self.sigma);
            }
        }
        self.active.retain(|f| f.end_sec() >= t1);
        self.pos += out.len() as i64;
    }
}

impl Generator for LoraRawGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
