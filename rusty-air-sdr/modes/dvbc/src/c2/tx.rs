// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-C2 test signal (port of `core/src/dvbc2/dvbc2_gen.cpp`): one C2 system of up to one L1 block width (3409
//! carriers, 7.61 MHz) with its data slices, PLPs and notches, built in the frequency domain symbol by symbol
//! (preamble with the L1 part 2, data symbols with scattered / continual / edge pilots), 4K IFFT at 64/7 Msample/s,
//! guard interval, then an echo, the sample clock error, the carrier offset and noise.
//! Fixed from the C++: the CRC-8 that replaces each packet's sync byte now carries over from the last packet of the
//! previous BB frame (the C++ restarted it at 0 in every frame).
use super::bicm::{Fec, cod_name, dims, encode_block, mod_name, net_bitrate};
use super::frame::*;
use super::l1::{L1Coded, L1DataSlice, L1Notch, L1Part2, L1Plp, encode_l1};
use crate::util::{Fft, FracResampler, Noise};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_dvbt::t2::ofdm::freq_seq;
use rusty_air_sdr_mode_tvcore::bbunpack::{BbHeader, crc8};
use std::collections::VecDeque;

/// A packet source.
pub type TsSource = Box<dyn FnMut() -> [u8; 188] + Send>;

#[derive(Clone, Debug)]
pub struct PlpConfig {
    pub id: u8,
    pub fec: Fec,
    pub ts_id: u16,
    pub on_id: u16,
}

impl Default for PlpConfig {
    fn default() -> Self {
        PlpConfig {
            id: 1,
            fec: Fec {
                fec_type: 1,
                modulation: 3,
                cod: 2,
            },
            ts_id: 1,
            on_id: 1,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct SliceConfig {
    pub id: u8,
    /// Multiples of D_X from START_FREQUENCY.
    pub tune_pos: i64,
    pub offset_left: i64,
    pub offset_right: i64,
    /// 0 Type 1 (one PLP, pointer in the L1), 1 Type 2 (FECFrame headers).
    pub slice_type: u8,
    /// Type 2: 0 robust QPSK header, 1 high efficiency 16-QAM header.
    pub fec_header_type: u8,
    /// 0 none, 1 four symbols, 2 eight, 3 sixteen.
    pub ti_depth: u8,
    pub plps: Vec<PlpConfig>,
}

/// NOTCH_START / NOTCH_WIDTH in multiples of D_X.
#[derive(Clone, Copy, Debug, Default)]
pub struct NotchConfig {
    pub start: i64,
    pub width: i64,
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    /// 0 = 1/128, 1 = 1/64.
    pub gi: u8,
    /// K_min (a multiple of D_X).
    pub start_frequency: i64,
    pub bandwidth: i64,
    /// The absolute carrier at the centre of the output.
    pub tune_carrier: i64,
    pub network_id: u16,
    pub system_id: u16,
    pub l1_ti_mode: u8,
    pub slices: Vec<SliceConfig>,
    pub notches: Vec<NotchConfig>,
    /// Es/N0 per data cell; 200 = no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// The transmitter's clock fast (positive) or slow.
    pub clock_ppm: f64,
    /// One echo: attenuation (0 = none), delay, phase.
    pub echo_db: f64,
    pub echo_us: f64,
    pub echo_deg: f64,
    pub reserved_tones: bool,
    /// Rms of the output.
    pub level: f64,
    pub seed: u64,
}

impl GenConfig {
    /// A complete system centred on `tune_carrier`, 7.61 MHz wide, one data slice over the whole width.
    pub fn default_system(gi: u8, tune_carrier: i64) -> Self {
        let d = dx(gi);
        let tune = tune_carrier - floor_mod(tune_carrier, d);
        let tp = L1_CARRIERS / 2 / d;
        GenConfig {
            gi,
            start_frequency: tune - L1_CARRIERS / 2,
            bandwidth: L1_CARRIERS / d,
            tune_carrier: tune,
            network_id: 0x3001,
            system_id: 1,
            l1_ti_mode: 0,
            slices: vec![SliceConfig {
                id: 1,
                tune_pos: tp,
                offset_left: -tp,
                offset_right: tp,
                plps: vec![PlpConfig::default()],
                ..Default::default()
            }],
            notches: Vec::new(),
            snr_db: 200.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            echo_db: 0.0,
            echo_us: 0.0,
            echo_deg: 0.0,
            reserved_tones: false,
            level: 0.22,
            seed: 1,
        }
    }

    pub fn describe(&self) -> String {
        let s = &self.slices[0];
        let p = &s.plps[0];
        format!(
            "GI 1/{} {} {}{} slice Type {}",
            if self.gi == 1 { 64 } else { 128 },
            mod_name(p.fec.modulation),
            cod_name(p.fec.fec_type, p.fec.cod),
            if p.fec.fec_type == 0 { " 16K" } else { "" },
            s.slice_type + 1
        )
    }
}

struct PlpSource {
    cfg: PlpConfig,
    src: TsSource,
    prev_crc: u8,
    packets: u64,
}

impl PlpSource {
    fn make_cells(&mut self) -> Vec<Complex32> {
        let Some(d) = dims(&self.cfg.fec) else {
            return Vec::new();
        };
        let npk = (d.k_bch - 80) / 1504;
        let mut bytes = Vec::with_capacity(d.k_bch / 8);
        let h = BbHeader {
            dfl: (npk * 1504) as u16,
            syncd: 0,
            ..Default::default()
        };
        bytes.extend_from_slice(&h.build());
        for _ in 0..npk {
            let pk = (self.src)();
            self.packets += 1;
            bytes.push(self.prev_crc);
            bytes.extend_from_slice(&pk[1..]);
            self.prev_crc = crc8(&pk[1..]);
        }
        let mut bits = vec![0u8; d.k_bch];
        for (i, b) in bytes.iter().enumerate() {
            for q in 0..8 {
                bits[i * 8 + q] = (b >> (7 - q)) & 1;
            }
        }
        encode_block(&self.cfg.fec, &bits)
    }
}

struct SliceStream {
    cfg: SliceConfig,
    plps: Vec<PlpSource>,
    next_plp: usize,
    pending: VecDeque<Complex32>,
}

impl SliceStream {
    fn refill(&mut self) {
        if self.plps.is_empty() {
            self.pending.push_back(Complex32::new(0.0, 0.0));
            return;
        }
        let i = self.next_plp;
        self.next_plp = (self.next_plp + 1) % self.plps.len();
        let p = &mut self.plps[i];
        if self.cfg.slice_type == 1 {
            let h = FecFrameHeader {
                plp_id: p.cfg.id,
                fec_type: p.cfg.fec.fec_type,
                modulation: p.cfg.fec.modulation,
                cod: p.cfg.fec.cod,
                counter: 0,
            };
            self.pending
                .extend(encode_header(h.pack(), self.cfg.fec_header_type == 1));
        }
        let cells = p.make_cells();
        if cells.is_empty() {
            self.pending.push_back(Complex32::new(0.0, 0.0));
        }
        self.pending.extend(cells);
    }
    fn next(&mut self) -> Complex32 {
        if self.pending.is_empty() {
            self.refill();
        }
        self.pending.pop_front().unwrap_or_default()
    }
}

pub struct C2Generator {
    cfg: GenConfig,
    l1: L1Part2,
    k_base: i64,
    k_min: i64,
    k_max: i64,
    slices: Vec<SliceStream>,
    geom: Vec<SliceCells>,
    notches: Vec<(i64, i64)>,
    wk: Vec<u8>,
    pilot_bit: Vec<u8>,
    cp: Vec<bool>,
    in_system: Vec<bool>,
    in_notch: Vec<bool>,
    q_of: Vec<i32>,
    frames: u64,
    sym_in_frame: usize,
    preamble_syms: usize,
    coded: L1Coded,
    ti_out: Vec<Vec<Vec<Complex32>>>,
    ti_row: Vec<usize>,
    fft: Fft,
    out: Vec<Complex32>,
    out_pos: usize,
    scale: f32,
    resampler: Option<FracResampler>,
    echo: Vec<Complex32>,
    echo_pos: usize,
    echo_gain: Complex32,
    phase: f64,
    dph: f64,
    symbol_no: u64,
    noise_sigma: f32,
    noise: Noise,
    rng: Noise,
}

/// Symbols of a time interleaving block.
pub fn ti_depth(code: u8) -> usize {
    if code == 0 { 1 } else { 4 << (code.min(3) - 1) }
}

mod c2_generator;
