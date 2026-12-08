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
use onair_core::Complex32;
use onair_mode_dvbt::t2::ofdm::freq_seq;
use onair_mode_tvcore::bbunpack::{BbHeader, crc8};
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

impl C2Generator {
    /// `src(plp_id)` gives each PLP its packet source.
    pub fn new(cfg: GenConfig, mut src: impl FnMut(u8) -> TsSource) -> Self {
        let d = dx(cfg.gi);
        let k_base = cfg.tune_carrier - (FFT / 2) as i64;
        let k_min = cfg.start_frequency;
        let k_max = cfg.start_frequency + cfg.bandwidth * d;
        let notches: Vec<(i64, i64)> = cfg
            .notches
            .iter()
            .filter(|n| n.width > 0)
            .map(|n| (k_min + n.start * d + 1, k_min + (n.start + n.width) * d - 1))
            .collect();
        let mut l1 = L1Part2 {
            network_id: cfg.network_id,
            system_id: cfg.system_id,
            start_frequency: cfg.start_frequency,
            bandwidth: cfg.bandwidth,
            guard_interval: cfg.gi,
            frame_length: DATA_SYMBOLS as u16,
            reserved_tone: cfg.reserved_tones as u8,
            version: 1,
            notches: cfg
                .notches
                .iter()
                .map(|n| L1Notch {
                    start: n.start,
                    width: n.width,
                    reserved3: 0,
                })
                .collect(),
            ..Default::default()
        };
        let mut slices = Vec::new();
        let mut geom = Vec::new();
        for s in &cfg.slices {
            slices.push(SliceStream {
                cfg: s.clone(),
                plps: s
                    .plps
                    .iter()
                    .map(|p| PlpSource {
                        cfg: p.clone(),
                        src: src(p.id),
                        prev_crc: 0,
                        packets: 0,
                    })
                    .collect(),
                next_plp: 0,
                pending: VecDeque::new(),
            });
            let g = SliceCells {
                gi: cfg.gi,
                sys_k_min: k_min,
                sys_k_max: k_max,
                notches: notches.clone(),
                reserved_tones: cfg.reserved_tones,
                k_min: k_min + (s.tune_pos + s.offset_left) * d,
                k_max: k_min + (s.tune_pos + s.offset_right) * d - 1,
            };
            l1.slices.push(L1DataSlice {
                id: s.id,
                tune_pos: s.tune_pos,
                offset_left: s.offset_left,
                offset_right: s.offset_right,
                ti_depth: s.ti_depth,
                slice_type: s.slice_type,
                fec_header_type: s.fec_header_type,
                const_conf: (s.slice_type == 1) as u8,
                left_notch: notches.iter().any(|n| n.1 + 1 == g.k_min) as u8,
                plps: s
                    .plps
                    .iter()
                    .map(|p| L1Plp {
                        id: p.id,
                        plp_type: 2,
                        payload_type: 3,
                        fec_type: p.fec.fec_type,
                        modulation: p.fec.modulation,
                        cod: p.fec.cod,
                        ts_id: p.ts_id,
                        on_id: p.on_id,
                        ..Default::default()
                    })
                    .collect(),
                reserved2: 0,
            });
            geom.push(g);
        }
        let mut wk = vec![0u8; FFT];
        let mut pilot_bit = vec![0u8; FFT];
        let mut cp = vec![false; FFT];
        let mut in_system = vec![false; FFT];
        let mut in_notch = vec![false; FFT];
        let mut q_of = vec![-1i32; FFT];
        let mut rb = ReferenceBlock::default();
        for b in 0..FFT {
            let k = k_base + b as i64;
            wk[b] = data_scramble(k);
            in_system[b] = k >= k_min && k <= k_max;
            in_notch[b] = notches.iter().any(|n| k >= n.0 && k <= n.1);
            cp[b] = is_continual_pilot(k);
            if floor_mod(k, PREAMBLE_PILOT_SPACING) == 0 {
                rb.set(floor_div(k, L1_CARRIERS));
                pilot_bit[b] = rb.bit(k);
            } else {
                q_of[b] = preamble_cell_index(floor_mod(k, L1_CARRIERS)) as i32;
            }
        }
        // the mean power of a data symbol over the window
        let (mut p, mut cnt) = (0f64, 0);
        for b in 0..FFT {
            if in_system[b] && !in_notch[b] {
                let k = k_base + b as i64;
                let pil = cp[b] || k == k_min || k == k_max || is_scattered_pilot(k, 0, cfg.gi);
                p += if pil {
                    (PILOT_AMP * PILOT_AMP) as f64
                } else {
                    1.0
                };
                cnt += 1;
            }
        }
        if cnt == 0 {
            p = 1.0;
        }
        let scale = (cfg.level / (p / FFT as f64).sqrt()) as f32;
        let (echo, echo_gain) = if cfg.echo_db > 0.0 && cfg.echo_us > 0.0 {
            let n = ((cfg.echo_us * 1e-6 * SAMPLE_RATE).round() as usize).max(1);
            (
                vec![Complex32::new(0.0, 0.0); n],
                Complex32::from_polar(
                    10f32.powf(-cfg.echo_db as f32 / 20.0),
                    cfg.echo_deg.to_radians() as f32,
                ),
            )
        } else {
            (Vec::new(), Complex32::new(0.0, 0.0))
        };
        let noise_sigma = if cfg.snr_db < 199.0 {
            let snr = 10f64.powf(cfg.snr_db / 10.0);
            ((scale as f64 * scale as f64 / snr) / 2.0).sqrt() as f32
        } else {
            0.0
        };
        let n_slices = slices.len();
        C2Generator {
            resampler: (cfg.clock_ppm != 0.0 && cfg.clock_ppm.is_finite())
                .then(|| FracResampler::new(1.0 + cfg.clock_ppm * 1e-6)),
            dph: 2.0 * std::f64::consts::PI * cfg.cfo_hz / SAMPLE_RATE,
            noise: Noise::new(cfg.seed),
            rng: Noise::new(cfg.seed ^ 0x5555),
            cfg,
            l1,
            k_base,
            k_min,
            k_max,
            slices,
            geom,
            notches,
            wk,
            pilot_bit,
            cp,
            in_system,
            in_notch,
            q_of,
            frames: 0,
            sym_in_frame: 0,
            preamble_syms: 1,
            coded: L1Coded::default(),
            ti_out: vec![Vec::new(); n_slices],
            ti_row: vec![0; n_slices],
            fft: Fft::new(FFT),
            out: Vec::new(),
            out_pos: 0,
            scale,
            echo,
            echo_pos: 0,
            echo_gain,
            phase: 0.0,
            symbol_no: 0,
            noise_sigma,
        }
    }

    pub fn config(&self) -> &GenConfig {
        &self.cfg
    }
    pub fn l1(&self) -> &L1Part2 {
        &self.l1
    }
    pub fn frames(&self) -> u64 {
        self.frames
    }
    pub fn packets(&self) -> u64 {
        self.slices
            .iter()
            .flat_map(|s| s.plps.iter())
            .map(|p| p.packets)
            .sum()
    }

    /// Transport stream bit/s of a PLP (its share of the slice).
    pub fn net_bitrate(&self, slice: usize, plp: usize) -> f64 {
        let (Some(g), Some(ss)) = (self.geom.get(slice), self.slices.get(slice)) else {
            return 0.0;
        };
        let Some(ps) = ss.plps.get(plp) else {
            return 0.0;
        };
        let cells: f64 = (0..DY as usize)
            .map(|ld| g.data_carriers(ld).len() as f64)
            .sum::<f64>()
            / DY as f64;
        let cps = cells / symbol_seconds(self.cfg.gi) * DATA_SYMBOLS as f64
            / (DATA_SYMBOLS + self.preamble_syms.max(1)) as f64;
        let share = if ss.cfg.slice_type == 1 {
            let hc = header_cells(ss.cfg.fec_header_type == 1) as f64;
            hc / (dims(&ps.cfg.fec).map(|d| d.cells).unwrap_or(1) as f64 + hc)
        } else {
            0.0
        };
        net_bitrate(&ps.cfg.fec, cps * (1.0 - share)) / ss.plps.len() as f64
    }

    fn build_l1(&mut self) {
        for (i, ls) in self.l1.slices.iter_mut().enumerate() {
            if ls.slice_type == 0 {
                let start = self.slices[i].pending.len() as u32;
                for p in ls.plps.iter_mut() {
                    p.start = start;
                }
            }
        }
        if let Some(c) = encode_l1(&self.l1, self.cfg.l1_ti_mode) {
            self.coded = c;
        }
        self.preamble_syms = self.coded.preamble_symbols.max(1);
    }

    fn preamble_symbol(&mut self, lp: usize, x: &mut [Complex32]) {
        let mut unit = encode_header(self.coded.header.pack(), false);
        if let Some(r) = self.coded.rows.get(lp) {
            unit.extend_from_slice(r);
        }
        let h = freq_seq(2, L1_DATA_CELLS, lp & 1 != 0);
        let a: Vec<Complex32> = (0..L1_DATA_CELLS)
            .map(|q| unit[h[q] as usize % unit.len()])
            .collect();
        let app = preamble_pilot_amp(self.cfg.gi);
        x.fill(Complex32::new(0.0, 0.0));
        for b in 0..FFT {
            if !self.in_system[b] || self.in_notch[b] {
                continue;
            }
            if self.q_of[b] < 0 {
                x[b] = Complex32::new(app * (1.0 - 2.0 * self.pilot_bit[b] as f32), 0.0);
            } else {
                let v = a[self.q_of[b] as usize];
                x[b] = if self.wk[b] != 0 { -v } else { v };
            }
        }
    }

    fn ti_block(&mut self, s: usize, ld: usize) {
        let depth = ti_depth(self.slices[s].cfg.ti_depth);
        let g = &self.geom[s];
        let width = g.width();
        let mut rows = vec![Vec::new(); depth];
        if width > 0 {
            let is_data: Vec<Vec<bool>> = (0..depth)
                .map(|r| {
                    (0..width)
                        .map(|c| g.is_data(g.k_min + c as i64, ld + r))
                        .collect()
                })
                .collect();
            let mut mem = vec![vec![Complex32::new(0.0, 0.0); width]; depth];
            for (r, c) in ti_write_order(depth, width) {
                if is_data[r][c] {
                    mem[r][c] = self.slices[s].next();
                }
            }
            for r in 0..depth {
                for c in 0..width {
                    if is_data[r][c] {
                        rows[r].push(mem[r][c]);
                    }
                }
            }
        }
        self.ti_out[s] = rows;
    }

    fn data_symbol(&mut self, ld: usize, x: &mut [Complex32]) {
        x.fill(Complex32::new(0.0, 0.0));
        for b in 0..FFT {
            if !self.in_system[b] || self.in_notch[b] {
                continue;
            }
            let k = self.k_base + b as i64;
            let pil = self.cp[b]
                || k == self.k_min
                || k == self.k_max
                || is_scattered_pilot(k, ld, self.cfg.gi)
                || self.notches.iter().any(|n| k == n.0 - 1 || k == n.1 + 1);
            if pil {
                x[b] = Complex32::new(PILOT_AMP * (1.0 - 2.0 * self.pilot_bit[b] as f32), 0.0);
            } else if self.cfg.reserved_tones && is_reserved_tone(k, ld, self.cfg.gi) {
                // free values: a random phase at 0.8 of the pilot amplitude
                let a = (self.rng.uniform() * 2.0 * std::f64::consts::PI) as f32;
                x[b] = Complex32::from_polar(0.8 * PILOT_AMP, a);
            }
        }
        for s in 0..self.slices.len() {
            let depth = ti_depth(self.slices[s].cfg.ti_depth);
            if ld.is_multiple_of(depth) {
                self.ti_block(s, ld);
                self.ti_row[s] = 0;
            }
            let row = self.ti_row[s];
            self.ti_row[s] += 1;
            let carriers = self.geom[s].data_carriers(ld);
            let Some(cells) = self.ti_out[s].get(row) else {
                continue;
            };
            let n = carriers.len();
            if n == 0 || cells.len() != n {
                continue;
            }
            let h = freq_seq(2, n, ld & 1 != 0);
            for q in 0..n {
                let b = carriers[q] - self.k_base;
                if (0..FFT as i64).contains(&b) {
                    x[b as usize] = cells[h[q] as usize];
                }
            }
        }
    }

    fn next_symbol(&mut self) {
        if self.sym_in_frame == 0 {
            self.build_l1();
            self.frames += 1;
        }
        let mut x = vec![Complex32::new(0.0, 0.0); FFT];
        if self.sym_in_frame < self.preamble_syms {
            self.preamble_symbol(self.sym_in_frame, &mut x);
        } else {
            self.data_symbol(self.sym_in_frame - self.preamble_syms, &mut x);
        }
        self.sym_in_frame += 1;
        if self.sym_in_frame >= self.preamble_syms + DATA_SYMBOLS {
            self.sym_in_frame = 0;
        }
        let mut t = vec![Complex32::new(0.0, 0.0); FFT];
        for b in 0..FFT {
            t[(b + FFT / 2) % FFT] = x[b];
        }
        self.fft.inverse(&mut t);
        let gs = guard_samples(self.cfg.gi);
        let ns = FFT + gs;
        let s = self.scale / (FFT as f32).sqrt();
        let mut sym = Vec::with_capacity(ns);
        sym.extend(t[FFT - gs..].iter().map(|v| v * s));
        sym.extend(t.iter().map(|v| v * s));
        // clause 10.1: the phase reference of carrier k at the start of each symbol's useful part
        {
            let num = (self.cfg.tune_carrier as i128
                * (gs as i128 + (self.symbol_no % FFT as u64) as i128 * ns as i128))
                .rem_euclid(FFT as i128);
            let ph = -2.0 * std::f64::consts::PI * num as f64 / FFT as f64;
            let rot = Complex32::new(ph.cos() as f32, ph.sin() as f32);
            for v in sym.iter_mut() {
                *v *= rot;
            }
            self.symbol_no += 1;
        }
        if !self.echo.is_empty() {
            for v in sym.iter_mut() {
                let d = self.echo[self.echo_pos];
                self.echo[self.echo_pos] = *v;
                self.echo_pos = (self.echo_pos + 1) % self.echo.len();
                *v += self.echo_gain * d;
            }
        }
        let mut o = Vec::with_capacity(ns + 8);
        match self.resampler.as_mut() {
            Some(r) => r.process(&sym, &mut o),
            None => o = sym,
        }
        for v in o.iter_mut() {
            if self.dph != 0.0 {
                *v *= Complex32::new(self.phase.cos() as f32, self.phase.sin() as f32);
                self.phase = (self.phase + self.dph + std::f64::consts::PI)
                    .rem_euclid(2.0 * std::f64::consts::PI)
                    - std::f64::consts::PI;
            }
            if self.noise_sigma > 0.0 {
                *v += self.noise.complex(self.noise_sigma);
            }
        }
        self.out.extend(o);
    }

    pub fn generate(&mut self, dst: &mut [Complex32]) {
        let mut done = 0;
        while done < dst.len() {
            if self.out_pos >= self.out.len() {
                self.out.clear();
                self.out_pos = 0;
                while self.out.is_empty() {
                    self.next_symbol();
                }
            }
            let take = (dst.len() - done).min(self.out.len() - self.out_pos);
            dst[done..done + take].copy_from_slice(&self.out[self.out_pos..self.out_pos + take]);
            self.out_pos += take;
            done += take;
        }
    }
}

/// Symbols of a time interleaving block.
pub fn ti_depth(code: u8) -> usize {
    if code == 0 { 1 } else { 4 << (code.min(3) - 1) }
}
