// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 3.0 physical layer frame after the bootstrap: the Preamble and the subframes. [`build_frame`] makes a frame of
//! one subframe from baseband packets (the test signal); [`decode_frame`] reads the Preamble, finds the PLPs that
//! L1-Detail describes and decodes their FEC blocks (without time interleaving, and with the intra-subframe hybrid
//! interleaver); PLPs with the convolutional interleaver, and FEC blocks that run on into the next frame, are handed
//! on as cells for the receiver to finish. After `core/src/atsc3/atsc3_frame.cpp`.
use crate::bicm::{BicmConfig, bicm_for};
use crate::bootstrap::Bootstrap;
use crate::l1::*;
use crate::ofdm::preamble_params;
use crate::preamble::*;
use crate::subframe::*;
use crate::ti::*;
use crate::util::{C32, bb_scramble, bits_to_bytes, bytes_to_bits, c32};

/// A PLP as L1-Detail describes its coding.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FramePlp {
    pub id: u32,
    /// L1D_plp_fec_type: 0 BCH+16K, 1 BCH+64K, 2 CRC+16K, 3 CRC+64K, 4 16K, 5 64K.
    pub fec_type: u32,
    /// 0 QPSK .. 5 4096QAM.
    pub modulation: u32,
    /// 0 = 2/15 .. 11 = 13/15.
    pub cod: u32,
    /// Transmit side: whole baseband packets, k_payload / 8 bytes each.
    pub bb_packets: Vec<Vec<u8>>,
}

pub fn plp_bicm(p: &FramePlp) -> Option<BicmConfig> {
    if p.fec_type > 5 || p.modulation > 5 || p.cod > 11 {
        return None;
    }
    let c = BicmConfig {
        n_inner: if p.fec_type & 1 == 1 { 64800 } else { 16200 },
        outer: if p.fec_type <= 1 {
            0
        } else if p.fec_type <= 3 {
            1
        } else {
            2
        },
        bits_per_cell: 2 + 2 * p.modulation as usize,
        rate15: 2 + p.cod as usize,
    };
    (!(c.n_inner == 16200 && c.bits_per_cell > 8)).then_some(c)
}

/// LDM (A/322 6.4): the Core layer is decoded with the Enhanced layer counted as noise.
#[derive(Clone, Copy, Debug, Default)]
pub struct LdmCore {
    pub on: bool,
    pub alpha2: f64,
    pub beta: f64,
}

pub fn ldm_injection_db(code: u32) -> Option<f64> {
    match code {
        0..=10 => Some(0.5 * code as f64),
        11..=30 => Some(6.0 + (code - 11) as f64),
        _ => None,
    }
}

pub fn ldm_core_of(sf: &L1DetailSubframe, plp: &L1DetailPlp) -> LdmCore {
    let mut l = LdmCore {
        beta: 1.0,
        ..Default::default()
    };
    if plp.layer != 0 || plp.size == 0 {
        return l;
    }
    for q in &sf.plps {
        if q.layer != 1
            || q.size == 0
            || q.start >= plp.start + plp.size
            || plp.start >= q.start + q.size
        {
            continue;
        }
        let Some(db) = ldm_injection_db(q.ldm_injection_level) else {
            continue;
        };
        l.on = true;
        l.alpha2 = 10f64.powf(-db / 10.0);
        l.beta = 1.0 / (1.0 + l.alpha2).sqrt();
        break;
    }
    l
}

/// How the test frame is made.
#[derive(Clone, Debug)]
pub struct FrameSetup {
    pub bs: Bootstrap,
    pub preamble_symbols: usize,
    pub preamble_reduced: u32,
    /// L1-Detail FEC mode 1..7.
    pub l1_detail_mode: u32,
    pub fft_code: u32,
    pub reduced: u32,
    pub guard_code: u32,
    pub sp_pattern: u32,
    pub sp_boost: u32,
    pub num_symbols: usize,
    pub sbs_first: bool,
    pub sbs_last: bool,
    pub sbs_null_cells: u32,
    pub freq_interleaver: bool,
    /// Time of the frame for L1-Detail (seconds since 1970; 0: no time information).
    pub time_sec: u32,
    pub time_msec: u32,
}

impl Default for FrameSetup {
    fn default() -> Self {
        FrameSetup {
            bs: Bootstrap::default(),
            preamble_symbols: 1,
            preamble_reduced: 2,
            l1_detail_mode: 3,
            fft_code: 0,
            reduced: 0,
            guard_code: 1,
            sp_pattern: 4,
            sp_boost: 1,
            num_symbols: 40,
            sbs_first: true,
            sbs_last: true,
            sbs_null_cells: 0,
            freq_interleaver: true,
            time_sec: 0,
            time_msec: 0,
        }
    }
}

fn subframe_from(l1: &L1Basic, d: &L1Detail) -> SubframeParams {
    let mut s = SubframeParams {
        fft_size: fft_from_code(l1.first_sub_fft_size),
        cred: l1.first_sub_reduced_carriers.min(4) as usize,
        guard: guard_from_code(l1.first_sub_guard_interval),
        sp_pattern: l1.first_sub_sp_pattern as usize & 15,
        sp_boost: l1.first_sub_sp_boost as usize,
        num_symbols: l1.first_sub_num_ofdm_symbols as usize + 1,
        sbs_first: l1.first_sub_sbs_first != 0,
        sbs_last: l1.first_sub_sbs_last != 0,
        fi_offset: l1.preamble_num_symbols as usize + 1,
        ..Default::default()
    };
    if let Some(sf) = d.subframes.first() {
        s.freq_interleaver = sf.frequency_interleaver != 0;
        s.sbs_null_cells = sf.sbs_null_cells as usize;
    }
    s
}

fn subframe_params(l1: &L1Basic, d: &L1Detail, i: usize) -> Option<SubframeParams> {
    let s = if i == 0 {
        subframe_from(l1, d)
    } else {
        let q = d.subframes.get(i)?;
        SubframeParams {
            fft_size: fft_from_code(q.fft_size),
            cred: q.reduced_carriers.min(4) as usize,
            guard: guard_from_code(q.guard_interval),
            sp_pattern: q.sp_pattern as usize & 15,
            sp_boost: q.sp_boost as usize,
            num_symbols: q.num_ofdm_symbols as usize + 1,
            sbs_first: q.sbs_first != 0,
            sbs_last: q.sbs_last != 0,
            freq_interleaver: q.frequency_interleaver != 0,
            sbs_null_cells: q.sbs_null_cells as usize,
            fi_offset: 0,
        }
    };
    (s.fft_size != 0 && s.guard != 0 && s.guard < s.fft_size).then_some(s)
}

/// The L1 of a test frame (sizes set), the subframe and the cells the Preamble leaves for data.
pub fn frame_layout(
    fs: &FrameSetup,
    plps: &[FramePlp],
) -> Option<(L1Basic, L1Detail, SubframeParams, usize)> {
    let mut l1 = L1Basic {
        preamble_num_symbols: fs.preamble_symbols.clamp(1, 8) as u32 - 1,
        preamble_reduced_carriers: if fs.preamble_symbols > 1 {
            fs.preamble_reduced
        } else {
            0
        },
        l1_detail_fec_type: fs.l1_detail_mode.clamp(1, 7) - 1,
        first_sub_fft_size: fs.fft_code,
        first_sub_reduced_carriers: fs.reduced,
        first_sub_guard_interval: fs.guard_code,
        first_sub_num_ofdm_symbols: fs.num_symbols.max(1) as u32 - 1,
        first_sub_sp_pattern: fs.sp_pattern,
        first_sub_sp_boost: fs.sp_boost,
        first_sub_sbs_first: fs.sbs_first as u32,
        first_sub_sbs_last: fs.sbs_last as u32,
        time_info_flag: if fs.time_sec != 0 { 1 } else { 0 },
        frame_length_mode: 1,
        ..Default::default()
    };
    let sf = L1DetailSubframe {
        frequency_interleaver: fs.freq_interleaver as u32,
        sbs_null_cells: fs.sbs_null_cells,
        plps: plps
            .iter()
            .map(|p| L1DetailPlp {
                id: p.id,
                fec_type: p.fec_type,
                modulation: p.modulation,
                cod: p.cod,
                lls_flag: 1,
                ..Default::default()
            })
            .collect(),
        ..Default::default()
    };
    let d = L1Detail {
        subframes: vec![sf],
        bsid: 0x1234,
        time_sec: fs.time_sec,
        time_msec: fs.time_msec,
        ..Default::default()
    };
    let size = l1_detail_size_bytes(&l1, &d);
    l1.l1_detail_size_bytes = size as u32;
    l1.l1_detail_total_cells = l1_detail_cells(size, fs.l1_detail_mode as usize) as u32;
    let prefix = preamble_leftover_cells(&fs.bs, &l1)?;
    let sp = subframe_from(&l1, &d);
    if sp.fft_size == 0 || sp.guard == 0 {
        return None;
    }
    Some((l1, d, sp, prefix))
}

/// The frame as samples at the frame's rate: Preamble, then the subframe. Also the data cells left free.
pub fn build_frame(fs: &FrameSetup, plps: &[FramePlp]) -> Option<(Vec<C32>, usize)> {
    let (mut l1, mut d, sp, prefix) = frame_layout(fs, plps)?;
    let total = total_cells(&sp, prefix);
    let mut placed = Vec::new();
    let mut pos = prefix;
    for (i, p) in plps.iter().enumerate() {
        let bicm = bicm_for(plp_bicm(p)?)?;
        let mut cells = Vec::new();
        for pk in &p.bb_packets {
            if pk.len() * 8 != bicm.k_payload() {
                return None;
            }
            let mut bits = bytes_to_bits(pk);
            bb_scramble(&mut bits);
            cells.extend(bicm.encode(&bits));
        }
        let a = PlpAlloc {
            start: pos,
            size: cells.len(),
            ..Default::default()
        };
        d.subframes[0].plps[i].start = pos as u32;
        d.subframes[0].plps[i].size = cells.len() as u32;
        pos += cells.len();
        placed.push((a, cells));
    }
    if pos > total {
        return None;
    }
    let all = multiplex(&sp, prefix, &placed);
    let (mut out, got) = build_preamble(&fs.bs, &mut l1, &d, &all[..prefix])?;
    if got != prefix {
        return None;
    }
    out.extend(modulate_subframe(&sp, &all[prefix..]));
    Some((out, total - pos))
}

/// Length of the frame after the bootstrap at the frame's rate (Preamble and subframes); 0 when not valid.
pub fn frame_length_samples(bs: &Bootstrap, l1: &L1Basic, d: &L1Detail) -> usize {
    let Some(pp) = preamble_params(bs.preamble_structure) else {
        return 0;
    };
    let mut total = (pp.fft_size + pp.guard) * (l1.preamble_num_symbols as usize + 1);
    for i in 0..d.subframes.len().min(l1.num_subframes as usize + 1) {
        let Some(s) = subframe_params(l1, d, i) else {
            return 0;
        };
        total += (s.fft_size + s.guard) * s.num_symbols;
    }
    total
}

/// One PLP of a decoded frame.
#[derive(Clone, Debug, Default)]
pub struct PlpResult {
    pub id: u32,
    pub cfg: FramePlp,
    /// Per FEC block: decoded.
    pub ok: Vec<bool>,
    /// The baseband packets of the blocks that decoded (header included), in order.
    pub packets: Vec<Vec<u8>>,
    /// Convolutional time interleaver: the receiver de-interleaves these cells.
    pub cti: Option<CtiCells>,
    /// Without time interleaving: the cells before the first whole block (end of the last frame's block) and after
    /// the last one (start of a block that ends in the next frame).
    pub head: Vec<C32>,
    pub head_w: Vec<f32>,
    pub tail: Vec<C32>,
    pub tail_w: Vec<f32>,
    pub noise: f32,
}

/// The cells of a CTI PLP in a frame.
#[derive(Clone, Debug, Default)]
pub struct CtiCells {
    pub cells: Vec<C32>,
    pub weights: Vec<f32>,
    pub rows: usize,
    pub start_row: usize,
    pub fec_block_start: usize,
}

/// A decoded frame.
#[derive(Clone, Debug, Default)]
pub struct FrameResult {
    pub preamble: PreambleResult,
    pub ok: bool,
    pub plps: Vec<PlpResult>,
    pub subframe: Option<SubframeParams>,
    /// Noise per data cell of the first subframe (1 / SNR), 0 until measured.
    pub noise_var: f32,
}

/// Decodes FEC blocks into `pr` (descrambled baseband packets).
pub fn decode_blocks(
    cfg: BicmConfig,
    blocks: &[(Vec<C32>, Vec<f32>)],
    noise: f32,
    pr: &mut PlpResult,
) {
    let Some(bicm) = bicm_for(cfg) else {
        pr.ok.extend(std::iter::repeat_n(false, blocks.len()));
        return;
    };
    for (cells, w) in blocks {
        match bicm.decode(cells, noise, w) {
            Some(mut bits) => {
                bb_scramble(&mut bits);
                pr.packets.push(bits_to_bytes(&bits));
                pr.ok.push(true);
            }
            None => pr.ok.push(false),
        }
    }
}

mod decode_frame;
pub use decode_frame::*;

#[cfg(test)]
mod tests;
