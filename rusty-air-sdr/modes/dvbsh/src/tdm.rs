// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-SH TDM (SH-B, the satellite waveform of EN 302 583 V1.2.1 clause 5.6) over the same channel coding as SH-A,
//! port of `core/src/dvbsh/dvbsh_tdm.cpp`:
//!  - the TDM SH frame (clause 5.5.2.4): a HEADER of 3 CU (the 288-bit SOF and the 5760-bit signalling field: table
//!    5.9 coded with the turbo code at rate 1/5 and the bit-wise interleaver H(w) = 73 w mod 5760), the DATA part
//!    (whole code words through the time interleaver) and the PADDING (the PRBS restarted every SH frame); the frame
//!    width in CU from table 5.12 or as signalled,
//!  - QPSK, 8PSK (the DVB-S2 mappings) and 16APSK with gamma = 3 (figure 5.19),
//!  - PL slots of 2176 symbols: two pilot fields of 80 symbols (1 + j) / sqrt(2), each before a sub-slot of 1008
//!    data symbols; the PL scrambling of clause 5.6.4.3 (the DVB-S2 Gold sequence, code number n), restarted every slot,
//!  - the symbol rates of table 5.13 and root raised cosine shaping with roll-off 0.15, 0.25 or 0.35.
//!
//! The low latency extension (annex B) is not implemented: LL_par_present is read, LL bursts are not separated.
use crate::fec::*;
use crate::front::{Front, FrontConfig, rrc_at};
use crate::ofdm_gen::PacketSource;
use crate::rx::{CwDecoder, CwStats, LLR_SCALE, MAX_TI_BYTES, TsEvent};
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const TDM_QPSK: u8 = 0;
pub const TDM_8PSK: u8 = 1;
pub const TDM_16APSK: u8 = 2;
pub const SLOT_SYMBOLS: usize = 2176;
pub const PILOT_FIELD: usize = 80;
pub const SUB_SLOT: usize = 1008;
pub const SLOT_DATA: usize = 2016;
pub const HEADER_CU: usize = 3;
pub const SOF_BITS: usize = 288;
pub const SF_BITS: usize = 5760;

pub fn tdm_bits_per_symbol(m: u8) -> usize {
    m.min(2) as usize + 2
}
/// Table 5.14.
pub fn tdm_cu_per_slot(m: u8) -> usize {
    m.min(2) as usize + 2
}
pub fn tdm_mod_name(m: u8) -> &'static str {
    ["QPSK", "8PSK", "16APSK"][m.min(2) as usize]
}
/// True for the pilot fields (symbols 0..79 and 1088..1167).
pub fn tdm_is_pilot(i: usize) -> bool {
    i < PILOT_FIELD || (PILOT_FIELD + SUB_SLOT..2 * PILOT_FIELD + SUB_SLOT).contains(&i)
}
/// 0 0.15, 1 0.25, 2 0.35.
pub fn tdm_roll_off(r: u8) -> f64 {
    match r {
        1 => 0.25,
        2 => 0.35,
        _ => 0.15,
    }
}

/// Table 5.12: rows GI 1/4, 1/8, 1/16, 1/32; per row the roll-offs; per roll-off OFDM QPSK: TDM QPSK, 8PSK, 16APSK,
/// then OFDM 16-QAM: the same.
const FRAME_CU: [[[u16; 6]; 3]; 4] = [
    [
        [952, 1428, 1904, 476, 714, 952],
        [896, 1344, 1792, 448, 672, 896],
        [812, 1218, 1624, 406, 609, 812],
    ],
    [
        [868, 1302, 1736, 434, 651, 868],
        [784, 1176, 1568, 392, 588, 784],
        [728, 1092, 1456, 364, 546, 728],
    ],
    [
        [812, 1218, 1624, 406, 609, 812],
        [756, 1134, 1512, 378, 567, 756],
        [700, 1050, 1400, 350, 525, 700],
    ],
    [
        [784, 1176, 1568, 392, 588, 784],
        [728, 1092, 1456, 364, 546, 728],
        [672, 1008, 1344, 336, 504, 672],
    ],
];
fn bw_index(bw: f64) -> Option<usize> {
    [8.0, 7.0, 6.0, 5.0, 1.7]
        .iter()
        .position(|w| (bw - w).abs() < 0.05)
}
/// Table 5.12: CU of a TDM SH frame. `ofdm_guard` 0..3 = 1/32 .. 1/4.
pub fn tdm_frame_cu(m: u8, ofdm_guard: u8, roll: u8, ofdm16qam: bool) -> usize {
    if m > 2 || ofdm_guard > 3 || roll > 2 {
        return 0;
    }
    FRAME_CU[3 - ofdm_guard as usize][roll as usize][if ofdm16qam { 3 } else { 0 } + m as usize]
        as usize
}
/// Table 5.13: the symbol rate (symbols/s); 0 if unknown.
pub fn tdm_symbol_rate(bw: f64, ofdm_guard: u8, roll: u8) -> f64 {
    match bw_index(bw) {
        Some(b) if ofdm_guard <= 3 && roll <= 2 => {
            let (n, d) = RATE[b][3 - ofdm_guard as usize][roll as usize];
            1e6 * n as f64 / d as f64
        }
        _ => 0.0,
    }
}
/// Whole code words in the DATA part of a frame of `frame_cu` CU.
pub fn tdm_codewords(frame_cu: usize, pat: usize) -> usize {
    let cw = nbil(pat) / CU_BITS;
    if cw > 0 && frame_cu > HEADER_CU {
        (frame_cu - HEADER_CU) / cw
    } else {
        0
    }
}
pub fn tdm_data_cu(frame_cu: usize, pat: usize) -> usize {
    tdm_codewords(frame_cu, pat) * (nbil(pat) / CU_BITS)
}

// ============================================================================ signalling field (table 5.9)
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TdmSignalling {
    pub version: u32,
    pub frame_width_cu: usize,
    pub pat: usize,
    pub ti: TiConfig,
    pub ll_present: bool,
    pub ll_sat_active: bool,
    pub next_conf: bool,
    pub ll_pat: u32,
    pub bursts: u32,
    pub burst: [u16; 16],
}

fn put_at(b: &mut [u8], at: usize, v: u32, n: usize) {
    let mut p = at;
    put_bits(b, &mut p, v, n);
}

/// The 1146 payload bits.
pub fn pack_signalling(s: &TdmSignalling, b: &mut [u8; SIG_INPUT]) {
    b.fill(0);
    put_at(b, 0, s.version, 8);
    put_at(b, 16, s.frame_width_cu as u32, 12);
    put_at(b, 28, s.pat as u32, 4);
    put_at(b, 32, s.ti.common_multiplier, 6);
    put_at(b, 38, s.ti.late_taps, 6);
    put_at(b, 44, s.ti.slices, 6);
    put_at(b, 50, s.ti.slice_distance, 8);
    put_at(b, 58, s.ti.non_late_increment, 6);
    let c = crc16_bits(&b[..96]);
    put_at(b, 96, c as u32, 16);
    b[112] = s.ll_present as u8;
    b[114] = s.ll_sat_active as u8;
    b[115] = s.next_conf as u8;
    put_at(b, 116, s.ll_pat, 4);
    put_at(b, 124, s.bursts, 4);
    for i in 0..16 {
        put_at(b, 128 + 16 * i, s.burst[i] as u32, 16);
    }
    let c = crc16_bits(&b[112..384]);
    put_at(b, 384, c as u32, 16);
}

fn sf_addr(w: usize) -> usize {
    (73 * w) % SF_BITS
}

/// Rate 1/5 turbo code (Punct_Pat_ID 0) and the bit-wise interleaver of table 5.6: 5760 bits.
pub fn encode_signalling(s: &TdmSignalling) -> Vec<u8> {
    let mut info = [0u8; SIG_INPUT];
    pack_signalling(s, &mut info);
    let mut coded = Vec::new();
    turbo_encode(&info, 0, &mut coded);
    (0..SF_BITS)
        .map(|w| coded.get(sf_addr(w)).copied().unwrap_or(0))
        .collect()
}

/// From 5760 LLRs (> 0 bit 0) in transmission order.
pub fn decode_signalling(llr: &[f32], dec: &mut TurboDecoder) -> Option<TdmSignalling> {
    if llr.len() < SF_BITS {
        return None;
    }
    let mut a = vec![0f32; ntcb(0, SIG_INPUT).max(SF_BITS)];
    for w in 0..SF_BITS {
        a[sf_addr(w)] = llr[w];
    }
    let mut info = Vec::new();
    dec.decode(&a, SIG_INPUT, 0, 8, &mut info, &|b| {
        get_bits(b, 96, 16) == crc16_bits(&b[..96]) as u32
    });
    unpack_signalling(&info)
}

/// F3484536 ... 1EDDACCF9E4F, the first bit first.
pub fn sof_bits() -> &'static [u8; SOF_BITS] {
    static B: OnceLock<[u8; SOF_BITS]> = OnceLock::new();
    B.get_or_init(|| {
        const W: [u32; 9] = [
            0xF3484536, 0xB855DF1B, 0x6FD32468, 0xF368BC5A, 0x6CD02627, 0x074CB0A4, 0x11979705,
            0x08F31EDD, 0xACCF9E4F,
        ];
        let mut r = [0u8; SOF_BITS];
        for (i, v) in r.iter_mut().enumerate() {
            *v = ((W[i / 32] >> (31 - i % 32)) & 1) as u8;
        }
        r
    })
}

// ============================================================================ constellations
fn polar(r: f64, deg: f64) -> Complex32 {
    let a = deg * PI / 180.0;
    Complex32::new((r * a.cos()) as f32, (r * a.sin()) as f32)
}

/// Max-log LLRs (> 0 bit 0), `sigma2` the noise variance per real dimension.
pub fn tdm_demap(y: &[Complex32], m: u8, sigma2: f32, llr: &mut Vec<f32>) {
    let nb = tdm_bits_per_symbol(m);
    let c = tdm_constellation(m);
    let w = 1.0 / (2.0 * sigma2.max(1e-6));
    llr.clear();
    let mut d = [0f32; 16];
    for v in y {
        for (p, pt) in c.iter().enumerate() {
            d[p] = (v - pt).norm_sqr();
        }
        for b in 0..nb {
            let sh = nb - 1 - b;
            let (mut m0, mut m1) = (f32::MAX, f32::MAX);
            for p in 0..c.len() {
                if (p >> sh) & 1 == 1 {
                    m1 = m1.min(d[p]);
                } else {
                    m0 = m0.min(d[p]);
                }
            }
            let l = w * (m1 - m0);
            llr.push(if l.is_finite() { l } else { 0.0 });
        }
    }
}

/// exp(j R(i) pi / 2) of the PL scrambling sequence for Gold code n, i < 2176 (restarted every slot).
pub fn tdm_scrambling(n: u32) -> Vec<Complex32> {
    const N: usize = (1 << 18) - 1;
    static XY: OnceLock<(Vec<u8>, Vec<u8>)> = OnceLock::new();
    let (xs, ys) = XY.get_or_init(|| {
        let mut xs = vec![0u8; N];
        let mut ys = vec![0u8; N];
        xs[0] = 1;
        ys[..18].fill(1);
        for i in 0..N - 18 {
            xs[i + 18] = xs[i + 7] ^ xs[i];
            ys[i + 18] = ys[i + 10] ^ ys[i + 7] ^ ys[i + 5] ^ ys[i];
        }
        (xs, ys)
    });
    let n = n as usize % N;
    let z = |i: usize| xs[(i + n) % N] ^ ys[i % N];
    let rot = [
        Complex32::new(1.0, 0.0),
        Complex32::new(0.0, 1.0),
        Complex32::new(-1.0, 0.0),
        Complex32::new(0.0, -1.0),
    ];
    (0..SLOT_SYMBOLS)
        .map(|i| rot[(2 * z((i + 131072) % N) + z(i)) as usize & 3])
        .collect()
}

// ============================================================================ generator
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TdmParams {
    pub modulation: u8,
    pub pat: usize,
    pub ti: TiConfig,
    pub bw_mhz: f64,
    /// The OFDM guard the frame is aligned to (tables 5.12 / 5.13).
    pub ofdm_guard: u8,
    pub roll: u8,
    pub ofdm16qam: bool,
    /// 0: table 5.12.
    pub frame_cu: usize,
    pub gold_n: u32,
}

impl Default for TdmParams {
    fn default() -> Self {
        TdmParams {
            modulation: TDM_QPSK,
            pat: 4,
            ti: TiConfig::default(),
            bw_mhz: 5.0,
            ofdm_guard: 3,
            roll: 0,
            ofdm16qam: false,
            frame_cu: 0,
            gold_n: 0,
        }
    }
}

impl TdmParams {
    pub fn frame_cu_or_table(&self) -> usize {
        if self.frame_cu > 0 {
            self.frame_cu
        } else {
            tdm_frame_cu(self.modulation, self.ofdm_guard, self.roll, self.ofdm16qam)
        }
    }
    pub fn symbol_rate(&self) -> f64 {
        tdm_symbol_rate(self.bw_mhz, self.ofdm_guard, self.roll)
    }
    /// Useful bit rate of the transport stream.
    pub fn net_bitrate(&self) -> f64 {
        let cu = self.frame_cu_or_table() as f64;
        let sec = cu / tdm_cu_per_slot(self.modulation) as f64 * SLOT_SYMBOLS as f64
            / self.symbol_rate().max(1.0);
        tdm_codewords(self.frame_cu_or_table(), self.pat) as f64 * 8.0 * 188.0 * 8.0 / sec
    }
}

/// The SH-B frame builder: PL slots of 2176 symbols.
pub struct TdmGenerator {
    p: TdmParams,
    src: PacketSource,
    ti: TimeInterleaver<u8>,
    frame_bits: Vec<u8>,
    pos: usize,
    codewords: u64,
    frames: u64,
    scr: Vec<Complex32>,
}

/// RRC pulse taps: `PHASES` fractional delays x `SPAN` symbols.
const PHASES: usize = 512;
const SPAN: usize = 16;

/// The TDM signal at a sample rate: the symbols shaped by the root raised cosine pulse evaluated directly at each
/// output instant (so the transmitter clock error needs no separate resampler), the carrier offset and white noise at
/// `snr_db` Es/N0.
pub struct TdmSignal {
    tx: TdmGenerator,
    taps: Vec<f32>,
    syms: VecDeque<Complex32>,
    /// absolute index of syms[0]
    sym_base: i64,
    /// output instant in symbols
    t: f64,
    step: f64,
    slot: Vec<Complex32>,
    ph: f64,
    dph: f64,
    sigma: f32,
    gain: f32,
    noise: u64,
}

// ============================================================================ receiver
#[derive(Clone, Copy, Debug, Default)]
pub struct TdmStatus {
    /// 0 searching, 1 PL slots found, 2 frames found (SOF), 3 signalling decoded, 4 transport stream flowing.
    pub level: u8,
    pub modulation: Option<u8>,
    pub symbol_rate: f64,
    /// The symbol rate of table 5.13 (or the one set) nearest to what the timing loop follows.
    pub nominal_rate: f64,
    pub cfo_hz: f64,
    pub snr_db: f64,
    pub clock_ppm: f64,
    pub sf: Option<TdmSignalling>,
    pub slots: u64,
    pub frames: u64,
    pub sf_ok: u64,
    pub sf_bad: u64,
    pub stats: CwStats,
    pub ti_lmax: usize,
    pub ti_bytes: usize,
    pub ti_too_large: bool,
    /// Automatic symbol rate: the candidate of table 5.13 in use.
    pub rate_candidate: Option<usize>,
}

/// The SH-B receiver: input at any rate (the front end resamples to two samples per symbol).
pub struct TdmReceiver {
    fs: f64,
    bw: f64,
    fixed_rate: f64,
    gold_n: u32,
    max_ti_bytes: usize,
    st: TdmStatus,
    cands: Vec<(f64, f64)>,
    cand: usize,
    cand_symbols: f64,
    front: Front,
    sy: Vec<Complex32>,
    sy_base: i64,
    symbols_in: i64,
    samples_in: i64,
    lock_samples: i64,
    lock_symbols: i64,
    pref: Vec<Complex32>,
    scr: Vec<Complex32>,
    slot_lock: bool,
    slot_start: i64,
    w: f64,
    bad_fields: u64,
    last_phase: f64,
    good_rate: f64,
    amp: f64,
    sigma2: f64,
    slot_idx: i64,
    have_prev_field: bool,
    nco_ref: i64,
    nco_ph: f64,
    modulation: Option<u8>,
    frame_lock: bool,
    frame_slot: i64,
    slots_per_frame: usize,
    frame_cu: usize,
    missed_sof: u32,
    sf: TdmSignalling,
    sf_ok: bool,
    sf_llr: Vec<f32>,
    sof_sym: [Vec<Complex32>; 3],
    frame_bit_pos: i64,
    llr_buf: Vec<f32>,
    ti: TimeInterleaver<i8>,
    l: Vec<usize>,
    data_on: bool,
    pat: usize,
    ncw: usize,
    cw_iu: usize,
    g_in: i64,
    iu_acc: Vec<i8>,
    cw_llr: Vec<f32>,
    cw_idx: Option<usize>,
    cw_fill: usize,
    cw_valid: bool,
    dec: CwDecoder,
    sig_dec: TurboDecoder,
    blocked: bool,
    good_power: f64,
    tmp: Vec<Complex32>,
}

fn front_for(fs: f64, rate: f64, roll: f64) -> Front {
    let mut f = Front::new(FrontConfig {
        fs,
        symbol_rate: rate,
        center_hz: 0.0,
        roll_off: roll,
    });
    f.timer().set_loop(0.002, 0.707);
    f
}

/// IEEE remainder (the result in -m/2 ..= m/2).
fn remainder(x: f64, m: f64) -> f64 {
    if !x.is_finite() {
        return 0.0;
    }
    x - (x / m).round() * m
}

mod process_slot;
mod slot_done;
mod tdm_signal;
pub use tdm_signal::*;
