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
use onair_core::Complex32;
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
/// Table 5.13 in MHz as fractions: [bandwidth 8, 7, 6, 5, 1.7][GI 1/4, 1/8, 1/16, 1/32][roll-off].
const RATE: [[[(u32, u32); 3]; 4]; 5] = [
    [
        [(34, 5), (32, 5), (29, 5)],
        [(62, 9), (56, 9), (52, 9)],
        [(116, 17), (108, 17), (100, 17)],
        [(224, 33), (208, 33), (64, 11)],
    ],
    [
        [(119, 20), (28, 5), (203, 40)],
        [(217, 36), (49, 9), (91, 18)],
        [(203, 34), (189, 34), (175, 34)],
        [(196, 33), (182, 33), (56, 11)],
    ],
    [
        [(51, 10), (24, 5), (87, 20)],
        [(31, 6), (14, 3), (13, 3)],
        [(87, 17), (81, 17), (75, 17)],
        [(56, 11), (52, 11), (48, 11)],
    ],
    [
        [(17, 4), (4, 1), (29, 8)],
        [(155, 36), (35, 9), (65, 18)],
        [(145, 34), (135, 34), (125, 34)],
        [(140, 33), (130, 33), (40, 11)],
    ],
    [
        [(34, 25), (32, 25), (29, 25)],
        [(62, 45), (56, 45), (52, 45)],
        [(116, 85), (108, 85), (20, 17)],
        [(224, 165), (208, 165), (64, 55)],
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

/// None when the first CRC fails or the RFU byte is not 0.
pub fn unpack_signalling(b: &[u8]) -> Option<TdmSignalling> {
    if b.len() < SIG_INPUT
        || get_bits(b, 96, 16) != crc16_bits(&b[..96]) as u32
        || get_bits(b, 8, 8) != 0
    {
        return None;
    }
    let mut s = TdmSignalling {
        version: get_bits(b, 0, 8),
        frame_width_cu: get_bits(b, 16, 12) as usize,
        pat: get_bits(b, 28, 4) as usize,
        ti: TiConfig {
            common_multiplier: get_bits(b, 32, 6),
            late_taps: get_bits(b, 38, 6),
            slices: get_bits(b, 44, 6),
            slice_distance: get_bits(b, 50, 8),
            non_late_increment: get_bits(b, 58, 6),
        },
        ..Default::default()
    };
    if get_bits(b, 384, 16) == crc16_bits(&b[112..384]) as u32 {
        s.ll_present = b[112] != 0;
        s.ll_sat_active = b[114] != 0;
        s.next_conf = b[115] != 0;
        s.ll_pat = get_bits(b, 116, 4);
        s.bursts = get_bits(b, 124, 4);
        for i in 0..16 {
            s.burst[i] = get_bits(b, 128 + 16 * i, 16) as u16;
        }
    }
    Some(s)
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

/// Unit mean energy; index = label, the MSB the first bit.
pub fn tdm_constellation(m: u8) -> &'static [Complex32] {
    static C: OnceLock<[Vec<Complex32>; 3]> = OnceLock::new();
    let c = C.get_or_init(|| {
        let s = std::f32::consts::FRAC_1_SQRT_2;
        let qpsk = (0..4)
            .map(|l| Complex32::new((1 - 2 * (l >> 1)) as f32 * s, (1 - 2 * (l & 1)) as f32 * s))
            .collect();
        let psk8 = [45.0, 0.0, 180.0, 225.0, 90.0, 315.0, 135.0, 270.0]
            .iter()
            .map(|&d| polar(1.0, d))
            .collect();
        const P: [(usize, usize, f64); 16] = [
            (0xC, 0, 45.0),
            (0xE, 0, 135.0),
            (0xF, 0, 225.0),
            (0xD, 0, 315.0),
            (0x4, 1, 15.0),
            (0x0, 1, 45.0),
            (0x8, 1, 75.0),
            (0xA, 1, 105.0),
            (0x2, 1, 135.0),
            (0x6, 1, 165.0),
            (0x7, 1, 195.0),
            (0x3, 1, 225.0),
            (0xB, 1, 255.0),
            (0x9, 1, 285.0),
            (0x1, 1, 315.0),
            (0x5, 1, 345.0),
        ];
        let r = [1.0 / 7f64.sqrt(), 3.0 / 7f64.sqrt()];
        let mut apsk = vec![Complex32::new(0.0, 0.0); 16];
        for &(l, ring, d) in &P {
            apsk[l] = polar(r[ring], d);
        }
        [qpsk, psk8, apsk]
    });
    &c[m.min(2) as usize]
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

impl TdmGenerator {
    pub fn new(p: TdmParams, src: PacketSource) -> Self {
        let mut p = p;
        p.modulation = p.modulation.min(2);
        p.pat = p.pat.min(11);
        p.roll = p.roll.min(2);
        p.ofdm_guard = p.ofdm_guard.min(3);
        if bw_index(p.bw_mhz).is_none() {
            p.bw_mhz = 5.0;
        }
        let fw = p.frame_cu_or_table();
        let l = match ti_delays(&p.ti, tdm_data_cu(fw, p.pat).max(3)) {
            Some(l) => l,
            None => {
                p.ti = TiConfig::default();
                ti_delays(&p.ti, tdm_data_cu(fw, p.pat)).unwrap_or_default()
            }
        };
        let mut ti = TimeInterleaver::default();
        ti.configure(&l, false);
        TdmGenerator {
            p,
            src,
            ti,
            frame_bits: Vec::new(),
            pos: 0,
            codewords: 0,
            frames: 0,
            scr: tdm_scrambling(p.gold_n),
        }
    }
    pub fn params(&self) -> &TdmParams {
        &self.p
    }
    pub fn codewords_sent(&self) -> u64 {
        self.codewords
    }

    fn build_frame(&mut self) {
        let fw = self.p.frame_cu_or_table();
        self.frame_bits.clear();
        self.frame_bits.resize(fw * CU_BITS, 0);
        self.frame_bits[..SOF_BITS].copy_from_slice(sof_bits());
        let s = TdmSignalling {
            frame_width_cu: fw,
            pat: self.p.pat,
            ti: self.p.ti,
            ..Default::default()
        };
        let sf = encode_signalling(&s);
        self.frame_bits[SOF_BITS..SOF_BITS + SF_BITS].copy_from_slice(&sf);
        let ncw = tdm_codewords(fw, self.p.pat);
        let mut at = HEADER_CU * CU_BITS;
        let mut ef = vec![0u8; TC_INPUT];
        let mut cw = Vec::new();
        let mut data = Vec::with_capacity(ncw * nbil(self.p.pat));
        for c in 0..ncw {
            let mut pk = [[0u8; 188]; PACKETS];
            for p in pk.iter_mut() {
                *p = (self.src)();
            }
            build_eframe(&pk, c as u32, &mut ef);
            encode_codeword(&ef, self.p.pat, &mut cw);
            data.extend_from_slice(&cw);
            self.codewords += 1;
        }
        for (i, iu) in data.chunks_exact(IU_BITS).enumerate() {
            let o = at + i * IU_BITS;
            self.ti.process(iu, &mut self.frame_bits[o..o + IU_BITS]);
        }
        at += data.len();
        if at < self.frame_bits.len() {
            prbs_bits(&mut self.frame_bits[at..]);
        }
        self.pos = 0;
        self.frames += 1;
    }

    /// One PL slot of 2176 scrambled symbols.
    pub fn next_slot(&mut self, out: &mut Vec<Complex32>) {
        let m = tdm_bits_per_symbol(self.p.modulation);
        if self.pos >= self.frame_bits.len() {
            self.build_frame();
        }
        let c = tdm_constellation(self.p.modulation);
        let s = std::f32::consts::FRAC_1_SQRT_2;
        let pilot = Complex32::new(s, s);
        out.clear();
        for i in 0..SLOT_SYMBOLS {
            let v = if tdm_is_pilot(i) {
                pilot
            } else {
                let mut l = 0usize;
                for _ in 0..m {
                    l = (l << 1) | self.frame_bits.get(self.pos).copied().unwrap_or(0) as usize;
                    self.pos += 1;
                }
                c[l]
            };
            out.push(v * self.scr[i]);
        }
    }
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

impl TdmSignal {
    /// `level`: rms of the output; `seed` of the noise.
    pub fn new(
        p: TdmParams,
        src: PacketSource,
        fs: f64,
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        level: f64,
        seed: u64,
    ) -> Self {
        let tx = TdmGenerator::new(p, src);
        let p = *tx.params();
        let rsym = p.symbol_rate() * (1.0 + clock_ppm * 1e-6);
        let fs = if fs.is_finite() && fs > 0.0 {
            fs
        } else {
            4.0 * rsym
        };
        let sps = fs / rsym;
        let roll = tdm_roll_off(p.roll);
        let mut taps = vec![0f32; PHASES * SPAN];
        for ph in 0..PHASES {
            for j in 0..SPAN {
                // delay of symbol j of the window from the output instant
                let d = ph as f64 / PHASES as f64 + (SPAN / 2 - 1) as f64 - j as f64;
                taps[ph * SPAN + j] = rrc_at(d, roll) as f32;
            }
        }
        // unit-power symbols through a pulse of unit energy per symbol: unit mean power per sample
        let sigma = if snr_db >= 150.0 {
            0.0
        } else {
            level * (sps / 10f64.powf(snr_db / 10.0) / 2.0).sqrt()
        };
        TdmSignal {
            tx,
            taps,
            syms: VecDeque::new(),
            sym_base: -(SPAN as i64),
            t: 0.0,
            step: rsym / fs,
            slot: Vec::new(),
            ph: 0.0,
            dph: 2.0 * PI * cfo_hz / fs,
            sigma: sigma as f32,
            gain: level as f32,
            noise: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
        }
    }

    pub fn generator(&self) -> &TdmGenerator {
        &self.tx
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let n0 = self.t.floor();
            let frac = self.t - n0;
            let first = n0 as i64 - (SPAN as i64 / 2 - 1);
            // symbols first .. first + SPAN must be there
            while self.sym_base + (self.syms.len() as i64) < first + SPAN as i64 {
                if self.sym_base < 0 && self.syms.is_empty() {
                    self.syms
                        .extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), SPAN));
                    continue;
                }
                self.tx.next_slot(&mut self.slot);
                self.syms.extend(self.slot.iter());
            }
            let drop = (first - self.sym_base).max(0) as usize;
            if drop > 0 {
                self.syms.drain(..drop.min(self.syms.len()));
                self.sym_base += drop as i64;
            }
            let p = ((frac * PHASES as f64) as usize).min(PHASES - 1);
            let h = &self.taps[p * SPAN..(p + 1) * SPAN];
            let mut acc = Complex32::new(0.0, 0.0);
            for (j, &w) in h.iter().enumerate() {
                acc += self.syms[j] * w;
            }
            let mut v =
                acc * self.gain * Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            self.ph += self.dph;
            if self.ph > PI {
                self.ph -= 2.0 * PI;
            } else if self.ph < -PI {
                self.ph += 2.0 * PI;
            }
            if self.sigma > 0.0 {
                v += crate::rx::gauss_pair(&mut self.noise) * self.sigma;
            }
            *o = v;
            self.t += self.step;
            if self.t > 1e6 {
                // keep the precision: move the time origin by whole symbols
                let sh = self.t.floor() - SPAN as f64;
                self.t -= sh;
                self.sym_base -= sh as i64;
            }
        }
    }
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

impl TdmReceiver {
    /// Input rate and channel width; the symbol rate is searched over table 5.13 for that width unless set.
    pub fn new(fs: f64, bw: f64) -> Self {
        let fs = if fs.is_finite() && fs > 0.0 { fs } else { 1e6 };
        let mut r = TdmReceiver {
            fs,
            bw,
            fixed_rate: 0.0,
            gold_n: 0,
            max_ti_bytes: MAX_TI_BYTES,
            st: TdmStatus::default(),
            cands: Vec::new(),
            cand: 0,
            cand_symbols: 0.0,
            front: front_for(fs, fs / 4.0, 0.25),
            sy: Vec::new(),
            sy_base: 0,
            symbols_in: 0,
            samples_in: 0,
            lock_samples: 0,
            lock_symbols: 0,
            pref: Vec::new(),
            scr: Vec::new(),
            slot_lock: false,
            slot_start: 0,
            w: 0.0,
            bad_fields: 0,
            last_phase: 0.0,
            good_rate: 0.0,
            amp: 1.0,
            sigma2: 0.1,
            slot_idx: 0,
            have_prev_field: false,
            nco_ref: 0,
            nco_ph: 0.0,
            modulation: None,
            frame_lock: false,
            frame_slot: 0,
            slots_per_frame: 0,
            frame_cu: 0,
            missed_sof: 0,
            sf: TdmSignalling::default(),
            sf_ok: false,
            sf_llr: Vec::new(),
            sof_sym: Default::default(),
            frame_bit_pos: 0,
            llr_buf: Vec::new(),
            ti: TimeInterleaver::default(),
            l: Vec::new(),
            data_on: false,
            pat: 4,
            ncw: 0,
            cw_iu: 0,
            g_in: 0,
            iu_acc: Vec::new(),
            cw_llr: Vec::new(),
            cw_idx: None,
            cw_fill: 0,
            cw_valid: false,
            dec: CwDecoder::default(),
            sig_dec: TurboDecoder::default(),
            blocked: false,
            good_power: 0.0,
            tmp: Vec::new(),
        };
        let sof = sof_bits();
        for m in 0..3u8 {
            let k = tdm_bits_per_symbol(m);
            let c = tdm_constellation(m);
            let mut i = 0;
            while i + k <= SOF_BITS {
                let l = (0..k).fold(0usize, |l, j| (l << 1) | sof[i + j] as usize);
                r.sof_sym[m as usize].push(c[l]);
                i += k;
            }
        }
        r.configure();
        r
    }

    fn configure(&mut self) {
        self.cands.clear();
        for roll in 0..3u8 {
            for g in (0..4u8).rev() {
                let s = tdm_symbol_rate(self.bw, g, roll);
                if s > 0.0
                    && s * 1.4 < self.fs
                    && !self
                        .cands
                        .iter()
                        .any(|c| (c.0 - s).abs() < 1.0 && c.1 == tdm_roll_off(roll))
                {
                    self.cands.push((s, tdm_roll_off(roll)));
                }
            }
        }
        self.cand = 0;
        self.scr = tdm_scrambling(self.gold_n);
        let s = std::f32::consts::FRAC_1_SQRT_2;
        let pilot = Complex32::new(s, s);
        self.pref = (0..SLOT_SYMBOLS)
            .map(|i| {
                if tdm_is_pilot(i) {
                    pilot * self.scr[i]
                } else {
                    Complex32::new(0.0, 0.0)
                }
            })
            .collect();
        self.st = TdmStatus::default();
        self.setup_front();
    }

    fn setup_front(&mut self) {
        let (rate, ro) = if self.fixed_rate > 0.0 {
            (self.fixed_rate, 0.25)
        } else {
            self.cands
                .get(self.cand)
                .copied()
                .unwrap_or((self.fs / 4.0, 0.25))
        };
        self.front = front_for(self.fs, rate, ro);
        self.sy.clear();
        self.sy_base = 0;
        self.cand_symbols = 0.0;
        self.slot_lock = false;
        self.frame_lock = false;
        self.modulation = None;
        self.sf_ok = false;
        self.data_on = false;
        self.blocked = false;
        self.good_power = 0.0;
        self.st.level = 0;
        self.st.symbol_rate = rate;
        self.st.rate_candidate = (self.fixed_rate <= 0.0).then_some(self.cand);
        self.st.modulation = None;
    }

    pub fn set_symbol_rate(&mut self, r: f64) {
        self.fixed_rate = if r.is_finite() && r > 0.0 { r } else { 0.0 };
        self.setup_front();
    }
    pub fn set_gold_code(&mut self, n: u32) {
        self.gold_n = n;
        self.configure();
    }
    pub fn set_max_interleaver_bytes(&mut self, b: usize) {
        self.max_ti_bytes = b;
    }
    pub fn reset(&mut self) {
        let keep = self.st.stats;
        self.configure();
        self.st.stats = keep;
    }
    pub fn status(&self) -> TdmStatus {
        self.st
    }

    fn sym_at(&self, n: i64) -> Complex32 {
        let i = n - self.sy_base;
        if i < 0 || i as usize >= self.sy.len() {
            return Complex32::new(0.0, 0.0);
        }
        let p = self.nco_ph + self.w * (n - self.nco_ref) as f64;
        self.sy[i as usize] * Complex32::new(p.cos() as f32, -p.sin() as f32)
    }

    // ---- slot search: the pilot fields of four slots, correlated in blocks of 20 symbols
    fn search_slot(&mut self) -> bool {
        let need = SLOT_SYMBOLS * 5;
        if self.sy.len() < need {
            return false;
        }
        let e: f64 = self.sy[..SLOT_SYMBOLS * 4]
            .iter()
            .map(|v| v.norm_sqr() as f64)
            .sum();
        let ms = (e / (SLOT_SYMBOLS as f64 * 4.0)).sqrt() as f32;
        let block = |sy: &[Complex32], pref: &[Complex32], at: usize, o: usize| -> Complex32 {
            let mut z = Complex32::new(0.0, 0.0);
            for i in 0..20 {
                z += sy[at + o + i] * pref[o + i].conj();
            }
            z
        };
        let mut m = vec![0f32; SLOT_SYMBOLS];
        for t in 0..SLOT_SYMBOLS {
            let mut acc = 0.0f32;
            for s in 0..4 {
                for f in 0..2 {
                    for b in 0..4 {
                        let o = f * (PILOT_FIELD + SUB_SLOT) + b * 20;
                        acc += block(&self.sy, &self.pref, t + s * SLOT_SYMBOLS, o).norm();
                    }
                }
            }
            m[t] = acc / (ms * 640.0).max(1e-20);
        }
        let mut best = 0;
        for t in 1..SLOT_SYMBOLS {
            if m[t] > m[best] {
                best = t;
            }
        }
        let mut srt = m.clone();
        srt.sort_by(|a, b| a.total_cmp(b));
        let med = srt[SLOT_SYMBOLS / 2];
        if !(m[best] > 0.45 && m[best] > 2.5 * med) {
            let drop = SLOT_SYMBOLS * 3;
            self.sy.drain(..drop);
            self.sy_base += drop as i64;
            return false;
        }
        // frequency: phase steps between the 20-symbol blocks (coarse), then between the two fields of each slot
        let (mut c1, mut c2) = (Complex32::new(0.0, 0.0), Complex32::new(0.0, 0.0));
        for s in 0..4 {
            let mut zf = [Complex32::new(0.0, 0.0); 2];
            for (f, z) in zf.iter_mut().enumerate() {
                let mut zb = [Complex32::new(0.0, 0.0); 4];
                for (b, v) in zb.iter_mut().enumerate() {
                    *v = block(
                        &self.sy,
                        &self.pref,
                        best + s * SLOT_SYMBOLS,
                        f * (PILOT_FIELD + SUB_SLOT) + b * 20,
                    );
                }
                for b in 0..3 {
                    c1 += zb[b + 1] * zb[b].conj();
                }
                *z = zb[0] + zb[1] + zb[2] + zb[3];
            }
            c2 += zf[1] * zf[0].conj();
        }
        let wc = (c1.im as f64).atan2(c1.re as f64) / 20.0;
        let span = (PILOT_FIELD + SUB_SLOT) as f64;
        let res = remainder((c2.im as f64).atan2(c2.re as f64) - wc * span, 2.0 * PI);
        self.w = wc + res / span;
        if !self.w.is_finite() {
            self.w = 0.0;
        }
        self.slot_lock = true;
        self.good_rate = 0.0;
        self.slot_start = self.sy_base + best as i64;
        self.lock_samples = self.samples_in;
        self.lock_symbols = self.symbols_in;
        self.have_prev_field = false;
        self.bad_fields = 0;
        self.slot_idx = 0;
        self.frame_lock = false;
        self.modulation = None;
        self.st.level = self.st.level.max(1);
        true
    }

    /// Phase, amplitude, variance of the pilot field at absolute index s (field f of its slot); true when it is there.
    fn field_at(&self, s: i64, f: usize) -> (bool, f64, f64, f64) {
        let o = f * (PILOT_FIELD + SUB_SLOT);
        let mut z = (0.0f64, 0.0f64);
        let mut p = 0.0f64;
        for i in 0..PILOT_FIELD {
            let v = self.sym_at(s + i as i64) * self.pref[o + i].conj();
            z.0 += v.re as f64;
            z.1 += v.im as f64;
            p += v.norm_sqr() as f64;
        }
        let n = PILOT_FIELD as f64;
        let (zr, zi, p) = (z.0 / n, z.1 / n, p / n);
        let a2 = zr * zr + zi * zi;
        let var = (p - a2).max(1e-9);
        (a2 > 0.25 * p, zi.atan2(zr), a2.sqrt(), var)
    }

    fn process_slot(&mut self, out: &mut Vec<TsEvent>) -> bool {
        let s = self.slot_start;
        let need = s + (SLOT_SYMBOLS + PILOT_FIELD + 4) as i64;
        if need > self.sy_base + self.sy.len() as i64 {
            return false;
        }
        if self.slot_idx == 0 && !self.have_prev_field {
            self.nco_ref = s;
            self.nco_ph = 0.0;
            self.have_prev_field = true;
        }
        let (ok1, mut p1, a1, v1) = self.field_at(s, 0);
        if ok1 || self.bad_fields > 0 {
            let (mut best_a, mut a0, mut best_d) = (-1.0, 0.0, 0i64);
            let span: i64 = if self.bad_fields > 0 { 32 } else { 2 };
            for d in -span..=span {
                if s + d - self.sy_base < 0 {
                    continue;
                }
                let (there, _, a, _) = self.field_at(s + d, 0);
                if d == 0 {
                    a0 = a;
                }
                if there && a > best_a {
                    best_a = a;
                    best_d = d;
                }
            }
            if best_d != 0 && best_a > 1.5 * a0 {
                self.slot_start += best_d;
                return true;
            }
        }
        let (ok2, mut p2, a2, v2) = self.field_at(s + (PILOT_FIELD + SUB_SLOT) as i64, 1);
        let (ok3, mut p3, _, _) = self.field_at(s + SLOT_SYMBOLS as i64, 0);
        let good = ok1 && ok2 && ok3;
        if !ok1 && !ok2 {
            self.bad_fields += 1;
            let lim = (2.0 * self.front.symbol_rate_now() / SLOT_SYMBOLS as f64).max(50.0);
            if self.bad_fields as f64 > lim {
                self.slot_lock = false;
                self.frame_lock = false;
                self.data_on = false;
                self.st.level = 0;
                return true;
            }
        } else {
            self.bad_fields = 0;
        }
        if !ok1 {
            p1 = self.last_phase;
        }
        if !ok2 {
            p2 = if ok1 { p1 } else { self.last_phase };
        }
        if !ok3 {
            p3 = if ok2 { p2 } else { p1 };
        }
        self.last_phase = if ok3 {
            p3
        } else if ok2 {
            p2
        } else {
            p1
        };
        let u2 = p1 + remainder(p2 - p1, 2.0 * PI);
        let u3 = u2 + remainder(p3 - p2, 2.0 * PI);
        let cen1 = s as f64 + 39.5;
        let cen2 = (s + (PILOT_FIELD + SUB_SLOT) as i64) as f64 + 39.5;
        let cen3 = (s + SLOT_SYMBOLS as i64) as f64 + 39.5;
        if good {
            let r = self.front.symbol_rate_now();
            self.good_rate = if self.good_rate > 0.0 {
                0.95 * self.good_rate + 0.05 * r
            } else {
                r
            };
            self.amp = 0.9 * self.amp + 0.1 * ((a1 + a2) / 2.0).max(1e-3);
            self.sigma2 =
                0.9 * self.sigma2 + 0.1 * ((v1 + v2) / 2.0 / (self.amp * self.amp).max(1e-6)) / 2.0;
            if !self.sigma2.is_finite() || !self.amp.is_finite() {
                self.sigma2 = 0.1;
                self.amp = 1.0;
            }
        }
        let mut d = Vec::with_capacity(SLOT_DATA);
        for i in 0..SLOT_SYMBOLS {
            if tdm_is_pilot(i) {
                continue;
            }
            let pos = (s + i as i64) as f64;
            let ph = if i < PILOT_FIELD + SUB_SLOT {
                p1 + (u2 - p1) * (pos - cen1) / (cen2 - cen1)
            } else {
                u2 + (u3 - u2) * (pos - cen2) / (cen3 - cen2)
            };
            let rot = Complex32::new(ph.cos() as f32, -ph.sin() as f32);
            d.push(self.sym_at(s + i as i64) * self.scr[i].conj() * rot / self.amp as f32);
        }
        // frequency loop: the phase drifts by (u3 - p1) over one slot
        let drift = if good { (u3 - p1) / (cen3 - cen1) } else { 0.0 };
        let drift = if drift.is_finite() { drift } else { 0.0 };
        self.w += 0.5 * drift;
        self.nco_ph += (self.w - 0.5 * drift) * (s + SLOT_SYMBOLS as i64 - self.nco_ref) as f64;
        self.nco_ph = remainder(self.nco_ph, 2.0 * PI);
        self.nco_ref = s + SLOT_SYMBOLS as i64;
        self.slot_start = s + SLOT_SYMBOLS as i64;
        self.slot_done(&d, !ok1 && !ok2, out);
        self.slot_idx += 1;
        let keep = self.slot_start - 40;
        if keep > self.sy_base {
            let n = ((keep - self.sy_base) as usize).min(self.sy.len());
            self.sy.drain(..n);
            self.sy_base += n as i64;
        }
        true
    }

    fn sof_score(&self, d: &[Complex32], m: usize) -> f32 {
        let s = &self.sof_sym[m];
        let (mut zr, mut zi, mut ey, mut es) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
        for (y, r) in d.iter().zip(s.iter()) {
            let z = y * r.conj();
            zr += z.re as f64;
            zi += z.im as f64;
            ey += y.norm_sqr() as f64;
            es += r.norm_sqr() as f64;
        }
        ((zr * zr + zi * zi).sqrt() / (ey * es).max(1e-12).sqrt()) as f32
    }

    fn slot_done(&mut self, d: &[Complex32], erased: bool, out: &mut Vec<TsEvent>) {
        self.st.slots += 1;
        self.st.snr_db = 10.0 * (1.0 / (2.0 * self.sigma2).max(1e-9)).log10();
        let rate = self.front.symbol_rate_now();
        self.st.cfo_hz = self.w / (2.0 * PI) * rate;
        self.st.symbol_rate = rate;
        let mut nominal = if self.fixed_rate > 0.0 {
            self.fixed_rate
        } else {
            self.cands.get(self.cand).map_or(0.0, |c| c.0)
        };
        if self.fixed_rate <= 0.0 {
            for c in &self.cands {
                if (c.0 / rate - 1.0).abs() < (nominal / rate - 1.0).abs() {
                    nominal = c.0;
                }
            }
        }
        self.st.nominal_rate = nominal;
        let secs = (self.samples_in - self.lock_samples) as f64 / self.fs;
        if nominal > 0.0 && secs > 0.05 {
            self.st.clock_ppm =
                ((self.symbols_in - self.lock_symbols) as f64 / secs / nominal - 1.0) * 1e6;
        }
        let at_frame_start = self.frame_lock
            && self.slots_per_frame > 0
            && (self.slot_idx - self.frame_slot) % self.slots_per_frame as i64 == 0;
        if erased && (!self.frame_lock || at_frame_start) {
            if !self.frame_lock {
                return;
            }
            self.frame_slot = self.slot_idx;
            self.frame_bit_pos = 0;
            self.sf_llr.clear();
        } else if !self.frame_lock || at_frame_start {
            let (mut best_m, mut best_s) = (None, 0.0f32);
            for m in 0..3u8 {
                if self.frame_lock && Some(m) != self.modulation {
                    continue;
                }
                let sc = self.sof_score(d, m as usize);
                if sc > best_s {
                    best_s = sc;
                    best_m = Some(m);
                }
            }
            if best_s > 0.6 {
                if !self.frame_lock || best_m != self.modulation {
                    self.modulation = best_m;
                    self.frame_lock = true;
                    self.sf_ok = false;
                    self.slots_per_frame = 0;
                    self.data_on = false;
                }
                self.frame_slot = self.slot_idx;
                self.frame_bit_pos = 0;
                self.missed_sof = 0;
                self.sf_llr.clear();
                self.st.frames += 1;
                self.st.modulation = self.modulation;
                self.st.level = self.st.level.max(2);
            } else if self.frame_lock {
                self.missed_sof += 1;
                if self.missed_sof >= 3 {
                    self.frame_lock = false;
                    self.sf_ok = false;
                    self.data_on = false;
                    return;
                }
                self.frame_slot = self.slot_idx;
                self.frame_bit_pos = 0;
                self.sf_llr.clear();
            } else {
                return;
            }
        }
        let Some(m) = self.modulation.filter(|_| self.frame_lock) else {
            return;
        };
        let mut llr = std::mem::take(&mut self.llr_buf);
        tdm_demap(d, m, self.sigma2 as f32, &mut llr);
        // a slot without its pilots (a blockage) carries no information: erasures
        if erased {
            llr.iter_mut().for_each(|v| *v = 0.0);
        }
        for &l in &llr {
            self.bit_in(l, out);
        }
        self.llr_buf = llr;
    }

    fn bit_in(&mut self, l: f32, out: &mut Vec<TsEvent>) {
        let b = self.frame_bit_pos;
        self.frame_bit_pos += 1;
        if b < SOF_BITS as i64 {
            return;
        }
        if b < (HEADER_CU * CU_BITS) as i64 {
            self.sf_llr.push(l);
            if self.sf_llr.len() == SF_BITS {
                self.signalling();
            }
            return;
        }
        if !self.sf_ok || !self.data_on {
            return;
        }
        let db = b - (HEADER_CU * CU_BITS) as i64;
        if db >= (self.ncw * nbil(self.pat)) as i64 {
            return; // padding
        }
        let t = (l * LLR_SCALE).round().clamp(-127.0, 127.0);
        self.iu_acc.push(if t == 0.0 {
            if l >= 0.0 { 1 } else { -1 }
        } else {
            t as i8
        });
        if self.iu_acc.len() == IU_BITS {
            self.push_iu(out);
            self.iu_acc.clear();
        }
    }

    fn signalling(&mut self) {
        let r = decode_signalling(&self.sf_llr, &mut self.sig_dec);
        let Some(s) = r else {
            self.st.sf_bad += 1;
            return;
        };
        self.st.sf_ok += 1;
        self.st.sf = Some(s);
        self.st.level = self.st.level.max(3);
        let Some(m) = self.modulation else { return };
        if s.frame_width_cu <= HEADER_CU
            || s.frame_width_cu % tdm_cu_per_slot(m) != 0
            || nbil(s.pat) == 0
        {
            return;
        }
        let changed = !self.sf_ok || s != self.sf;
        self.sf = s;
        self.sf_ok = true;
        self.frame_cu = s.frame_width_cu;
        self.slots_per_frame = self.frame_cu / tdm_cu_per_slot(m);
        if changed || !self.data_on {
            self.start_data();
        }
    }

    fn start_data(&mut self) {
        self.pat = self.sf.pat;
        self.ncw = tdm_codewords(self.frame_cu, self.pat);
        self.cw_iu = nbil(self.pat) / IU_BITS;
        self.st.ti_too_large = false;
        let l = if self.ncw > 0 {
            ti_delays(&self.sf.ti, tdm_data_cu(self.frame_cu, self.pat))
        } else {
            None
        };
        let Some(l) = l else {
            self.data_on = false;
            return;
        };
        let bytes = ti_cells(&l);
        self.st.ti_lmax = l.iter().copied().max().unwrap_or(0);
        self.st.ti_bytes = bytes;
        if bytes > self.max_ti_bytes {
            self.st.ti_too_large = true;
            self.data_on = false;
            return;
        }
        self.ti.configure(&l, true);
        self.l = l;
        self.g_in = 0;
        self.iu_acc.clear();
        self.cw_idx = None;
        self.cw_fill = 0;
        self.cw_valid = false;
        self.cw_llr = vec![0.0; nbil(self.pat)];
        self.data_on = true;
    }

    fn push_iu(&mut self, out: &mut Vec<TsEvent>) {
        let mut o = [0i8; IU_BITS];
        let branch = (self.g_in % BRANCHES as i64) as usize;
        self.ti.set_branch(branch);
        self.ti.process(&self.iu_acc, &mut o);
        let valid = self.g_in >= 48 * self.l[branch] as i64;
        let g_out = self.g_in - 48 * self.ti.lmax() as i64;
        self.g_in += 1;
        let frame_iu = (self.ncw * self.cw_iu) as i64;
        if frame_iu == 0 {
            return;
        }
        let pos_out = g_out.rem_euclid(frame_iu) as usize;
        let (c, off) = (pos_out / self.cw_iu, pos_out % self.cw_iu);
        if off == 0 {
            self.cw_idx = Some(c);
            self.cw_fill = 0;
            self.cw_valid = true;
        }
        if self.cw_idx != Some(c) || off != self.cw_fill {
            self.cw_idx = None;
            return;
        }
        if !valid {
            self.cw_valid = false;
        }
        for i in 0..IU_BITS {
            self.cw_llr[off * IU_BITS + i] = o[i] as f32 / LLR_SCALE;
        }
        self.cw_fill += 1;
        if self.cw_fill == self.cw_iu {
            if self.cw_valid {
                self.dec
                    .decode(&self.cw_llr, self.pat, &mut self.st.stats, out);
                self.st.level = 4;
            }
            self.cw_idx = None;
        }
    }

    /// Input at the rate given to `new`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<TsEvent>) {
        // in pieces of about half a slot, so that a blockage holds the timing loop before it wanders on the noise
        let piece = ((self.fs / self.front.config().symbol_rate.max(1.0) * SLOT_SYMBOLS as f64
            / 2.0) as usize)
            .max(1024);
        for c in x.chunks(piece) {
            self.feed_piece(c, out);
        }
    }

    fn feed_piece(&mut self, x: &[Complex32], out: &mut Vec<TsEvent>) {
        let pw = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len().max(1) as f64;
        let low = self.slot_lock && self.good_power > 0.0 && pw < 0.3 * self.good_power;
        if low && !self.blocked {
            self.blocked = true;
            let sr = self.front.config().symbol_rate;
            let t = self.front.timer();
            t.set_loop(1e-7, 0.707);
            if self.good_rate > 0.0 {
                let ro = t.rate_offset();
                t.shift_integrator(ro - (self.good_rate / sr - 1.0));
            }
        } else if !low && self.blocked && pw > 0.5 * self.good_power {
            self.blocked = false;
            self.front.timer().set_loop(0.002, 0.707);
        }
        if self.slot_lock && self.bad_fields == 0 && !self.blocked {
            self.good_power = if self.good_power > 0.0 {
                0.98 * self.good_power + 0.02 * pw
            } else {
                pw
            };
        }
        if !self.slot_lock {
            self.good_power = 0.0;
        }
        self.tmp.clear();
        self.front.process(x, &mut self.tmp);
        self.samples_in += x.len() as i64;
        self.sy.extend_from_slice(&self.tmp);
        self.symbols_in += self.tmp.len() as i64;
        self.cand_symbols += self.tmp.len() as f64;
        if self.front.timer_ref().symbols() % 4096 < self.tmp.len() as u64 && !self.blocked {
            self.front.recentre();
        }
        loop {
            if !self.slot_lock {
                if !self.search_slot() {
                    break;
                }
                continue;
            }
            if !self.process_slot(out) {
                break;
            }
        }
        // bound the symbol buffer whatever happens
        if self.sy.len() > SLOT_SYMBOLS * 16 {
            let n = self.sy.len() - SLOT_SYMBOLS * 8;
            self.sy.drain(..n);
            self.sy_base += n as i64;
        }
        // automatic symbol rate: the next row of table 5.13 when no PL slot is found in 0.1 s, or no frame in 0.7 s
        let have_frames = self.st.level >= 2;
        let rate = self.front.config().symbol_rate;
        if self.fixed_rate <= 0.0
            && !self.cands.is_empty()
            && !have_frames
            && self.cand_symbols > if self.slot_lock { 0.7 } else { 0.1 } * rate
        {
            self.cand = (self.cand + 1) % self.cands.len();
            self.setup_front();
        }
        if have_frames {
            self.cand_symbols = 0.0;
        }
    }
}

/// IEEE remainder (the result in -m/2 ..= m/2).
fn remainder(x: f64, m: f64) -> f64 {
    if !x.is_finite() {
        return 0.0;
    }
    x - (x / m).round() * m
}
