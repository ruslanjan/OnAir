// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CMMB (GY/T 220.1-2006): the frame geometry and the tables that the receiver and the transmitter share.
//! Every number comes from the standard; the clause is named next to it. Only the 8 MHz channel is here.
//!
//! One frame is 1 s and holds 40 slots. A slot is 25 ms (250000 samples at 10 MHz) and holds the beacon
//! (the transmitter identification signal and two identical sync signals) and 53 OFDM symbols:
//!
//! ```text
//!   slot start 0                       384                4504                        250000
//!   |--- TxID ---|------ sync (2 x 2048) ------|--- OFDM symbol 0 --- ... --- OFDM symbol 52 ---|
//! ```
//!
//! 4504 + 53 * 4632 = 250000. Consecutive windowed segments overlap by the 24 sample guard interval.

use crate::tables;
use rusty_air_sdr_core::Complex32;
use std::sync::OnceLock;

/// The channel sample rate (8 MHz channel), Hz.
pub const SAMPLE_RATE: f64 = 10e6;
/// The carrier spacing of the OFDM symbols, Hz (5.7).
pub const CARRIER_SPACING: f64 = 2441.40625;

pub const SLOT_SAMPLES: usize = 250_000;
pub const FRAME_SLOTS: usize = 40;
pub const SLOT_SECONDS: f64 = 0.025;
pub const GI: usize = 24;
pub const TXID_WINDOW: usize = 408;
pub const TXID_CP: usize = 104;
pub const TXID_BODY: usize = 256;
pub const SYNC_WINDOW: usize = 4144;
pub const SYNC_BODY: usize = 4096;
pub const SYNC_LEN: usize = 2048;
pub const OFDM_WINDOW: usize = 4656;
pub const OFDM_CP: usize = 512;
pub const FFT: usize = 4096;
pub const OFDM_STEP: usize = 4632;
pub const FIRST_SYMBOL: usize = 4504;
pub const SYMBOLS: usize = 53;
/// N_V: the carriers that carry a signal.
pub const VALID: usize = 3076;
pub const DATA_PER_SYMBOL: usize = 2610;
/// The data carriers that carry symbols in a slot (the last 90 carry zero).
pub const PAYLOAD_CARRIERS: usize = 138_240;
pub const SLOT_CARRIERS: usize = SYMBOLS * VALID;
/// Where the sync body starts inside the slot (the TxID window, minus the overlap, plus the guard).
pub const SYNC_BODY_AT: usize = FIRST_SYMBOL - SYNC_WINDOW + GI + GI;

/// 5.7, (19): the bin of a valid carrier (1..=1538 and 2558..=4095).
pub fn carrier_bin(valid: usize) -> usize {
    if valid < 1538 {
        valid + 1
    } else {
        valid + 1020
    }
}

/// The signed frequency index of a valid carrier (-1538..=1538, without 0).
pub fn carrier_freq(valid: usize) -> i32 {
    if valid < 1538 {
        valid as i32 + 1
    } else {
        valid as i32 - 3076
    }
}

/// Table 5: the 82 continuous pilots of the 8 MHz channel.
pub const CONTINUOUS_PILOTS: [u16; 82] = [
    0, 22, 78, 92, 168, 174, 244, 274, 278, 344, 382, 424, 426, 496, 500, 564, 608, 650, 688, 712,
    740, 772, 846, 848, 932, 942, 950, 980, 1012, 1066, 1126, 1158, 1214, 1244, 1276, 1280, 1326,
    1378, 1408, 1508, 1537, 1538, 1566, 1666, 1736, 1748, 1794, 1798, 1830, 1860, 1916, 1948, 2008,
    2062, 2094, 2124, 2132, 2142, 2226, 2228, 2302, 2334, 2362, 2386, 2424, 2466, 2510, 2574, 2578,
    2648, 2650, 2692, 2730, 2796, 2800, 2830, 2900, 2906, 2982, 2996, 3052, 3075,
];

/// Table 6: the continuous pilots that carry the transmission indication information, four per bit.
pub const TXINFO_PILOTS: [[u16; 4]; 16] = [
    [22, 650, 1860, 2466],
    [78, 688, 1916, 2510],
    [92, 712, 1948, 2574],
    [168, 740, 2008, 2578],
    [174, 772, 2062, 2648],
    [244, 846, 2094, 2650],
    [274, 848, 2124, 2692],
    [278, 932, 2132, 2730],
    [344, 942, 2142, 2796],
    [382, 950, 2226, 2800],
    [424, 980, 2228, 2830],
    [426, 1012, 2302, 2900],
    [496, 1066, 2334, 2906],
    [500, 1126, 2362, 2982],
    [564, 1158, 2386, 2996],
    [608, 1214, 2424, 3052],
];

/// Table 8: the initial values of the scrambler register.
const SCRAMBLER_INIT: [u16; 8] = [0x001, 0x093, 0x04C, 0x2B3, 0x744, 0x04C, 0x16D, 0x2B3];
pub const SCRAMBLER_OPTIONS: usize = 8;

/// The kind of every valid carrier of a symbol of each parity: 0 data, 1 scattered pilot, 2 continuous pilot.
pub struct CarrierMap {
    pub kind: [[u8; VALID]; 2],
    /// The bit of the indication information a continuous pilot carries (-1: none).
    pub txinfo_bit: [i8; VALID],
}

pub fn carrier_map() -> &'static CarrierMap {
    static M: OnceLock<Box<CarrierMap>> = OnceLock::new();
    M.get_or_init(|| {
        let mut m = Box::new(CarrierMap {
            kind: [[0; VALID]; 2],
            txinfo_bit: [-1; VALID],
        });
        for par in 0..2 {
            for i in 0..VALID {
                if is_scattered_pilot(par, i) {
                    m.kind[par][i] = 1;
                }
            }
            for &p in CONTINUOUS_PILOTS.iter() {
                m.kind[par][p as usize] = 2;
            }
        }
        for (b, row) in TXINFO_PILOTS.iter().enumerate() {
            for &p in row {
                m.txinfo_bit[p as usize] = b as i8;
            }
        }
        m
    })
}

/// 5.5.2, (13): the scattered pilots. Even symbols: m = 8p+1 (m <= 1529) or 8p+3 (1539..=3067); odd
/// symbols: m = 8p+5 (m <= 1533) or 8p+7 (1543..=3071). The bounds keep the continuous pilots 1537, 1538
/// and 3075 out, so every symbol has 384 of them.
pub fn is_scattered_pilot(symbol: usize, m: usize) -> bool {
    if m >= VALID {
        return false;
    }
    if symbol.is_multiple_of(2) {
        (m % 8 == 1 && m <= 1529) || (m % 8 == 3 && (1539..=3067).contains(&m))
    } else {
        (m % 8 == 5 && m <= 1533) || (m % 8 == 7 && (1543..=3071).contains(&m))
    }
}

/// The transmission indication information (Table 7).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TxInfo {
    pub slot_number: u8,
    pub byte_interleaver_sync: bool,
    pub config_change: bool,
}

impl TxInfo {
    pub fn from_bits(bits: &[bool; 16]) -> TxInfo {
        let mut slot = 0u8;
        for &b in &bits[..6] {
            slot = (slot << 1) | b as u8;
        }
        TxInfo {
            slot_number: slot,
            byte_interleaver_sync: bits[6],
            config_change: bits[7],
        }
    }

    pub fn to_bits(self) -> [bool; 16] {
        let mut b = [false; 16];
        for (i, v) in b.iter_mut().take(6).enumerate() {
            *v = (self.slot_number >> (5 - i)) & 1 != 0;
        }
        b[6] = self.byte_interleaver_sync;
        b[7] = self.config_change;
        b
    }
}

/// Annex A: the 191 bits of a transmitter identification sequence (8 MHz).
pub fn txid_sequence(index: usize) -> [u8; 191] {
    let mut out = [0u8; 191];
    let w = &tables::TXID_8M[index.min(255)];
    for (b, o) in out.iter_mut().enumerate() {
        *o = ((w[b / 64] >> (63 - b % 64)) & 1) as u8;
    }
    out
}

/// 4.3.2.2, (7): the 2048 chips of the sync signal: x^11 + x^9 + 1, initial value 01110101101.
pub fn sync_sequence() -> &'static [i8; SYNC_LEN] {
    static S: OnceLock<[i8; SYNC_LEN]> = OnceLock::new();
    S.get_or_init(|| {
        let mut s = [0u8, 1, 1, 1, 0, 1, 0, 1, 1, 0, 1];
        let mut pn = Vec::with_capacity(1600);
        for _ in 0..1600 {
            pn.push(s[0]);
            let fb = s[0] ^ s[2];
            s.copy_within(1.., 0);
            s[10] = fb;
        }
        let mut out = [0i8; SYNC_LEN];
        for i in 1..=768 {
            out[i] = 1 - 2 * pn[i - 1] as i8;
        }
        for i in 1280..SYNC_LEN {
            out[i] = 1 - 2 * pn[i - 512] as i8;
        }
        out
    })
}

/// 5.6: the complex scrambler sequence of a slot (53 * 3076 values), for each of the eight options.
///
/// Figure 15: twelve stages shifting towards the output, the feedback of stages 1, 2, 5 and 7 (from the
/// left) into the last one; I is the first stage, Q the fourth. The polynomial printed in the text is the
/// reciprocal of this structure; the C++ app checked the figure against captured IQ (the scattered pilots).
pub fn scrambler(option: usize) -> &'static [Complex32] {
    static S: [OnceLock<Vec<Complex32>>; SCRAMBLER_OPTIONS] =
        [const { OnceLock::new() }; SCRAMBLER_OPTIONS];
    let option = option.min(SCRAMBLER_OPTIONS - 1);
    S[option].get_or_init(|| {
        let init = SCRAMBLER_INIT[option];
        let mut s = [0u8; 12];
        for (i, v) in s.iter_mut().enumerate() {
            *v = ((init >> (11 - i)) & 1) as u8;
        }
        let k = std::f32::consts::FRAC_1_SQRT_2;
        (0..SLOT_CARRIERS)
            .map(|_| {
                let v =
                    Complex32::new(k * (1.0 - 2.0 * s[0] as f32), k * (1.0 - 2.0 * s[3] as f32));
                let fb = s[0] ^ s[1] ^ s[4] ^ s[6];
                s.copy_within(1.., 0);
                s[11] = fb;
                v
            })
            .collect()
    })
}

/// 5.4: the constellations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Modulation {
    Bpsk,
    Qpsk,
    Qam16,
}

impl Modulation {
    pub const ALL: [Modulation; 3] = [Modulation::Bpsk, Modulation::Qpsk, Modulation::Qam16];
    pub fn bits(self) -> usize {
        match self {
            Modulation::Bpsk => 1,
            Modulation::Qpsk => 2,
            Modulation::Qam16 => 4,
        }
    }
    pub fn index(self) -> usize {
        self as usize
    }
    pub fn name(self) -> &'static str {
        ["BPSK", "QPSK", "16QAM"][self as usize]
    }
    /// The points with unit mean power, indexed by the label whose least significant bit is the first
    /// transmitted bit. QPSK: b0 the sign of Q, b1 the sign of I. 16QAM: Q takes (b0, b2), I (b1, b3), the
    /// higher bit of each pair the more significant one of the Gray code.
    pub fn points(self) -> &'static [Complex32] {
        static Q16: OnceLock<[Complex32; 16]> = OnceLock::new();
        const H: f32 = std::f32::consts::FRAC_1_SQRT_2;
        static BPSK: [Complex32; 2] = [Complex32::new(H, H), Complex32::new(-H, -H)];
        static QPSK: [Complex32; 4] = [
            Complex32::new(H, H),
            Complex32::new(H, -H),
            Complex32::new(-H, H),
            Complex32::new(-H, -H),
        ];
        match self {
            Modulation::Bpsk => &BPSK,
            Modulation::Qpsk => &QPSK,
            Modulation::Qam16 => Q16.get_or_init(|| {
                let lvl = |a: usize, b: usize| match (a, b) {
                    (0, 0) => 3.0,
                    (0, 1) => 1.0,
                    (1, 1) => -1.0,
                    _ => -3.0,
                };
                let k = 0.316_227_77f32;
                let mut v = [Complex32::new(0.0, 0.0); 16];
                for (l, p) in v.iter_mut().enumerate() {
                    let b = |i: usize| (l >> i) & 1;
                    *p = Complex32::new(k * lvl(b(3), b(1)), k * lvl(b(2), b(0)));
                }
                v
            }),
        }
    }
}

/// 5.2, Table 3: the LDPC rates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LdpcRate {
    Half,
    ThreeQuarters,
}

pub const LDPC_N: usize = 9216;

impl LdpcRate {
    pub fn info_bits(self) -> usize {
        match self {
            LdpcRate::Half => 4608,
            LdpcRate::ThreeQuarters => 6912,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            LdpcRate::Half => "1/2",
            LdpcRate::ThreeQuarters => "3/4",
        }
    }
}

/// 5.1: RS(240,K).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RsCode {
    R240,
    R224,
    R192,
    R176,
}

impl RsCode {
    pub const ALL: [RsCode; 4] = [RsCode::R240, RsCode::R224, RsCode::R192, RsCode::R176];
    pub fn info_bytes(self) -> usize {
        match self {
            RsCode::R240 => 240,
            RsCode::R224 => 224,
            RsCode::R192 => 192,
            RsCode::R176 => 176,
        }
    }
}

/// 5.1, Table 2: the rows MI of the byte interleaver (8 MHz).
pub fn byte_interleaver_rows(m: Modulation, r: LdpcRate) -> usize {
    let base = match m {
        Modulation::Bpsk => 72,
        Modulation::Qpsk => 144,
        Modulation::Qam16 => 288,
    };
    if r == LdpcRate::Half {
        base
    } else {
        base * 3 / 2
    }
}

/// 5.3, Table 4: the bit interleaver, 384 rows by 360 columns.
pub const BIT_IL_ROWS: usize = 384;
pub const BIT_IL_COLS: usize = 360;

/// The configuration of the physical layer. The system information does not carry the constellation,
/// the rate or the RS code, so the receiver is told them (or tries them).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxConfig {
    pub modulation: Modulation,
    pub rate: LdpcRate,
    pub rs: RsCode,
    pub scrambler: usize,
    pub txid: usize,
    pub first_slot: usize,
}

impl Default for TxConfig {
    fn default() -> Self {
        TxConfig {
            modulation: Modulation::Qpsk,
            rate: LdpcRate::Half,
            rs: RsCode::R224,
            scrambler: 0,
            txid: 0,
            first_slot: 0,
        }
    }
}

impl TxConfig {
    pub fn mi(&self) -> usize {
        byte_interleaver_rows(self.modulation, self.rate)
    }
    /// LDPC codewords per slot.
    pub fn codewords(&self) -> usize {
        15 * self.modulation.bits()
    }
    /// The bytes of the byte interleaver one slot carries (half a block).
    pub fn slot_bytes(&self) -> usize {
        self.codewords() * self.rate.info_bits() / 8
    }
    /// Annex E: the net bit rate (bit/s): the RS information of a slot times 40 slots.
    pub fn net_bitrate(&self) -> f64 {
        (self.mi() * self.rs.info_bytes() * 8) as f64 / 2.0 * FRAME_SLOTS as f64
    }
    pub fn describe(&self) -> String {
        format!(
            "{} {} RS(240,{}) scrambler {}",
            self.modulation.name(),
            self.rate.name(),
            self.rs.info_bytes(),
            self.scrambler
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geometry_and_pilots() {
        assert_eq!(FIRST_SYMBOL + SYMBOLS * OFDM_STEP, SLOT_SAMPLES);
        assert_eq!(SYNC_BODY_AT, 408);
        let m = carrier_map();
        for par in 0..2 {
            assert_eq!(m.kind[par].iter().filter(|&&k| k == 1).count(), 384);
            assert_eq!(
                m.kind[par].iter().filter(|&&k| k == 0).count(),
                DATA_PER_SYMBOL
            );
        }
        assert_eq!(DATA_PER_SYMBOL * SYMBOLS - PAYLOAD_CARRIERS, 90);
        for v in 0..VALID {
            let b = carrier_bin(v);
            assert!((1..=1538).contains(&b) || (2558..4096).contains(&b));
            assert_eq!((carrier_freq(v) + 4096) as usize % 4096, b);
        }
    }

    #[test]
    fn annex_e_rates() {
        // Annex E: QPSK 1/2 RS(240,224) is 129.024 kbit a slot
        let c = TxConfig::default();
        assert!((c.net_bitrate() - 129.024e3 * 40.0).abs() < 1.0);
        let c = TxConfig {
            modulation: Modulation::Qam16,
            rate: LdpcRate::ThreeQuarters,
            rs: RsCode::R240,
            ..TxConfig::default()
        };
        assert!((c.net_bitrate() - 414.720e3 * 40.0).abs() < 1.0);
        let c = TxConfig {
            modulation: Modulation::Bpsk,
            rate: LdpcRate::Half,
            rs: RsCode::R176,
            ..TxConfig::default()
        };
        assert!((c.net_bitrate() - 50.688e3 * 40.0).abs() < 1.0);
        for m in Modulation::ALL {
            for r in [LdpcRate::Half, LdpcRate::ThreeQuarters] {
                let c = TxConfig {
                    modulation: m,
                    rate: r,
                    ..TxConfig::default()
                };
                assert_eq!(c.slot_bytes() * 2, c.mi() * 240);
            }
        }
    }

    #[test]
    fn constellation_power() {
        for m in Modulation::ALL {
            let p = m.points();
            let e: f32 = p.iter().map(|v| v.norm_sqr()).sum::<f32>() / p.len() as f32;
            assert!((e - 1.0).abs() < 1e-3);
        }
        let s = sync_sequence();
        assert_eq!(s.iter().filter(|&&c| c != 0).count(), 1536);
        assert_eq!(scrambler(3).len(), SLOT_CARRIERS);
        assert_eq!(scrambler(0)[0], Complex32::new(0.70710677, 0.70710677));
    }
}
