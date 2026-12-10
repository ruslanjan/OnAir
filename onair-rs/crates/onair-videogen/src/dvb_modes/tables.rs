// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The standard tables behind the DVB modes, each from the ETSI table named beside it (the same figures as
//! `core/src/tv/dvb_modes.cpp` of the C++ app, which has them from the sheet Std_Tables of DVB_transmission_modes.xlsx).
//! The module is not formatted by rustfmt, so that a table keeps the rows of the standard.

const NAN: f64 = f64::NAN;

/// A channel and its elementary period T in microseconds.
pub struct Bw {
    pub name: &'static str,
    pub t: f64,
}

/// DVB-T FFT: points, K carriers and data carriers (EN 300 744 table 4 and clause 4.5.1).
pub struct TFft {
    pub name: &'static str,
    pub points: i32,
    pub k: i32,
    pub data: i32,
}

/// DVB-T2: data cells (EN 302 755 table 48, no tone reservation) and the pilot boost correction (TS 102 831 table 46)
/// for an FFT, carrier mode and pilot pattern.
pub struct T2Pp {
    pub fft: usize,
    pub ext: usize,
    pub pp: usize,
    pub cdata: i32,
    pub dbp: f64,
}

/// A DVB-S2X MODCOD (EN 302 307-2 tables 4, 6, 17a, 18a, 19a to 19d) with the ideal Es/N0 of tables 20a to 20c.
/// `frame` is the index into [`S2X_FRAME`]; `plframe` is the fixed VL-SNR frame length (0 = from the slots).
pub struct S2xModcod {
    pub name: &'static str,
    pub frame: usize,
    pub bits: i32,
    pub kbch: i32,
    pub nldpc: i32,
    pub plframe: i32,
    pub esn0: f64,
}

const fn pp(fft: usize, ext: usize, pp: usize, cdata: i32, dbp: f64) -> T2Pp {
    T2Pp { fft, ext, pp, cdata, dbp }
}

const fn mc(name: &'static str, frame: usize, bits: i32, kbch: i32, nldpc: i32, plframe: i32, esn0: f64) -> S2xModcod {
    S2xModcod { name, frame, bits, kbch, nldpc, plframe, esn0 }
}

// ---- DVB-T: EN 300 744 V1.6.2 ----

/// Elementary period per channel: clause 4.4 table 4 (8 MHz), annex E tables E.4 (7 MHz) and E.1 (6 MHz), annex G
/// table G.1 (5 MHz).
pub const T_BW: [Bw; 4] = [
    Bw { name: "5 MHz", t: 7.0 / 40.0 },
    Bw { name: "6 MHz", t: 7.0 / 48.0 },
    Bw { name: "7 MHz", t: 1.0 / 8.0 },
    Bw { name: "8 MHz", t: 7.0 / 64.0 },
];
/// Table 4 and clause 4.5.1.
pub const T_FFT: [TFft; 2] = [
    TFft { name: "2K", points: 2048, k: 1705, data: 1512 },
    TFft { name: "8K", points: 8192, k: 6817, data: 6048 },
];
/// Guard intervals.
pub const T_GI: [&str; 4] = ["1/4", "1/8", "1/16", "1/32"];
/// Modulations.
pub const T_MOD: [&str; 3] = ["QPSK", "16-QAM", "64-QAM"];
/// Code rates.
pub const T_CR: [&str; 5] = ["1/2", "2/3", "3/4", "5/6", "7/8"];
/// Annex A table A.1, Gaussian channel: [modulation][code rate].
pub const T_CN: [[f64; 5]; 3] = [[3.5, 5.3, 6.3, 7.3, 7.9], [9.3, 11.4, 12.6, 13.8, 14.4], [13.8, 16.7, 18.2, 19.4, 20.2]];

// ---- DVB-T2: EN 302 755 V1.4.1, TS 102 831 V1.2.1 ----

/// Table 65: T; 1.7 MHz is 71/131 us (its own system), 10 MHz is for professional use only.
pub const T2_BW: [Bw; 6] = [
    Bw { name: "1.7 MHz", t: 71.0 / 131.0 },
    Bw { name: "5 MHz", t: 7.0 / 40.0 },
    Bw { name: "6 MHz", t: 7.0 / 48.0 },
    Bw { name: "7 MHz", t: 1.0 / 8.0 },
    Bw { name: "8 MHz", t: 7.0 / 64.0 },
    Bw { name: "10 MHz", t: 7.0 / 80.0 },
];
/// FFT sizes.
pub const T2_FFT: [&str; 6] = ["1K", "2K", "4K", "8K", "16K", "32K"];
/// FFT points.
pub const T2_POINTS: [i32; 6] = [1024, 2048, 4096, 8192, 16384, 32768];
/// Table 66: Ktotal [FFT][normal, extended]; 0 = no extended carrier mode.
pub const T2_K: [[i32; 2]; 6] = [[853, 0], [1705, 0], [3409, 0], [6817, 6913], [13633, 13921], [27265, 27841]];
/// Carrier modes.
pub const T2_CARRIERS: [&str; 2] = ["Normal", "Extended"];
/// Guard intervals.
pub const T2_GI: [&str; 7] = ["1/128", "1/32", "1/16", "19/256", "1/8", "19/128", "1/4"];
/// Pilot patterns.
pub const T2_PP: [&str; 8] = ["PP1", "PP2", "PP3", "PP4", "PP5", "PP6", "PP7", "PP8"];
/// Modulations.
pub const T2_MOD: [&str; 4] = ["QPSK", "16-QAM", "64-QAM", "256-QAM"];
/// Code rates as PLP_COD (table 32): 1/3 and 2/5 are T2-Lite only.
pub const T2_CR: [&str; 8] = ["1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "1/3", "2/5"];
/// FEC frames.
pub const T2_FRAME: [&str; 2] = ["64 800", "16 200"];
/// Profiles.
pub const T2_PROFILE: [&str; 2] = ["T2-Base", "T2-Lite"];
/// LDPC block lengths.
pub const T2_NLDPC: [i32; 2] = [64800, 16200];
/// Tables 6(a) and 6(b): Kbch [frame][code rate]; 1/3 and 2/5 (16 200 only): annex I table I.1.
pub const T2_KBCH: [[i32; 8]; 2] = [[32208, 38688, 43040, 48408, 51648, 53840, 0, 0], [7032, 9552, 10632, 11712, 12432, 13152, 5232, 6312]];
/// TS 102 831 tables 44 (64 800) and 45 (16 200): raw (C/N)0 on the Gaussian channel
/// [frame][modulation][code rate].
pub const T2_CN: [[[f64; 6]; 4]; 2] = [
    [[1.0, 2.3, 3.1, 4.1, 4.7, 5.2], [6.0, 7.6, 8.9, 10.0, 10.8, 11.4], [9.9, 12.0, 13.5, 15.1, 16.1, 16.8], [13.2, 16.1, 17.8, 20.0, 21.3, 22.0]],
    [[0.7, 2.5, 3.4, 4.3, 4.9, 5.5], [5.5, 7.9, 9.1, 10.3, 11.1, 11.7], [9.2, 12.3, 13.8, 15.5, 16.4, 17.1], [12.6, 16.9, 18.1, 20.3, 21.6, 22.4]],
];
/// Cdata and the pilot boost correction per FFT, carrier mode and pilot pattern.
pub const T2_PP_TAB: [T2Pp; 57] = [
    pp(0, 0, 0, 764, 0.34), pp(0, 0, 1, 768, 0.32), pp(0, 0, 2, 798, 0.44), pp(0, 0, 3, 804, 0.42),
    pp(0, 0, 4, 818, 0.48), pp(1, 0, 0, 1522, 0.35), pp(1, 0, 1, 1532, 0.33), pp(1, 0, 2, 1596, 0.43),
    pp(1, 0, 3, 1602, 0.42), pp(1, 0, 4, 1632, 0.47), pp(1, 0, 6, 1646, 0.29), pp(2, 0, 0, 3084, 0.39),
    pp(2, 0, 1, 3092, 0.37), pp(2, 0, 2, 3228, 0.47), pp(2, 0, 3, 3234, 0.45), pp(2, 0, 4, 3298, 0.51),
    pp(2, 0, 6, 3328, 0.34), pp(3, 0, 0, 6208, 0.41), pp(3, 0, 1, 6214, 0.39), pp(3, 0, 2, 6494, 0.49),
    pp(3, 0, 3, 6498, 0.48), pp(3, 0, 4, 6634, 0.53), pp(3, 0, 6, 6698, 0.37), pp(3, 0, 7, 6698, 0.37),
    pp(3, 1, 0, 6296, 0.41), pp(3, 1, 1, 6298, 0.41), pp(3, 1, 2, 6584, 0.50), pp(3, 1, 3, 6588, 0.48),
    pp(3, 1, 4, 6728, 0.52), pp(3, 1, 6, 6788, 0.39), pp(3, 1, 7, 6788, 0.38), pp(4, 0, 0, 12418, 0.41),
    pp(4, 0, 1, 12436, 0.38), pp(4, 0, 2, 12988, 0.49), pp(4, 0, 3, 13002, 0.47), pp(4, 0, 4, 13272, 0.52),
    pp(4, 0, 5, 13288, 0.49), pp(4, 0, 6, 13416, 0.33), pp(4, 0, 7, 13406, 0.35), pp(4, 1, 0, 12678, 0.42),
    pp(4, 1, 1, 12698, 0.38), pp(4, 1, 2, 13262, 0.49), pp(4, 1, 3, 13276, 0.47), pp(4, 1, 4, 13552, 0.52),
    pp(4, 1, 5, 13568, 0.49), pp(4, 1, 6, 13698, 0.34), pp(4, 1, 7, 13688, 0.35), pp(5, 0, 1, 24886, 0.37),
    pp(5, 0, 3, 26022, 0.45), pp(5, 0, 5, 26592, 0.48), pp(5, 0, 6, 26836, 0.33), pp(5, 0, 7, 26812, 0.35),
    pp(5, 1, 1, 25412, 0.37), pp(5, 1, 3, 26572, 0.45), pp(5, 1, 5, 27152, 0.48), pp(5, 1, 6, 27404, 0.33),
    pp(5, 1, 7, 27376, 0.35),
];
/// The L1 index of each guard interval of [`T2_GI`] (t2profile numbers them as the L1 signalling does).
pub const T2_GI_L1: [usize; 7] = [4, 0, 1, 6, 2, 5, 3];

// ---- DVB-S: EN 300 421 V1.1.2 ----

/// Code rates.
pub const S_CR: [&str; 5] = ["1/2", "2/3", "3/4", "5/6", "7/8"];
/// Table 3: IF loop Eb/N0 for QEF, per useful bit (with the 0.8 dB modem margin).
pub const S_EBN0: [f64; 5] = [4.5, 5.0, 5.5, 6.0, 6.4];
/// Clause 4.4.
pub const S_ROLL_OFF: f64 = 0.35;

// ---- DVB-S2: EN 302 307-1 V1.4.1; DVB-S2X: EN 302 307-2 V1.1.1 ----

/// Modulations.
pub const S2_MOD: [&str; 4] = ["QPSK", "8PSK", "16APSK", "32APSK"];
/// Code rates.
pub const S2_CR: [&str; 11] = ["1/4", "1/3", "2/5", "1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "8/9", "9/10"];
/// Tables 5a (64 800) and 5b (16 200; 9/10 not defined): Kbch [frame][code rate].
pub const S2_KBCH: [[i32; 11]; 2] = [[16008, 21408, 25728, 32208, 38688, 43040, 48408, 51648, 53840, 57472, 58192],
                            [3072, 5232, 6312, 7032, 9552, 10632, 11712, 12432, 13152, 14232, 0]];
/// Table 13: ideal Es/N0 for QEF on AWGN, normal FECFRAME; NAN = no such MODCOD [modulation][code rate].
pub const S2_ESN0: [[f64; 11]; 4] = [
    [-2.35, -1.24, -0.30, 1.00, 2.23, 3.10, 4.03, 4.68, 5.18, 6.20, 6.42],
    [NAN, NAN, NAN, NAN, 5.50, 6.62, 7.91, NAN, 9.35, 10.69, 10.98],
    [NAN, NAN, NAN, NAN, NAN, 8.97, 10.21, 11.03, 11.61, 12.89, 13.13],
    [NAN, NAN, NAN, NAN, NAN, NAN, 12.73, 13.64, 14.28, 15.69, 16.05],
];
/// FEC frames.
pub const S2_FRAME: [&str; 2] = ["Normal (64 800)", "Short (16 200)"];
/// Pilots.
pub const S2_PILOTS: [&str; 2] = ["Off", "On"];
/// Roll-off values of DVB-S2.
pub const S2_ROLL_OFF: [&str; 3] = ["0.35", "0.25", "0.20"];
/// Roll-off values of DVB-S2X.
pub const S2X_ROLL_OFF: [&str; 6] = ["0.35", "0.25", "0.20", "0.15", "0.10", "0.05"];
/// The values of [`S2X_ROLL_OFF`] ([`S2_ROLL_OFF`] is its start).
pub const ROLL_OFF: [f64; 6] = [0.35, 0.25, 0.20, 0.15, 0.10, 0.05];
/// FEC frames of DVB-S2X.
pub const S2X_FRAME: [&str; 4] = ["Normal (64 800)", "Short (16 200)", "VL-SNR set 1", "VL-SNR set 2"];
/// Pilots of DVB-S2X.
pub const S2X_PILOTS: [&str; 3] = ["Off", "On", "In the VL-SNR frame"];
/// The S2X MODCODs.
pub const S2X: [S2xModcod; 64] = [
    mc("QPSK 13/45", 0, 2, 18528, 64800, 0, -2.03), mc("QPSK 9/20", 0, 2, 28968, 64800, 0, 0.22),
    mc("QPSK 11/20", 0, 2, 35448, 64800, 0, 1.45), mc("8APSK 5/9-L", 0, 3, 35808, 64800, 0, 4.73),
    mc("8APSK 26/45-L", 0, 3, 37248, 64800, 0, 5.13), mc("8PSK 23/36", 0, 3, 41208, 64800, 0, 6.12),
    mc("8PSK 25/36", 0, 3, 44808, 64800, 0, 7.02), mc("8PSK 13/18", 0, 3, 46608, 64800, 0, 7.49),
    mc("16APSK 1/2-L", 0, 4, 32208, 64800, 0, 5.97), mc("16APSK 8/15-L", 0, 4, 34368, 64800, 0, 6.55),
    mc("16APSK 5/9-L", 0, 4, 35808, 64800, 0, 6.84), mc("16APSK 26/45", 0, 4, 37248, 64800, 0, 7.51),
    mc("16APSK 3/5", 0, 4, 38688, 64800, 0, 7.80), mc("16APSK 3/5-L", 0, 4, 38688, 64800, 0, 7.41),
    mc("16APSK 28/45", 0, 4, 40128, 64800, 0, 8.10), mc("16APSK 23/36", 0, 4, 41208, 64800, 0, 8.38),
    mc("16APSK 2/3-L", 0, 4, 43008, 64800, 0, 8.43), mc("16APSK 25/36", 0, 4, 44808, 64800, 0, 9.27),
    mc("16APSK 13/18", 0, 4, 46608, 64800, 0, 9.71), mc("16APSK 7/9", 0, 4, 50208, 64800, 0, 10.65),
    mc("16APSK 77/90", 0, 4, 55248, 64800, 0, 11.99), mc("32APSK 2/3-L", 0, 5, 43040, 64800, 0, 11.10),
    mc("32APSK 32/45", 0, 5, 45888, 64800, 0, 11.75), mc("32APSK 11/15", 0, 5, 47328, 64800, 0, 12.17),
    mc("32APSK 7/9", 0, 5, 50208, 64800, 0, 13.05), mc("64APSK 32/45-L", 0, 6, 45888, 64800, 0, 13.98),
    mc("64APSK 11/15", 0, 6, 47328, 64800, 0, 14.81), mc("64APSK 7/9", 0, 6, 50208, 64800, 0, 15.47),
    mc("64APSK 4/5", 0, 6, 51648, 64800, 0, 15.87), mc("64APSK 5/6", 0, 6, 53840, 64800, 0, 16.55),
    mc("128APSK 3/4", 0, 7, 48408, 64800, 0, 17.73), mc("128APSK 7/9", 0, 7, 50208, 64800, 0, 18.53),
    mc("256APSK 29/45-L", 0, 8, 41568, 64800, 0, 16.98), mc("256APSK 2/3-L", 0, 8, 43008, 64800, 0, 17.24),
    mc("256APSK 31/45-L", 0, 8, 44448, 64800, 0, 18.10), mc("256APSK 32/45", 0, 8, 45888, 64800, 0, 18.59),
    mc("256APSK 11/15-L", 0, 8, 47328, 64800, 0, 18.84), mc("256APSK 3/4", 0, 8, 48408, 64800, 0, 19.57),
    mc("QPSK 11/45", 1, 2, 3792, 16200, 0, -2.50), mc("QPSK 4/15", 1, 2, 4152, 16200, 0, -2.24),
    mc("QPSK 14/45", 1, 2, 4872, 16200, 0, -1.46), mc("QPSK 7/15", 1, 2, 7392, 16200, 0, 0.60),
    mc("QPSK 8/15", 1, 2, 8472, 16200, 0, 1.45), mc("QPSK 32/45", 1, 2, 11352, 16200, 0, 3.66),
    mc("8PSK 7/15", 1, 3, 7392, 16200, 0, 3.83), mc("8PSK 8/15", 1, 3, 8472, 16200, 0, 4.71),
    mc("8PSK 26/45", 1, 3, 9192, 16200, 0, 5.52), mc("8PSK 32/45", 1, 3, 11352, 16200, 0, 7.54),
    mc("16APSK 7/15", 1, 4, 7392, 16200, 0, 5.99), mc("16APSK 8/15", 1, 4, 8472, 16200, 0, 6.93),
    mc("16APSK 26/45", 1, 4, 9192, 16200, 0, 7.66), mc("16APSK 3/5", 1, 4, 9552, 16200, 0, 8.10),
    mc("16APSK 32/45", 1, 4, 11352, 16200, 0, 9.81), mc("32APSK 2/3", 1, 5, 10632, 16200, 0, 11.41),
    mc("32APSK 32/45", 1, 5, 11352, 16200, 0, 12.18), mc("QPSK 2/9", 2, 2, 14208, 0, 33282, -2.85),
    mc("BPSK 1/5", 2, 1, 5660, 0, 33282, -6.85), mc("BPSK 11/45", 2, 1, 7740, 0, 33282, -5.50),
    mc("BPSK 1/3", 2, 1, 10620, 0, 33282, -4.00), mc("BPSK-S 1/5", 2, 1, 2512, 0, 33282, -9.90),
    mc("BPSK-S 11/45", 2, 1, 3792, 0, 33282, -8.30), mc("BPSK 1/5", 3, 1, 3072, 0, 16686, -6.10),
    mc("BPSK 4/15", 3, 1, 4152, 0, 16686, -4.90), mc("BPSK 1/3", 3, 1, 5232, 0, 16686, -3.72),
];
/// Constellations of DVB-S2X.
pub const S2X_CONST: [&str; 10] = ["BPSK", "BPSK-S", "QPSK", "8PSK", "8APSK", "16APSK", "32APSK", "64APSK", "128APSK", "256APSK"];
