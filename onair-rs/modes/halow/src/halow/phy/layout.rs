// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow (IEEE 802.11ah, S1G) physical layer: the OFDM layouts of the 1, 2, 4, 8 and 16 MHz channels, the training fields, the
// MCS table, CRC-4, scrambler, BCC (rate 1/2 with 2/3, 3/4, 5/6 puncturing) and its Viterbi decoder, the interleaver, BPSK to 256-QAM
// and the SIG fields of the S1G_1M, S1G_SHORT and S1G_LONG preambles. IEEE 802.11-2020 clause 23 (the 802.11ac VHT PHY clocked down
// by 10: 31.25 kHz tones, 40 us symbols). Port of core/src/halow/halow_phy.cpp, halow_code.cpp and halow_sig.cpp.
//
// One tone grid for every width: tone k is FFT bin k whatever the sample rate, so 1 / 2 / 4 MHz are handled on a 128-point grid at
// 4 Msps, 8 MHz on 256 points at 8 Msps, 16 MHz on 512 points at 16 Msps (two 8 MHz halves around +-128 tones).
//
// As in the C++ (see its README): written from public descriptions without the standard at hand; the 4 / 8 / 16 MHz LTF sequences,
// the SIG bit positions of the short / long preambles, the pilot values and the 2-encoder parsing are unverified against real radios.

use super::*;

pub(super) fn ltf4(k: i32) -> i32 {
    if !(-58..=58).contains(&k) || (-1..=1).contains(&k) {
        return 0;
    }
    if k <= -33 {
        return LTF_NEG[(k + 58) as usize];
    }
    if k == -32 {
        return 1;
    }
    if k <= -6 {
        return LTF_POS[(k + 31) as usize];
    }
    if k <= -2 {
        return [-1, -1, -1, 1][(k + 5) as usize];
    }
    if k <= 5 {
        return [-1, 1, 1, -1][(k - 2) as usize];
    }
    if k <= 31 {
        return LTF_NEG[(k - 6) as usize];
    }
    if k == 32 {
        return 1;
    }
    LTF_POS[(k - 33) as usize]
}

/// Unverified (as in the C++): the 4 MHz sequence inside +-58, the legacy halves repeated beyond.
pub(super) fn ltf8(k: i32) -> i32 {
    let a = k.abs();
    if !(2..=122).contains(&a) {
        return 0;
    }
    if a <= 58 {
        return ltf4(k);
    }
    let s = ((a - 59) % 26) as usize;
    if k > 0 { LTF_POS[s] } else { LTF_NEG[25 - s] }
}

pub(super) fn ltf16(k: i32) -> i32 {
    let c = if k < 0 { -128 } else { 128 };
    ltf8(k - c)
}

pub(super) fn stf2(k: i32) -> i32 {
    match k {
        -24 => 1,
        -20 => -1,
        -16 => 1,
        -12 => -1,
        -8 => -1,
        -4 => 1,
        4 => -1,
        8 => -1,
        12 => 1,
        16 => 1,
        20 => 1,
        24 => 1,
        _ => 0,
    }
}

pub(super) fn used_tone(wi: &WidthInfo, k: i32) -> bool {
    if k == 0 || k.abs() > wi.used_hi {
        return false;
    }
    match wi.w {
        W16 => {
            let t = (k.abs() - 128).abs();
            (2..=122).contains(&t)
        }
        W1 => (1..=13).contains(&k.abs()),
        W2 => (1..=28).contains(&k.abs()),
        _ => k.abs() >= 2,
    }
}

pub(super) fn build_layout(hi: i32, lo: i32, pil: &[i32], lay: &mut Layout, shift: i32) {
    lay.pilot_k.extend(pil.iter().map(|p| p + shift));
    for k in -hi..=hi {
        if k.abs() < lo || pil.contains(&k) {
            continue;
        }
        lay.data_k.push(k + shift);
    }
}

pub(super) const P8: [i32; 8] = [-103, -75, -39, -11, 11, 39, 75, 103];

pub(super) fn make_info(w: usize) -> WidthInfo {
    let mut wi = WidthInfo {
        w,
        n: nfft(w),
        ..WidthInfo::default()
    };
    match w {
        W1 => {
            wi.used_hi = 13;
            build_layout(13, 1, &[-7, 7], &mut wi.data, 0);
            (wi.ncol, wi.nrow) = (6, 4);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (6, 36, 640, 4);
        }
        W2 => {
            wi.used_hi = 28;
            build_layout(28, 1, &[-21, -7, 7, 21], &mut wi.data, 0);
            (wi.ncol, wi.nrow) = (13, 4);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (2, 52, 320, 2);
        }
        W4 => {
            wi.used_hi = 58;
            build_layout(58, 2, &[-53, -25, -11, 11, 25, 53], &mut wi.data, 0);
            (wi.ncol, wi.nrow) = (18, 6);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (2, 52, 320, 2);
        }
        W8 => {
            wi.used_hi = 122;
            build_layout(122, 2, &P8, &mut wi.data, 0);
            (wi.ncol, wi.nrow) = (26, 9);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (2, 52, 640, 2);
        }
        _ => {
            wi.used_hi = 250;
            let (mut lo8, mut hi8) = (Layout::default(), Layout::default());
            build_layout(122, 2, &P8, &mut lo8, -128);
            build_layout(122, 2, &P8, &mut hi8, 128);
            wi.data.data_k = lo8.data_k;
            wi.data.data_k.extend(hi8.data_k);
            wi.data.pilot_k = lo8.pilot_k;
            wi.data.pilot_k.extend(hi8.pilot_k);
            (wi.ncol, wi.nrow) = (26, 18);
            (wi.sig_syms, wi.sig_info_bits, wi.stf_samples, wi.ltf_syms) = (2, 52, 1280, 2);
        }
    }
    wi.data.pilot_k.sort_unstable();
    wi.nsd = wi.data.data_k.len();
    wi.n_used = wi.nsd + wi.data.pilot_k.len();
    if w == W1 {
        wi.sig.push(wi.data.clone());
        (wi.sig_ncbps, wi.sig_ncol, wi.sig_nrow) = (24, 6, 4);
    } else {
        let mut base = Layout::default();
        build_layout(28, 1, &[-21, -7, 7, 21], &mut base, 0);
        let shifts: &[i32] = match w {
            W2 => &[0],
            W4 => &[-32, 32],
            W8 => &[-96, -32, 32, 96],
            _ => &[-224, -160, -96, -32, 32, 96, 160, 224],
        };
        for &s in shifts {
            let l = Layout {
                data_k: base
                    .data_k
                    .iter()
                    .map(|&k| if used_tone(&wi, k + s) { k + s } else { 0 })
                    .collect(),
                pilot_k: base
                    .pilot_k
                    .iter()
                    .filter(|&&k| used_tone(&wi, k + s))
                    .map(|&k| k + s)
                    .collect(),
            };
            wi.sig.push(l);
        }
        (wi.sig_ncbps, wi.sig_ncol, wi.sig_nrow) = (52, 13, 4);
    }
    wi
}

/// The tables of a width (clamped to 1 - 16 MHz).
pub fn info(w: usize) -> &'static WidthInfo {
    static T: OnceLock<Vec<WidthInfo>> = OnceLock::new();
    &T.get_or_init(|| (0..NUM_WIDTHS).map(make_info).collect())[w.min(4)]
}

/// Cached FFT plans.
pub fn fft_plan(n: usize, inverse: bool) -> Arc<dyn Fft<f32>> {
    use std::sync::Mutex;
    static P: OnceLock<Mutex<FftPlanner<f32>>> = OnceLock::new();
    let m = P.get_or_init(|| Mutex::new(FftPlanner::new()));
    let mut p = match m.lock() {
        Ok(g) => g,
        Err(e) => e.into_inner(),
    };
    if inverse {
        p.plan_fft_inverse(n)
    } else {
        p.plan_fft_forward(n)
    }
}

/// Short training field spectrum: the 2 MHz sequence in every 2 MHz of the channel (the 11ac phase rotations are not applied).
pub fn stf_spectrum(w: usize, x: &mut [Complex32]) {
    let n = nfft(w);
    x[..n].iter_mut().for_each(|v| *v = Complex32::default());
    let mut put = |k: i32, v: i32| {
        if v != 0 {
            x[bin(k, n)] = Complex32::new(v as f32, v as f32);
        }
    };
    match w {
        W1 => {
            for k in [-12, -8, -4, 4, 8, 12] {
                put(k, stf2(k));
            }
        }
        W2 => {
            for k in (-24..=24).step_by(4) {
                put(k, stf2(k));
            }
        }
        _ => {
            let centres: &[i32] = match w {
                W4 => &[-32, 32],
                W8 => &[-96, -32, 32, 96],
                _ => &[-224, -160, -96, -32, 32, 96, 160, 224],
            };
            for &c in centres {
                for p in (-24..=24).step_by(4) {
                    if p != 0 {
                        put(c + p, stf2(p));
                    }
                }
            }
        }
    }
}

/// Long training field: +-1 on every used tone of the width.
pub fn ltf_spectrum(w: usize) -> Vec<f32> {
    let n = nfft(w);
    let mut l = vec![0.0f32; n];
    let hi = info(w).used_hi;
    for k in -hi..=hi {
        let v = match w {
            W1 => {
                if k.abs() <= 13 {
                    ltf2(k)
                } else {
                    0
                }
            }
            W2 => ltf2(k),
            W4 => ltf4(k),
            W8 => ltf8(k),
            _ => ltf16(k),
        };
        if v != 0 {
            l[bin(k, n)] = v as f32;
        }
    }
    l
}
