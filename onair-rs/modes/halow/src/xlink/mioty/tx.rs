// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// mioty uplink (ETSI TS 103 357 V1.1.1, TS-UNB, UL-ULP mode, standard TSMA mode, 2 380.371 Hz carrier spacing): a radio frame
// is split into 24 core radio-bursts (plus one extension burst per payload byte beyond 20) of 36 MSK symbols at
// 2 380.371 sym/s, spread over time and 24 carriers by a TSMA pattern.
//
// Receive chain: pilot search over the whole 100 kHz channel (FFT of each 12-symbol window against the pilot), a pattern
// search that fits the 17 uplink TSMA patterns to the bursts found, coherent demodulation of every burst of the fitted pattern,
// de-interleaving (clause 6.4.4.6), rate 1/3 K = 7 Viterbi, PN9 de-whitening, header and payload CRC-8, then the extension
// frame. MAC fields of the fixed MAC mode are shown; the MAC payload is encrypted with the network key and stays encrypted.
// Not implemented: the downlink, the sync burst, UL-ER mode, the narrow and wide TSMA modes. Port of core/src/xlink/mioty.cpp
// (with its marked choices where the specification is open: MAC header bit 0 = LSB, the extension LFSR shifting right, the
// code's tap order as in 802.11).

use super::*;

/// MAC fields of the fixed MAC mode (clause 6.3.2.2).
pub fn describe_mpdu(m: &[u8]) -> String {
    if m.len() < 10 {
        return "too short for the fixed MAC mode".into();
    }
    let h = m[0];
    let (mpf, full, attach) = (h >> 1 & 1 != 0, h >> 5 & 1 != 0, h >> 6 & 1 != 0);
    let na = if full { 8 } else { 2 };
    if m.len() < 1 + na + 3 + 4 {
        return "too short for the fixed MAC mode".into();
    }
    let addr = hex_compact(&m[1..1 + na]);
    let mut i = 1 + na;
    let cnt = u32::from(m[i]) << 16 | u32::from(m[i + 1]) << 8 | u32::from(m[i + 2]);
    i += 3;
    if mpf && i < m.len() {
        i += 1;
    }
    let pay = m.len() as i64 - i as i64 - 4;
    format!(
        "{} {addr}, counter {cnt}, {} payload bytes {}{}{}{}",
        if full { "EUI-64" } else { "short address" },
        pay.max(0),
        if attach {
            "(attach, unencrypted)"
        } else {
            "(encrypted)"
        },
        if h >> 2 & 1 != 0 { ", control" } else { "" },
        if h >> 3 & 1 != 0 {
            ", response wanted"
        } else {
            ""
        },
        if h >> 7 & 1 != 0 { ", ACK" } else { "" }
    )
}

/// Adds one uplink frame (test signal): burst 0's pilot centre at `start`, carrier 0 at `f0`.
pub fn add_frame(
    buf: &mut [Complex32],
    mpdu: &[u8],
    pattern: usize,
    fs: f64,
    f0: f64,
    start: i64,
    mmode: u32,
) {
    let (mut u, hc, pc) = phy_payload(mpdu, mmode);
    whiten(&mut u);
    u.extend([0; 6]);
    let c = encode(&u);
    let n = c.len();
    let se = (n - 576) / 24;
    let pl = placement(n);
    let mut bits = vec![[0u8; BURST_SYMS]; 24 + se];
    for j in 0..n {
        bits[pl[j].s][pl[j].m] = c[j];
    }
    for (s, b) in bits.iter_mut().enumerate() {
        for k in 0..12 {
            b[12 + k] = if s < 24 { PILOT_CORE[k] } else { PILOT_EXT[k] };
        }
    }
    let sc = schedule(pattern, se, hc, pc);
    let t = fs / SYM_RATE;
    for (s, b) in sc.iter().enumerate() {
        let tc = start as f64 + b.t * t;
        let f = f0 + f64::from(b.carrier) * CARRIER_STEP;
        let a = (tc - 19.0 * t).floor().max(0.0) as usize;
        let z = ((tc + 19.0 * t).ceil().max(0.0) as usize).min(buf.len());
        for i in a..z {
            let mut v = Complex32::default();
            for nn in 0..BURST_SYMS {
                let tn = tc + (nn as f64 + 0.5 - 18.0) * t;
                let d = (i as f64 - tn) / t;
                if d.abs() < 1.0 {
                    v += symbol_of(bits[s][nn], nn) * (PI * d / 2.0).cos() as f32;
                }
            }
            let ph = 2.0 * PI * f * i as f64 / fs;
            buf[i] += v * Complex32::new(ph.cos() as f32, ph.sin() as f32);
        }
    }
}
