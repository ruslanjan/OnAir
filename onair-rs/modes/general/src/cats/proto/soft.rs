// SPDX-License-Identifier: BSD-2-Clause AND GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// CATS framing and whiskers (port of core/src/cats/cats_proto.cpp and cats_modem.cpp). The LDPC chunk choice and the circulant
// encoder follow libCATS (Cam K. VE3KCN, https://github.com/CamK06/libCATS, BSD-2-Clause: keep this notice, reproduce it in
// binaries; provided "as is" without warranty, see libCATS LICENSE.md); the framing and whisker layout are written from the CATS
// standard and libCATS.

//! The soft decoder, the modulator and the demodulator.

use super::*;

pub(super) fn body_size(len: usize) -> usize {
    let mut t = len + 2;
    let mut i = 0;
    while i < len {
        let dl = pick_code(len - i).k / 8;
        t += dl;
        i += dl;
    }
    t
}

pub(super) fn soft_attempt(x: &[f32], l: usize) -> Option<Packet> {
    // body_size rises with len: find the len whose body is l bytes
    let (mut lo, mut hi) = (3usize, l);
    let mut len = 0;
    while lo <= hi {
        let mid = (lo + hi) / 2;
        let b = body_size(mid);
        if b == l {
            len = mid;
            break;
        }
        if b < l {
            lo = mid + 1;
        } else {
            if mid == 0 {
                break;
            }
            hi = mid - 1;
        }
    }
    if len == 0 {
        return None;
    }
    let nb = l * 8;
    if x.len() < nb {
        return None;
    }
    let a = x[..nb].iter().map(|v| f64::from(v.abs())).sum::<f64>() / nb as f64;
    if a.is_nan() || a <= 0.0 {
        return None;
    }
    let v = (x[..nb]
        .iter()
        .map(|v| (f64::from(v.abs()) - a).powi(2))
        .sum::<f64>()
        / nb as f64)
        .max(0.04 * a * a);
    let mut d = vec![0f32; nb]; // deinterleaved LLRs, positive = bit 1
    let mut k = 0;
    for i in 0..32 {
        let mut j = i;
        while j < nb {
            d[j] = (2.0 * a * f64::from(x[k]) / v).clamp(-20.0, 20.0) as f32;
            j += 32;
            k += 1;
        }
    }
    let mut data = vec![0u8; len];
    let mut i = 0;
    while i < len {
        let rem = len - i;
        let c = pick_code(rem);
        let dl = c.k / 8;
        if len + i + dl > l - 2 {
            return None;
        }
        let (_, n_tot) = ldpc::dims(c.id);
        let mut inp = vec![0f32; n_tot];
        for j in 0..dl * 8 {
            inp[j] = if j / 8 < rem {
                d[(i + j / 8) * 8 + j % 8]
            } else if (0xAA >> (7 - j % 8)) & 1 != 0 {
                30.0
            } else {
                -30.0
            };
        }
        for j in 0..dl * 8 {
            inp[dl * 8 + j] = d[(len + i) * 8 + j];
        }
        let (dec, _) = ldpc::decode(c.id, &inp, 60);
        let n = rem.min(dl);
        data[i..i + n].copy_from_slice(&dec[..n]);
        i += dl;
    }
    whiten(&mut data);
    let want = u16::from_le_bytes([data[len - 2], data[len - 1]]);
    if crc16(&data[..len - 2]) != want {
        return None;
    }
    let mut out = Packet::default();
    parse_whiskers(&data[..len - 2], &mut out).then_some(out)
}

/// Soft decoding from the symbol values after the sync word (positive = 1): the length (the weakest length bits flipped in turn)
/// and the body through the LDPC decoders.
pub fn decode_soft(x: &[f32]) -> Option<Packet> {
    if x.len() < 16 + 8 * 5 {
        return None;
    }
    let len_of = |flip: Option<usize>| {
        let mut l = 0usize;
        for b in 0..16 {
            let mut bit = x[b] > 0.0;
            if Some(b) == flip {
                bit = !bit;
            }
            if bit {
                l |= 1 << ((b / 8) * 8 + (7 - b % 8));
            }
        }
        l
    };
    let mut order: Vec<usize> = (0..16).collect();
    order.sort_by(|&a, &b| x[a].abs().total_cmp(&x[b].abs()));
    for t in 0..4 {
        let l = len_of(if t == 0 { None } else { Some(order[t - 1]) });
        if !(5..=MAX_LEN * 2 + 4).contains(&l) || 16 + l * 8 > x.len() {
            continue;
        }
        if let Some(p) = soft_attempt(&x[16..], l) {
            return Some(p);
        }
    }
    None
}

/// 2-FSK at `fs` (bit 1 = upper tone), four symbols of silence after.
pub fn modulate(frame: &[u8], fs: f64, offset_hz: f64) -> Vec<Complex32> {
    let sps = (fs / BAUD).round() as usize;
    let mut iq = Vec::with_capacity(frame.len() * 8 * sps + 4 * sps);
    let mut ph = 0.0f64;
    for b in 0..frame.len() * 8 {
        let bit = get_bit(frame, b);
        let w = 2.0 * PI * (offset_hz + if bit { DEVIATION_HZ } else { -DEVIATION_HZ }) / fs;
        for _ in 0..sps {
            ph = (ph + w).rem_euclid(2.0 * PI);
            iq.push(Complex32::from_polar(1.0, ph as f32));
        }
    }
    iq.extend(std::iter::repeat_n(Complex32::default(), 4 * sps));
    iq
}

/// Finds and decodes the packets in `iq` (each timing phase, the 40-bit preamble tail + sync word; soft decoding when the hard
/// one fails). Returns (sample index, packet), in time order, one per packet.
pub fn demodulate(iq: &[Complex32], fs: f64) -> Vec<(usize, Packet)> {
    let sps = (fs / BAUD).round() as usize;
    if sps < 4 || iq.len() < sps * 100 {
        return Vec::new();
    }
    let mut acc = vec![0f32; iq.len() + 1];
    for i in 1..iq.len() {
        let d = (iq[i] * iq[i - 1].conj()).arg();
        acc[i + 1] = acc[i] + if d.is_finite() { d } else { 0.0 };
    }
    const PAT: u64 = 0x55_ABCD_EF12;
    let mut found: Vec<(usize, Packet)> = Vec::new();
    for off in 0..sps {
        let nsym = (iq.len() - off) / sps;
        if nsym == 0 {
            continue;
        }
        let s: Vec<f32> = (0..nsym)
            .map(|k| acc[off + (k + 1) * sps] - acc[off + k * sps])
            .collect();
        let mean = s.iter().map(|&v| f64::from(v)).sum::<f64>() / nsym as f64;
        let mean = mean as f32; // the carrier offset; the alternating preamble keeps a burst unbiased
        let mut reg = 0u64;
        let byte_at = |q: usize| (0..8).fold(0u8, |b, i| (b << 1) | u8::from(s[q + i] > mean));
        for k in 0..nsym {
            reg = ((reg << 1) | u64::from(s[k] > mean)) & 0xFF_FFFF_FFFF;
            if k + 17 >= nsym {
                continue;
            }
            let diff = reg ^ PAT;
            if diff.count_ones() > 2 {
                continue; // up to 2 wrong bits in the sync word
            }
            let p = k + 1;
            let l = usize::from(byte_at(p)) | (usize::from(byte_at(p + 8)) << 8);
            if (5..=MAX_LEN * 2 + 4).contains(&l) && p + 16 + l * 8 <= nsym {
                let body: Vec<u8> = (0..l).map(|i| byte_at(p + 16 + i * 8)).collect();
                if let Some(pk) = decode_body(&body) {
                    found.push((off + k * sps, pk));
                    continue;
                }
            }
            let x: Vec<f32> = s[p..].iter().map(|&v| v - mean).collect();
            if let Some(pk) = decode_soft(&x) {
                found.push((off + k * sps, pk));
            }
        }
    }
    // the same frame is seen at neighbouring timing phases: one per 10 ms
    let mut uniq: Vec<(usize, Packet)> = Vec::new();
    for f in found {
        if !uniq
            .iter()
            .any(|u| u.0.abs_diff(f.0) < (fs * 0.01) as usize && u.1.callsign == f.1.callsign)
        {
            uniq.push(f);
        }
    }
    uniq.sort_by_key(|u| u.0);
    uniq
}
