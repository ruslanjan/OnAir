// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LR-FHSS framing, convolutional codes, hop sequence and the test-signal modulator. Port of core/src/lrfhss/lrfhss_proto.cpp.
//
// The frame layout, CRCs, whitening, convolutional tables, puncturing, interleavers, header layout and hop-sequence generator
// follow Semtech's published transmit-side driver (lr_fhss_mac.c, sx126x_lr_fhss.c; The Clear BSD License, Copyright Semtech
// Corporation 2021). RustyAirSDR's code re-implements them and adds the receive side.
//
// GMSK (BT 1) at 488.28125 bit/s; a header hop is 114 symbols (2 guard bits, 40 + 40 coded header bits around the sync word
// 0x2C0F7995), payload hops 48 coded bits + 2 guard bits; header replicas 1 - 4; coding rate 1/3, 2/3, 1/2, 5/6; hop grid
// 3.90625 or 25.390625 kHz. The pause between hops (6.8 ms) is RustyAirSDR's reading, not in that source.

use super::*;

/// Transmit settings of the test signal.
#[derive(Clone, Debug)]
pub struct Params {
    pub cr: u8,
    pub grid: u8,
    pub ocw_khz: f64,
    pub headers: usize,
    pub seq_id: u32,
    pub device_offset: i32,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            cr: 0,
            grid: 0,
            ocw_khz: 137.0,
            headers: 3,
            seq_id: 0,
            device_offset: 0,
        }
    }
}

pub fn packet_seconds(p: &Params, len: usize) -> f64 {
    let nf = fragment_count(len, p.cr);
    let h = p.headers.clamp(1, 4);
    ((h * HDR_SYMS + payload_symbols(len, p.cr)) as f64 + (h + nf) as f64 * GAP_SYMS) / SYM_RATE
}

/// One packet added into `buf` (rate `fs`) from sample `start`: GMSK BT 1, each hop on its carrier.
pub fn add_packet(
    buf: &mut [Complex32],
    fs: f64,
    start: f64,
    p: &Params,
    phy: &[u8],
    cfo_hz: f64,
    amp: f32,
    ppm: f64,
) {
    let bw = ocw_to_bw(p.ocw_khz);
    let nf = fragment_count(phy.len(), p.cr);
    let hh = p.headers.clamp(1, 4);
    let n_grid = channel_count(bw, p.grid);
    let seq = p.seq_id % hop_sequence_count(bw, p.grid);
    let pos4 = hop_channels(bw, p.grid, seq, 4 + nf);
    let pay = encode_payload(phy, p.cr);
    let sps = fs / (SYM_RATE * (1.0 + ppm * 1e-6));
    let sg = 2f64.ln().sqrt() / (2.0 * PI) * 32.0;
    let pad = 15i64;
    let mut pulse: Vec<f64> = (0..32 + 2 * pad)
        .map(|i| {
            (0..32)
                .map(|j| (-((i - pad - j) as f64).powi(2) / (2.0 * sg * sg)).exp())
                .sum()
        })
        .collect();
    let ps: f64 = pulse.iter().sum();
    pulse.iter_mut().for_each(|v| *v *= 32.0 / ps);
    let mut pos = start;
    let mut ph = 0.0;
    let mut pay_pos = 0;
    for hop in 0..hh + nf {
        let (bits, pos_idx) = if hop < hh {
            let h = Header {
                len: phy.len(),
                cr: p.cr,
                grid: p.grid,
                hop: true,
                bw,
                seq_id: seq,
                idx: (hh - 1 - hop) as u8,
            };
            (encode_header_bits(&h), 3 - h.idx as usize)
        } else {
            let ns = fragment_symbols(hop - hh, phy.len(), p.cr);
            let b = pay[pay_pos..(pay_pos + ns).min(pay.len())].to_vec();
            pay_pos += ns;
            (b, 4 + hop - hh)
        };
        let ns = bits.len();
        let pw = pulse.len();
        let mut f = vec![0f64; ns * 32 + pw + 64];
        for (k, &b) in bits.iter().enumerate() {
            let a = if b != 0 { 1.0 } else { -1.0 };
            for i in 0..pw {
                f[k * 32 + i] += a * pulse[i] * (SYM_RATE / 4.0);
            }
        }
        let mut fc = hop_offset_hz(p.grid, n_grid, pos4[pos_idx], p.device_offset) + cfo_hz;
        if hop < hh && (hh - hop).is_multiple_of(2) {
            fc += 244.140625;
        }
        let n0 = pos.round() as i64;
        let n1 = (pos + ns as f64 * sps).round() as i64;
        let ramp = (fs * 1e-4).max(8.0) as i64;
        for n in n0..n1 {
            if n < 0 || n >= buf.len() as i64 {
                continue;
            }
            let fi = ((n - n0) as f64 / sps * 32.0 + pad as f64).clamp(0.0, f.len() as f64 - 2.0);
            let i0 = fi as usize;
            let fd = f[i0] * (1.0 - (fi - i0 as f64)) + f[i0 + 1] * (fi - i0 as f64);
            ph += 2.0 * PI * (fc + fd) / fs;
            let mut e = 1.0;
            if n - n0 < ramp {
                e = 0.5 - 0.5 * (PI * (n - n0) as f64 / ramp as f64).cos();
            }
            if n1 - n < ramp {
                e = f64::min(e, 0.5 - 0.5 * (PI * (n1 - n) as f64 / ramp as f64).cos());
            }
            buf[n as usize] += Complex32::new(
                (ph.cos() * amp as f64 * e) as f32,
                (ph.sin() * amp as f64 * e) as f32,
            );
        }
        pos += (ns as f64 + GAP_SYMS) * sps;
    }
}
