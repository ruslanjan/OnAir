// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HFDL layers above `rust/rusty_air_sdr_hfdl` (C++ `hfdl_proto.cpp`): the PSK maps (liquid-dsp's Gray labels as dumphfdl
//! demodulates them: QPSK on the axes), the symbols of a burst and the reverse of the bit layers, and the PDU builders
//! of the test signal (squitter, logon, performance and frequency data, ACARS, MPDUs).
//!
//! Facts from ARINC 635 / ICAO Doc 9741 as dumphfdl (szpajder, GPL) implements them, read for reference, not copied:
//! 1800 symbols/s, carrier 1440 Hz above the dial; prekey 448 symbols, A1 A2 (127 each), M1 (127), M2 (15), 9 training
//! blocks of 15, then per data block 30 data symbols and a 15-symbol probe.

use num_complex::Complex32;
use rusty_air_sdr_hfdl::phy;
use std::f32::consts::PI;
use std::sync::LazyLock;

pub const BAUD: f64 = 1800.0;
pub const CARRIER_HZ: f64 = 1440.0;
pub const PREKEY: usize = 448;
pub const A_LEN: usize = 127;
pub const M1_LEN: usize = 127;
pub const T_LEN: usize = 15;
pub const TRAIN: usize = 9;
pub const DATA_LEN: usize = 30;
pub const BLOCK_LEN: usize = 45;
pub const PRE_LEN: usize = phy::PRE_LEN;
pub const FRAME_SEC: f64 = 32.0;
pub const SLOT_SEC: f64 = 32.0 / 13.0;
pub const RRC_ALPHA: f64 = 0.35;

/// v (first bit sent in bit 0) to the phase index k of k 360 / M degrees: the first bit is the MSB of the Gray label.
fn psk_phase(bps: usize, v: usize) -> usize {
    let mut g = 0;
    for q in 0..bps {
        g |= ((v >> q) & 1) << (bps - 1 - q);
    }
    let mut k = g;
    k ^= k >> 1;
    k ^= k >> 2;
    k & ((1 << bps) - 1)
}
fn psk_label(bps: usize, k: usize) -> usize {
    let g = k ^ (k >> 1);
    let mut v = 0;
    for q in 0..bps {
        v |= ((g >> (bps - 1 - q)) & 1) << q;
    }
    v
}

static PSK: LazyLock<[[Complex32; 8]; 4]> = LazyLock::new(|| {
    let mut t = [[Complex32::default(); 8]; 4];
    t[1][0] = Complex32::new(1.0, 0.0);
    t[1][1] = Complex32::new(-1.0, 0.0);
    for bps in 2..=3 {
        for v in 0..(1 << bps) {
            let ph = 2.0 * PI * psk_phase(bps, v) as f32 / (1 << bps) as f32;
            t[bps][v] = Complex32::new(ph.cos(), ph.sin());
        }
    }
    t
});

/// The point of `v` (bits_per_sym 1 .. 3).
pub fn psk(bps: usize, v: usize) -> Complex32 {
    PSK[bps.clamp(1, 3)][v & ((1 << bps.clamp(1, 3)) - 1)]
}

/// The nearest `v`.
pub fn decide(bps: usize, y: Complex32) -> usize {
    if bps <= 1 {
        return (y.re < 0.0) as usize;
    }
    let m = 1i32 << bps;
    let k = (y.im.atan2(y.re) / (2.0 * PI / m as f32)).round() as i32;
    psk_label(bps, k.rem_euclid(m) as usize)
}

/// Soft bits (positive = 0) of a received symbol, `bps` values into `out`.
pub fn soft_bits(bps: usize, y: Complex32, scale: f32, out: &mut [f32]) {
    if bps <= 1 {
        out[0] = y.re * scale;
        return;
    }
    let m = 1 << bps;
    let mut d = [0f32; 8];
    for v in 0..m {
        d[v] = (y - psk(bps, v)).norm_sqr();
    }
    for b in 0..bps {
        let (mut m0, mut m1) = (1e30f32, 1e30f32);
        for v in 0..m {
            if (v >> b) & 1 != 0 {
                m1 = m1.min(d[v]);
            } else {
                m0 = m0.min(d[v]);
            }
        }
        out[b] = (m1 - m0) * scale * 0.5;
    }
}

/// The 531 known symbols of rate `m1`, +-1.
pub fn preamble(m1: usize) -> &'static [i8; PRE_LEN] {
    static P: LazyLock<[[i8; PRE_LEN]; 8]> = LazyLock::new(|| {
        let mut t = [[0i8; PRE_LEN]; 8];
        for (m, row) in t.iter_mut().enumerate() {
            phy::preamble_ref(m as i32, row);
        }
        t
    });
    &P[m1 & 7]
}

/// The interleaver of rate `m1` (`out[j]` = channel position of decoder bit j).
pub fn interleaver(m1: usize) -> &'static [i32] {
    static I: LazyLock<Vec<Vec<i32>>> = LazyLock::new(|| {
        (0..8)
            .map(|m| {
                let n = phy::coded_bits(m) as usize;
                let mut v = vec![0i32; 2 * n];
                phy::interleave(m, &mut v);
                v.truncate(n);
                v
            })
            .collect()
    });
    &I[m1 & 7]
}

/// Scrambler signs of `n` data symbols.
pub fn scrambler(n: usize) -> Vec<i8> {
    let mut v = vec![0i8; n];
    phy::scrambler_signs(&mut v);
    v
}

/// The complex symbols of one burst (prekey included), unit amplitude; the PDU is cut at what the rate carries.
pub fn burst_symbols(m1: usize, pdu: &[u8]) -> Vec<Complex32> {
    let r = phy::rate(m1 as i32);
    let n = phy::coded_bits(m1 as i32) as usize;
    let info = n / if r.quarter != 0 { 4 } else { 2 };
    let mut bits = vec![0u8; info];
    let oct = pdu.len().min(phy::payload_octets(m1 as i32) as usize);
    for i in 0..oct {
        for b in 0..8 {
            bits[i * 8 + b] = (pdu[i] >> b) & 1;
        }
    }
    let mut c = vec![0u8; 2 * info];
    phy::conv_encode(&bits, &mut c);
    if r.quarter != 0 {
        c = c.iter().flat_map(|&x| [x, x]).collect();
    }
    let pos = interleaver(m1);
    let mut chan = vec![0u8; n];
    for j in 0..n {
        chan[pos[j] as usize] = c[j];
    }
    let bps = r.bits_per_sym as usize;
    let mut s = Vec::with_capacity(PREKEY + phy::burst_syms(m1 as i32) as usize);
    for k in 0..PREKEY {
        s.push(Complex32::new(phy::T[k % T_LEN] as f32, 0.0));
    }
    s.extend(preamble(m1).iter().map(|&v| Complex32::new(v as f32, 0.0)));
    let nd = r.blocks as usize * DATA_LEN;
    let scr = scrambler(nd);
    let mut di = 0;
    for _ in 0..r.blocks {
        for _ in 0..DATA_LEN {
            let mut v = 0;
            for q in 0..bps {
                v |= (chan[di * bps + q] as usize) << q;
            }
            s.push(psk(bps, v) * scr[di] as f32);
            di += 1;
        }
        s.extend(phy::T.iter().map(|&t| Complex32::new(t as f32, 0.0)));
    }
    s
}

/// The reverse of the bit layers: data-symbol soft bits (channel order, positive = 0) to octets.
pub fn decode_soft(m1: usize, chan: &[f32]) -> Vec<u8> {
    let r = phy::rate(m1 as i32);
    let n = phy::coded_bits(m1 as i32) as usize;
    let pos = interleaver(m1);
    let mut d: Vec<f32> = (0..n)
        .map(|j| chan.get(pos[j] as usize).copied().unwrap_or(0.0))
        .collect();
    if r.quarter != 0 {
        d = (0..n / 2).map(|j| d[2 * j] + d[2 * j + 1]).collect();
    }
    let info = d.len() / 2;
    let mut bits = vec![0u8; info];
    let mut surv = vec![0u64; info];
    phy::viterbi(&d, info, &mut bits, &mut surv);
    let mut o = vec![0u8; phy::payload_octets(m1 as i32) as usize];
    for (i, oc) in o.iter_mut().enumerate() {
        for b in 0..8 {
            *oc |= bits[i * 8 + b] << b;
        }
    }
    o
}

// ---------------------------------------------------------------- builders (test signal)

/// One other ground station in a squitter or a frequency data report.
#[derive(Clone, Copy, Debug, Default)]
pub struct GsMask {
    pub id: u8,
    pub utc: bool,
    pub mask: u32,
}

/// A squitter.
#[derive(Clone, Copy, Debug)]
pub struct Squitter {
    pub gs_id: u8,
    pub utc: bool,
    pub frame_index: u16,
    pub mask: u32,
    pub systable: u16,
    pub other: [GsMask; 2],
}

fn fcs_push(o: &mut Vec<u8>) {
    let f = phy::fcs(o);
    o.push(f as u8);
    o.push((f >> 8) as u8);
}

/// The 66-octet SPDU.
pub fn spdu(s: &Squitter) -> Vec<u8> {
    let mut b = vec![0u8; 64];
    b[0] = 0x20;
    b[1] = (s.gs_id & 0x7F) | if s.utc { 0x80 } else { 0 };
    b[2] = s.frame_index as u8;
    b[3] = ((s.frame_index >> 8) & 0xF) as u8;
    b[53] = s.systable as u8;
    b[54] = (((s.systable >> 8) & 0xF) as u8) | (((s.mask & 0xF) as u8) << 4);
    b[55] = (s.mask >> 4) as u8;
    b[56] = (s.mask >> 12) as u8;
    let (a, c) = (s.other[0], s.other[1]);
    b[57] = (a.id & 0x7F) | if a.utc { 0x80 } else { 0 };
    b[58] = a.mask as u8;
    b[59] = (a.mask >> 8) as u8;
    b[60] = (((a.mask >> 16) & 0xF) as u8) | ((c.id & 0xF) << 4);
    b[61] = ((c.id >> 4) & 7) | if c.utc { 8 } else { 0 } | (((c.mask & 0xF) as u8) << 4);
    b[62] = (c.mask >> 4) as u8;
    b[63] = (c.mask >> 12) as u8;
    fcs_push(&mut b);
    b
}

/// An LPDU: type, body, FCS.
pub fn lpdu(kind: u8, body: &[u8]) -> Vec<u8> {
    let mut o = vec![kind];
    o.extend_from_slice(body);
    fcs_push(&mut o);
    o
}

/// ICAO octets go on the air bit-reversed.
fn icao_wire(icao: u32) -> [u8; 3] {
    [
        ((icao >> 16) as u8).reverse_bits(),
        ((icao >> 8) as u8).reverse_bits(),
        (icao as u8).reverse_bits(),
    ]
}

pub fn logon_request(icao: u32) -> Vec<u8> {
    lpdu(0x8F, &icao_wire(icao))
}
pub fn logon_confirm(icao: u32, ac_id: u8) -> Vec<u8> {
    let mut b = icao_wire(icao).to_vec();
    b.extend([ac_id, 0, 0, 0]);
    lpdu(0x9F, &b)
}
pub fn unnumbered(hfnpdu: &[u8]) -> Vec<u8> {
    lpdu(0x0D, hfnpdu)
}

fn coord_raw(deg: f64) -> u32 {
    ((deg * 524288.0 / 180.0).round() as i32).clamp(-524288, 524287) as u32 & 0xFFFFF
}
fn put_pos_time(o: &mut Vec<u8>, flight: &str, lat: f64, lon: f64, utc_sec: i32) {
    let f = flight.as_bytes();
    for i in 0..6 {
        o.push(f.get(i).copied().unwrap_or(b' '));
    }
    let (la, lo) = (coord_raw(lat), coord_raw(lon));
    o.extend([
        la as u8,
        (la >> 8) as u8,
        (((la >> 16) & 0xF) | ((lo & 0xF) << 4)) as u8,
        (lo >> 4) as u8,
        (lo >> 12) as u8,
    ]);
    let t2 = utc_sec.max(0) / 2;
    o.extend([t2 as u8, (t2 >> 8) as u8]);
}

/// Performance data HFNPDU (FF D1) with a position.
pub fn perf_data(
    flight: &str,
    lat: f64,
    lon: f64,
    utc_sec: i32,
    gs_id: u8,
    freq_id: u8,
) -> Vec<u8> {
    let mut o = vec![0xFF, 0xD1];
    put_pos_time(&mut o, flight, lat, lon, utc_sec);
    o.extend([2, 1, gs_id & 0x7F, freq_id]);
    o.resize(47, 0);
    o[27] = 3;
    o[35] = 12;
    o
}

/// Frequency data HFNPDU (FF D5) with a position and the stations heard.
pub fn freq_data(flight: &str, lat: f64, lon: f64, utc_sec: i32, heard: &[GsMask]) -> Vec<u8> {
    let mut o = vec![0xFF, 0xD5];
    put_pos_time(&mut o, flight, lat, lon, utc_sec);
    for h in heard.iter().take(6) {
        let m = h.mask;
        o.extend([
            h.id & 0x7F,
            m as u8,
            (m >> 8) as u8,
            (((m >> 16) & 0xF) | ((m & 0xF) << 4)) as u8,
            (m >> 4) as u8,
            (m >> 12) as u8,
        ]);
    }
    o
}

fn with_parity(c: u8) -> u8 {
    let c = c & 0x7F;
    if c.count_ones().is_multiple_of(2) {
        c | 0x80
    } else {
        c
    }
}

/// An ACARS block as ARINC 618 sends it, from SOH to DEL (odd parity, CRC-16 KERMIT low octet first).
pub fn acars_block(reg: &str, label: &str, block_id: u8, text: &str) -> Vec<u8> {
    let mut blk = vec![with_parity(b'2')];
    let r = reg.as_bytes();
    let r = &r[..r.len().min(7)];
    for _ in r.len()..7 {
        blk.push(with_parity(b'.'));
    }
    blk.extend(r.iter().map(|&c| with_parity(c)));
    blk.push(with_parity(0x15));
    let l = label.as_bytes();
    blk.push(with_parity(l.first().copied().unwrap_or(b'H')));
    blk.push(with_parity(l.get(1).copied().unwrap_or(b'1')));
    blk.push(with_parity(block_id));
    if !text.is_empty() {
        blk.push(0x02);
        blk.extend(text.bytes().take(220).map(with_parity));
    }
    blk.push(0x83);
    let crc = rusty_air_sdr_acars::crc::crc(&blk, 0);
    let mut out = vec![0x01];
    out.extend(blk);
    out.extend([crc as u8, (crc >> 8) as u8, 0x7F]);
    out
}

/// An ACARS HFNPDU (FF FF and the block).
pub fn acars_hfnpdu(reg: &str, label: &str, block_id: u8, text: &str) -> Vec<u8> {
    let mut o = vec![0xFF, 0xFF];
    o.extend(acars_block(reg, label, block_id, text));
    o
}

/// A downlink MPDU from aircraft `ac_id` with its LPDUs.
pub fn mpdu_down(gs_id: u8, ac_id: u8, l: &[Vec<u8>]) -> Vec<u8> {
    let mut o = vec![
        0x03 | (((l.len() & 0xF) as u8) << 2),
        gs_id & 0x7F,
        ac_id,
        0,
        0,
        0,
    ];
    o.extend(l.iter().map(|x| (x.len() - 1) as u8));
    fcs_push(&mut o);
    for x in l {
        o.extend_from_slice(x);
    }
    o
}

/// An uplink MPDU to one aircraft.
pub fn mpdu_up(gs_id: u8, ac_id: u8, l: &[Vec<u8>]) -> Vec<u8> {
    let mut o = vec![0x01, gs_id & 0x7F, ac_id, ((l.len() & 0xF) as u8) << 4];
    o.extend(l.iter().map(|x| (x.len() - 1) as u8));
    fcs_push(&mut o);
    for x in l {
        o.extend_from_slice(x);
    }
    o
}
