// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Facts from rs1729/RS demod/mod/dfm09mod.c (cross-checked with einergehtnochrein/ra-firmware src/dfm/dfmgps.c):
// 2500 symbols/s Manchester (pair 10 = 0, 01 = 1; DFM-06 the opposite), 1250 bit/s. A frame is 280 bits: header 0x45CF,
// a configuration block of 7 Hamming(8,4) codewords and two data blocks of 13, each block interleaved (bit j of codeword i at
// L*j+i). Data block: 48 bits and a 4-bit id (0..8). Position mode from id 0: 2 (ellipsoid height + geoid difference in id 5),
// 3 and 4 (mean sea level). Id 8: date, time and the number of satellites. Configuration: 4-bit channel and a 24 bit float;
// channels 0..4 are the thermistor measurement (Epcos B57540G0502 polyfit), the battery in channel 5, the serial number in the
// last channel (two 16 bit halves for DFM-09/17, 6 hex digits for DFM-06).
// Not in the sources: humidity and pressure of the DFM-09P / 17P, burst / kill timers.

use super::*;

impl BitDecoder for Dfm {
    fn typ(&self) -> &'static str {
        "DFM"
    }
    fn symbol_rate(&self) -> f64 {
        2500.0
    }
    fn narrow(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        *self = Dfm::new();
    }
    fn push(&mut self, sym: &[u8], _soft: Option<&[f32]>, t: f64, out: &mut Vec<Fix>) {
        self.ss.feed(sym);
        if !self.ss.pend.is_empty() {
            let mut pend = std::mem::take(&mut self.ss.pend);
            pend.sort_by_key(|c| c.start);
            let mut keep = Vec::new();
            for c in pend {
                if c.start < self.ss.good_end {
                    continue;
                }
                if self.ss.total < c.start + FRAME_SYMS {
                    keep.push(c);
                    continue;
                }
                if self.frame(c.start, c.inv, t, out) {
                    self.ss.good_end = c.start + FRAME_SYMS;
                }
            }
            self.ss.pend = keep;
        }
        self.ss.trim();
    }
}

pub(super) fn variant_of(v: i32) -> Variant {
    match v {
        6 => Variant {
            id: 6,
            sn_ch: 6,
            nch: 7,
            mode: 2,
            rf: 220e3,
            rs: 10e3,
        },
        17 => Variant {
            id: 17,
            sn_ch: 0xB,
            nch: 12,
            mode: 3,
            rf: 332e3,
            rs: 20e3,
        },
        _ => Variant {
            id: 9,
            sn_ch: 0xA,
            nch: 11,
            mode: 2,
            rf: 220e3,
            rs: 20e3,
        },
    }
}

/// The serial number a DFM test frame carries for `s` (the decoder reports it in decimal, DFM-06 in hex).
pub fn serial_number(s: &str, variant: i32) -> u32 {
    if variant == 6 {
        if !s.is_empty()
            && s.len() <= 6
            && let Ok(v) = u32::from_str_radix(s, 16)
            && v != 0
        {
            return v;
        }
    } else if !s.is_empty()
        && s.len() <= 9
        && s.bytes().all(|c| c.is_ascii_digit())
        && let Ok(v) = s.parse::<u32>()
        && v != 0
    {
        return v;
    }
    let h = fnv(s);
    if variant == 6 {
        0x100000 + (h & 0x7FFFFF)
    } else {
        20_000_000 + h % 9_000_000
    }
}

pub(super) fn pack_meas(f: f64, dfm06: bool) -> u32 {
    let f = f.max(0.0);
    if dfm06 {
        ((f / 16.0).round().min(65535.0) as u32) << 4
    } else {
        f.round().min(1048575.0) as u32
    }
}

pub(super) fn conf_bits(v: &Variant, t: &Truth, ch: u32, cycle: i64, b: &mut [u8]) {
    let is6 = v.id == 6;
    let g = 2.0;
    let r = steinhart_resistance(t.temp_c.clamp(-110.0, 60.0), &DFM_POLY);
    let val = match ch {
        0 => pack_meas(g * (r + v.rs), is6),
        1 => 0x012340,
        2 => 0x023450,
        3 => pack_meas(g * v.rs, is6),
        4 => pack_meas(g * v.rf, is6),
        5 if is6 => 0xA00000,
        _ if is6 => {
            put_bits(b, 0, 4, u64::from(ch));
            put_bits(b, 4, 24, u64::from(serial_number(&t.serial, 6) & 0xFFFFFF));
            return;
        }
        5 => {
            let mv = if t.battery_v > 0.5 {
                t.battery_v * 1000.0
            } else {
                3000.0
            };
            (mv.round().min(65535.0) as u32) << 4
        }
        6 => 2500 << 4,
        7 => ((t.unix_time.max(0.0) as u32 & 0xFFFF) | 1) << 4,
        c if c == v.sn_ch => {
            let sn = serial_number(&t.serial, v.id);
            let hl = (cycle & 1) as u32;
            let half = if hl == 0 { sn >> 16 } else { sn & 0xFFFF };
            put_bits(b, 0, 4, u64::from(ch));
            put_bits(b, 4, 4, 0xC);
            put_bits(b, 8, 16, u64::from(half));
            put_bits(b, 24, 4, u64::from(hl));
            return;
        }
        c => 0x055555 + c * 0x1111,
    };
    put_bits(b, 0, 4, u64::from(ch));
    put_bits(b, 4, 24, u64::from(val & 0xFFFFFF));
}

pub(super) fn dat_bits(v: &Variant, t: &Truth, id: u32, b: &mut [u8]) {
    let ut = if t.unix_time > 0.0 {
        t.unix_time
    } else {
        1767225600.0
    };
    let days = (ut / 86400.0).floor();
    let (y, mo, d) = geo::civil_from_days(days as i64);
    let rem = ut - days * 86400.0;
    let hh = (rem / 3600.0) as u64;
    let mi = ((rem - hh as f64 * 3600.0) / 60.0) as u64;
    let ss = rem - hh as f64 * 3600.0 - mi as f64 * 60.0;
    let msek = (ss * 1000.0).round().min(59999.0) as u64;
    let lat = (t.lat * 1e7).round() as i32 as u32 as u64;
    let lon = (t.lon * 1e7).round() as i32 as u32 as u64;
    let s16 = |x: f64| u64::from(x.round().clamp(-32768.0, 32767.0) as i16 as u16);
    let hv = s16(t.h_speed * 100.0);
    let vv = s16(t.v_speed * 100.0);
    let dir = (t.heading_deg.rem_euclid(360.0) * 100.0)
        .round()
        .min(65535.0) as u64;
    let frnr = (ut.floor() as i64 & 0xFF) as u64;
    let dmsl = -20.0;
    put_bits(b, 48, 4, u64::from(id));
    if id == 8 {
        put_bits(b, 0, 12, y as u64);
        put_bits(b, 12, 4, mo as u64);
        put_bits(b, 16, 5, d as u64);
        put_bits(b, 21, 5, hh);
        put_bits(b, 26, 6, mi);
        put_bits(b, 32, 8, t.sats.clamp(0, 255) as u64);
        return;
    }
    if id == 0 {
        put_bits(b, 16, 8, u64::from(v.mode));
        put_bits(b, 24, 8, frnr);
        if v.mode >= 3 {
            put_bits(b, 0, 16, msek);
            put_bits(b, 32, 16, hv);
        }
        return;
    }
    let alt = |a: f64| (a * 100.0).round() as i32 as u32 as u64;
    if v.mode <= 2 {
        let mask: u64 = if t.sats >= 32 {
            0xFFFF_FFFF
        } else {
            (1u64 << t.sats.max(0)) - 1
        };
        match id {
            1 => {
                put_bits(b, 0, 32, mask);
                put_bits(b, 32, 16, msek);
            }
            2 => {
                put_bits(b, 0, 32, lat);
                put_bits(b, 32, 16, hv);
            }
            3 => {
                put_bits(b, 0, 32, lon);
                put_bits(b, 32, 16, dir);
            }
            4 => {
                put_bits(b, 0, 32, alt(t.alt_m - dmsl));
                put_bits(b, 32, 16, vv);
            }
            5 => put_bits(b, 0, 16, s16(dmsl * 100.0)),
            _ => {}
        }
    } else {
        match id {
            1 | 6 => {
                put_bits(b, 0, 32, if id == 1 { lat } else { lon });
                put_bits(b, 32, 16, dir);
            }
            2 => {
                put_bits(b, 0, 32, lon);
                put_bits(b, 32, 16, vv);
            }
            3 => put_bits(b, 0, 32, alt(t.alt_m)),
            5 => {
                put_bits(b, 0, 32, lat);
                put_bits(b, 32, 16, hv);
            }
            7 => {
                put_bits(b, 0, 32, alt(t.alt_m));
                put_bits(b, 32, 16, vv);
            }
            _ => {}
        }
    }
}

pub(super) fn hamming_block(bits: &[u8], l: usize, out: &mut [u8]) {
    for i in 0..l {
        let cw = hamming84_encode(get_bits(&bits[i * 4..], 4) as u8);
        for j in 0..8 {
            out[l * j + i] = (cw >> (7 - j)) & 1;
        }
    }
}

/// The 280 data bits of frame `t.frame` (variant 6, 9 or 17).
pub fn frame_bits(t: &Truth, variant: i32) -> Vec<u8> {
    let v = variant_of(variant);
    let f = t.frame.max(0);
    let mut bits = vec![0u8; FRAME_BITS];
    put_bits(&mut bits, 0, 16, u64::from(HEADER));
    let mut conf = [0u8; 28];
    conf_bits(&v, t, (f % v.nch) as u32, f / v.nch, &mut conf);
    let mut d1 = [0u8; 52];
    let mut d2 = [0u8; 52];
    dat_bits(&v, t, ((2 * f) % 9) as u32, &mut d1);
    dat_bits(&v, t, ((2 * f + 1) % 9) as u32, &mut d2);
    let mut blk = [0u8; 104];
    hamming_block(&conf, 7, &mut blk);
    bits[CONF_AT..CONF_AT + 56].copy_from_slice(&blk[..56]);
    hamming_block(&d1, 13, &mut blk);
    bits[DAT1_AT..DAT1_AT + 104].copy_from_slice(&blk);
    hamming_block(&d2, 13, &mut blk);
    bits[DAT2_AT..DAT2_AT + 104].copy_from_slice(&blk);
    bits
}

/// On-air symbols of one frame (560 at 2500 symbols/s).
pub fn symbols(t: &Truth, variant: i32) -> Vec<u8> {
    let m1 = variant == 6;
    let mut s = Vec::with_capacity(FRAME_SYMS as usize);
    for b in frame_bits(t, variant) {
        let x = if m1 { b ^ 1 } else { b };
        s.push(x ^ 1);
        s.push(x);
    }
    s
}
