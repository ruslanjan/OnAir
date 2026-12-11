// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Data in the vertical blanking interval (port of `atv_vbi.cpp`): teletext
//! (EN 300 706 system B), wide screen signalling (EN 300 294, line 23) and
//! line 21 captions (EIA-608). The decoders read a line as a function of the
//! time after 0H in microseconds, black 0, white 1; the encoders give the
//! level of a line at a time.

use rusty_air_sdr_mode_tvcore::teletext::{HAMMING84, header_data, row_data, teletext_pes};

pub const TTX_BIT_US: f64 = 1.0 / 6.9375;
pub const WSS_US: f64 = 0.2;
pub const CC_BIT_US: f64 = 1.0 / 0.503_496_5;
const TTX_START_PAT: &[u8; 24] = b"101010101010101011100100";
const WSS_RUN_IN: &str = "11111000111000111000111000111";
const WSS_START: &str = "000111100011110000011111";
pub const CC_START_US: f64 = 10.5;

/// Raised-cosine pulse (roll-off `a`) at `x` symbols from its centre.
fn rc_pulse(x: f64, a: f64) -> f64 {
    let s = crate::util::sinc(x);
    let d = 1.0 - (2.0 * a * x) * (2.0 * a * x);
    if d.abs() < 1e-6 {
        std::f64::consts::PI / 4.0 * crate::util::sinc(1.0 / (2.0 * a))
    } else {
        s * (std::f64::consts::PI * a * x).cos() / d
    }
}

/// A line of binary data shaped by raised-cosine pulses.
#[derive(Clone, Debug)]
pub struct BitLine {
    /// Start of the first bit, us after 0H.
    pub t0: f64,
    pub period: f64,
    pub bits: Vec<u8>,
    /// Level of a one (a zero is black).
    pub amp: f32,
    pub alpha: f64,
}

impl BitLine {
    pub fn level(&self, t: f64) -> f32 {
        let x = (t - self.t0) / self.period - 0.5;
        let k0 = x.round() as i64;
        let mut s = 0.0;
        for k in k0 - 4..=k0 + 4 {
            if k < 0 || k >= self.bits.len() as i64 {
                continue;
            }
            if self.bits[k as usize] != 0 {
                s += rc_pulse(x - k as f64, self.alpha);
            }
        }
        self.amp * s as f32
    }
    /// End of the data, us after 0H.
    pub fn end(&self) -> f64 {
        self.t0 + self.bits.len() as f64 * self.period
    }
}

/// The transmitted bits of a teletext packet: run-in, framing code, 42 bytes LSB first.
/// `data`: the 40 coded bytes after the address (header_data / row_data).
pub fn ttx_packet(mag: u8, row: u8, data: &[u8; 40]) -> BitLine {
    let m = mag & 7;
    let addr = m | (row << 3);
    let mut bytes = vec![
        HAMMING84[(addr & 15) as usize],
        HAMMING84[(addr >> 4) as usize],
    ];
    bytes.extend_from_slice(data);
    let mut bits: Vec<u8> = TTX_START_PAT.iter().map(|&c| c - b'0').collect();
    for b in bytes {
        for i in 0..8 {
            bits.push((b >> i) & 1);
        }
    }
    BitLine {
        t0: 12.0 - 14.5 * TTX_BIT_US,
        period: TTX_BIT_US,
        bits,
        amp: 0.66,
        alpha: 0.5,
    }
}

/// The teletext packets of the test page `page` (100..899): header and rows.
pub fn ttx_test_page(page: u16, sub: u16, rows: &[String]) -> Vec<BitLine> {
    let mag = ((page / 100) % 8) as u8;
    let mut v = vec![ttx_packet(
        mag,
        0,
        &header_data(page, sub, true, false, "ONAIR TELETEXT  "),
    )];
    for (i, r) in rows.iter().enumerate().take(23) {
        v.push(ttx_packet(mag, i as u8 + 1, &row_data(r.as_bytes())));
    }
    v
}

/// The elements (5 MHz) of a WSS line for the four aspect bits b0..b3.
pub fn wss_line(aspect: u8) -> BitLine {
    let mut e: Vec<u8> = WSS_RUN_IN
        .bytes()
        .chain(WSS_START.bytes())
        .map(|c| c - b'0')
        .collect();
    for b in 0..14 {
        let v = if b < 4 { (aspect >> (3 - b)) & 1 } else { 0 };
        for _ in 0..3 {
            e.push(v);
        }
        for _ in 0..3 {
            e.push(1 - v);
        }
    }
    BitLine {
        t0: 11.0,
        period: WSS_US,
        bits: e,
        amp: 0.5,
        alpha: 0.6,
    }
}

/// Odd parity in bit 7.
pub fn odd_parity(c: u8) -> u8 {
    let c = c & 0x7F;
    if c.count_ones().is_multiple_of(2) {
        c | 0x80
    } else {
        c
    }
}

/// Line 21: clock run-in (7 cycles of 32 fH), start bits 001, two bytes with odd parity, LSB first.
pub fn cc_line(b1: u8, b2: u8) -> BitLine {
    let mut bits = vec![0u8, 0, 1];
    for c in [odd_parity(b1), odd_parity(b2)] {
        for i in 0..8 {
            bits.push((c >> i) & 1);
        }
    }
    BitLine {
        t0: CC_START_US + 7.0 * CC_BIT_US,
        period: CC_BIT_US,
        bits,
        amp: 0.5,
        alpha: 0.7,
    }
}

/// The run-in of line 21 at time t (0 outside it).
pub fn cc_run_in(t: f64) -> f32 {
    let x = (t - CC_START_US) / CC_BIT_US;
    if !(0.0..7.0).contains(&x) {
        return 0.0;
    }
    (0.25 - 0.25 * (2.0 * std::f64::consts::PI * x).cos()) as f32
}

pub fn wss_aspect_name(b: u8) -> &'static str {
    match b & 15 {
        0b0001 => "full format 4:3",
        0b1000 => "box 14:9 centre",
        0b0100 => "box 14:9 top",
        0b1101 => "box 16:9 centre",
        0b0010 => "box 16:9 top",
        0b1011 => "box wider than 16:9 centre",
        0b0111 => "full format 4:3 (shoot and protect 14:9)",
        0b1110 => "full format 16:9 (anamorphic)",
        _ => "not defined",
    }
}

/// A teletext packet read from a line, as the 44-byte PES data unit, or None.
pub fn read_teletext(v: &dyn Fn(f64) -> f32) -> Option<[u8; 44]> {
    let base = 12.0 - 14.5 * TTX_BIT_US;
    let corr = |t: f64| -> f64 {
        TTX_START_PAT
            .iter()
            .enumerate()
            .map(|(i, &c)| {
                (if c == b'1' { 1.0 } else { -1.0 }) * v(t + (i as f64 + 0.5) * TTX_BIT_US) as f64
            })
            .sum()
    };
    let (mut best, mut t0) = (f64::MIN, base);
    let mut t = base - 1.2;
    while t <= base + 0.6 {
        let s = corr(t);
        if s > best {
            best = s;
            t0 = t;
        }
        t += 0.02;
    }
    let (mut hi, mut lo) = (0.0f64, 0.0f64);
    for (i, &c) in TTX_START_PAT.iter().enumerate() {
        let x = v(t0 + (i as f64 + 0.5) * TTX_BIT_US) as f64;
        if c == b'1' { hi += x } else { lo += x }
    }
    hi /= 13.0;
    lo /= 11.0;
    if hi - lo < 0.2 {
        return None;
    }
    let thr = 0.5 * (hi + lo) as f32;
    for i in 16..24 {
        if (v(t0 + (i as f64 + 0.5) * TTX_BIT_US) > thr) != (TTX_START_PAT[i] == b'1') {
            return None;
        }
    }
    let mut unit = [0u8; 44];
    unit[0] = 0x2C;
    unit[1] = 0xE4;
    let mut bt = t0 + 24.0 * TTX_BIT_US;
    for by in 0..42 {
        let mut val = 0u8;
        for i in 0..8 {
            if v(bt + (i as f64 + 0.5) * TTX_BIT_US) > thr {
                val |= 1 << i;
            }
        }
        unit[2 + by] = val.reverse_bits();
        bt += 8.0 * TTX_BIT_US;
    }
    // the address must pass Hamming 8/4
    let ok = |b: u8| rusty_air_sdr_dvbsi::teletext::hamming84(b.reverse_bits()) >= 0;
    if !ok(unit[2]) || !ok(unit[3]) {
        return None;
    }
    Some(unit)
}

/// The PES packet the teletext decoder takes, holding one data unit.
pub fn unit_pes(unit: &[u8; 44]) -> Vec<u8> {
    teletext_pes(&[*unit], None)
}

/// The WSS aspect bits of a line 23, or None.
pub fn read_wss(v: &dyn Fn(f64) -> f32) -> Option<u8> {
    let pre: Vec<u8> = WSS_RUN_IN
        .bytes()
        .chain(WSS_START.bytes())
        .map(|c| c - b'0')
        .collect();
    let (mut best, mut t0) = (f64::MIN, 11.0);
    let mut t = 10.4;
    while t <= 11.6 {
        let s: f64 = pre
            .iter()
            .enumerate()
            .map(|(i, &b)| {
                (if b == 1 { 1.0 } else { -1.0 }) * v(t + (i as f64 + 0.5) * WSS_US) as f64
            })
            .sum();
        if s > best {
            best = s;
            t0 = t;
        }
        t += 0.02;
    }
    let (mut hi, mut lo, mut nh, mut nl) = (0.0f64, 0.0f64, 0, 0);
    for (i, &b) in pre.iter().enumerate() {
        let x = v(t0 + (i as f64 + 0.5) * WSS_US) as f64;
        if b == 1 {
            hi += x;
            nh += 1;
        } else {
            lo += x;
            nl += 1;
        }
    }
    hi /= nh as f64;
    lo /= nl as f64;
    if hi - lo < 0.25 {
        return None;
    }
    let thr = (0.5 * (hi + lo)) as f32;
    let wrong = pre
        .iter()
        .enumerate()
        .filter(|&(i, &b)| (v(t0 + (i as f64 + 0.5) * WSS_US) > thr) != (b == 1))
        .count();
    if wrong > 2 {
        return None;
    }
    let mut bits = 0u32;
    for b in 0..14 {
        let tb = t0 + (pre.len() + b * 6) as f64 * WSS_US;
        let mut s = 0.0;
        for i in 0..3 {
            s += v(tb + (i as f64 + 0.5) * WSS_US) - v(tb + (i as f64 + 3.5) * WSS_US);
        }
        bits = (bits << 1) | (s > 0.0) as u32;
    }
    let a = ((bits >> 10) & 15) as u8;
    if a.count_ones().is_multiple_of(2) {
        return None;
    }
    Some(a)
}

/// The two bytes (parity checked, parity bit kept) of a line 21, or None.
pub fn read_cc(raw: &dyn Fn(f64) -> f32) -> Option<(u8, u8)> {
    // each read is the mean over the middle half of a bit (against noise)
    let v = |t: f64| -> f32 {
        (-2..=2)
            .map(|k| raw(t + k as f64 * 0.125 * CC_BIT_US))
            .sum::<f32>()
            / 5.0
    };
    let nominal = CC_START_US + 7.0 * CC_BIT_US;
    let (mut best, mut t0) = (f64::MIN, nominal);
    let mut t = nominal - 1.5;
    while t <= nominal + 1.5 {
        // start bits 0 0 1, and the last run-in cycle (a one half a bit before)
        let s = -v(t + 0.5 * CC_BIT_US) - v(t + 1.5 * CC_BIT_US) + v(t + 2.5 * CC_BIT_US);
        if s as f64 > best {
            best = s as f64;
            t0 = t;
        }
        t += 0.05;
    }
    if best < 0.2 {
        return None;
    }
    let thr = 0.25;
    let mut c = [0u8; 2];
    for (by, cb) in c.iter_mut().enumerate() {
        let mut val = 0u8;
        for i in 0..8 {
            if v(t0 + ((3 + by * 8 + i) as f64 + 0.5) * CC_BIT_US) > thr {
                val |= 1 << i;
            }
        }
        if val.count_ones().is_multiple_of(2) {
            return None;
        }
        *cb = val;
    }
    Some((c[0], c[1]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vbi_round_trips() {
        let p = ttx_packet(1, 0, &header_data(100, 0, true, false, "HELLO"));
        let u = read_teletext(&|t| p.level(t)).expect("teletext");
        let mut d = rusty_air_sdr_mode_tvcore::teletext::TeletextDecoder::new(0);
        d.feed_pes(&unit_pes(&u));
        assert_eq!(d.packets, 1);
        let w = wss_line(0b1110);
        assert_eq!(read_wss(&|t| w.level(t)), Some(0b1110));
        let c = cc_line(b'H', b'I');
        let (a, b) = read_cc(&|t| c.level(t) + cc_run_in(t)).expect("cc");
        assert_eq!((a & 0x7F, b & 0x7F), (b'H', b'I'));
        assert!(read_teletext(&|_| 0.0).is_none());
        assert!(read_wss(&|_| f32::NAN).is_none());
    }
}
