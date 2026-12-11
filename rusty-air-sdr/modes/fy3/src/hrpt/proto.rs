// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HRPT / AHRPT, the layers above the demodulator, both directions (port of
//! core/src/hrpt/hrpt_proto.cpp). Formats as SatDump has them (GPL-3.0, Aang23 and contributors).
//!
//! MetOp AHRPT: QPSK, CCSDS convolutional code (K = 7, r = 1/2, G2 inverted), 1024-byte CADUs (sync
//! word 0x1ACFFC1D, randomiser, Reed-Solomon (255,223) interleave 4). AVHRR/3 lines are source
//! packets of APID 103 (channel 3A) or 104 (3B): 12960 bytes of user data, a CDS time stamp (days
//! since 1958, ms of day), and from byte 14 on 10-bit words; the five channels, interleaved, start at
//! word 55. NOAA HRPT: BPSK, Manchester, 665.4 kbit/s, minor frames of 11090 10-bit words (six a
//! second): six sync words, the time code and the AVHRR line (2048 x 5 words from word 750).

pub const WIDTH: usize = 2048;
pub const CHANNELS: usize = 5;
pub const AVHRR_USER_BYTES: usize = 12960;
pub const AVHRR_DATA_BYTE: usize = 14;
pub const AVHRR_FIRST_WORD: usize = 55;
pub const LINE_MS: f64 = 1000.0 / 6.0;
pub const APID_3A: u16 = 103;
pub const APID_3B: u16 = 104;
pub const NOAA_WORDS: usize = 11090;
pub const NOAA_IMAGE_WORD: usize = 750;
pub const NOAA_SYNC: [u16; 6] = [0x284, 0x16F, 0x35C, 0x19D, 0x20F, 0x095];
pub const METOP_VCID: u32 = 9;

/// One AVHRR line: 10-bit pixels, channel major.
#[derive(Clone, Debug)]
pub struct Line {
    pub day: u32,
    pub ms: u32,
    pub px: Vec<u16>,
}

impl Default for Line {
    fn default() -> Self {
        Line {
            day: 0,
            ms: 0,
            px: vec![0; CHANNELS * WIDTH],
        }
    }
}

/// 10-bit words, MSB first, from bytes (bits past the end read as zero).
pub fn unpack10(input: &[u8], n: usize) -> Vec<u16> {
    (0..n)
        .map(|i| crate::fy3::proto::get_bits(input, i * 10, 10) as u16)
        .collect()
}

/// 10-bit words, MSB first, into bytes.
pub fn pack10(w: &[u16], out: &mut [u8]) {
    for (i, &v) in w.iter().enumerate() {
        crate::fy3::proto::put_bits(out, i * 10, 10, (v & 0x3FF) as u32);
    }
}

pub fn decode_avhrr_packet(u: &[u8]) -> Option<Line> {
    if u.len() < AVHRR_USER_BYTES {
        return None;
    }
    let nw = (AVHRR_USER_BYTES - AVHRR_DATA_BYTE) * 8 / 10;
    let w = unpack10(&u[AVHRR_DATA_BYTE..], nw);
    let mut l = Line {
        day: (u[0] as u32) << 8 | u[1] as u32,
        ms: (u[2] as u32) << 24 | (u[3] as u32) << 16 | (u[4] as u32) << 8 | u[5] as u32,
        ..Default::default()
    };
    for x in 0..WIDTH {
        for c in 0..CHANNELS {
            l.px[c * WIDTH + x] = w[AVHRR_FIRST_WORD + x * CHANNELS + c];
        }
    }
    Some(l)
}

pub fn encode_avhrr_packet(l: &Line) -> Vec<u8> {
    let mut u = vec![0u8; AVHRR_USER_BYTES];
    u[0] = (l.day >> 8) as u8;
    u[1] = l.day as u8;
    u[2..6].copy_from_slice(&l.ms.to_be_bytes());
    let nw = (AVHRR_USER_BYTES - AVHRR_DATA_BYTE) * 8 / 10;
    let mut w = vec![0u16; nw];
    for x in 0..WIDTH {
        for c in 0..CHANNELS {
            w[AVHRR_FIRST_WORD + x * CHANNELS + c] = l.px[c * WIDTH + x] & 0x3FF;
        }
    }
    pack10(&w, &mut u[AVHRR_DATA_BYTE..]);
    u
}

pub fn noaa_sync60() -> u64 {
    NOAA_SYNC.iter().fold(0u64, |v, &w| v << 10 | w as u64)
}

/// None when more than 12 of the 60 sync bits are wrong.
pub fn decode_noaa_frame(w: &[u16]) -> Option<Line> {
    if w.len() < NOAA_WORDS {
        return None;
    }
    let err: u32 = (0..6)
        .map(|i| ((w[i] ^ NOAA_SYNC[i]) & 0x3FF).count_ones())
        .sum();
    if err > 12 {
        return None;
    }
    let mut l = Line {
        day: (w[8] >> 1 & 0x1FF) as u32,
        ms: ((w[9] & 0x7F) as u32) << 20 | ((w[10] & 0x3FF) as u32) << 10 | (w[11] & 0x3FF) as u32,
        ..Default::default()
    };
    for x in 0..WIDTH {
        for c in 0..CHANNELS {
            l.px[c * WIDTH + x] = w[NOAA_IMAGE_WORD + x * CHANNELS + c] & 0x3FF;
        }
    }
    Some(l)
}

pub fn encode_noaa_frame(l: &Line, scid: u32) -> Vec<u16> {
    let mut w = vec![0u16; NOAA_WORDS];
    w[..6].copy_from_slice(&NOAA_SYNC);
    w[6] = ((scid & 15) << 3) as u16;
    w[8] = ((l.day & 0x1FF) << 1) as u16;
    w[9] = (l.ms >> 20 & 0x7F) as u16;
    w[10] = (l.ms >> 10 & 0x3FF) as u16;
    w[11] = (l.ms & 0x3FF) as u16;
    for x in 0..WIDTH {
        for c in 0..CHANNELS {
            w[NOAA_IMAGE_WORD + x * CHANNELS + c] = l.px[c * WIDTH + x] & 0x3FF;
        }
    }
    w
}

/// The spacecraft address of a NOAA minor frame (ID word).
pub fn noaa_scid(w: &[u16]) -> u32 {
    (w.get(6).copied().unwrap_or(0) >> 3 & 15) as u32
}

pub fn noaa_sat_name(id: u32) -> Option<&'static str> {
    match id {
        7 => Some("NOAA-15"),
        13 => Some("NOAA-18"),
        15 => Some("NOAA-19"),
        _ => None,
    }
}

/// MetOp spacecraft ids of the VCDU header.
pub fn metop_sat_name(scid: u32) -> Option<&'static str> {
    match scid {
        11 => Some("MetOp-B"),
        12 => Some("MetOp-A"),
        13 => Some("MetOp-C"),
        _ => None,
    }
}

/// The test picture's 10-bit pixel of a channel (0 .. 4) at (x, y).
pub fn test_pixel(c: usize, x: usize, y: usize) -> u16 {
    let v = crate::fy3::proto::test_pixel(c % 3, x, y);
    if c >= 3 && v != 940 { 1023 - v } else { v }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line() -> Line {
        let mut l = Line {
            day: 20000,
            ms: 36_000_167,
            ..Default::default()
        };
        for c in 0..CHANNELS {
            for x in 0..WIDTH {
                l.px[c * WIDTH + x] = test_pixel(c, x, 9);
            }
        }
        l
    }

    #[test]
    fn avhrr_packet_round_trip() {
        let l = line();
        let u = encode_avhrr_packet(&l);
        let o = decode_avhrr_packet(&u).unwrap();
        assert_eq!((o.day, o.ms), (20000, 36_000_167));
        assert_eq!(o.px, l.px);
        assert!(decode_avhrr_packet(&u[..100]).is_none());
    }

    #[test]
    fn noaa_frame_round_trip() {
        let mut l = line();
        l.day = 300;
        let mut w = encode_noaa_frame(&l, 15);
        w[0] ^= 0x7;
        let o = decode_noaa_frame(&w).unwrap();
        assert_eq!((o.day, o.ms), (300, 36_000_167));
        assert_eq!(o.px, l.px);
        assert_eq!(noaa_sat_name(noaa_scid(&w)), Some("NOAA-19"));
        w[1] ^= 0x3FF;
        w[2] ^= 0x3FF;
        assert!(decode_noaa_frame(&w).is_none());
    }
}
