// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice coding and the build and parse of a frame.

use super::*;

pub fn vd2_voice_encode(v: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(104);
    for i in 0..27 {
        for _ in 0..3 {
            b.push(v[i] & 1);
        }
    }
    for i in 27..49 {
        b.push(v[i] & 1);
    }
    b.push(0);
    whiten(&mut b);
    ilv(&b, 26, 1, false)
}

pub fn vd2_voice_decode(bits104: &[u8]) -> [u8; 49] {
    let mut b = ilv(bits104, 26, 1, true);
    whiten(&mut b);
    let mut o = [0u8; 49];
    for i in 0..27 {
        o[i] = u8::from(b[3 * i] + b[3 * i + 1] + b[3 * i + 2] >= 2);
    }
    o[27..49].copy_from_slice(&b[81..103]);
    o
}

/// Kind 1 V/D mode 1 channel frame (9 bytes), 2 V/D mode 2 (49 bits in 7 bytes), 3 voice FR channel frame (18 bytes).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VoiceUnit {
    pub kind: u8,
    pub bytes: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
pub struct FrameContent {
    pub fich: Fich,
    pub units: Vec<Vec<u8>>,
    pub unit_ok: Vec<bool>,
    pub voice: Vec<VoiceUnit>,
}

/// The 960 bits of a frame (sync included); None when the content does not fit its data type.
pub fn build_frame_bits(c: &FrameContent) -> Option<Vec<u8>> {
    let mut out = Vec::with_capacity(FRAME_BITS);
    put_bits(&mut out, (SYNC_WORD >> 8) as u32, 32);
    put_bits(&mut out, (SYNC_WORD & 0xFF) as u32, 8);
    out.extend(fich_encode(&c.fich));
    let f = &c.fich;
    let hdr = f.fi == 0 || f.fi == 2;
    let unit = |i: usize, n: usize| {
        c.units
            .get(i)
            .filter(|u| u.len() == n)
            .map(|u| dch_encode(u))
    };
    if hdr || f.dt == 1 {
        let (u0, u1) = (unit(0, 20)?, unit(1, 20)?);
        for i in 0..5 {
            out.extend_from_slice(&u0[72 * i..72 * (i + 1)]);
            out.extend_from_slice(&u1[72 * i..72 * (i + 1)]);
        }
    } else if f.dt == 0 {
        let u = unit(0, 20)?;
        if c.voice.len() != 5 {
            return None;
        }
        for i in 0..5 {
            if c.voice[i].bytes.len() != 9 {
                return None;
            }
            out.extend_from_slice(&u[72 * i..72 * (i + 1)]);
            bytes_to_bits(&c.voice[i].bytes, &mut out);
        }
    } else if f.dt == 2 {
        let u = unit(0, 10)?;
        if c.voice.len() != 5 {
            return None;
        }
        for i in 0..5 {
            if c.voice[i].bytes.len() != 7 {
                return None;
            }
            let mut v = Vec::new();
            bytes_to_bits(&c.voice[i].bytes, &mut v);
            out.extend_from_slice(&u[40 * i..40 * (i + 1)]);
            out.extend(vd2_voice_encode(&v));
        }
    } else {
        if f.fn_ == 0 && f.ft == 1 {
            let u = unit(0, 20)?;
            if c.voice.len() != 2 {
                return None;
            }
            out.extend_from_slice(&u);
            out.extend_from_slice(&[0; 72]); // reserved
        } else if c.voice.len() != 5 {
            return None;
        }
        for v in &c.voice {
            if v.bytes.len() != 18 {
                return None;
            }
            bytes_to_bits(&v.bytes, &mut out);
        }
    }
    (out.len() == FRAME_BITS).then_some(out)
}

/// Reads a frame from 960 hard bits and their soft values (positive = 1); None when the FICH does not check.
pub fn parse_frame(b: &[u8], sf: &[f32]) -> Option<FrameContent> {
    if b.len() < FRAME_BITS || sf.len() < FRAME_BITS {
        return None;
    }
    let (fich, _) = fich_decode(&sf[40..240])?;
    let mut c = FrameContent {
        fich,
        ..FrameContent::default()
    };
    let p = &b[240..];
    let sp = &sf[240..];
    let add_unit = |c: &mut FrameContent, at: &[usize]| {
        let soft: Vec<f32> = at.iter().map(|&k| sp[k]).collect();
        let d = dch_decode(&soft);
        c.unit_ok.push(d.is_some());
        c.units.push(d.unwrap_or_default());
    };
    let span = |v: &mut Vec<usize>, from: usize, n: usize| v.extend(from..from + n);
    let hdr = fich.fi == 0 || fich.fi == 2;
    if hdr || fich.dt == 1 {
        let (mut a0, mut a1) = (Vec::new(), Vec::new());
        for i in 0..5 {
            span(&mut a0, 144 * i, 72);
            span(&mut a1, 144 * i + 72, 72);
        }
        add_unit(&mut c, &a0);
        add_unit(&mut c, &a1);
    } else if fich.dt == 0 {
        let mut at = Vec::new();
        for i in 0..5 {
            span(&mut at, 144 * i, 72);
            let mut v = vec![0u8; 9];
            bits_to_bytes(&p[144 * i + 72..144 * i + 144], &mut v);
            c.voice.push(VoiceUnit { kind: 1, bytes: v });
        }
        add_unit(&mut c, &at);
    } else if fich.dt == 2 {
        let mut at = Vec::new();
        for i in 0..5 {
            span(&mut at, 144 * i, 40);
            let v49 = vd2_voice_decode(&p[144 * i + 40..144 * i + 144]);
            let mut v = vec![0u8; 7];
            bits_to_bytes(&v49, &mut v);
            c.voice.push(VoiceUnit { kind: 2, bytes: v });
        }
        add_unit(&mut c, &at);
    } else if fich.fn_ == 0 && fich.ft == 1 {
        let at: Vec<usize> = (0..360).collect();
        add_unit(&mut c, &at);
        for i in 0..2 {
            let mut v = vec![0u8; 18];
            bits_to_bytes(&p[432 + 144 * i..432 + 144 * (i + 1)], &mut v);
            c.voice.push(VoiceUnit { kind: 3, bytes: v });
        }
    } else {
        for i in 0..5 {
            let mut v = vec![0u8; 18];
            bits_to_bytes(&p[144 * i..144 * (i + 1)], &mut v);
            c.voice.push(VoiceUnit { kind: 3, bytes: v });
        }
    }
    Some(c)
}
