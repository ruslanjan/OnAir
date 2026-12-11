// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CIS HF test generators (port of core/src/cishf/cishf_gen.cpp), 12 kHz complex. The test signals follow the published
//! parameters; where a detail is not published (the BEE start word, the CIS-14 parity rule, the CIS-12 pulse shape, the CIS-128
//! carrier spacing and guard) the generator picks a value that fits the published figures.

use crate::bee::{BEE_EOM, bee_valid};
use crate::dsp::{RATE, rrc};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_hfutil::common::Rng;
use std::f64::consts::PI;

/// One BEE message.
#[derive(Clone, Debug, Default)]
pub struct BeeMsg {
    /// 44-bit start word; 0 = a fixed word with 21 ones (the real word is not published, only its weight).
    pub sync: u64,
    /// 10 characters (3:4).
    pub key: Vec<u8>,
    /// The message (3:4 characters).
    pub chars: Vec<u8>,
    /// false: a follow-on message, sent without the start sequence.
    pub with_start: bool,
}

#[derive(Clone, Debug)]
pub struct GenOpts {
    pub centre_hz: f64,
    pub shift_hz: f64,
    /// BEE idle and traffic rates; CIS-36: the tone rate (10, 20 or 40) in `traffic_baud`.
    pub idle_baud: f64,
    pub traffic_baud: f64,
    /// BEE idle reversals before the traffic.
    pub idle_sec: f64,
    /// FSK: false = the 1 bits on the lower tone (as Rivet reads real BEE recordings), true = on the higher.
    pub invert: bool,
    /// CIS-12: PSK order 4 (0) or 2 (1). OFDM HDR: 0 CIS-45 40 Bd, 1 CIS-45 33.3 Bd, 2 CIS-60, 3 CIS-93. CIS-128: 0 3 kHz, 1 6 kHz.
    pub variant: i32,
    /// CIS-12 / CIS-36 / OFDM / CIS-3000: number of symbols.
    pub symbols: usize,
    pub seed: u64,
    /// Silence around the burst.
    pub lead_sec: f64,
    pub tail_sec: f64,
}

impl Default for GenOpts {
    fn default() -> Self {
        GenOpts {
            centre_hz: 1500.0,
            shift_hz: 200.0,
            idle_baud: 36.0,
            traffic_baud: 50.0,
            idle_sec: 2.0,
            invert: false,
            variant: 0,
            symbols: 600,
            seed: 1,
            lead_sec: 0.3,
            tail_sec: 0.3,
        }
    }
}

fn cis(ph: f64) -> Complex32 {
    Complex32::new(ph.cos() as f32, ph.sin() as f32)
}

/// Continuous-phase 2-FSK of a bit list at one rate, appended to out; phase carried in ph, the bit fraction in t_frac.
fn fsk_bits(
    out: &mut Vec<Complex32>,
    bits: &[u8],
    baud: f64,
    o: &GenOpts,
    ph: &mut f64,
    t_frac: &mut f64,
) {
    let sps = RATE / baud;
    let mut t = *t_frac;
    for &b in bits {
        let high = if o.invert { b != 0 } else { b == 0 };
        let f = o.centre_hz + if high { 0.5 } else { -0.5 } * o.shift_hz;
        let w = 2.0 * PI * f / RATE;
        while t < sps {
            out.push(cis(*ph) * 0.5);
            *ph += w;
            if *ph > PI {
                *ph -= 2.0 * PI;
            }
            t += 1.0;
        }
        t -= sps;
    }
    *t_frac = t;
}

fn silence(out: &mut Vec<Complex32>, sec: f64) {
    out.extend(std::iter::repeat_n(
        Complex32::default(),
        (sec.max(0.0) * RATE) as usize,
    ));
}

/// Most significant bit first.
fn push7(b: &mut Vec<u8>, c: u8) {
    for i in (0..7).rev() {
        b.push((c >> i) & 1);
    }
}

/// The 3:4 characters (35 of them).
pub fn bee_alphabet() -> Vec<u8> {
    (0..128u8).filter(|&c| bee_valid(c)).collect()
}

/// BEE: the messages in one transmission (the first must have the start sequence).
pub fn gen_bee(o: &GenOpts, msgs: &[BeeMsg]) -> Vec<Complex32> {
    let mut out = Vec::new();
    silence(&mut out, o.lead_sec);
    let (mut ph, mut tf) = (0.0, 0.0);
    let idle: Vec<u8> = (0..(o.idle_sec * o.idle_baud) as usize)
        .map(|i| (i & 1) as u8)
        .collect();
    fsk_bits(&mut out, &idle, o.idle_baud, o, &mut ph, &mut tf);
    // bit sync at the traffic rate
    let mut b: Vec<u8> = (0..(0.6 * o.traffic_baud) as usize)
        .map(|i| (i & 1) as u8)
        .collect();
    for m in msgs {
        if m.with_start {
            let s = if m.sync != 0 {
                m.sync
            } else {
                0xA5C3B1E4D21u64
            } & ((1u64 << 44) - 1);
            for i in (0..44).rev() {
                b.push(((s >> i) & 1) as u8);
            }
            for _ in 0..2 {
                for &c in &m.key {
                    push7(&mut b, c);
                }
            }
        }
        for &c in &m.chars {
            push7(&mut b, c);
        }
        for _ in 0..4 {
            push7(&mut b, BEE_EOM);
        }
    }
    fsk_bits(&mut out, &b, o.traffic_baud, o, &mut ph, &mut tf);
    silence(&mut out, o.tail_sec);
    out
}

/// CIS-14 frame: bits 0-1 state, 2..11 a / b interleaved (a on even), 12-13 parity.
pub fn cis14_frame(state2: u16, a5: u16, b5: u16, parity2: u16) -> u16 {
    let mut f = state2 & 3;
    for i in 0..5 {
        f |= ((a5 >> (4 - i)) & 1) << (2 + 2 * i);
        f |= ((b5 >> (4 - i)) & 1) << (3 + 2 * i);
    }
    f | ((parity2 & 3) << 12)
}

/// CIS-14: the frames' 14 bits each, sent as given (bit 0 first), 96 Bd.
pub fn gen_cis14(o: &GenOpts, frames: &[u16]) -> Vec<Complex32> {
    let mut out = Vec::new();
    silence(&mut out, o.lead_sec);
    let b: Vec<u8> = frames
        .iter()
        .flat_map(|&f| (0..14).map(move |i| ((f >> i) & 1) as u8))
        .collect();
    let (mut ph, mut tf) = (0.0, 0.0);
    fsk_bits(&mut out, &b, 96.0, o, &mut ph, &mut tf);
    silence(&mut out, o.tail_sec);
    out
}

/// CIS-12: 0.5 s of pilot, then the symbols; the transmitted phase steps (per symbol, 12 carriers, 0 .. order-1) go to `steps`.
pub fn gen_cis12(o: &GenOpts, mut steps: Option<&mut Vec<Vec<u8>>>) -> Vec<Complex32> {
    let order: u64 = if o.variant == 1 { 2 } else { 4 };
    let t_sym = (RATE / 120.0).round() as usize;
    let mut rng = Rng::new(o.seed);
    let mut out = Vec::new();
    silence(&mut out, o.lead_sec);
    let a = 0.5 / 13f32.sqrt();
    let mut ph_pil = 0.0f64;
    let wp = 2.0 * PI * 3300.0 / RATE;
    let mut ph = [0.0f64; 12];
    for p in ph.iter_mut() {
        *p = 2.0 * PI * (rng.next_u64() % 1000) as f64 / 1000.0;
    }
    let n0 = out.len();
    for _ in 0..(0.5 * RATE) as usize {
        out.push(cis(ph_pil) * a);
        ph_pil += wp;
    }
    if let Some(s) = steps.as_deref_mut() {
        s.clear();
    }
    for _ in 0..o.symbols {
        let mut st = vec![0u8; 12];
        for k in 0..12 {
            st[k] = (rng.next_u64() % order) as u8;
            ph[k] += 2.0 * PI * st[k] as f64 / order as f64;
        }
        if let Some(s) = steps.as_deref_mut() {
            s.push(st);
        }
        for _ in 0..t_sym {
            let t = (out.len() - n0) as f64;
            let mut v = cis(ph_pil) * a;
            ph_pil += wp;
            for k in 0..12 {
                let f = 700.0 + 200.0 * k as f64;
                v += cis((2.0 * PI * f * t / RATE + ph[k]) % (2.0 * PI)) * a;
            }
            out.push(v);
        }
    }
    silence(&mut out, o.tail_sec);
    out
}

/// CIS-36: tones 1 .. 36, 40 Hz apart, centred on centre_hz; the control tones 1, 12, 24, 36 only rarely.
pub fn gen_cis36(o: &GenOpts) -> Vec<Complex32> {
    let baud = if [10.0, 20.0, 40.0].contains(&o.traffic_baud) {
        o.traffic_baud
    } else {
        40.0
    };
    let mut rng = Rng::new(o.seed);
    let mut out = Vec::new();
    silence(&mut out, o.lead_sec);
    let f1 = o.centre_hz - 17.5 * 40.0;
    let grp: Vec<u64> = (1..=36).filter(|t| ![1, 12, 24, 36].contains(t)).collect();
    let ctl = [1u64, 12, 24, 36];
    let sps = RATE / baud;
    let (mut ph, mut t) = (0.0f64, 0.0f64);
    for _ in 0..o.symbols {
        let tone = if rng.next_u64().is_multiple_of(60) {
            ctl[(rng.next_u64() % 4) as usize]
        } else {
            grp[(rng.next_u64() % grp.len() as u64) as usize]
        };
        let w = 2.0 * PI * (f1 + (tone - 1) as f64 * 40.0) / RATE;
        while t < sps {
            out.push(cis(ph) * 0.5);
            ph += w;
            if ph > PI {
                ph -= 2.0 * PI;
            }
            t += 1.0;
        }
        t -= sps;
    }
    silence(&mut out, o.tail_sec);
    out
}

/// OFDM of the CIS OFDM HDR modem (`hdr` true) or of CIS-128.
/// Published: CIS-45 Tu 16 ms + Tg 9 ms (40 Bd) or 33.3 Bd, BPSK; CIS-60 Tu 22.5 ms + 5.625 ms, 8-PSK; CIS-93 Tu 32 ms + 13 ms,
/// QPSK. CIS-128: 128 carriers (centre one off) at about 21 Bd in 3.1 kHz; spacing and guard are not published: 24 Hz and 1/21 s.
pub fn gen_ofdm(hdr: bool, o: &GenOpts) -> Vec<Complex32> {
    let (mut n, mut order, mut gap) = (45usize, 2u64, usize::MAX);
    let (mut tu, mut ts) = (0.016f64, 0.025f64);
    let mut centre = if o.centre_hz > 0.0 {
        o.centre_hz
    } else {
        1650.0
    };
    let mut pilot = true;
    if hdr {
        match o.variant {
            1 => ts = 0.030,
            2 => {
                n = 60;
                order = 8;
                tu = 0.0225;
                ts = 0.028125;
            }
            3 => {
                n = 93;
                order = 4;
                tu = 0.032;
                ts = 0.045;
            }
            _ => {}
        }
    } else {
        n = 128;
        order = 4;
        gap = 64;
        pilot = false;
        tu = 1.0 / 24.0;
        ts = 1.0 / 21.0;
        if o.variant == 1 {
            tu = 1.0 / 48.0;
            ts = 1.0 / 42.0;
            centre = 3300.0;
        }
    }
    let df = 1.0 / tu;
    // carriers on whole multiples of df: the guard is then a cyclic prefix
    let k_lo = ((centre - (n as f64 - 1.0) / 2.0 * df) / df).round() as i64;
    let mut rng = Rng::new(o.seed);
    let mut out = Vec::new();
    silence(&mut out, o.lead_sec);
    let amp = 0.5 / (n as f32).sqrt();
    let n0 = out.len();
    let mut sym = vec![Complex32::default(); n];
    let off = if order == 4 { PI / 4.0 } else { 0.0 };
    // per carrier phasor steps
    let steps: Vec<Complex32> = (0..n)
        .map(|k| cis(2.0 * PI * (k_lo + k as i64) as f64 * df / RATE))
        .collect();
    for m in 0..o.symbols {
        for (k, s) in sym.iter_mut().enumerate() {
            *s = if k == gap {
                Complex32::default()
            } else {
                cis(2.0 * PI * (rng.next_u64() % order) as f64 / order as f64 + off) * amp
            };
        }
        let s0 = n0 + (m as f64 * ts * RATE).round() as usize;
        let s1 = n0 + ((m + 1) as f64 * ts * RATE).round() as usize;
        let t0 = (s0 - n0) as f64 / RATE - m as f64 * ts - (ts - tu);
        // phasors at the first sample of the symbol
        let mut rot: Vec<Complex32> = (0..n)
            .map(|k| cis((2.0 * PI * (k_lo + k as i64) as f64 * df * t0) % (2.0 * PI)))
            .collect();
        for i in s0..s1 {
            let mut v = Complex32::default();
            for k in 0..n {
                if k != gap {
                    v += sym[k] * rot[k];
                }
                rot[k] *= steps[k];
            }
            if pilot {
                v += cis((2.0 * PI * 3300.0 * (i - n0) as f64 / RATE) % (2.0 * PI)) * (amp * 2.0);
            }
            out.push(v);
        }
    }
    silence(&mut out, o.tail_sec);
    out
}

/// CIS-3000: single carrier 8-PSK at 3000 Bd, root-raised-cosine 0.15.
pub fn gen_cis3000(o: &GenOpts) -> Vec<Complex32> {
    let sps = 4usize;
    let h = rrc(0.15, sps, 8);
    let nt = h.len();
    let mut rng = Rng::new(o.seed);
    let mut sy = vec![Complex32::default(); o.symbols * sps + nt];
    for m in 0..o.symbols {
        let s = cis(2.0 * PI * (rng.next_u64() % 8) as f64 / 8.0);
        for j in 0..nt {
            sy[m * sps + j] += s * h[j] as f32;
        }
    }
    let mut out = Vec::new();
    silence(&mut out, o.lead_sec);
    let w = 2.0
        * PI
        * if o.centre_hz > 0.0 {
            o.centre_hz
        } else {
            1800.0
        }
        / RATE;
    for (i, v) in sy.iter().enumerate() {
        out.push(*v * 0.35 * cis((w * i as f64) % (2.0 * PI)));
    }
    silence(&mut out, o.tail_sec);
    out
}
