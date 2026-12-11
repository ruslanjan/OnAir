// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: frames from the field definitions, 4-level FSK with a raised-cosine pulse.

use super::*;

// ---- generator: frames from the field definitions, 4-level FSK with a raised-cosine pulse ----

pub type Syms = Vec<i8>;

/// Whitened frame bits in hexadecimal (the standard's test signals) to symbols.
pub fn hex_syms(hex: &str, s: &mut Syms) {
    for c in hex.chars() {
        let v = c.to_digit(16).unwrap_or(0) as u8;
        s.push(nxdn::dibit_to_sym(v >> 2));
        s.push(nxdn::dibit_to_sym(v & 3));
    }
}

/// The standard's chapter 7 test signal: SB0, `n_audio` audio frames, the end frame (user code `uc`).
pub fn spec_transmission(
    sb: &str,
    sc: &str,
    end: &str,
    tch1: &str,
    tch2: &str,
    n_audio: usize,
) -> Syms {
    let mut s = Syms::new();
    for _ in 0..3 {
        s.extend_from_slice(&[3, 3, -3, -3]);
    }
    hex_syms("5775FD", &mut s);
    hex_syms("CDF59", &mut s);
    hex_syms("5F7D", &mut s);
    hex_syms(sb, &mut s);
    hex_syms("82022028832C2AA08399EAAEF82838802E2B", &mut s);
    hex_syms("000A02822028822AAA202280A88A08A0AA02", &mut s);
    for _ in 0..n_audio {
        for h in ["CDF59", "DDDD", sc, tch1, tch2] {
            hex_syms(h, &mut s);
        }
    }
    for h in ["CDF59", "DF5D", end, tch1, tch2] {
        hex_syms(h, &mut s);
    }
    s
}

pub(super) fn put(v: &mut Vec<u8>, val: u32, n: usize) {
    for i in (0..n).rev() {
        v.push(((val >> i) & 1) as u8);
    }
}

pub(super) fn sacch_air(lead: u8, wr: u32, ty: u32, pl18: &[u8]) -> [u8; 60] {
    let mut info = vec![lead, ((wr >> 1) & 1) as u8, (wr & 1) as u8];
    put(&mut info, ty, 5);
    info.extend_from_slice(&pl18[..18]);
    let mut air = [0u8; 60];
    let _ = nxdn::encode(Ch::Sacch, &info, &mut air);
    air
}

pub(super) fn first_unit(comm: u32, uc: u32, mfr: u32) -> Vec<u8> {
    let mut b = Vec::new();
    put(&mut b, comm, 2);
    put(&mut b, uc, 9);
    put(&mut b, mfr, 7);
    b
}

pub struct FrameGen {
    pub s: Syms,
    pub(super) rng: u32,
}

impl FrameGen {
    pub fn new(seed: u32) -> Self {
        FrameGen {
            s: Syms::new(),
            rng: seed,
        }
    }
    pub(super) fn rnd(&mut self) -> u32 {
        self.rng = self.rng.wrapping_mul(1664525).wrapping_add(1013904223);
        self.rng >> 16
    }
    pub(super) fn voice_bits(&mut self) -> [u8; 144] {
        let mut t = [0u8; 144];
        for v in t.iter_mut() {
            *v = (self.rnd() & 1) as u8;
        }
        t
    }
    pub(super) fn frame(&mut self, f: u8, m: u8, sacch: &[u8; 60], t1: &[u8; 144], t2: &[u8; 144]) {
        let v = [f, 0, 0, (m >> 2) & 1, (m >> 1) & 1, m & 1, 0];
        let mut b8 = [0u8; 8];
        b8[..7].copy_from_slice(&v);
        b8[7] = v.iter().sum::<u8>() & 1;
        let mut pay = [0i8; PAYLOAD_SYM];
        for k in 0..8 {
            pay[k] = if b8[k] != 0 { -3 } else { 3 };
        }
        let mut bits = [0u8; 348];
        bits[..60].copy_from_slice(sacch);
        bits[60..204].copy_from_slice(t1);
        bits[204..].copy_from_slice(t2);
        for k in 0..174 {
            pay[8 + k] = nxdn::dibit_to_sym(bits[2 * k] << 1 | bits[2 * k + 1]);
        }
        let mut pn = [0u8; PAYLOAD_SYM];
        nxdn::pn9(&mut pn);
        self.s.extend(FSW.iter().map(|&v| v as i8));
        for k in 0..PAYLOAD_SYM {
            self.s.push(if pn[k] != 0 { -pay[k] } else { pay[k] });
        }
    }
    pub(super) fn preamble(&mut self) {
        for _ in 0..3 {
            self.s.extend_from_slice(&[3, 3, -3, -3]);
        }
        hex_syms("5775FD", &mut self.s);
    }
    /// Synchronous burst: the voice message in the SACCH, the call sign in the PICH.
    pub fn sb0(&mut self, comm: u32, uc: u32, mfr: u32, csm: &str) {
        self.preamble();
        let sa = sacch_air(1, 0, 1, &first_unit(comm, uc, mfr));
        let mut info = [0u8; 80];
        for (i, c) in csm.bytes().take(9).enumerate() {
            let d = c.wrapping_sub(b'0');
            for k in 0..4 {
                info[4 * i + k] = (d >> (3 - k)) & 1;
            }
        }
        let mut pich = [0u8; 144];
        let _ = nxdn::encode(Ch::Facch1, &info, &mut pich);
        self.frame(0, 4, &sa, &pich, &[0; 144]);
    }
    pub fn audio(&mut self, comm: u32, uc: u32, mfr: u32, n: usize) {
        let sa = sacch_air(1, 0, 1, &first_unit(comm, uc, mfr));
        for _ in 0..n {
            let (t1, t2) = (self.voice_bits(), self.voice_bits());
            self.frame(1, 3, &sa, &t1, &t2);
        }
    }
    pub fn end(&mut self, comm: u32, uc: u32, mfr: u32) {
        let sa = sacch_air(1, 0, 30, &first_unit(comm, uc, mfr));
        let (t1, t2) = (self.voice_bits(), self.voice_bits());
        self.frame(1, 5, &sa, &t1, &t2);
    }
    pub fn mfr_message(
        &mut self,
        ty: u32,
        comm: u32,
        uc: u32,
        mfr: u32,
        units: usize,
        extra: &[u8],
        reps: usize,
    ) {
        for _ in 0..reps {
            for u in 0..units {
                let pl: Vec<u8> = if u == 0 {
                    first_unit(comm, uc, mfr)
                } else {
                    (0..18)
                        .map(|i| extra.get(18 * (u - 1) + i).copied().unwrap_or(0))
                        .collect()
                };
                let sa = sacch_air((u == 0) as u8, (units - 1 - u) as u32, ty, &pl);
                let (t1, t2) = (self.voice_bits(), self.voice_bits());
                self.frame(1, 5, &sa, &t1, &t2);
            }
        }
    }
    pub fn data(&mut self, comm: u32, uc: u32, mfr: u32, a: &[u8], b: &[u8], n: usize) {
        let sa = sacch_air(1, 0, 1, &first_unit(comm, uc, mfr));
        let (mut t1, mut t2) = ([0u8; 144], [0u8; 144]);
        let _ = nxdn::encode(Ch::Facch1, a, &mut t1);
        let _ = nxdn::encode(Ch::Facch1, b, &mut t2);
        for _ in 0..n {
            self.frame(1, 4, &sa, &t1, &t2);
        }
    }
}

/// A transmission and the silence after it.
pub struct Seg {
    pub sym: Syms,
    pub gap: f64,
}

#[derive(Clone, Copy)]
pub struct Imp {
    pub fs: f64,
    pub offset_hz: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub snr_db: f64,
    pub amp: f64,
    pub invert: bool,
    pub dev_scale: f64,
    pub seed: u64,
}
impl Default for Imp {
    fn default() -> Self {
        Imp {
            fs: RATE,
            offset_hz: 0.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            snr_db: 99.0,
            amp: 0.05,
            invert: false,
            dev_scale: 1.0,
            seed: 1,
        }
    }
}

/// The frequency of the transmissions at 96 kHz (NaN: no carrier), raised-cosine pulses (roll-off 0.2).
pub fn shape(segs: &[Seg], lead: f64, dev_scale: f64, invert: bool) -> Vec<f64> {
    let (rate, sps) = (96000.0, 40usize);
    let unit = 315.0 * dev_scale;
    let span = 4 * sps;
    let g: Vec<f64> = (0..=2 * span)
        .map(|j| {
            let t = (j as f64 - span as f64) / sps as f64;
            let a = 0.2;
            let sinc = if t.abs() < 1e-9 {
                1.0
            } else {
                (PI * t).sin() / (PI * t)
            };
            let d = 1.0 - 4.0 * a * a * t * t;
            let c = if d.abs() < 1e-9 {
                PI / 4.0
            } else {
                (PI * a * t).cos() / d
            };
            sinc * c
        })
        .collect();
    let mut f = vec![f64::NAN; (lead * rate) as usize];
    for sg in segs {
        let n = sg.sym.len() * sps + 2 * span;
        let mut y = vec![0.0; n];
        for (k, &s) in sg.sym.iter().enumerate() {
            for (j, gv) in g.iter().enumerate() {
                y[k * sps + j] += s as f64 * unit * gv;
            }
        }
        f.extend(
            y[span..n - span]
                .iter()
                .map(|&v| if invert { -v } else { v }),
        );
        f.extend(std::iter::repeat_n(f64::NAN, (sg.gap * rate) as usize));
    }
    f
}

/// Add the channel to `x`.
pub fn render(x: &mut [C32], f: &[f64], m: &Imp) {
    let step = 96000.0 * (1.0 + m.clock_ppm * 1e-6) / m.fs;
    let (mut pos, mut ph) = (0.0f64, 0.0f64);
    let off = m.offset_hz + m.cfo_hz;
    for v in x.iter_mut() {
        let k = pos as usize;
        if k + 1 >= f.len() {
            break;
        }
        let (a, b) = (f[k], f[k + 1]);
        if !a.is_nan() && !b.is_nan() {
            let fq = a + (b - a) * (pos - k as f64) + off;
            ph = (ph + 2.0 * PI * fq / m.fs) % (2.0 * PI);
            *v += C32::new((m.amp * ph.cos()) as f32, (m.amp * ph.sin()) as f32);
        }
        pos += step;
    }
}

/// Noise for the carrier-to-noise ratio in 6.25 kHz.
pub fn noise(x: &mut [C32], m: &Imp) {
    if m.snr_db >= 99.0 {
        return;
    }
    let nb = m.amp * m.amp / 10f64.powf(m.snr_db / 10.0);
    let sg = (nb * m.fs / 6250.0 / 2.0).sqrt();
    let mut r = Rng::new(m.seed * 7919 + 3);
    for v in x.iter_mut() {
        *v += r.cnoise(sg);
    }
}

pub fn capture(segs: &[Seg], m: &Imp, lead: f64, tail: f64) -> Vec<C32> {
    let f = shape(segs, lead, m.dev_scale, m.invert);
    let mut x = vec![
        C32::new(0.0, 0.0);
        (f.len() as f64 / 96000.0 * m.fs) as usize + (tail * m.fs) as usize
    ];
    render(&mut x, &f, m);
    noise(&mut x, m);
    x
}

/// One call: SB0 with the call sign, `n` audio frames, the end frame.
pub fn tx_syms(uc: u32, mfr: u32, comm: u32, csm: &str, n: usize) -> Syms {
    let mut g = FrameGen::new(777 + uc);
    g.sb0(comm, uc, mfr, csm);
    g.audio(comm, uc, mfr, n);
    g.end(comm, uc, mfr);
    g.s
}

pub fn generator() -> Box<dyn Generator> {
    let segs = [
        Seg {
            sym: tx_syms(1, 0, 0, "100000001", 12),
            gap: 0.6,
        },
        Seg {
            sym: tx_syms(511, 5, 1, "123456789", 12),
            gap: 0.6,
        },
    ];
    let m = Imp {
        amp: 0.5,
        ..Imp::default()
    };
    Box::new(LoopGen::new(ID, capture(&segs, &m, 0.3, 0.5), 0.005, 11))
}
