// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CIS-3000, identification only: a single carrier 8-PSK at 3000 Bd, from its symbol-rate line and the carrier lines of the
//! matched-filtered symbols raised to the 2nd, 4th and 8th power. Port of Cis3000Decoder in core/src/cishf/cishf_dsp.cpp.

use crate::dsp::{Decoder, OCC_THR, Psd, RATE, Sink, Status, kv, median, psk_name, rrc, snr_db_of};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_hfutil::common::FftC;
use std::f64::consts::PI;

const BLOCK: usize = 12000;
const N: usize = 16384;
const NS: usize = 4096;

pub struct Cis3000Decoder {
    fft: FftC,
    fft_s: FftC,
    rrc: Vec<f32>,
    psd: Psd,
    buf: Vec<Complex32>,
    acc: Vec<f64>,
    blocks: u32,
    fc_prev: f64,
    reported: bool,
    st: Status,
}

impl Cis3000Decoder {
    pub fn new() -> Self {
        Cis3000Decoder {
            fft: FftC::new(N),
            fft_s: FftC::new(NS),
            // roll-off 0.15 (not published; the matched filter only has to be close), 4 samples a symbol at 3000 Bd
            rrc: rrc(0.15, 4, 8).into_iter().map(|v| v as f32).collect(),
            psd: Psd::new(0.15),
            buf: Vec::with_capacity(BLOCK + 4096),
            acc: vec![0.0; N],
            blocks: 0,
            fc_prev: 0.0,
            reported: false,
            st: Status::default(),
        }
    }

    fn clear_acc(&mut self) {
        self.acc.iter_mut().for_each(|v| *v = 0.0);
    }

    fn block(&mut self, sink: &mut Sink) {
        let mut s = Status::default();
        let occ = if self.psd.frames() >= 4 {
            self.psd.occupied(100.0, 5900.0, OCC_THR, 60.0, 800.0)
        } else {
            None
        };
        let Some((f0, f1)) = occ else {
            s.mode = "searching for a single-carrier PSK signal".into();
            self.st = s;
            self.blocks = 0;
            self.reported = false;
            self.clear_acc();
            return;
        };
        let fc = 0.5 * (f0 + f1);
        if self.blocks > 0 && (fc - self.fc_prev).abs() > 40.0 {
            self.blocks = 0;
            self.clear_acc();
        }
        self.fc_prev = fc;
        let w = -2.0 * PI * fc / RATE;
        let y: Vec<Complex32> = (0..BLOCK)
            .map(|i| {
                let a = (w * i as f64) % (2.0 * PI);
                self.buf[i] * Complex32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect();
        // |y|^2: the symbol rate line
        let mean = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / BLOCK as f64;
        let mut v = vec![Complex32::default(); N];
        for i in 0..BLOCK {
            v[i] = Complex32::new((y[i].norm_sqr() as f64 - mean) as f32, 0.0);
        }
        self.fft.forward(&mut v);
        for i in 0..N {
            self.acc[i] += v[i].norm_sqr() as f64;
        }
        self.blocks += 1;
        let bh = RATE / N as f64;
        let (fb, rb) = {
            let (b0, b1) = ((500.0 / bh).floor() as usize, (5000.0 / bh).ceil() as usize);
            let mut bb = b0;
            let mut vals = Vec::with_capacity(b1 - b0 + 1);
            for b in b0..=b1 {
                vals.push(self.acc[b]);
                if self.acc[b] > self.acc[bb] {
                    bb = b;
                }
            }
            let med = median(&mut vals);
            (
                bb as f64 * bh,
                10.0 * (self.acc[bb] / med.max(1e-30)).max(1e-30).log10(),
            )
        };
        // carrier lines of the matched-filtered symbols: u^2, u^4, u^8, the best of the 4 sample phases
        let (mut r2, mut r4, mut r8) = (0.0f64, 0.0f64, 0.0f64);
        let (mut f2, mut f4, mut f8) = (0.0, 0.0, 0.0);
        let nt = self.rrc.len();
        let mut mf = vec![Complex32::default(); BLOCK];
        for i in nt..BLOCK {
            let mut a = Complex32::default();
            for j in 0..nt {
                a += y[i - j] * self.rrc[j];
            }
            mf[i] = a;
        }
        let mut vs = vec![Complex32::default(); NS];
        let mut pw = vec![0f64; NS];
        for ph in 0..4 {
            for q in 1..=3 {
                vs.iter_mut().for_each(|x| *x = Complex32::default());
                for (m, i) in (nt + ph..BLOCK).step_by(4).take(NS).enumerate() {
                    let a = mf[i].norm();
                    let u = if a > 0.0 {
                        mf[i] / a
                    } else {
                        Complex32::default()
                    };
                    let mut w = u * u;
                    if q >= 2 {
                        w *= w;
                    }
                    if q >= 3 {
                        w *= w;
                    }
                    vs[m] = w;
                }
                self.fft_s.forward(&mut vs);
                let mut bb = 0;
                for b in 0..NS {
                    pw[b] = vs[b].norm_sqr() as f64;
                    if pw[b] > pw[bb] {
                        bb = b;
                    }
                }
                let pk = pw[bb];
                let med = median(&mut pw);
                let rr = 10.0 * (pk / med.max(1e-30)).max(1e-30).log10();
                let fl = (if bb < NS / 2 {
                    bb as f64
                } else {
                    bb as f64 - NS as f64
                }) * 3000.0
                    / NS as f64;
                match q {
                    1 if rr > r2 => (r2, f2) = (rr, fl),
                    2 if rr > r4 => (r4, f4) = (rr, fl),
                    3 if rr > r8 => (r8, f8) = (rr, fl),
                    _ => {}
                }
            }
        }
        // the carrier lines: the best of 4 phases is taken, so a higher bar than one spectrum
        let (thr, thr_l) = (16.0, 20.0);
        let order = if r2 > thr_l {
            2
        } else if r4 > thr_l {
            4
        } else if r8 > thr_l {
            8
        } else {
            0
        };
        let fine = match order {
            2 => f2 / 2.0,
            4 => f4 / 4.0,
            8 => f8 / 8.0,
            _ => 0.0,
        };
        let rate_ok = rb > thr;
        s.state = 1;
        s.snr_db = snr_db_of(&self.psd, f0, f1);
        let is3000 = rate_ok && fb > 2900.0 && fb < 3100.0 && order == 8;
        s.mode = if is3000 {
            format!("CIS-3000: 8-PSK, {fb:.0} Bd, centre {:.0} Hz", fc + fine)
        } else {
            format!(
                "PSK signal {:.0} Hz wide: {}, {}: no CIS-3000 match",
                f1 - f0,
                if rate_ok {
                    format!("{fb:.0} Bd")
                } else {
                    "no symbol rate line".into()
                },
                psk_name(order)
            )
        };
        s.params = vec![
            kv("identified", if is3000 { "CIS-3000" } else { "no" }),
            kv("band", format!("{f0:.0} .. {f1:.0} Hz")),
            kv("centre", format!("{:.1} Hz", fc + fine)),
            kv(
                "symbol rate",
                if rate_ok {
                    format!("{fb:.1} Bd")
                } else {
                    "-".into()
                },
            ),
            kv("modulation", psk_name(order)),
            kv(
                "lines y^2 / y^4 / y^8",
                format!("{r2:.0} / {r4:.0} / {r8:.0} dB"),
            ),
            kv("rate line", format!("{rb:.0} dB")),
            kv("SNR", format!("{:.1} dB", s.snr_db)),
        ];
        if is3000 && !self.reported {
            sink.event_with(s.mode.clone(), s.params.clone());
            self.reported = true;
        }
        if !is3000 {
            self.reported = false;
        }
        if self.blocks >= 8 {
            self.acc.iter_mut().for_each(|v| *v *= 0.5);
            self.blocks = 4;
        }
        self.st = s;
    }
}

impl Default for Cis3000Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder for Cis3000Decoder {
    fn reset(&mut self) {
        self.buf.clear();
        self.st = Status::default();
        self.psd.reset();
        self.clear_acc();
        self.blocks = 0;
        self.reported = false;
    }
    fn push(&mut self, x: &[Complex32], s: &mut Sink) {
        // cut at the block's end: the spectrum then holds the same samples whatever the input block size
        let mut x = x;
        while !x.is_empty() {
            let n = x.len().min(BLOCK.saturating_sub(self.buf.len()).max(1));
            let (piece, rest) = x.split_at(n);
            x = rest;
            self.psd.push(piece);
            self.buf.extend_from_slice(piece);
            if self.buf.len() >= BLOCK {
                self.block(s);
                self.buf.drain(..BLOCK);
            }
        }
    }
    fn status(&self) -> Status {
        self.st.clone()
    }
}
