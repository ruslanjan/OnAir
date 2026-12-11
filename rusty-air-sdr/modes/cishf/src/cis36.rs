// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CIS-36 (MFSK-36 duplex ARQ), identification only: tone count, 40 Hz spacing, 10 / 20 / 40 Bd, the three tone groups.
//! Port of Cis36Decoder in core/src/cishf/cishf_dsp.cpp.

use crate::dsp::{Decoder, RATE, Sink, Status, kv, median, parabola};
use num_complex::Complex64;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_hfutil::common::FftC;
use std::collections::VecDeque;
use std::f64::consts::PI;

const L: usize = 300;
const H: usize = 150;
const F: usize = 1024;

#[derive(Clone, Copy)]
struct Rec {
    f: f64,
    ok: bool,
}

pub struct Cis36Decoder {
    fft: FftC,
    win: Vec<f32>,
    buf: Vec<Complex32>,
    rec: VecDeque<Rec>,
    since_ana: u32,
    reported: bool,
    st: Status,
    v: Vec<Complex32>,
}

impl Cis36Decoder {
    pub fn new() -> Self {
        Cis36Decoder {
            fft: FftC::new(F),
            win: (0..L)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / L as f64).cos()) as f32)
                .collect(),
            buf: Vec::new(),
            rec: VecDeque::new(),
            since_ana: 0,
            reported: false,
            st: Status::default(),
            v: vec![Complex32::default(); F],
        }
    }

    fn frame(&mut self) {
        self.v.iter_mut().for_each(|x| *x = Complex32::default());
        for i in 0..L {
            self.v[i] = self.buf[i] * self.win[i];
        }
        self.fft.forward(&mut self.v);
        let p: Vec<f64> = self.v.iter().map(|x| x.norm_sqr() as f64).collect();
        let b0 = (150.0 / RATE * F as f64) as usize;
        let b1 = (4500.0 / RATE * F as f64) as usize;
        let mut best = b0;
        for b in b0..=b1 {
            if p[b] > p[best] {
                best = b;
            }
        }
        let mut q = p.clone();
        let med = median(&mut q);
        let ok = p[best] > 25.0 * med;
        let d = parabola(p[best - 1], p[best], p[best + 1]);
        self.rec.push_back(Rec {
            f: (best as f64 + d) * RATE / F as f64,
            ok,
        });
        if self.rec.len() > 80 * 12 {
            self.rec.pop_front();
        }
    }

    fn analyse(&mut self, sink: &mut Sink) {
        let mut s = Status::default();
        // tone histogram, 2 Hz bins up to 6 kHz
        let mut h = vec![0f64; 3000];
        let mut nok = 0usize;
        for r in &self.rec {
            if r.ok {
                let b = (r.f / 2.0) as i64;
                if (0..3000).contains(&b) {
                    h[b as usize] += 1.0;
                }
                nok += 1;
            }
        }
        if nok < 80 {
            s.mode = "searching for an MFSK signal".into();
            self.st = s;
            self.reported = false;
            return;
        }
        let mut hs = vec![0f64; 3000];
        for i in 2..2998 {
            hs[i] = h[i - 2] * 0.25 + h[i - 1] * 0.75 + h[i] + h[i + 1] * 0.75 + h[i + 2] * 0.25;
        }
        let mut tones: Vec<(f64, f64)> = Vec::new(); // frequency, weight
        let min_w = (nok as f64 * 0.004).max(3.0);
        for i in 7..2993 {
            if hs[i] < min_w || hs[i] < hs[i - 1] || hs[i] < hs[i + 1] {
                continue;
            }
            if (-7i64..=7).any(|j| j != 0 && hs[(i as i64 + j) as usize] > hs[i]) {
                continue;
            }
            let (mut sw, mut sf) = (0.0, 0.0);
            for j in i - 4..=i + 4 {
                sw += h[j];
                sf += h[j] * (j as f64 + 0.5) * 2.0;
            }
            if sw > 0.0 && tones.last().is_none_or(|t| sf / sw - t.0 > 14.0) {
                tones.push((sf / sw, sw));
            }
        }
        let nt = tones.len();
        if nt < 4 {
            s.mode = "a few tones only: not an MFSK signal".into();
            self.st = s;
            self.reported = false;
            return;
        }
        // tone spacing: the widest grid that the tones sit on
        let mut sp = 0.0;
        let mut c = 100.0;
        while c >= 15.0 {
            let mut z = Complex64::default();
            let mut w = 0.0;
            for t in &tones {
                z += Complex64::from_polar(t.1, 2.0 * PI * t.0 / c);
                w += t.1;
            }
            if z.norm() / w > 0.85 {
                sp = c;
                break;
            }
            c -= 0.05;
        }
        // symbol rate from the tone changes
        let (mut changes, mut pairs) = (0usize, 0usize);
        for i in 1..self.rec.len() {
            let (a, b) = (self.rec[i - 1], self.rec[i]);
            if a.ok && b.ok {
                pairs += 1;
                if (b.f - a.f).abs() > (sp * 0.5).max(8.0) {
                    changes += 1;
                }
            }
        }
        let rate_fr = RATE / H as f64;
        let baud = if pairs > 0 {
            changes as f64 / pairs as f64 * rate_fr / (1.0 - 1.0 / nt as f64).max(0.5)
        } else {
            0.0
        };
        let mut snapped = 0.0;
        for b in [10.0, 20.0, 40.0] {
            if (baud - b).abs() < 0.3 * b {
                snapped = b;
            }
        }
        let gaps = (1..nt)
            .filter(|&i| sp > 0.0 && (tones[i].0 - tones[i - 1].0 - 2.0 * sp).abs() < 0.25 * sp)
            .count();
        let (lo, hi) = (tones[0].0, tones[nt - 1].0);
        let span = hi - lo;
        let cis36 = sp > 37.0 && sp < 43.0 && nt >= 20 && span > 1000.0 && span < 1500.0;
        s.state = 1;
        let shown = if snapped > 0.0 { snapped } else { baud };
        s.mode = if cis36 {
            format!("CIS-36 (MFSK-36): {nt} tones at {sp:.1} Hz spacing, about {shown:.0} Bd")
        } else {
            format!(
                "MFSK, {nt} tones at {sp:.1} Hz spacing, about {baud:.0} Bd: does not match CIS-36"
            )
        };
        s.params = vec![
            kv("identified", if cis36 { "CIS-36" } else { "no" }),
            kv("tones seen", nt.to_string()),
            kv(
                "spacing",
                if sp > 0.0 {
                    format!("{sp:.1} Hz")
                } else {
                    "-".into()
                },
            ),
            kv("lowest / highest", format!("{lo:.0} / {hi:.0} Hz")),
            kv("span", format!("{span:.0} Hz")),
            kv(
                "symbol rate",
                if snapped > 0.0 {
                    format!("{snapped:.0} Bd")
                } else {
                    format!("about {baud:.1} Bd")
                },
            ),
            kv("double gaps", format!("{gaps} (control tones not sent)")),
        ];
        if cis36 && !self.reported {
            sink.event_with(s.mode.clone(), s.params.clone());
            self.reported = true;
        }
        if !cis36 {
            self.reported = false;
        }
        self.st = s;
    }
}

impl Default for Cis36Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder for Cis36Decoder {
    fn reset(&mut self) {
        self.buf.clear();
        self.rec.clear();
        self.st = Status::default();
        self.since_ana = 0;
        self.reported = false;
    }
    fn push(&mut self, x: &[Complex32], s: &mut Sink) {
        self.buf.extend_from_slice(x);
        let mut off = 0;
        while self.buf.len() - off >= L {
            // frame reads buf[0..L]: shift the view
            if off > 0 {
                self.buf.drain(..off);
                off = 0;
            }
            self.frame();
            off += H;
            self.since_ana += 1;
            if self.since_ana >= 80 {
                self.since_ana = 0;
                self.analyse(s);
            }
        }
        self.buf.drain(..off);
    }
    fn status(&self) -> Status {
        self.st.clone()
    }
}
