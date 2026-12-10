// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow receive chain at one internal rate (4, 8 or 16 Msps): front end, STF delay-and-correlate detector (lag 8 us), and per
//! candidate the long training symbols (timing, residual offset, channel), the SIG field of the S1G_1M / S1G_SHORT / S1G_LONG
//! preambles (the long one told by the QBPSK rotation of its second SIG symbol) and the data field (BCC, MCS 0 - 10, one stream).
//! Several streams, STBC, LDPC, A-MPDU and NDP are reported from the SIG field only. Port of core/src/halow/halow_chain.cpp and
//! halow_demod.cpp.

use super::phy::*;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::Resampler;
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;

mod demod;
mod frame;

use demod::*;

const THR: f64 = 0.30;

/// One PPDU the chain read.
#[derive(Clone, Debug)]
pub struct Event {
    pub sig: Sig,
    /// Some: the data field was decoded (bytes with their FCS, not yet checked).
    pub psdu: Option<Vec<u8>>,
    pub why: &'static str,
    pub cfo_hz: f64,
    pub rssi: f32,
    pub snr_db: f32,
    /// Chain-rate sample of the first long training symbol.
    pub at: i64,
}

#[derive(Clone, Copy, Default, Debug)]
pub struct Stats {
    pub preambles: u64,
    pub sig_ok: u64,
    pub sig_bad: u64,
    pub data_bad: u64,
    pub per_width: [u64; NUM_WIDTHS],
}

#[derive(Clone, Default)]
struct Cand {
    fire: i64,
    cfo: f64,
    stage: u8,
    s0: i64,
    cfo_total: f64,
    w: usize,
    b1: i64,
    sig: Sig,
    h: Vec<Complex32>,
    sigma2: f32,
    rssi: f32,
    snr: f32,
}

/// FFT of symbol windows and the per-symbol demodulation.
struct Demod {
    n: usize,
    fft: Arc<dyn rustfft::Fft<f32>>,
    y: Vec<Complex32>,
}

fn polar(a: f64) -> Complex32 {
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

/// One receive chain.
pub struct Chain {
    ri: f64,
    s: i64,
    n: usize,
    lag: usize,
    k_w: usize,
    k_run_min: i32,
    delta: i64,
    back: i64,
    gate: i64,
    widths: Vec<usize>,
    mask: u32,
    dm: Demod,
    pub stats: Stats,
    rs: Option<Resampler>,
    rs_out: Vec<Complex32>,
    buf: Vec<Complex32>,
    p_re: Vec<f32>,
    p_im: Vec<f32>,
    q1: Vec<f32>,
    q2: Vec<f32>,
    base: i64,
    g: i64,
    sa: (f64, f64),
    sp1: f64,
    sp2: f64,
    run: i32,
    armed: bool,
    quiet_until: i64,
    cands: VecDeque<Cand>,
    ltf_t: Vec<Vec<Complex32>>,
    ltf_s: Vec<Vec<f32>>,
}

impl Chain {
    /// `in_rate`: rate of the input; `ri`: 4, 8 or 16 Msps; `widths`: the channel widths this chain tries.
    pub fn new(in_rate: f64, ri: f64, widths: &[usize]) -> Self {
        let s = (ri / 4e6).round().max(1.0) as i64;
        let su = s as usize;
        let gate = if widths.contains(&W1) {
            2300
        } else {
            (240e-6 * ri) as i64 + 500 * s
        };
        let direct = (in_rate - ri).abs() < 1.0;
        Chain {
            ri,
            s,
            n: 128 * su,
            lag: 32 * su,
            k_w: 96 * su,
            k_run_min: 64 * s as i32,
            delta: 8 * s,
            back: 520 * s,
            gate,
            widths: widths.to_vec(),
            mask: 31,
            dm: Demod::new(128 * su),
            stats: Stats::default(),
            rs: (!direct).then(|| Resampler::new(in_rate, ri)),
            rs_out: Vec::new(),
            buf: Vec::new(),
            p_re: Vec::new(),
            p_im: Vec::new(),
            q1: Vec::new(),
            q2: Vec::new(),
            base: 0,
            g: 0,
            sa: (0.0, 0.0),
            sp1: 0.0,
            sp2: 0.0,
            run: 0,
            armed: true,
            quiet_until: 0,
            cands: VecDeque::new(),
            ltf_t: (0..NUM_WIDTHS)
                .map(|w| {
                    if nfft(w) == 128 * su {
                        ltf_time(w)
                    } else {
                        Vec::new()
                    }
                })
                .collect(),
            ltf_s: (0..NUM_WIDTHS).map(ltf_spectrum).collect(),
        }
    }

    pub fn rate(&self) -> f64 {
        self.ri
    }

    pub fn set_width_mask(&mut self, m: u32) {
        self.mask = m;
    }

    fn active(&self) -> bool {
        self.widths.iter().any(|&w| self.mask >> w & 1 != 0)
    }

    /// Takes samples centred on the channel; events of PPDUs read go to `ev`.
    pub fn feed(&mut self, x: &[Complex32], ev: &mut Vec<Event>) {
        if !self.active() {
            return;
        }
        if let Some(rs) = &mut self.rs {
            let mut o = std::mem::take(&mut self.rs_out);
            rs.process(x, &mut o);
            self.detect(&o);
            self.rs_out = o;
        } else {
            self.detect(x);
        }
        self.process(ev);
    }

    fn detect(&mut self, y: &[Complex32]) {
        if y.is_empty() {
            return;
        }
        let n0 = self.buf.len();
        let n = y.len();
        self.buf.extend_from_slice(y);
        let l = self.lag;
        for i in n0..n0 + n {
            let (yr, yi) = (self.buf[i].re, self.buf[i].im);
            let (zr, zi) = if i >= l {
                (self.buf[i - l].re, self.buf[i - l].im)
            } else {
                (0.0, 0.0)
            };
            self.p_re.push(yr * zr + yi * zi);
            self.p_im.push(yi * zr - yr * zi);
            self.q1.push(yr * yr + yi * yi);
            self.q2.push(zr * zr + zi * zi);
        }
        self.g += n as i64;
        let w = self.k_w;
        for i in n0..n0 + n {
            let (mut dr, mut di, mut d1, mut d2) = (
                self.p_re[i] as f64,
                self.p_im[i] as f64,
                self.q1[i] as f64,
                self.q2[i] as f64,
            );
            if i >= w {
                dr -= self.p_re[i - w] as f64;
                di -= self.p_im[i - w] as f64;
                d1 -= self.q1[i - w] as f64;
                d2 -= self.q2[i - w] as f64;
            }
            self.sa.0 += dr;
            self.sa.1 += di;
            self.sp1 += d1;
            self.sp2 += d2;
            let a2 = self.sa.0 * self.sa.0 + self.sa.1 * self.sa.1;
            let pp = self.sp1 * self.sp2 + 1e-30;
            if a2 > THR * THR * pp && self.sp1 > 1e-8 {
                self.run += 1;
            } else {
                self.run = 0;
            }
            if a2 < 0.09 * pp {
                self.armed = true;
            }
            let n_abs = self.base + i as i64;
            if self.armed && self.run >= self.k_run_min && n_abs >= self.quiet_until {
                self.armed = false;
                self.stats.preambles += 1;
                if self.cands.len() >= 8 {
                    continue;
                }
                let (mut sr, mut si) = (0f64, 0f64);
                for k in 1..=(64 * self.s as usize).min(i + 1) {
                    sr += self.p_re[i + 1 - k] as f64;
                    si += self.p_im[i + 1 - k] as f64;
                }
                self.cands.push_back(Cand {
                    fire: n_abs,
                    cfo: si.atan2(sr) * self.ri / (2.0 * PI * self.lag as f64),
                    sigma2: 1e-9,
                    rssi: -200.0,
                    ..Cand::default()
                });
            }
        }
        // the sliding sums drift in floating point: re-sum them exactly once in a while
        if self.g % (1 << 20) < n as i64 {
            let e = self.buf.len();
            let st = e.saturating_sub(w);
            self.sa = (
                self.p_re[st..e].iter().map(|&v| v as f64).sum(),
                self.p_im[st..e].iter().map(|&v| v as f64).sum(),
            );
            self.sp1 = self.q1[st..e].iter().map(|&v| v as f64).sum();
            self.sp2 = self.q2[st..e].iter().map(|&v| v as f64).sum();
        }
    }

    /// Samples s0 .. end rotated by -cfo.
    fn make_seg(&self, s0: i64, end: i64, cfo: f64) -> Option<Vec<Complex32>> {
        if s0 < self.base || end > self.g || end <= s0 || end - s0 > 131_072 * self.s {
            return None;
        }
        let w = -2.0 * PI * cfo / self.ri;
        let off = (s0 - self.base) as usize;
        Some(
            self.buf[off..off + (end - s0) as usize]
                .iter()
                .enumerate()
                .map(|(i, v)| v * polar(w * i as f64))
                .collect(),
        )
    }

    fn sig_start(&self, w: usize, b1: i64) -> i64 {
        let n = self.n as i64;
        let full = n + n / 4;
        if w == W1 {
            b1 - n / 4 + 4 * full
        } else {
            b1 + 2 * n
        }
    }
    fn data_start(&self, s: &Sig, b1: i64) -> i64 {
        let n = self.n as i64;
        self.sig_start(s.w, b1)
            + (info(s.w).sig_syms + extra_syms(s.pre, s.nsts)) as i64 * (n + n / 4)
    }
    fn nsym_of(s: &Sig) -> usize {
        if s.ndp {
            0
        } else if s.agg {
            s.len
        } else {
            data_symbols(s.w, s.mcs, s.len, s.nss(), s.stbc)
        }
    }
    fn frame_end(&self, s: &Sig, b1: i64) -> i64 {
        self.data_start(s, b1) + (Self::nsym_of(s) * sym_len(s.w, s.sgi)) as i64
    }

    fn process(&mut self, ev: &mut Vec<Event>) {
        while let Some(mut c) = self.cands.pop_front() {
            if c.fire < self.quiet_until && c.stage == 0 {
                continue;
            }
            if self.try_cand(&mut c, ev) == 2 {
                self.cands.push_front(c);
                break;
            }
        }
        let s = self.s;
        let mut keep = self.g - 16_384 * s;
        if let Some(c) = self.cands.front() {
            keep = keep.min(if c.stage == 0 {
                c.fire - self.back - 8
            } else {
                c.s0
            });
        }
        if keep > self.base && keep - self.base > 262_144 * s {
            let drop = ((keep - self.base - 16_384 * s) as usize).min(self.buf.len());
            if drop > 0 {
                self.buf.drain(..drop);
                self.p_re.drain(..drop);
                self.p_im.drain(..drop);
                self.q1.drain(..drop);
                self.q2.drain(..drop);
                self.base += drop as i64;
            }
        }
        while self.cands.len() > 8 {
            self.cands.pop_front();
        }
    }
}
