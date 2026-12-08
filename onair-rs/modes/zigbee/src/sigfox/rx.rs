// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Sigfox uplink receiver. Port of core/src/ism/ism_sigfox.cpp (the demodulator is the C++ app's own) and of
//! core/src/sigfox/sigfox_rx.cpp (the mode). The dial (band centre) is at 0 Hz in the input; the input is low-passed and
//! decimated to about 400 kHz, a ~100 Hz resolution spectrogram over +-98 kHz is watched for narrow carriers that stay up, and
//! when one ends it is demodulated: carrier frequency from the squared signal, symbol timing, differential bits (both polarities
//! tried), preamble, frame type, convolution code, CRC. The three repetitions of a message (ranks 1 - 3, on other frequencies)
//! are merged into one message. The authentication code is shown as received, never checked.

use super::proto::{self, PREAMBLE_BITS};
use crate::util::hex;
use onair_core::{Complex32, Decode, Hz, ImageOut, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

const BAND_HZ: f64 = 98e3;
const AVG: usize = 8;
const THR: f32 = 3.1;
const TRACK_HZ: f64 = 350.0;
const MIN_DUR: f64 = 0.1;
const MAX_DUR: f64 = 3.2;
const GAP: f64 = 0.15;
const SURE: f64 = 0.3;
const RING_SEC: f64 = 3.8;
pub const COLS: usize = 192;
const ROWS_MAX: usize = 160;
const MSG_MAX: usize = 300;
const MAX_TRACKS: usize = 400;

type C64 = rustfft::num_complex::Complex<f64>;

/// One message: its repetitions merged.
#[derive(Clone, Debug, Default)]
pub struct Message {
    pub sec: f64,
    pub id: u32,
    pub seq: u32,
    pub payload: Vec<u8>,
    pub auth: Vec<u8>,
    pub crc: u16,
    pub frame_type: u16,
    pub li: u8,
    pub downlink_request: bool,
    pub single_bit: bool,
    pub bit_value: bool,
    pub control: bool,
    pub container: usize,
    pub rank_mask: u8,
    pub baud: u32,
    pub reps: u32,
    pub freqs: Vec<f64>,
    pub rep_secs: Vec<f64>,
    pub level_db: f32,
}

impl Message {
    pub fn payload_text(&self) -> String {
        if self.single_bit {
            format!("bit {}", self.bit_value as u8)
        } else if self.payload.is_empty() {
            "(no payload)".into()
        } else {
            hex(&self.payload, "")
        }
    }
}

#[derive(Clone, Debug)]
struct Track {
    f: f64,
    start: u64,
    last: u64,
    peak: f32,
    dead: bool,
}

/// The receiver core (ism_sigfox.cpp's SigfoxRx).
pub struct SigfoxCore {
    pub dial_hz: f64,
    on: bool,
    d1: usize,
    fs1: f64,
    taps: Vec<f32>,
    rot: C64,
    osc: C64,
    pend: Vec<Complex32>,
    ring: Vec<Complex32>,
    total1: u64,
    n: usize,
    hop: usize,
    nb: usize,
    k_lo: i64,
    bin_hz: f64,
    fft: Option<Arc<dyn Fft<f32>>>,
    scratch: Vec<Complex32>,
    win: Vec<f32>,
    fb: Vec<Complex32>,
    hist: Vec<Vec<f32>>,
    sum: Vec<f32>,
    e: Vec<f32>,
    hpos: usize,
    nframes: u64,
    wf_acc: Vec<f32>,
    col_of: Vec<usize>,
    wf_frames: usize,
    row_frames: usize,
    pub rows: Vec<u8>,
    pub row_count: u64,
    tracks: Vec<Track>,
    pub carriers: u64,
    pub frames: u64,
    pub messages: Vec<Message>,
    /// Indexes into `messages` of new messages since the last take.
    new_msgs: Vec<(u32, u32, Vec<u8>)>,
    planner: FftPlanner<f32>,
}

impl SigfoxCore {
    pub fn new(rate: f64, dial_off: f64, dial_hz: f64) -> Self {
        let mut s = SigfoxCore {
            dial_hz,
            on: false,
            d1: 1,
            fs1: 0.0,
            taps: Vec::new(),
            rot: C64::new(1.0, 0.0),
            osc: C64::new(1.0, 0.0),
            pend: Vec::new(),
            ring: Vec::new(),
            total1: 0,
            n: 256,
            hop: 128,
            nb: 0,
            k_lo: 0,
            bin_hz: 100.0,
            fft: None,
            scratch: Vec::new(),
            win: Vec::new(),
            fb: Vec::new(),
            hist: Vec::new(),
            sum: Vec::new(),
            e: Vec::new(),
            hpos: 0,
            nframes: 0,
            wf_acc: vec![0.0; COLS],
            col_of: Vec::new(),
            wf_frames: 0,
            row_frames: 20,
            rows: Vec::new(),
            row_count: 0,
            tracks: Vec::new(),
            carriers: 0,
            frames: 0,
            messages: Vec::new(),
            new_msgs: Vec::new(),
            planner: FftPlanner::new(),
        };
        if !(rate.is_finite() && rate >= 4e5) {
            return s;
        }
        let dial_off = if dial_off.is_finite() { dial_off } else { 0.0 };
        s.on = true;
        s.d1 = ((rate / 400e3).floor() as usize).max(1);
        s.fs1 = rate / s.d1 as f64;
        let fc = 108e3;
        let nt = ((3.3 * rate / (50e3f64).max(s.fs1 - 2.0 * fc)).ceil() as usize).max(15) | 1;
        let mut taps = vec![0f32; nt];
        let mut sum = 0.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let m = i as f64 - (nt - 1) as f64 / 2.0;
            let f = fc / rate;
            let h = if m == 0.0 {
                2.0 * f
            } else {
                (2.0 * PI * f * m).sin() / (PI * m)
            };
            let v = h * (0.54 - 0.46 * (2.0 * PI * i as f64 / (nt - 1) as f64).cos());
            *t = v as f32;
            sum += v;
        }
        for t in taps.iter_mut() {
            *t = (*t as f64 / sum) as f32;
        }
        s.taps = taps;
        s.rot = C64::from_polar(1.0, -2.0 * PI * dial_off / rate);
        s.ring = vec![Complex32::new(0.0, 0.0); (RING_SEC * s.fs1) as usize];
        let mut n = 256;
        while n < 65536 && s.fs1 / (n as f64 * 2.0) >= 80.0 {
            n *= 2;
        }
        s.n = n;
        s.hop = n / 2;
        s.bin_hz = s.fs1 / n as f64;
        let fft = s.planner.plan_fft_forward(n);
        s.scratch = vec![Complex32::new(0.0, 0.0); fft.get_inplace_scratch_len()];
        s.fft = Some(fft);
        s.win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        s.fb = vec![Complex32::new(0.0, 0.0); n];
        let half = (BAND_HZ / s.bin_hz) as usize;
        s.nb = 2 * half + 1;
        s.k_lo = -(half as i64);
        s.hist = vec![vec![0.0; s.nb]; AVG];
        s.sum = vec![0.0; s.nb];
        s.e = vec![0.0; s.nb];
        s.col_of = (0..s.nb).map(|j| j * COLS / s.nb).collect();
        s.row_frames = ((0.1 * s.fs1 / s.hop as f64).round() as usize).max(1);
        s
    }

    pub fn active(&self) -> bool {
        self.on
    }

    pub fn seconds(&self) -> f64 {
        if self.fs1 > 0.0 {
            self.total1 as f64 / self.fs1
        } else {
            0.0
        }
    }

    /// Messages that appeared since the last call (id, seq, payload), oldest first.
    pub fn take_new(&mut self) -> Vec<(u32, u32, Vec<u8>)> {
        std::mem::take(&mut self.new_msgs)
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if !self.on {
            return;
        }
        let nt = self.taps.len();
        for chunk in x.chunks(4096) {
            for &v in chunk {
                let v = if v.re.is_finite() && v.im.is_finite() {
                    v
                } else {
                    Complex32::new(0.0, 0.0)
                };
                self.osc *= self.rot;
                self.pend
                    .push(v * Complex32::new(self.osc.re as f32, self.osc.im as f32));
            }
            let a = self.osc.norm();
            if a > 0.0 {
                self.osc /= a;
            } else {
                self.osc = C64::new(1.0, 0.0);
            }
            let mut pos = 0;
            while pos + nt <= self.pend.len() {
                let (mut re, mut im) = (0f32, 0f32);
                for (t, p) in self.taps.iter().zip(&self.pend[pos..pos + nt]) {
                    re += t * p.re;
                    im += t * p.im;
                }
                pos += self.d1;
                self.push1(Complex32::new(re, im));
            }
            self.pend.drain(..pos.min(self.pend.len()));
        }
    }

    fn push1(&mut self, v: Complex32) {
        let r = self.ring.len() as u64;
        self.ring[(self.total1 % r) as usize] = v;
        self.total1 += 1;
        if self.total1.is_multiple_of(self.hop as u64) && self.total1 >= self.n as u64 {
            self.frame();
        }
    }

    fn sec(&self, s: u64) -> f64 {
        s as f64 / self.fs1
    }

    fn frame(&mut self) {
        let n = self.n;
        let base = self.total1 - n as u64;
        let r = self.ring.len();
        let b0 = (base % r as u64) as usize;
        for i in 0..n {
            self.fb[i] = self.ring[(b0 + i) % r] * self.win[i];
        }
        if let Some(f) = &self.fft {
            f.process_with_scratch(&mut self.fb, &mut self.scratch);
        }
        let h = &mut self.hist[self.hpos];
        for j in 0..self.nb {
            let k = self.k_lo + j as i64;
            let k = if k < 0 { k + n as i64 } else { k } as usize;
            let p = self.fb[k].norm_sqr();
            self.sum[j] += p - h[j];
            h[j] = p;
        }
        self.hpos = (self.hpos + 1) % AVG;
        self.nframes += 1;
        if self.nframes < AVG as u64 + 1 {
            return;
        }
        for j in 0..self.nb {
            self.e[j] = self.sum[j].max(0.0) / AVG as f32;
        }
        let mut srt = self.e.clone();
        let mid = self.nb / 2;
        srt.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let noise = srt[mid].max(1e-20);
        let thr = THR * noise;
        // waterfall
        for j in 0..self.nb {
            let c = self.col_of[j];
            self.wf_acc[c] = self.wf_acc[c].max(self.e[j] / noise);
        }
        self.wf_frames += 1;
        if self.wf_frames >= self.row_frames {
            self.wf_frames = 0;
            for c in 0..COLS {
                let db = 10.0 * (self.wf_acc[c].max(1e-3) as f64).log10();
                self.rows.push((db * 6.0).clamp(0.0, 255.0) as u8);
                self.wf_acc[c] = 0.0;
            }
            self.row_count += 1;
            if self.rows.len() > ROWS_MAX * COLS {
                self.rows.drain(..COLS);
            }
        }
        // narrow carriers
        let lookback = (n + (AVG + 2) * self.hop) as u64;
        for j in 1..self.nb.saturating_sub(1) {
            let e = &self.e;
            if !(e[j] > thr && e[j] >= e[j - 1] && e[j] >= e[j + 1]) {
                continue;
            }
            let a = (e[j - 1] as f64 + 1e-30).ln();
            let b = (e[j] as f64 + 1e-30).ln();
            let c = (e[j + 1] as f64 + 1e-30).ln();
            let den = a - 2.0 * b + c;
            let d = if den < -1e-9 {
                0.5 * (a - c) / den
            } else {
                0.0
            };
            let f = (self.k_lo as f64 + j as f64 + d.clamp(-1.0, 1.0)) * self.bin_hz;
            let ej = e[j];
            match self.tracks.iter_mut().find(|t| (t.f - f).abs() <= TRACK_HZ) {
                None => {
                    if self.tracks.len() < MAX_TRACKS {
                        self.tracks.push(Track {
                            f,
                            peak: ej,
                            last: self.total1,
                            start: self.total1.saturating_sub(lookback),
                            dead: false,
                        });
                    }
                }
                Some(t) => {
                    if ej >= 0.7 * t.peak {
                        t.f = 0.5 * t.f + 0.5 * f;
                    }
                    t.peak = (t.peak * 0.995).max(ej);
                    t.last = self.total1;
                }
            }
        }
        let mut t = 0;
        while t < self.tracks.len() {
            let tr = self.tracks[t].clone();
            let dur = self.sec(tr.last - tr.start);
            if dur > MAX_DUR {
                self.tracks[t].dead = true;
            }
            let gap = if dur >= SURE {
                (4.0 * self.hop as f64).max(GAP * self.fs1)
            } else {
                4.0 * self.hop as f64
            };
            if (self.total1 - tr.last) as f64 > gap {
                if !self.tracks[t].dead && dur >= MIN_DUR {
                    self.finish(&tr);
                }
                self.tracks.remove(t);
            } else {
                t += 1;
            }
        }
    }

    fn finish(&mut self, tr: &Track) {
        self.carriers += 1;
        let pad = (0.06 * self.fs1) as u64;
        let mut s0 = tr.start.saturating_sub(pad);
        let s1 = self.total1.min(tr.last + pad);
        let r = self.ring.len() as u64;
        if self.total1 > r && s0 < self.total1 - r {
            s0 = self.total1 - r;
        }
        if s1 <= s0 + 1000 {
            return;
        }
        // the mix to the coarse frequency as a running sum, the same for both bit rates
        let len = (s1 - s0) as usize;
        let mut c = Vec::with_capacity(len + 1);
        let rot = C64::from_polar(1.0, -2.0 * PI * tr.f / self.fs1);
        let mut o = C64::new(1.0, 0.0);
        let mut acc = C64::new(0.0, 0.0);
        c.push(acc);
        for i in 0..len {
            o *= rot;
            if i & 1023 == 1023 {
                o /= o.norm();
            }
            let v = self.ring[((s0 + i as u64) % r) as usize];
            acc += C64::new(v.re as f64, v.im as f64) * o;
            c.push(acc);
        }
        for baud in [100u32, 600] {
            if let Some((mut m, f)) = self.demod(&c, tr.f, baud) {
                m.sec = self.sec(s0);
                self.report(m, f);
                return;
            }
        }
    }

    fn demod(&mut self, c: &[C64], f0: f64, baud: u32) -> Option<(Message, f64)> {
        let l = c.len() - 1;
        let r1 = 20.0 * baud as f64;
        let step = self.fs1 / r1;
        let n_out = (l as f64 / step) as usize;
        if n_out < 20 * 40 {
            return None;
        }
        let at = |t: f64| {
            let i = (t as usize).min(l - 1);
            let fr = t - i as f64;
            c[i] + (c[i + 1] - c[i]) * fr
        };
        let mut y: Vec<C64> = (0..n_out)
            .map(|k| (at((k + 1) as f64 * step) - at(k as f64 * step)) / step)
            .collect();
        // fine frequency: the square of BPSK is a line at twice the carrier
        let mut nf = 4096;
        while nf < n_out * 4 {
            nf *= 2;
        }
        let fft = self.planner.plan_fft_forward(nf);
        let mut z = vec![Complex32::new(0.0, 0.0); nf];
        for k in 0..n_out {
            let q = y[k] * y[k] * (0.5 - 0.5 * (2.0 * PI * (k as f64 + 0.5) / n_out as f64).cos());
            z[k] = Complex32::new(q.re as f32, q.im as f32);
        }
        fft.process(&mut z);
        let df = r1 / nf as f64;
        let kmax = (0.12 * r1 * 2.0 / df) as i64;
        let mag: Vec<f32> = (-kmax..=kmax)
            .map(|d| z[((d + nf as i64) % nf as i64) as usize].norm_sqr())
            .collect();
        let mut kb = 0i64;
        for d in -kmax..=kmax {
            if mag[(d + kmax) as usize] > mag[(kb + kmax) as usize] {
                kb = d;
            }
        }
        let mut fr = 0.0;
        {
            let mut s = mag.clone();
            let mid = s.len() / 2;
            s.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
            if mag[(kb + kmax) as usize] > 25.0 * s[mid] && kb > -kmax && kb < kmax {
                let i = (kb + kmax) as usize;
                let a = (mag[i - 1] as f64 + 1e-30).ln();
                let b = (mag[i] as f64 + 1e-30).ln();
                let cc = (mag[i + 1] as f64 + 1e-30).ln();
                let den = a - 2.0 * b + cc;
                let d = if den < -1e-9 {
                    0.5 * (a - cc) / den
                } else {
                    0.0
                };
                fr = (kb as f64 + d.clamp(-1.0, 1.0)) * df / 2.0;
            }
        }
        let f_carrier = f0 + fr;
        for (k, v) in y.iter_mut().enumerate() {
            *v *= C64::from_polar(1.0, -2.0 * PI * fr * k as f64 / r1);
        }
        // symbol timing
        let sps = 20usize;
        let (mut bp, mut bm) = (0usize, -1.0);
        for p in 0..sps {
            let mut m = 0.0;
            let mut k = p;
            while k + sps <= n_out {
                let s: C64 = y[k..k + sps].iter().sum();
                m += s.norm_sqr();
                k += sps;
            }
            if m > bm {
                bm = m;
                bp = p;
            }
        }
        let mut sy = Vec::new();
        let mut k = bp;
        while k + sps <= n_out {
            let s: C64 = y[k..k + sps].iter().sum();
            sy.push(s / sps as f64);
            k += sps;
        }
        let ns = sy.len();
        if ns < 40 {
            return None;
        }
        let pw: Vec<f64> = sy.iter().map(|s| s.norm_sqr()).collect();
        let mut sp = pw.clone();
        let q = sp.len() * 6 / 10;
        sp.select_nth_unstable_by(q, |a, b| a.total_cmp(b));
        let gate = 0.3 * sp[q];
        let n0 = (0..ns - 1).find(|&i| pw[i] > gate && pw[i + 1] > gate)?;
        let n1 = (1..ns).rev().find(|&i| pw[i] > gate && pw[i - 1] > gate)?;
        if n1 <= n0 + PREAMBLE_BITS {
            return None;
        }
        // differential products, turned back by the local phase step (drift), from the squared products over 31 symbols
        let dp: Vec<C64> = (0..ns - 1).map(|i| sy[i + 1] * sy[i].conj()).collect();
        let mut c2 = vec![C64::new(0.0, 0.0); ns];
        for i in 0..ns - 1 {
            c2[i + 1] = c2[i] + dp[i] * dp[i] / (dp[i].norm() + 1e-30);
        }
        let b: Vec<u8> = (0..ns - 1)
            .map(|i| {
                let lo = i.saturating_sub(15);
                let hi = (i + 16).min(ns - 1);
                let turn = 0.5 * (c2[hi] - c2[lo]).arg();
                ((dp[i] * C64::from_polar(1.0, -turn)).re > 0.0) as u8
            })
            .collect();
        let mut found = None;
        'outer: for pol in 0..2u8 {
            let bb: Vec<u8> = b.iter().map(|v| v ^ pol).collect();
            for sh in -2i64..=5 {
                let st = n0 as i64 + sh;
                if st < 0 || st as usize + PREAMBLE_BITS > bb.len() {
                    continue;
                }
                let st = st as usize;
                let ok = (0..PREAMBLE_BITS)
                    .filter(|&j| bb[st + j] == (j % 2 == 0) as u8)
                    .count();
                if ok < 17 {
                    continue;
                }
                if let Some(u) = proto::parse_frame(&bb, st + PREAMBLE_BITS)
                    && st + PREAMBLE_BITS + proto::frame_bits_after_preamble(u.container) <= n1 + 4
                {
                    found = Some(u);
                    break 'outer;
                }
            }
        }
        let u = found?;
        let acc: f64 = pw[n0..=n1].iter().sum();
        let m = Message {
            sec: 0.0,
            id: u.id,
            seq: u.mc,
            payload: u.payload,
            auth: u.auth,
            crc: u.crc,
            frame_type: u.ft,
            li: u.li,
            downlink_request: u.downlink_request,
            single_bit: u.single_bit,
            bit_value: u.bit_value,
            control: u.control,
            container: u.container,
            rank_mask: 1 << (u.rank - 1),
            baud,
            reps: 1,
            freqs: Vec::new(),
            rep_secs: Vec::new(),
            level_db: (10.0 * (acc / (n1 - n0 + 1) as f64).max(1e-30).log10()) as f32,
        };
        Some((m, f_carrier))
    }

    fn report(&mut self, mut m: Message, f_rel: f64) {
        let f_abs = if self.dial_hz > 0.0 {
            self.dial_hz + f_rel
        } else {
            f_rel
        };
        self.frames += 1;
        for i in 0..self.messages.len() {
            let q = &mut self.messages[i];
            if q.id != m.id || q.seq != m.seq || q.payload != m.payload {
                continue;
            }
            let near = q.rep_secs.iter().any(|t| (m.sec - t).abs() <= 20.0);
            let same = q
                .freqs
                .iter()
                .zip(&q.rep_secs)
                .any(|(f, t)| (f - f_abs).abs() < 2e3 && (m.sec - t).abs() < 0.5);
            if !near {
                continue;
            }
            if !same {
                q.reps += 1;
                q.freqs.push(f_abs);
                q.rep_secs.push(m.sec);
                q.sec = q.sec.min(m.sec);
            }
            q.rank_mask |= m.rank_mask;
            q.level_db = q.level_db.max(m.level_db);
            let q = self.messages.remove(i);
            self.messages.insert(0, q);
            return;
        }
        m.freqs = vec![f_abs];
        m.rep_secs = vec![m.sec];
        self.new_msgs.push((m.id, m.seq, m.payload.clone()));
        self.messages.insert(0, m);
        self.messages.truncate(MSG_MAX);
    }
}

/// The Sigfox mode.
pub struct SigfoxReceiver {
    id: ModeId,
    rate: f64,
    center: Hz,
    core: SigfoxCore,
    level: f32,
    last_decode: f64,
    next_pub: f64,
    last_rows: u64,
    pending: Vec<(u32, u32, Vec<u8>)>,
}

impl SigfoxReceiver {
    pub fn new(id: ModeId, rate: f64) -> Self {
        SigfoxReceiver {
            id,
            rate,
            center: 0.0,
            core: SigfoxCore::new(rate, 0.0, 0.0),
            level: -200.0,
            last_decode: -1e9,
            next_pub: 0.0,
            last_rows: 0,
            pending: Vec::new(),
        }
    }

    pub fn core(&self) -> &SigfoxCore {
        &self.core
    }

    fn decode_of(&self, m: &Message) -> Decode {
        let mut d = Decode::new(
            self.id,
            format!("Sigfox {:08X} #{} {}", m.id, m.seq, m.payload_text()),
        )
        .field("device", format!("{:08X}", m.id))
        .field("counter", m.seq)
        .field("payload", m.payload_text())
        .field("length", m.payload.len())
        .field("auth", hex(&m.auth, ""))
        .field("crc", format!("{:04X}", m.crc))
        .field("downlink_request", m.downlink_request)
        .field("frame_type", format!("{:03X}", m.frame_type))
        .field("container", m.container)
        .field("baud", m.baud)
        .field("level_dbfs", format!("{:.1}", m.level_db));
        if m.control {
            d = d.field("control", true);
        }
        if let Some(f) = m.freqs.first() {
            d = d.field("frequency_hz", format!("{f:.0}"));
        }
        d
    }

    fn tables(&self, out: &mut RxOutput) {
        let ranks = |m: u8| {
            (1..=3)
                .filter(|r| m >> (r - 1) & 1 != 0)
                .map(|r: u8| r.to_string())
                .collect::<Vec<_>>()
                .join(" ")
        };
        out.tables.push(TableOut {
            key: "messages".into(),
            title: "Uplinks".into(),
            columns: [
                "Device",
                "Counter",
                "Payload",
                "Auth",
                "Downlink",
                "Bit/s",
                "Ranks",
                "Frequencies",
                "Level dBFS",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .core
                .messages
                .iter()
                .map(|m| {
                    vec![
                        format!("{:08X}", m.id),
                        m.seq.to_string(),
                        m.payload_text(),
                        hex(&m.auth, ""),
                        if m.downlink_request { "yes" } else { "" }.into(),
                        m.baud.to_string(),
                        ranks(m.rank_mask),
                        m.freqs
                            .iter()
                            .map(|f| format!("{:.3}", f / 1e3))
                            .collect::<Vec<_>>()
                            .join(" "),
                        format!("{:.1}", m.level_db),
                    ]
                })
                .collect(),
        });
    }

    fn image(&self, out: &mut RxOutput) {
        let h = self.core.rows.len() / COLS;
        if h == 0 {
            return;
        }
        let mut rgba = Vec::with_capacity(h * COLS * 4);
        for &v in &self.core.rows {
            let x = v as f32 / 255.0;
            rgba.extend_from_slice(&[
                (255.0 * x.powf(0.7)) as u8,
                (230.0 * x) as u8,
                (80.0 + 120.0 * (1.0 - x)) as u8,
                255,
            ]);
        }
        out.images.push(ImageOut {
            key: "waterfall".into(),
            title: "Waterfall +-96 kHz (0.1 s rows)".into(),
            width: COLS as u32,
            height: h as u32,
            rgba,
            partial: false,
        });
    }
}

impl Receiver for SigfoxReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        let mut n = 0usize;
        for x in iq.iter().step_by(16) {
            if x.re.is_finite() && x.im.is_finite() {
                p += (x.re as f64).powi(2) + (x.im as f64).powi(2);
                n += 1;
            }
        }
        if n > 0 {
            self.level = (10.0 * (p / n as f64 + 1e-20).log10()) as f32;
        }
        for chunk in iq.chunks(65536) {
            self.core.feed(chunk);
            self.pending.extend(self.core.take_new());
        }
        let now = self.core.seconds();
        if !self.pending.is_empty() {
            self.last_decode = now;
        }
        // a new message is reported once, when its first repetition is decoded
        for (id, seq, pl) in std::mem::take(&mut self.pending) {
            if let Some(m) = self
                .core
                .messages
                .iter()
                .find(|m| m.id == id && m.seq == seq && m.payload == pl)
            {
                out.decodes.push(self.decode_of(m));
            }
        }
        if now >= self.next_pub {
            self.next_pub = now + 0.25;
            if !self.core.messages.is_empty() {
                self.tables(out);
            }
            if self.core.row_count != self.last_rows {
                self.last_rows = self.core.row_count;
                self.image(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let zone = proto::zone_of(self.center);
        let text = if !self.core.active() {
            "waiting for samples (needs 400 ksps or more)".into()
        } else if let Some(m) = self.core.messages.first() {
            format!(
                "Sigfox {:08X} #{} {}, {} carriers, {} frames",
                m.id,
                m.seq,
                m.payload_text(),
                self.core.carriers,
                self.core.frames
            )
        } else {
            format!(
                "listening{}, {} carriers",
                zone.map(|z| format!(" on {} ({} bit/s)", z.name, z.baud))
                    .unwrap_or_default(),
                self.core.carriers
            )
        };
        RxStatus {
            locked: self.core.seconds() - self.last_decode < 300.0,
            level_db: self.level,
            snr_db: None,
            text,
            decodes: self.core.messages.len() as u64,
        }
    }

    fn reset(&mut self) {
        self.core = SigfoxCore::new(self.rate, 0.0, self.center);
        self.last_decode = -1e9;
        self.next_pub = 0.0;
        self.last_rows = 0;
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        let c = if c.is_finite() && c > 0.0 { c } else { 0.0 };
        self.center = c;
        self.core.dial_hz = c;
    }
}
