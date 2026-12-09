// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared pieces of the 4FSK receivers (DMR, P25) and of the test-signal generators: random numbers, pulse shapes, the
//! 4FSK frequency modulator, the FM front end (DC removal, channel filter, discriminator, symbol filter) and the frame sync
//! correlator over the filtered discriminator output.

use onair_core::Complex32;
use onair_dsp::Fir;
use onair_dsp::fir::lowpass_taps;
use std::f64::consts::PI;

/// Sample rate of the 4FSK receivers and generators (ten samples per symbol at 4800 Bd).
pub const RATE48: f64 = 48_000.0;
/// Samples per symbol at 4800 Bd and 48 kHz.
pub const SPS: usize = 10;

// ------------------------------------------------------------------------------------------------ random numbers

/// xorshift64* generator: deterministic, the same on every platform.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        let mut r = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x2545_F491_4F6C_DD1D);
        if r.0 == 0 {
            r.0 = 1;
        }
        r.next_u64();
        r.next_u64();
        r
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0, 1).
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0)
    }
    pub fn bit(&mut self) -> u8 {
        (self.next_u64() >> 33) as u8 & 1
    }
    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f32 {
        let u = self.uni().max(1e-300);
        let v = self.uni();
        ((-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()) as f32
    }
}

/// Adds complex white Gaussian noise of total power `var` to `x`.
pub fn add_noise(rng: &mut Rng, x: &mut [Complex32], var: f32) {
    if var <= 0.0 || !var.is_finite() {
        return;
    }
    let s = (var / 2.0).sqrt();
    for v in x {
        *v += Complex32::new(rng.gauss() * s, rng.gauss() * s);
    }
}

// ------------------------------------------------------------------------------------------------ pulse shapes

/// Root raised cosine taps, `sps` samples per symbol, `span` symbols each side, unit DC gain of the impulse response
/// sampled at the symbol rate (the peak is 1 for a lone symbol after the matched filter pair).
pub fn rrc_taps(sps: usize, span: usize, alpha: f64) -> Vec<f32> {
    let n = 2 * span * sps + 1;
    let mut h = vec![0f64; n];
    for (i, v) in h.iter_mut().enumerate() {
        let t = (i as f64 - (span * sps) as f64) / sps as f64;
        *v = if t.abs() < 1e-9 {
            1.0 - alpha + 4.0 * alpha / PI
        } else if (t.abs() - 1.0 / (4.0 * alpha)).abs() < 1e-9 {
            alpha / 2f64.sqrt()
                * ((1.0 + 2.0 / PI) * (PI / (4.0 * alpha)).sin()
                    + (1.0 - 2.0 / PI) * (PI / (4.0 * alpha)).cos())
        } else {
            ((PI * t * (1.0 - alpha)).sin() + 4.0 * alpha * t * (PI * t * (1.0 + alpha)).cos())
                / (PI * t * (1.0 - (4.0 * alpha * t).powi(2)))
        };
    }
    let e: f64 = h.iter().map(|v| v * v).sum();
    let g = 1.0 / e.sqrt();
    h.iter().map(|v| (v * g) as f32).collect()
}

/// Root raised cosine taps scaled for a transmitter: a run of equal symbols gives that level at the output.
pub fn rrc_tx_taps(sps: usize, span: usize, alpha: f64) -> Vec<f32> {
    let h = rrc_taps(sps, span, alpha);
    let s: f32 = h.iter().sum();
    h.iter().map(|v| v * sps as f32 / s).collect()
}

/// Raised cosine taps (peak 1), `sps` samples per symbol, `span` symbols each side.
pub fn rc_taps(sps: usize, span: usize, alpha: f64) -> Vec<f32> {
    let n = 2 * span * sps + 1;
    (0..n)
        .map(|i| {
            let t = (i as f64 - (span * sps) as f64) / sps as f64;
            let sinc = if t.abs() < 1e-9 {
                1.0
            } else {
                (PI * t).sin() / (PI * t)
            };
            let d = 1.0 - 4.0 * alpha * alpha * t * t;
            let c = if d.abs() < 1e-9 {
                PI / 4.0
            } else {
                (PI * alpha * t).cos() / d
            };
            (sinc * c) as f32
        })
        .collect()
}

// ------------------------------------------------------------------------------------------------ 4FSK modulator

/// 4FSK frequency modulator at 48 kHz: symbol levels (+-1, +-3, or 0 for no carrier) in, complex samples out. The
/// frequency pulse is shaped by `shape` (taps at 10 samples per symbol); the output can be read with a clock error
/// (`ppm`) and a carrier offset.
pub struct Fsk4Mod {
    shape: Vec<f32>,
    unit_hz: f32,
    /// Frequency (Hz) per sample at 48 kHz; NaN where there is no carrier.
    fq: std::collections::VecDeque<f32>,
    acc: Vec<f32>,
    on: Vec<bool>,
    pos: f64,
    phase: f64,
    step: f64,
    off_hz: f64,
    amp: f32,
}

impl Fsk4Mod {
    /// `unit_hz`: the deviation of level 1 (DMR 648 Hz, P25 600 Hz).
    pub fn new(shape: Vec<f32>, unit_hz: f32, amp: f32) -> Fsk4Mod {
        Fsk4Mod {
            shape,
            unit_hz,
            fq: std::collections::VecDeque::new(),
            acc: Vec::new(),
            on: Vec::new(),
            pos: 0.0,
            phase: 0.0,
            step: 1.0,
            off_hz: 0.0,
            amp,
        }
    }
    /// Clock error of the transmitter in parts per million and its carrier offset in Hz.
    pub fn set_errors(&mut self, ppm: f64, off_hz: f64) {
        self.step = 1.0 + ppm * 1e-6;
        self.off_hz = off_hz;
    }
    /// Samples queued and not yet read.
    pub fn queued(&self) -> usize {
        self.fq.len()
    }
    /// Queue symbols; `None` is a symbol of silence (no carrier).
    pub fn push(&mut self, syms: &[Option<i8>]) {
        let half = self.shape.len() / 2;
        let n = syms.len() * SPS;
        // the pulse tails of the symbols before were added to `acc` already
        if self.acc.len() < n + 2 * half {
            self.acc.resize(n + 2 * half, 0.0);
        }
        if self.on.len() < half {
            self.on.resize(half, false);
        }
        for s in syms {
            self.on.extend(std::iter::repeat_n(s.is_some(), SPS));
        }
        for (k, s) in syms.iter().enumerate() {
            if let Some(v) = s {
                for (j, &h) in self.shape.iter().enumerate() {
                    self.acc[k * SPS + j] += f32::from(*v) * self.unit_hz * h;
                }
            }
        }
        // acc[i] is the frequency of output sample i (the filter delay is in the `half` leading flags of `on`)
        for i in 0..n {
            self.fq
                .push_back(if self.on[i] { self.acc[i] } else { f32::NAN });
        }
        self.on.drain(..n);
        self.acc.drain(..n);
    }
    /// Read `out.len()` samples; false when fewer than needed are queued (the rest is left untouched).
    pub fn read(&mut self, out: &mut [Complex32]) -> usize {
        let mut done = 0;
        for o in out.iter_mut() {
            if (self.pos as usize) + 2 >= self.fq.len() {
                break;
            }
            let k = self.pos as usize;
            let fr = (self.pos - k as f64) as f32;
            let a = self.fq[k];
            let b = self.fq[k + 1];
            if a.is_nan() || b.is_nan() {
                *o = Complex32::new(0.0, 0.0);
            } else {
                let f = f64::from(a + (b - a) * fr) + self.off_hz;
                self.phase += 2.0 * PI * f / RATE48;
                if self.phase > PI {
                    self.phase -= 2.0 * PI;
                } else if self.phase < -PI {
                    self.phase += 2.0 * PI;
                }
                *o = Complex32::new(
                    self.amp * self.phase.cos() as f32,
                    self.amp * self.phase.sin() as f32,
                );
            }
            self.pos += self.step;
            done += 1;
            let drop = self.pos as usize;
            if drop > 4096 {
                self.fq.drain(..drop);
                self.pos -= drop as f64;
            }
        }
        done
    }
}

// ------------------------------------------------------------------------------------------------ FM front end

/// Complex 48 kHz in, discriminator output in Hz through a symbol filter out. Removes DC, mixes out a frequency offset
/// that the caller measured (`set_offset`), and measures the channel power.
pub struct FmFront {
    dc: Complex32,
    dc_n: u32,
    chan: Fir<Complex32>,
    sym: Fir<f32>,
    prev: Complex32,
    nco_phase: f64,
    nco_hz: f64,
    pub pow_acc: f64,
    pub pow_n: u64,
    /// Discriminator output limit (Hz): noise clicks are cut before the symbol filter.
    pub clip: f32,
}

impl FmFront {
    /// `sym_taps`: the filter on the discriminator output (the matched filter).
    pub fn new(sym_taps: Vec<f32>) -> FmFront {
        FmFront {
            dc: Complex32::new(0.0, 0.0),
            dc_n: 0,
            chan: Fir::new(lowpass_taps(7000.0 / RATE48 as f32, 3000.0 / RATE48 as f32)),
            sym: Fir::new(sym_taps),
            prev: Complex32::new(1.0, 0.0),
            nco_phase: 0.0,
            nco_hz: 0.0,
            pow_acc: 0.0,
            pow_n: 0,
            clip: 3500.0,
        }
    }
    /// Delay of the whole chain in samples (channel and symbol filters).
    pub fn reset(&mut self) {
        self.dc = Complex32::new(0.0, 0.0);
        self.dc_n = 0;
        self.chan.reset();
        self.sym.reset();
        self.prev = Complex32::new(1.0, 0.0);
        self.nco_phase = 0.0;
        self.nco_hz = 0.0;
        self.pow_acc = 0.0;
        self.pow_n = 0;
    }
    /// The oscillator offset now in use (Hz).
    pub fn offset(&self) -> f64 {
        self.nco_hz
    }
    /// Move the oscillator by `d` Hz (the signal moves down by `d`), kept within +-4 kHz.
    pub fn shift_offset(&mut self, d: f64) {
        if d.is_finite() {
            self.nco_hz = (self.nco_hz + d).clamp(-4000.0, 4000.0);
        }
    }
    pub fn process(&mut self, iq: &[Complex32], out: &mut Vec<f32>) {
        out.clear();
        out.reserve(iq.len());
        for &x0 in iq {
            let x0 =
                if x0.re.is_finite() && x0.im.is_finite() && x0.re.abs() < 1e6 && x0.im.abs() < 1e6
                {
                    x0
                } else {
                    Complex32::new(0.0, 0.0)
                };
            self.dc_n = (self.dc_n + 1).min(4800);
            let a = 1.0 / self.dc_n as f32;
            self.dc += (x0 - self.dc) * a;
            let x = x0 - self.dc;
            let rot = Complex32::new(self.nco_phase.cos() as f32, -self.nco_phase.sin() as f32);
            self.nco_phase += 2.0 * PI * self.nco_hz / RATE48;
            if self.nco_phase > PI {
                self.nco_phase -= 2.0 * PI;
            } else if self.nco_phase < -PI {
                self.nco_phase += 2.0 * PI;
            }
            let y = self.chan.process_sample(x * rot);
            self.pow_acc += f64::from(y.norm_sqr());
            self.pow_n += 1;
            let p = y * self.prev.conj();
            self.prev = y;
            let d = if p.norm_sqr() > 0.0 {
                p.im.atan2(p.re) * (RATE48 as f32 / (2.0 * std::f32::consts::PI))
            } else {
                0.0
            };
            out.push(self.sym.process_sample(d.clamp(-self.clip, self.clip)));
        }
    }
    /// Mean channel power since the last call, in dBFS, and restart the sum.
    pub fn take_level_db(&mut self) -> Option<f32> {
        if self.pow_n == 0 {
            return None;
        }
        let p = self.pow_acc / self.pow_n as f64;
        self.pow_acc = 0.0;
        self.pow_n = 0;
        Some((10.0 * p.max(1e-20).log10()) as f32)
    }
}

// ------------------------------------------------------------------------------------------------ sample ring and sync search

/// Ring of the filtered discriminator output with an absolute sample counter.
pub struct Ring {
    buf: Vec<f32>,
    mask: usize,
    /// Samples pushed so far.
    pub n: u64,
}

impl Ring {
    pub fn new(bits: u32) -> Ring {
        let len = 1usize << bits;
        Ring {
            buf: vec![0.0; len],
            mask: len - 1,
            n: 0,
        }
    }
    pub fn push(&mut self, y: f32) {
        let i = self.n as usize & self.mask;
        self.buf[i] = y;
        self.n += 1;
    }
    pub fn clear(&mut self) {
        self.buf.iter_mut().for_each(|v| *v = 0.0);
        self.n = 0;
    }
    /// Sample `i` (absolute index); 0 when outside what the ring holds.
    pub fn at(&self, i: i64) -> f32 {
        if i < 0 || i as u64 >= self.n || self.n - i as u64 > self.buf.len() as u64 {
            return 0.0;
        }
        self.buf[i as usize & self.mask]
    }
    /// Cubic (Catmull-Rom) interpolation at a fractional absolute position.
    pub fn interp(&self, pos: f64) -> f32 {
        if !pos.is_finite() {
            return 0.0;
        }
        let i = pos.floor() as i64;
        let t = (pos - i as f64) as f32;
        let (a, b, c, d) = (self.at(i - 1), self.at(i), self.at(i + 1), self.at(i + 2));
        b + 0.5 * t * (c - a + t * (2.0 * a - 5.0 * b + 4.0 * c - d + t * (3.0 * (b - c) + d - a)))
    }
}

/// Level calibration of a burst: received value = `a` * level + `b` (level +-1, +-3).
#[derive(Clone, Copy, Debug)]
pub struct Cal {
    pub a: f32,
    pub b: f32,
}

impl Cal {
    /// The level of a received value (about -3 .. +3).
    pub fn level(&self, y: f32) -> f32 {
        if self.a.abs() < 1e-6 {
            0.0
        } else {
            (y - self.b) / self.a
        }
    }
}

/// Nearest 4FSK level of a normalised value.
pub fn hard_level(v: f32) -> i32 {
    if v >= 2.0 {
        3
    } else if v >= 0.0 {
        1
    } else if v >= -2.0 {
        -1
    } else {
        -3
    }
}

/// A sync found by [`SyncSearch`]: pattern index, sign of the correlation and the position of the last sync symbol.
#[derive(Clone, Copy, Debug)]
pub struct SyncHit {
    pub pat: usize,
    pub positive: bool,
    pub pos: f64,
    pub rho: f32,
}

/// Normalised correlation of the ring against sync patterns at every sample, with a peak search over five samples.
pub struct SyncSearch {
    tmpl: Vec<Vec<f32>>,
    tsum: Vec<f32>,
    tden: Vec<f32>,
    hist: Vec<[f32; 5]>,
    threshold: f32,
    win: Vec<f32>,
}

impl SyncSearch {
    /// Patterns as levels (+-1, +-3); all of the same length.
    pub fn new(patterns: &[Vec<i8>], threshold: f32) -> SyncSearch {
        let tmpl: Vec<Vec<f32>> = patterns
            .iter()
            .map(|p| p.iter().map(|&v| f32::from(v)).collect())
            .collect();
        let tsum: Vec<f32> = tmpl.iter().map(|t| t.iter().sum()).collect();
        let tden: Vec<f32> = tmpl
            .iter()
            .zip(&tsum)
            .map(|(t, &s)| {
                let l = t.len() as f32;
                t.iter().map(|v| v * v).sum::<f32>() - s * s / l
            })
            .collect();
        let n = tmpl.len();
        SyncSearch {
            tmpl,
            tsum,
            tden,
            hist: vec![[0.0; 5]; n],
            threshold,
            win: Vec::new(),
        }
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    pub fn len(&self) -> usize {
        self.tmpl.first().map_or(0, |t| t.len())
    }
    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|h| *h = [0.0; 5]);
    }
    /// Run after each new sample of `ring`; hits go to `out`. `both`: negative correlations are hits too.
    pub fn step(&mut self, ring: &Ring, both: bool, out: &mut Vec<SyncHit>) {
        let l = self.len();
        if l == 0 || ring.n < (l * SPS + 4) as u64 {
            return;
        }
        let e = ring.n as i64 - 1;
        self.win.clear();
        let mut sum = 0.0;
        for j in 0..l {
            let v = ring.at(e - (SPS * (l - 1 - j)) as i64);
            sum += v;
            self.win.push(v);
        }
        let m = sum / l as f32;
        let q: f32 = self.win.iter().map(|v| (v - m) * (v - m)).sum();
        for p in 0..self.tmpl.len() {
            let mut rho = 0.0;
            if q > 1e-3 && self.tden[p] > 0.0 {
                let c: f32 = self.tmpl[p].iter().zip(&self.win).map(|(t, w)| t * w).sum();
                rho = (c - m * self.tsum[p]) / (q * self.tden[p]).sqrt();
            }
            let h = &mut self.hist[p];
            h.copy_within(1.., 0);
            h[4] = rho;
            let (prev, mid, next) = (h[1].abs(), h[2].abs(), h[3].abs());
            if mid >= self.threshold && mid >= prev && mid > next && (both || h[2] > 0.0) {
                let den = prev - 2.0 * mid + next;
                let delta = if den < -1e-6 {
                    (0.5 * (prev - next) / den).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
                out.push(SyncHit {
                    pat: p,
                    positive: h[2] > 0.0,
                    pos: (e - 2) as f64 + f64::from(delta),
                    rho: h[2],
                });
            }
        }
    }
}

/// Least-squares fit of `y = a * level + b` over the sync symbols ending at `last` (sample position of the last symbol).
/// Returns the calibration and the count of symbols whose nearest level is not the pattern's.
pub fn fit_sync(ring: &Ring, last: f64, pattern: &[i8], sign: f32) -> (Cal, usize) {
    let l = pattern.len();
    let (mut sy, mut st, mut stt, mut sty) = (0f32, 0f32, 0f32, 0f32);
    let mut ys = [0f32; 64];
    for (j, &p) in pattern.iter().enumerate().take(64) {
        let y = ring.interp(last - (SPS * (l - 1 - j)) as f64);
        let t = f32::from(p) * sign;
        ys[j] = y;
        sy += y;
        st += t;
        stt += t * t;
        sty += t * y;
    }
    let n = l as f32;
    let den = n * stt - st * st;
    let a = if den.abs() > 1e-9 {
        (n * sty - st * sy) / den
    } else {
        0.0
    };
    let b = (sy - a * st) / n;
    let cal = Cal { a, b };
    let mut bad = 0;
    for (j, &p) in pattern.iter().enumerate().take(64) {
        if hard_level(cal.level(ys[j])) != i32::from(p) * sign as i32 {
            bad += 1;
        }
    }
    (cal, bad)
}

/// Text of a 24-bit id; "all" for the broadcast address 0xFFFFFF.
pub fn id_text(v: u32) -> String {
    if v == 0xFF_FFFF {
        "all".to_string()
    } else {
        v.to_string()
    }
}

/// A NUL-terminated static name of the protocol crates as a plain `&str`.
pub fn cstr(s: &'static str) -> &'static str {
    s.trim_end_matches('\0')
}

/// Lossy text of a byte buffer written by the protocol crates (UTF-8 or Latin-1 bytes).
pub fn buf_text(b: &[u8]) -> String {
    match std::str::from_utf8(b) {
        Ok(s) => s.to_string(),
        Err(_) => b.iter().map(|&c| c as char).collect(),
    }
}

/// The codec plug-in frame (12 bytes, id `ambe2` / `ambe`) of 72 AMBE voice
/// bits in the DMR / NXDN order: the bits are put in mbelib's code words
/// C0..C3 (`fr[4][24]`), then packed row by row, MSB first (as the C++
/// `NxdnAmbe::decode` and `packCodeWords`).
pub fn ambe72_plugin_frame(bits: &[u8; 72]) -> Vec<u8> {
    let mut fr = [0u8; 96];
    onair_nxdn::msg::ambe_frame(bits, &mut fr);
    onair_core::codec::pack_code_words(&fr)
}

/// The three plug-in frames of the 216 voice bits of a DMR voice burst
/// (bits 0..107 and 156..263 of the burst).
pub fn dmr_burst_frames(burst: &[u8; 264]) -> [Vec<u8>; 3] {
    let mut vs = [0u8; 216];
    vs[..108].copy_from_slice(&burst[..108]);
    vs[108..].copy_from_slice(&burst[156..]);
    std::array::from_fn(|k| {
        let mut f = [0u8; 72];
        f.copy_from_slice(&vs[72 * k..72 * k + 72]);
        ambe72_plugin_frame(&f)
    })
}

/// A codec for the tests: 160 samples of silence per frame; it counts the frames and checks their size.
#[cfg(test)]
pub mod test_codec {
    use onair_core::codec::{LocalCodecs, SpeechCodecs, SpeechDecoder, install_local};
    use std::sync::Arc;
    use std::sync::atomic::{AtomicU64, Ordering};

    struct Count(Arc<AtomicU64>, usize);
    impl SpeechDecoder for Count {
        fn sample_rate(&self) -> u32 {
            8000
        }
        fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
            assert_eq!(coded.len(), self.1);
            self.0.fetch_add(1, Ordering::Relaxed);
            vec![0; 160]
        }
    }
    struct Set(&'static str, usize, Arc<AtomicU64>);
    impl SpeechCodecs for Set {
        fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
            (id == self.0).then(|| Box::new(Count(self.2.clone(), self.1)) as _)
        }
        fn available(&self, id: &str) -> bool {
            id == self.0
        }
    }

    /// Installs the codec `id` (frames of `size` bytes) for this thread; `n` counts the frames.
    pub fn install(id: &'static str, size: usize, n: Arc<AtomicU64>) -> LocalCodecs {
        install_local(Arc::new(Set(id, size, n)))
    }
}
