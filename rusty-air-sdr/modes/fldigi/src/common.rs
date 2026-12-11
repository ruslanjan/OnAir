// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shared parts of the fldigi-family modes: the upper sideband front end (complex baseband at 12 kHz, centred on the dial
//! frequency, to 8 kHz real audio, as `hfdig_rx.cpp` feeds its decoders), the transmitter side (8 kHz test audio to the
//! upper sideband at 12 kHz, as `hfdig_gen.cpp`), the Kaiser low-pass of `hfdig_usb.h`, an FFT wrapper and a small PRNG.

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::{ComplexTapFir, Resampler};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

/// Complex input rate of every receiver of this crate (and output rate of the generators).
pub const RATE: f64 = 12_000.0;
/// The audio rate the decoders run at.
pub const AUDIO_RATE: f64 = 8_000.0;
/// The upper sideband the front end keeps, Hz above the dial frequency.
pub const USB_LOW_HZ: f64 = 200.0;
pub const USB_HIGH_HZ: f64 = 3_800.0;

/// I0, the modified Bessel function of the first kind, by its series.
pub fn bessel_i0(x: f64) -> f64 {
    let mut sum = 1.0;
    let mut term = 1.0;
    let y = x * x / 4.0;
    for k in 1..60 {
        term *= y / (k as f64 * k as f64);
        sum += term;
        if term < 1e-12 * sum {
            break;
        }
    }
    sum
}

/// `n` taps, cut-off `fc` in cycles per sample, Kaiser window `beta`, unity gain at 0 Hz (hfdig_usb.h `lowpass`).
pub fn kaiser_lowpass(n: usize, fc: f64, beta: f64) -> Vec<f64> {
    let n = n.max(1);
    let c = (n as f64 - 1.0) * 0.5;
    let mut h: Vec<f64> = (0..n)
        .map(|k| {
            let t = k as f64 - c;
            let sinc = if t == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * t).sin() / (PI * t)
            };
            let r = if c > 0.0 { t / c } else { 0.0 };
            sinc * bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / bessel_i0(beta)
        })
        .collect();
    let s: f64 = h.iter().sum();
    if s.abs() > 1e-30 {
        h.iter_mut().for_each(|v| *v /= s);
    }
    h
}

/// Complex band-pass at `rate` that keeps 200 .. 3800 Hz and stops the negative frequencies (hfdig_usb.h `usbTaps`).
pub fn usb_taps(n: usize, rate: f64) -> Vec<Complex32> {
    let lp = kaiser_lowpass(n, 0.5 * (USB_HIGH_HZ - USB_LOW_HZ) / rate, 7.0);
    let w0 = 2.0 * PI * 0.5 * (USB_HIGH_HZ + USB_LOW_HZ) / rate;
    let c = (n as f64 - 1.0) * 0.5;
    lp.iter()
        .enumerate()
        .map(|(k, &h)| {
            let a = w0 * (k as f64 - c);
            Complex32::new((h * a.cos()) as f32, (h * a.sin()) as f32)
        })
        .collect()
}

/// Complex baseband at [`RATE`] (dial frequency at 0 Hz) to the real upper sideband audio at [`AUDIO_RATE`].
pub struct UsbFront {
    rs: Resampler,
    fir: ComplexTapFir,
    tmp: Vec<Complex32>,
    /// Sum of |x|^2 of the input and count since the last `take_level`.
    power: f64,
    count: u64,
}

impl Default for UsbFront {
    fn default() -> Self {
        Self::new()
    }
}

impl UsbFront {
    pub fn new() -> Self {
        UsbFront {
            rs: Resampler::with_passband(RATE, AUDIO_RATE, 0.95),
            fir: ComplexTapFir::new(usb_taps(127, AUDIO_RATE)),
            tmp: Vec::new(),
            power: 0.0,
            count: 0,
        }
    }
    /// Feed complex samples; the audio is appended to `audio` (not cleared). Non-finite input counts as silence.
    pub fn process(&mut self, iq: &[Complex32], audio: &mut Vec<f32>) {
        for v in iq {
            let p = v.norm_sqr();
            if p.is_finite() {
                self.power += p as f64;
            }
        }
        self.count += iq.len() as u64;
        self.rs.process(iq, &mut self.tmp);
        for &x in &self.tmp {
            let y = self.fir.process_sample(x);
            audio.push(if y.re.is_finite() { y.re } else { 0.0 });
        }
    }
    /// Mean input power in dBFS since the last call (-200 with no input).
    pub fn take_level(&mut self) -> f32 {
        let db = if self.count > 0 {
            (10.0 * (self.power / self.count as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.count = 0;
        db
    }
    pub fn level_peek(&self) -> f32 {
        if self.count > 0 {
            (10.0 * (self.power / self.count as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        }
    }
    pub fn reset(&mut self) {
        *self = UsbFront::new();
    }
}

/// A source of 8 kHz test audio (-1 .. 1), endless.
pub trait AudioSource: Send {
    fn fill(&mut self, out: &mut [f32]);
}

/// 8 kHz audio on the upper sideband at [`RATE`]: the analytic signal (the band-pass keeps one half of each tone, doubled back
/// to the tone's amplitude) brought up to 12 kHz.
pub struct UsbTx {
    src: Box<dyn AudioSource>,
    fir: ComplexTapFir,
    rs: Resampler,
    audio: Vec<f32>,
    cplx: Vec<Complex32>,
    out: Vec<Complex32>,
    pos: usize,
}

impl UsbTx {
    pub fn new(src: Box<dyn AudioSource>) -> Self {
        UsbTx {
            src,
            fir: ComplexTapFir::new(usb_taps(255, AUDIO_RATE)),
            rs: Resampler::with_passband(AUDIO_RATE, RATE, 0.95),
            audio: vec![0.0; 256],
            cplx: Vec::with_capacity(256),
            out: Vec::new(),
            pos: 0,
        }
    }
    pub fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.out.len() {
                self.src.fill(&mut self.audio);
                self.cplx.clear();
                for &a in &self.audio {
                    let a = if a.is_finite() { a } else { 0.0 };
                    let y = self.fir.process_sample(Complex32::new(a, 0.0));
                    self.cplx.push(y * 2.0);
                }
                self.rs.process(&self.cplx, &mut self.out);
                self.pos = 0;
                continue;
            }
            let n = (out.len() - i).min(self.out.len() - self.pos);
            out[i..i + n].copy_from_slice(&self.out[self.pos..self.pos + n]);
            i += n;
            self.pos += n;
        }
    }
}

/// Forward / inverse complex FFT of one size (rustfft), with its scratch buffer.
#[derive(Clone)]
pub struct FftC {
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
    n: usize,
}

impl FftC {
    pub fn new(n: usize) -> Self {
        let n = n.max(1);
        let mut p = FftPlanner::new();
        let fwd = p.plan_fft_forward(n);
        let inv = p.plan_fft_inverse(n);
        let s = fwd
            .get_inplace_scratch_len()
            .max(inv.get_inplace_scratch_len());
        FftC {
            fwd,
            inv,
            scratch: vec![Complex32::default(); s],
            n,
        }
    }
    pub fn len(&self) -> usize {
        self.n
    }
    pub fn is_empty(&self) -> bool {
        self.n == 0
    }
    /// e^{-j 2 pi k n / N}, no scaling. `x` must have `len()` samples.
    pub fn forward(&mut self, x: &mut [Complex32]) {
        if x.len() == self.n {
            self.fwd.process_with_scratch(x, &mut self.scratch);
        }
    }
    /// e^{+j 2 pi k n / N}, no scaling.
    pub fn inverse(&mut self, x: &mut [Complex32]) {
        if x.len() == self.n {
            self.inv.process_with_scratch(x, &mut self.scratch);
        }
    }
}

/// xorshift64* PRNG (deterministic test signals and noise).
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [0, 1).
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        let u = self.uni().max(1e-300);
        let v = self.uni();
        (-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()
    }
}

/// Clean up text for a `TextOut`: bytes as Latin-1 / UTF-8 best effort.
pub fn bytes_to_text(b: &[u8]) -> String {
    String::from_utf8_lossy(b).into_owned()
}

/// The text of `s` cut to at most `max` bytes at its end (on a char boundary).
pub fn keep_tail(s: &mut String, max: usize) {
    if s.len() > max {
        let mut cut = s.len() - max;
        while !s.is_char_boundary(cut) {
            cut += 1;
        }
        s.drain(..cut);
    }
}

/// A callsign in a line of text (ITU shape: prefix, digit, suffix; at least one letter after the digit); "" when none
/// (hfdig_kbd.cpp `kbdFindCallsign`).
pub fn find_callsign(t: &str) -> String {
    let b = t.as_bytes();
    let mut best = String::new();
    let mut i = 0;
    while i < b.len() {
        while i < b.len() && !b[i].is_ascii_alphanumeric() {
            i += 1;
        }
        let mut j = i;
        while j < b.len() && (b[j].is_ascii_alphanumeric() || b[j] == b'/') {
            j += 1;
        }
        let w = &b[i..j];
        i = j;
        if w.len() < 3 || w.len() > 10 {
            continue;
        }
        let core: &[u8] = match w.iter().position(|&c| c == b'/') {
            Some(sl) if sl >= w.len() - sl - 1 => &w[..sl],
            Some(sl) => &w[sl + 1..],
            None => w,
        };
        if core.len() < 3 || core.len() > 7 || core.iter().any(|c| c.is_ascii_lowercase()) {
            continue;
        }
        let mut d = None;
        for k in 1..core.len() - 1 {
            if core[k].is_ascii_digit() && core[k + 1].is_ascii_alphabetic() {
                d = Some(k);
            }
        }
        let Some(d) = d else { continue };
        let suf = core.len() - d - 1;
        let ok = d <= 2 && core[d + 1..].iter().all(|c| c.is_ascii_alphabetic());
        if !ok || !(1..=3).contains(&suf) {
            continue;
        }
        let letter = core[..d].iter().any(|c| c.is_ascii_alphabetic());
        if !letter && d == 1 {
            continue;
        }
        best = String::from_utf8_lossy(w).into_owned();
    }
    best
}

#[cfg(test)]
pub mod testutil {
    //! Test harness: a generator through noise, a frequency offset and a clock offset into a receiver.
    use super::*;
    use rusty_air_sdr_core::{Generator, Receiver, RxOutput};

    pub struct Run {
        pub text: String,
        pub out: Vec<RxOutput>,
    }

    /// Signal power of `seconds` of the generator's clean output (mean |x|^2 over the samples that are not silent).
    pub fn signal_power(g: &mut dyn Generator, seconds: f64) -> f64 {
        let mut buf = vec![Complex32::default(); (seconds * RATE) as usize];
        g.generate(&mut buf);
        let (mut s, mut n) = (0.0f64, 0usize);
        for v in &buf {
            let p = v.norm_sqr() as f64;
            if p > 1e-6 {
                s += p;
                n += 1;
            }
        }
        if n > 0 { s / n as f64 } else { 0.0 }
    }

    /// Options of one run. `snr_db`: signal power over the noise power in 3 kHz (`None`: no noise).
    pub struct Opt {
        pub seconds: f64,
        pub snr_db: Option<f64>,
        pub sig_power: f64,
        pub cfo_hz: f64,
        pub ppm: f64,
        pub block: usize,
        pub seed: u64,
    }

    impl Default for Opt {
        fn default() -> Self {
            Opt {
                seconds: 10.0,
                snr_db: None,
                sig_power: 0.25,
                cfo_hz: 0.0,
                ppm: 0.0,
                block: 4096,
                seed: 5,
            }
        }
    }

    pub fn run(g: &mut dyn Generator, rx: &mut dyn Receiver, o: &Opt) -> Run {
        let total = (o.seconds * RATE) as usize;
        let mut rng = Rng::new(o.seed);
        let sigma = o
            .snr_db
            .map(|s| (o.sig_power / 10f64.powf(s / 10.0) * RATE / 3000.0).sqrt())
            .unwrap_or(0.0);
        let comp = (sigma / 2f64.sqrt()) as f32;
        let mut rs = (o.ppm != 0.0).then(|| Resampler::new(RATE, RATE * (1.0 + o.ppm * 1e-6)));
        let w = 2.0 * PI * o.cfo_hz / RATE;
        let mut ph = 0.0f64;
        let mut res = Run {
            text: String::new(),
            out: Vec::new(),
        };
        let mut done = 0;
        let mut gb = vec![Complex32::default(); o.block.max(1)];
        let mut tmp = Vec::new();
        let mut pending: Vec<Complex32> = Vec::new();
        while done < total {
            let n = o.block.max(1).min(total - done);
            while pending.len() < n {
                g.generate(&mut gb);
                if let Some(r) = rs.as_mut() {
                    r.process(&gb, &mut tmp);
                    pending.extend_from_slice(&tmp);
                } else {
                    pending.extend_from_slice(&gb);
                }
            }
            let mut buf: Vec<Complex32> = pending.drain(..n).collect();
            for v in buf.iter_mut() {
                if w != 0.0 {
                    *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
                    ph = (ph + w) % (2.0 * PI);
                }
                if comp > 0.0 {
                    *v += Complex32::new(rng.gauss() as f32 * comp, rng.gauss() as f32 * comp);
                }
            }
            let mut out = RxOutput::default();
            rx.process(&buf, &mut out);
            for t in &out.text {
                res.text.push_str(&t.text);
            }
            res.out.push(out);
            done += n;
        }
        res
    }

    /// Noise, NaN, empty and huge input do not panic.
    pub fn abuse(rx: &mut dyn Receiver) {
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut rng = Rng::new(9);
        let noise: Vec<Complex32> = (0..48_000)
            .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
            .collect();
        rx.process(&noise, &mut out);
        let nan = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
        rx.process(&nan, &mut out);
        let big = vec![Complex32::new(1e30, -1e30); 5000];
        rx.process(&big, &mut out);
        rx.process(&noise[..1000], &mut out);
        let _ = rx.status();
        rx.reset();
        rx.process(&noise[..1000], &mut out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn usb_round_trip() {
        struct Tone(f64);
        impl AudioSource for Tone {
            fn fill(&mut self, out: &mut [f32]) {
                for v in out {
                    *v = (0.5 * self.0.sin()) as f32;
                    self.0 += 2.0 * PI * 1500.0 / AUDIO_RATE;
                }
            }
        }
        let mut tx = UsbTx::new(Box::new(Tone(0.0)));
        let mut iq = vec![Complex32::default(); 12000];
        tx.generate(&mut iq);
        // one positive tone at 1500 Hz with amplitude 0.5
        let p: f32 = iq[2000..].iter().map(|v| v.norm_sqr()).sum::<f32>() / 10000.0;
        assert!((p - 0.25).abs() < 0.02, "power {p}");
        let mut f = UsbFront::new();
        let mut a = Vec::new();
        f.process(&iq, &mut a);
        let rms = (a[2000..].iter().map(|v| v * v).sum::<f32>() / (a.len() - 2000) as f32).sqrt();
        assert!((rms - 0.5 / 2f32.sqrt()).abs() < 0.03, "rms {rms}");
    }

    #[test]
    fn callsign() {
        assert_eq!(find_callsign("CQ CQ DE LY0AIR LY0AIR PSE K"), "LY0AIR");
        assert_eq!(find_callsign("THE QUICK BROWN FOX 0123"), "");
        assert_eq!(find_callsign("de DL1ABC/P k"), "DL1ABC/P");
    }
}
