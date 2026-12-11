// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pieces shared by the modes of this crate: the deterministic random source of the test signals, white noise, great circle
//! distance and the implausible-speed check of positions, channel lists, a channelizer (mixer and decimator) and HDLC bit stuffing.

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::{FirDecimator, Resampler};
use std::f64::consts::PI;

/// Deterministic random numbers (SplitMix64) for the test signals and the tests.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed ^ 0x9E37_79B9_7F4A_7C15)
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in [0, 1).
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Uniform in [a, b).
    pub fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.uni()
    }
    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        let u = self.uni().max(1e-300);
        let v = self.uni();
        (-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()
    }
    /// Below `n` (n > 0).
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n.max(1)
    }
}

/// Adds complex white noise of `sigma` per component.
pub fn add_noise(x: &mut [Complex32], sigma: f32, rng: &mut Rng) {
    if sigma <= 0.0 || !sigma.is_finite() {
        return;
    }
    for v in x {
        *v += Complex32::new(rng.gauss() as f32 * sigma, rng.gauss() as f32 * sigma);
    }
}

/// Noise sigma per component that puts a signal of power `p` at `snr_db` in `bw_hz` of a band sampled at `rate`.
pub fn sigma_for(p: f64, snr_db: f64, bw_hz: f64, rate: f64) -> f32 {
    let n_bw = p / 10f64.powf(snr_db / 10.0);
    ((n_bw * rate / bw_hz / 2.0).max(0.0)).sqrt() as f32
}

/// Great circle distance in nautical miles.
pub fn dist_nm(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let r = PI / 180.0;
    let (la1, la2) = (lat1 * r, lat2 * r);
    let (dla, dlo) = ((lat2 - lat1) * r, (lon2 - lon1) * r);
    let h = (dla * 0.5).sin().powi(2) + la1.cos() * la2.cos() * (dlo * 0.5).sin().powi(2);
    2.0 * h.sqrt().min(1.0).asin() * 3440.065
}

/// Great circle distance (km) and initial bearing (degrees) from the first point to the second.
pub fn dist_bearing_km(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> (f64, f64) {
    let r = PI / 180.0;
    let km = dist_nm(lat1, lon1, lat2, lon2) * 1.852;
    let (p1, p2, dl) = (lat1 * r, lat2 * r, (lon2 - lon1) * r);
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    (km, (y.atan2(x) / r + 360.0) % 360.0)
}

/// Fastest speed (knots) that a new position may need to be reached from the last one: a faster one is a bad decode.
pub const MAX_POS_KT: f64 = 1500.0;

/// A new position is plausible when getting there from the last one needs no more than [`MAX_POS_KT`]. Gaps shorter than 5 s count as
/// 5 s, so two reports of the same moment cannot divide by zero.
pub fn pos_plausible(
    prev_lat: f64,
    prev_lon: f64,
    prev_t: f64,
    lat: f64,
    lon: f64,
    t: f64,
) -> bool {
    pos_plausible_within(prev_lat, prev_lon, prev_t, lat, lon, t, 0.0)
}

/// [`pos_plausible`] when the last position is only known to `slack_nm` (a coarse XID location).
pub fn pos_plausible_within(
    prev_lat: f64,
    prev_lon: f64,
    prev_t: f64,
    lat: f64,
    lon: f64,
    t: f64,
    slack_nm: f64,
) -> bool {
    if !(lat.abs() <= 90.0 && lon.abs() <= 180.0) {
        return false;
    }
    let dt = (t - prev_t).abs().max(5.0);
    (dist_nm(prev_lat, prev_lon, lat, lon) - slack_nm).max(0.0) / (dt / 3600.0) <= MAX_POS_KT
}

/// Parses a channel list: frequencies in MHz (or Hz when above 1e5) separated by commas, spaces or semicolons. Bad entries are refused.
pub fn parse_channels(s: &str, lo_mhz: f64, hi_mhz: f64) -> Option<Vec<f64>> {
    let mut v = Vec::new();
    for w in s
        .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
        .filter(|w| !w.is_empty())
    {
        let x: f64 = w.parse().ok()?;
        let mhz = if x > 1e5 { x / 1e6 } else { x };
        if !(mhz.is_finite() && mhz >= lo_mhz && mhz <= hi_mhz) {
            return None;
        }
        v.push((mhz * 1e6).round());
    }
    if v.is_empty() || v.len() > 64 {
        return None;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    v.dedup();
    Some(v)
}

/// Channel list as text (MHz, three decimals).
pub fn channels_text(v: &[f64]) -> String {
    v.iter()
        .map(|f| format!("{:.3}", f / 1e6))
        .collect::<Vec<_>>()
        .join(" ")
}

/// One channel of a wide capture: a mixer to bring it to 0 Hz and a decimator (or resampler) to the channel rate.
pub struct Channelizer {
    rot: (f64, f64),
    step: (f64, f64),
    renorm: u32,
    dec: Option<FirDecimator<Complex32>>,
    rs: Option<Resampler>,
    mix: Vec<Complex32>,
}

impl Channelizer {
    /// `offset_hz`: where the channel is in the input; `in_rate` to `out_rate`. An integer ratio uses a decimator with `taps`
    /// (designed by the caller), otherwise the general resampler.
    pub fn new(in_rate: f64, out_rate: f64, offset_hz: f64, taps: Option<Vec<f32>>) -> Channelizer {
        let w = -2.0 * PI * offset_hz / in_rate;
        let ratio = in_rate / out_rate;
        let (dec, rs) = if (ratio - ratio.round()).abs() < 1e-9 && ratio >= 1.0 {
            let f = ratio.round() as usize;
            let d = match taps {
                Some(t) => FirDecimator::with_taps(f, t),
                None => FirDecimator::new(f, 0.8),
            };
            (Some(d), None)
        } else {
            (None, Some(Resampler::with_passband(in_rate, out_rate, 0.9)))
        };
        Channelizer {
            rot: (1.0, 0.0),
            step: (w.cos(), w.sin()),
            renorm: 0,
            dec,
            rs,
            mix: Vec::new(),
        }
    }

    /// Mixes and decimates `x` into `out` (cleared first). Non-finite input samples count as zero.
    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        self.mix.clear();
        self.mix.reserve(x.len());
        let (mut a, mut b) = self.rot;
        let (s, t) = self.step;
        for v in x {
            let (re, im) = if v.re.is_finite() && v.im.is_finite() {
                (v.re as f64, v.im as f64)
            } else {
                (0.0, 0.0)
            };
            self.mix.push(Complex32::new(
                (re * a - im * b) as f32,
                (re * b + im * a) as f32,
            ));
            let na = a * s - b * t;
            b = a * t + b * s;
            a = na;
            self.renorm += 1;
            if self.renorm >= 1024 {
                self.renorm = 0;
                let m = (a * a + b * b).sqrt();
                if m > 0.0 && m.is_finite() {
                    a /= m;
                    b /= m;
                } else {
                    a = 1.0;
                    b = 0.0;
                }
            }
        }
        self.rot = (a, b);
        if let Some(d) = &mut self.dec {
            d.process(&self.mix, out);
        } else if let Some(r) = &mut self.rs {
            r.process(&self.mix, out);
        } else {
            out.clear();
        }
    }
}

/// HDLC framing: a flag, each frame with zero-bit insertion (bits least significant first) followed by a flag.
pub fn hdlc_bits(frames: &[Vec<u8>]) -> Vec<u8> {
    let mut out = Vec::new();
    let flag = |out: &mut Vec<u8>| (0..8).for_each(|b| out.push((0x7Eu8 >> b) & 1));
    flag(&mut out);
    for f in frames {
        let mut ones = 0;
        for &v in f {
            for b in 0..8 {
                let bit = (v >> b) & 1;
                out.push(bit);
                if bit != 0 {
                    ones += 1;
                    if ones == 5 {
                        out.push(0);
                        ones = 0;
                    }
                } else {
                    ones = 0;
                }
            }
        }
        flag(&mut out);
    }
    out
}

/// Frames between HDLC flags (FCS still on), with the deframer of `rusty_air_sdr_vdl2`.
pub fn hdlc_frames(bits: &[u8]) -> Vec<Vec<u8>> {
    let mut out = vec![0u8; bits.len() / 8 + 1];
    let mut lens = vec![0u32; bits.len() / 16 + 1];
    let mut res = Vec::new();
    if let Some((n, _)) = rusty_air_sdr_vdl2::burst::hdlc_frames(bits, &mut out, &mut lens) {
        let mut at = 0usize;
        for &l in &lens[..n] {
            let l = l as usize;
            if at + l > out.len() {
                break;
            }
            res.push(out[at..at + l].to_vec());
            at += l;
        }
    }
    res
}

/// Upper case hex of the octets.
pub fn hex(p: &[u8]) -> String {
    p.iter().map(|b| format!("{b:02X}")).collect()
}

/// A short one-line form of a text: line breaks as spaces, at most `max` characters, "..." when cut.
pub fn one_line(s: &str, max: usize) -> String {
    let t: String = s
        .chars()
        .map(|c| if c == '\n' || c == '\r' { ' ' } else { c })
        .collect();
    if t.chars().count() > max {
        let cut: String = t.chars().take(max).collect();
        format!("{cut}...")
    } else {
        t
    }
}

#[cfg(test)]
pub mod testutil {
    use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

    /// Runs `seconds` of the generator through the receiver in blocks of `block` samples; returns every decode.
    pub fn run(
        g: &mut dyn Generator,
        rx: &mut dyn Receiver,
        rate: f64,
        seconds: f64,
        block: usize,
    ) -> (Vec<Decode>, RxOutput) {
        let total = (seconds * rate) as usize;
        let mut buf = vec![Complex32::default(); block.max(1)];
        let mut all = Vec::new();
        let mut last = RxOutput::default();
        let mut done = 0;
        while done < total {
            let n = buf.len().min(total - done);
            g.generate(&mut buf[..n]);
            let mut out = RxOutput::default();
            rx.process(&buf[..n], &mut out);
            all.append(&mut out.decodes);
            if !out.tables.is_empty() {
                last.tables = out.tables;
            }
            done += n;
        }
        (all, last)
    }

    /// Makes `seconds` of a generator's samples.
    pub fn samples(g: &mut dyn Generator, rate: f64, seconds: f64) -> Vec<Complex32> {
        let mut v = vec![Complex32::default(); (seconds * rate) as usize];
        g.generate(&mut v);
        v
    }

    /// Feeds the samples in blocks of `block`; returns the decode summaries.
    pub fn feed(rx: &mut dyn Receiver, x: &[Complex32], block: usize) -> Vec<String> {
        let mut v = Vec::new();
        for c in x.chunks(block.max(1)) {
            let mut out = RxOutput::default();
            rx.process(c, &mut out);
            v.extend(out.decodes.into_iter().map(|d| d.summary));
        }
        v
    }

    /// Random, NaN, huge and empty input must not panic.
    pub fn bad_input(rx: &mut dyn Receiver) {
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut r = super::Rng::new(5);
        let noise: Vec<Complex32> = (0..50_000)
            .map(|_| Complex32::new(r.gauss() as f32, r.gauss() as f32))
            .collect();
        rx.process(&noise, &mut out);
        let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
        junk[100] = Complex32::new(1e30, -1e30);
        rx.process(&junk, &mut out);
        rx.process(&vec![Complex32::new(1.0, 0.0); 10_000], &mut out);
        rx.process(&noise[..1], &mut out);
        let _ = rx.status();
        let _ = rx.params();
        assert!(rx.set_param("no-such-key", "x").is_err());
        rx.reset();
        rx.process(&noise, &mut out);
    }
}
