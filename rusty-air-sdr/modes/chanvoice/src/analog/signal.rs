// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signals of the channelised voice services (a port of `chv_gen.cpp`). A scene is a list of transmissions on
//! absolute frequencies (FM, AM, USB, LSB, wide FM), each with speech-like audio, an optional CTCSS tone or DCS code and an
//! optional MDC-1200 or FleetSync burst before the voice, plus white noise. It loops. Nothing is transmitted.

use super::ffsk::{MdcPacket, fsync_encode, mdc_encode};
use super::plan::{Demod, Service, channels, find_label, plan_centre_mhz};
use super::tones::{CTCSS, dcs_audio};
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_dsp::Resampler;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// One transmission.
#[derive(Clone, Debug)]
pub struct Tx {
    pub mhz: f64,
    pub demod: Demod,
    pub start_s: f64,
    pub dur_s: f64,
    /// Carrier (or SSB peak) amplitude.
    pub amp: f32,
    /// FM: deviation as a fraction of 5 kHz; WFM: of 40 kHz.
    pub dev_scale: f64,
    pub depth: f64,
    pub cfo_hz: f64,
    pub ctcss_hz: f64,
    pub dcs: Option<(u16, bool)>,
    /// Speech-like audio (else the tones).
    pub speech: bool,
    pub tones: Vec<f64>,
    pub mdc: Option<MdcPacket>,
    pub fsync: Option<(u32, u32, bool)>,
    /// Clock error of the data burst (MDC-1200 / FleetSync), ppm.
    pub clock_ppm: f64,
    pub seed: u64,
}

impl Tx {
    pub fn new(mhz: f64, demod: Demod, start_s: f64, dur_s: f64) -> Tx {
        Tx {
            mhz,
            demod,
            start_s,
            dur_s,
            amp: 0.12,
            dev_scale: 0.5,
            depth: 0.8,
            cfo_hz: 0.0,
            ctcss_hz: 0.0,
            dcs: None,
            speech: true,
            tones: vec![1000.0],
            mdc: None,
            fsync: None,
            clock_ppm: 0.0,
            seed: (mhz * 1000.0) as u64 & 0xFFFF,
        }
    }
}

/// Speech-like audio: harmonics of a wandering pitch between 300 and 2800 Hz, formant-shaped, in syllables with pauses.
/// `next` gives the real audio and its analytic (90 degree shifted) partner, so SSB is exact.
struct Speech {
    rng: Rng,
    rate: f64,
    t: f64,
    f0: f64,
    ph: [f64; 24],
    syl_left: f64,
    gap_left: f64,
    syl_len: f64,
    f1: f64,
    f2: f64,
}

impl Speech {
    fn new(seed: u64, rate: f64) -> Speech {
        let mut rng = Rng::new(seed);
        let f0 = 110.0 + 60.0 * rng.uni();
        Speech {
            rng,
            rate,
            t: 0.0,
            f0,
            ph: [0.0; 24],
            syl_left: 0.0,
            gap_left: 0.05,
            syl_len: 0.2,
            f1: 500.0,
            f2: 1500.0,
        }
    }
    fn next(&mut self) -> (f64, f64) {
        let dt = 1.0 / self.rate;
        self.t += dt;
        let env = if self.gap_left > 0.0 {
            self.gap_left -= dt;
            if self.gap_left <= 0.0 {
                self.syl_len = 0.12 + 0.2 * self.rng.uni();
                self.syl_left = self.syl_len;
                self.f1 = 300.0 + 500.0 * self.rng.uni();
                self.f2 = 900.0 + 1300.0 * self.rng.uni();
            }
            0.0
        } else {
            self.syl_left -= dt;
            if self.syl_left <= 0.0 {
                self.gap_left = 0.03 + 0.12 * self.rng.uni();
            }
            let x = 1.0 - self.syl_left.max(0.0) / self.syl_len;
            (PI * x).sin()
        };
        let f0 = self.f0 * (1.0 + 0.08 * (2.0 * PI * 0.7 * self.t).sin());
        let (mut re, mut im) = (0.0, 0.0);
        for k in 1..=self.ph.len() {
            let f = f0 * k as f64;
            self.ph[k - 1] = (self.ph[k - 1] + 2.0 * PI * f * dt) % (2.0 * PI);
            if !(300.0..=2800.0).contains(&f) {
                continue;
            }
            let a = (-((f - self.f1) / 180.0).powi(2)).exp()
                + 0.7 * (-((f - self.f2) / 260.0).powi(2)).exp()
                + 0.08;
            let (s, c) = self.ph[k - 1].sin_cos();
            re += a * c;
            im += a * s;
        }
        (re * env * 0.25, im * env * 0.25)
    }
}

/// A transmission being generated: baseband at its own rate (48 or 192 kHz), resampled to the span and shifted.
struct TxState {
    tx: Tx,
    base_rate: f64,
    n_base: u64,
    total: u64,
    speech: Speech,
    burst: Vec<f32>,
    dcs: Vec<f32>,
    voice_start: u64,
    phase: f64,
    rs: Resampler,
    fifo: VecDeque<Complex32>,
    buf_in: Vec<Complex32>,
    buf_out: Vec<Complex32>,
    mix_ph: f64,
    mix_step: f64,
    tone_ph: Vec<f64>,
}

impl TxState {
    fn new(tx: Tx, span_rate: f64, centre_mhz: f64) -> TxState {
        let base_rate = if tx.demod == Demod::Wfm {
            192_000.0
        } else {
            48_000.0
        };
        let total = (tx.dur_s * base_rate) as u64;
        let mut burst = Vec::new();
        if let Some(p) = &tx.mdc {
            burst = mdc_encode(p, 0.2, 7);
        }
        if let Some((f, u, fs2)) = tx.fsync {
            burst = fsync_encode(f, u, fs2, 0.2, 48);
        }
        if tx.clock_ppm != 0.0 && !burst.is_empty() {
            // a transmitter clock off by `clock_ppm`: the burst is played that much faster
            let k = 1.0 + tx.clock_ppm * 1e-6;
            let n = (burst.len() as f64 / k) as usize;
            burst = (0..n)
                .map(|i| {
                    let x = i as f64 * k;
                    let i0 = x as usize;
                    let f = (x - i0 as f64) as f32;
                    let a = burst.get(i0).copied().unwrap_or(0.0);
                    let b = burst.get(i0 + 1).copied().unwrap_or(a);
                    a + (b - a) * f
                })
                .collect();
        }
        let voice_start = if burst.is_empty() {
            0
        } else {
            burst.len() as u64 + (0.15 * base_rate) as u64
        };
        let dcs = match tx.dcs {
            Some((c, inv)) => dcs_audio(
                c,
                inv,
                base_rate,
                (23.0 * base_rate / 134.4).round() as usize * 4,
                0.1,
            ),
            None => Vec::new(),
        };
        let off = (tx.mhz - centre_mhz) * 1e6 + tx.cfo_hz;
        let n = tx.tones.len();
        TxState {
            speech: Speech::new(tx.seed, base_rate),
            tx,
            base_rate,
            n_base: 0,
            total,
            burst,
            dcs,
            voice_start,
            phase: 0.0,
            rs: Resampler::new(base_rate, span_rate),
            fifo: VecDeque::new(),
            buf_in: Vec::new(),
            buf_out: Vec::new(),
            mix_ph: 0.0,
            mix_step: 2.0 * PI * off / span_rate,
            tone_ph: vec![0.0; n],
        }
    }

    /// The next baseband sample at the base rate (zero after the end).
    fn base(&mut self) -> Complex32 {
        if self.n_base >= self.total {
            return Complex32::new(0.0, 0.0);
        }
        let i = self.n_base;
        self.n_base += 1;
        let t = i as f64 / self.base_rate;
        let r = self.base_rate;
        let mut voice = (0.0, 0.0);
        if i >= self.voice_start {
            if self.tx.speech {
                voice = self.speech.next();
            } else {
                let n = self.tone_ph.len().max(1) as f64;
                for (k, f) in self.tx.tones.iter().enumerate() {
                    self.tone_ph[k] = (self.tone_ph[k] + 2.0 * PI * f / r) % (2.0 * PI);
                    let (s, c) = self.tone_ph[k].sin_cos();
                    voice.0 += 0.3 / n * c;
                    voice.1 += 0.3 / n * s;
                }
            }
        }
        let mut a = voice.0;
        if let Some(&b) = self.burst.get(i as usize) {
            a += b as f64;
        }
        if self.tx.ctcss_hz > 0.0 {
            a += 0.08 * (2.0 * PI * self.tx.ctcss_hz * t).sin();
        }
        if !self.dcs.is_empty() {
            a += self.dcs[i as usize % self.dcs.len()] as f64;
        }
        let amp = self.tx.amp as f64;
        let v = match self.tx.demod {
            Demod::Nfm | Demod::Auto => {
                self.phase =
                    (self.phase + 2.0 * PI * a * 5000.0 * self.tx.dev_scale / r) % (2.0 * PI);
                (amp * self.phase.cos(), amp * self.phase.sin())
            }
            Demod::Wfm => {
                self.phase = (self.phase + 2.0 * PI * a * 2.0 * 40000.0 * self.tx.dev_scale / r)
                    % (2.0 * PI);
                (amp * self.phase.cos(), amp * self.phase.sin())
            }
            Demod::Am => (
                amp * (1.0 + self.tx.depth * (a / 0.4).clamp(-1.0, 1.0)),
                0.0,
            ),
            Demod::Usb => (amp * voice.0 * 2.5, amp * voice.1 * 2.5),
            Demod::Lsb => (amp * voice.0 * 2.5, -amp * voice.1 * 2.5),
        };
        Complex32::new(v.0 as f32, v.1 as f32)
    }

    fn next(&mut self) -> Complex32 {
        while self.fifo.is_empty() {
            self.buf_in.clear();
            for _ in 0..64 {
                let b = self.base();
                self.buf_in.push(b);
            }
            self.rs.process(&self.buf_in, &mut self.buf_out);
            self.fifo.extend(self.buf_out.iter().copied());
        }
        let s = self.fifo.pop_front().unwrap_or_default();
        self.mix_ph = (self.mix_ph + self.mix_step) % (2.0 * PI);
        let (sn, cs) = self.mix_ph.sin_cos();
        s * Complex32::new(cs as f32, sn as f32)
    }
}

/// A looped scene.
pub struct Scene {
    pub rate: f64,
    pub centre_mhz: f64,
    pub dur_s: f64,
    /// Noise variance (complex, total).
    pub noise_var: f32,
    pub tx: Vec<Tx>,
}

impl Scene {
    /// Noise for a carrier-to-noise ratio in 10 kHz of a carrier of amplitude `amp`.
    pub fn set_snr(&mut self, amp: f64, snr_db: f64) {
        let sigma = amp * (self.rate / (2.0 * 10e3)).sqrt() * 10f64.powf(-snr_db / 20.0);
        self.noise_var = (2.0 * sigma * sigma) as f32;
    }
}

/// The generator of a scene.
pub struct ChvGen {
    id: ModeId,
    scene: Scene,
    states: Vec<TxState>,
    pos: u64,
    len: u64,
    rng: Rng,
}

impl ChvGen {
    pub fn new(id: ModeId, scene: Scene) -> ChvGen {
        let len = (scene.dur_s * scene.rate).max(1.0) as u64;
        let mut g = ChvGen {
            id,
            scene,
            states: Vec::new(),
            pos: 0,
            len,
            rng: Rng::new(77),
        };
        g.restart();
        g
    }
    fn restart(&mut self) {
        self.states.clear();
        self.pos = 0;
    }
}

impl Generator for ChvGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.pos >= self.len {
                self.restart();
            }
            // start the transmissions whose time has come
            let t = self.pos as f64 / self.scene.rate;
            for tx in &self.scene.tx {
                let s0 = (tx.start_s * self.scene.rate) as u64;
                if s0 == self.pos {
                    let _ = t;
                    self.states.push(TxState::new(
                        tx.clone(),
                        self.scene.rate,
                        self.scene.centre_mhz,
                    ));
                }
            }
            let mut v = Complex32::new(0.0, 0.0);
            for s in &mut self.states {
                v += s.next();
            }
            *o = v;
            self.pos += 1;
            if self.pos.is_multiple_of(4096) {
                self.states.retain(|s| s.n_base < s.total + 4096);
            }
        }
        add_noise(&mut self.rng, out, self.scene.noise_var);
    }
}

/// The demonstration scene of a service around the plan's centre (what the built-in test source plays, looped).
pub fn demo_scene(svc: Service, region: usize, rate: f64, snr_db: f64) -> Scene {
    let centre = plan_centre_mhz(svc, region);
    let chs = channels(svc, region);
    let ch = |l: &str| find_label(&chs, l).map(|c| c.mhz).unwrap_or(centre);
    let mut sc = Scene {
        rate,
        centre_mhz: centre,
        dur_s: 6.0,
        noise_var: 0.0,
        tx: Vec::new(),
    };
    match svc {
        Service::Cb => {
            let mut a = Tx::new(ch("19"), Demod::Am, 0.3, 2.2);
            let mut b = Tx::new(ch("9"), Demod::Nfm, 1.5, 2.0);
            let c = Tx::new(ch("16"), Demod::Usb, 3.2, 2.4);
            let d = Tx::new(ch("17"), Demod::Lsb, 4.4, 1.4);
            if region == 2 {
                a.demod = Demod::Nfm;
            }
            b.dev_scale = 0.6;
            sc.tx = vec![a, b, c, d];
            sc.dur_s = 7.0;
        }
        Service::Frs => {
            let mut a = Tx::new(ch("3"), Demod::Nfm, 0.3, 2.0);
            let mut b = Tx::new(ch("17"), Demod::Nfm, 1.8, 2.0);
            let c = Tx::new(ch("20"), Demod::Nfm, 3.6, 1.8);
            a.ctcss_hz = 88.5;
            b.dcs = Some((23, false));
            sc.tx = vec![a, b, c];
        }
        Service::Pmr => {
            let mut a = Tx::new(ch("5"), Demod::Nfm, 0.3, 2.0);
            let mut b = Tx::new(ch("12"), Demod::Nfm, 1.8, 2.0);
            let c = Tx::new(ch("2"), Demod::Nfm, 3.8, 1.8);
            a.ctcss_hz = 67.0;
            b.dcs = Some((754, true));
            sc.tx = vec![a, b, c];
        }
        Service::Ham => {
            let m = |i: usize| chs.get(i).map(|c| c.mhz).unwrap_or(centre);
            let mut a = Tx::new(m(3), Demod::Nfm, 0.3, 2.2);
            let mut b = Tx::new(m(9), Demod::Nfm, 1.5, 2.4);
            let mut c = Tx::new(m(6), Demod::Nfm, 3.6, 1.8);
            a.dev_scale = 0.7;
            b.dev_scale = 0.7;
            c.dev_scale = 0.7;
            a.ctcss_hz = 123.0;
            b.ctcss_hz = 88.5;
            sc.tx = vec![a, b, c];
        }
        Service::HfVoice => {
            let mut a = Tx::new(ch("HFGCS 11175"), Demod::Usb, 0.3, 4.5);
            a.amp = 0.15;
            sc.tx = vec![a];
            sc.dur_s = 7.0;
        }
        Service::Mdc => {
            let mut a = Tx::new(centre - 0.0375, Demod::Nfm, 0.3, 2.2);
            let mut b = Tx::new(centre + 0.0625, Demod::Nfm, 2.0, 2.4);
            a.dev_scale = 0.7;
            b.dev_scale = 0.7;
            a.mdc = Some(MdcPacket {
                op: 0x01,
                arg: 0x80,
                unit: 0x1A2B,
                ..Default::default()
            });
            b.mdc = Some(MdcPacket {
                op: 0x01,
                arg: 0x00,
                unit: 0xC0DE,
                ..Default::default()
            });
            sc.tx = vec![a, b];
            sc.dur_s = 5.0;
        }
        Service::Fsync => {
            let mut a = Tx::new(centre - 0.0375, Demod::Nfm, 0.3, 2.2);
            let mut b = Tx::new(centre + 0.0625, Demod::Nfm, 2.0, 2.4);
            a.dev_scale = 0.7;
            b.dev_scale = 0.7;
            a.fsync = Some((107, 1772, false));
            b.fsync = Some((215, 3041, true));
            sc.tx = vec![a, b];
            sc.dur_s = 5.0;
        }
        Service::Mic => {
            sc.dur_s = 3.0;
            let mut a = Tx::new(centre - 0.6, Demod::Wfm, 0.1, 2.8);
            let mut b = Tx::new(centre + 0.7, Demod::Wfm, 0.1, 2.8);
            let mut c = Tx::new(centre + 0.2, Demod::Wfm, 0.1, 2.8);
            for t in [&mut a, &mut b, &mut c] {
                t.amp = 0.3;
            }
            a.speech = false;
            a.tones = vec![440.0, 880.0];
            a.dev_scale = 1.0;
            b.dev_scale = 0.7;
            c.speech = false;
            c.dev_scale = 0.5;
            sc.tx = vec![a, b, c];
        }
    }
    let amp = sc.tx.first().map(|t| t.amp as f64).unwrap_or(0.12);
    sc.set_snr(amp, snr_db);
    let _ = CTCSS;
    sc
}
