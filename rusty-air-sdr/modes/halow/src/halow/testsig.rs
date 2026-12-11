// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow test signal: a schedule of PPDUs (1 - 16 MHz, S1G_1M / SHORT / LONG, any MCS) separated by silence, over white noise.
//! Each PPDU is built on its tone grid and brought to the radio rate with a windowed sinc; carrier offset, clock error, a one-echo
//! multipath and a start inside a PPDU can be added. Port of core/src/halow/halow_gen.cpp.

use super::mac::*;
use super::phy::*;
use super::ppdu::{PpduSpec, build_ppdu, ppdu_samples};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct GenFrame {
    pub psdu: Vec<u8>,
    pub width: usize,
    pub mcs: u32,
    pub pre: Option<u8>,
    pub nss: usize,
    pub stbc: bool,
    pub ldpc: bool,
    pub sgi: bool,
    pub agg: bool,
    pub ndp: bool,
    pub beamformed: bool,
    pub beam_tilt: f64,
    pub gap_sec: f64,
    pub amp_scale: f64,
    pub cfo_hz: f64,
    pub seed: u8,
    pub bad_fcs: bool,
}

impl Default for GenFrame {
    fn default() -> Self {
        GenFrame {
            psdu: Vec::new(),
            width: W1,
            mcs: 0,
            pre: None,
            nss: 1,
            stbc: false,
            ldpc: false,
            sgi: false,
            agg: false,
            ndp: false,
            beamformed: false,
            beam_tilt: 0.0,
            gap_sec: 0.003,
            amp_scale: 1.0,
            cfo_hz: 0.0,
            seed: 0x5D,
            bad_fcs: false,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GenCfg {
    pub rate: f64,
    /// Signal to noise in 1 MHz; >= 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub amp: f64,
    pub lead_sec: f64,
    pub looping: bool,
    pub seed: u64,
    pub echo_delay_sec: f64,
    pub echo_gain_db: f64,
    pub skip_samples: usize,
    pub frames: Vec<GenFrame>,
}

impl GenCfg {
    pub fn new(rate: f64) -> Self {
        GenCfg {
            rate,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.3,
            lead_sec: 0.0005,
            looping: true,
            seed: 1,
            echo_delay_sec: 0.0,
            echo_gain_db: -99.0,
            skip_samples: 0,
            frames: test_schedule(rate),
        }
    }
}

fn spec_of(f: &GenFrame) -> PpduSpec {
    let mut psdu = f.psdu.clone();
    if f.bad_fcs && !psdu.is_empty() {
        let m = psdu.len() / 2;
        psdu[m] ^= 0x10;
    }
    PpduSpec {
        w: f.width.min(W16),
        pre: f.pre,
        mcs: f.mcs,
        nss: f.nss.clamp(1, 4),
        stbc: f.stbc,
        ldpc: f.ldpc,
        sgi: f.sgi,
        agg: f.agg,
        ndp: f.ndp,
        beamformed: f.beamformed,
        beam_tilt: f.beam_tilt,
        seed: f.seed,
        psdu,
        ..PpduSpec::default()
    }
}

pub fn frame_seconds(f: &GenFrame) -> f64 {
    ppdu_samples(&spec_of(f)) as f64 / grid_rate(f.width.min(W16))
}

pub struct HalowGen {
    c: GenCfg,
    q: VecDeque<Complex32>,
    idx: usize,
    done: bool,
    ph: f64,
    rng: Rng,
    noise: Rng,
    noise_pw: f64,
}

impl HalowGen {
    pub fn new(c: GenCfg) -> Self {
        let noise_pw = if c.snr_db >= 99.0 {
            0.0
        } else {
            c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * c.rate / 1e6
        };
        let mut g = HalowGen {
            rng: Rng::new(c.seed),
            noise: Rng::new(c.seed ^ 0xA5A5),
            noise_pw,
            q: VecDeque::new(),
            idx: 0,
            done: false,
            ph: 0.0,
            c,
        };
        g.silence(g.c.lead_sec);
        let mut left = g.c.skip_samples;
        while left > 0 {
            if g.q.is_empty() {
                g.refill();
            }
            let k = left.min(g.q.len());
            g.q.drain(..k);
            left -= k;
        }
        g
    }

    fn silence(&mut self, sec: f64) {
        let n = (sec * self.c.rate).round().max(0.0) as usize;
        self.q.extend(std::iter::repeat_n(Complex32::default(), n));
    }

    fn interp(x: &[Complex32], u: f64, cutoff: f64, half: i64) -> Complex32 {
        let i0 = u.floor() as i64;
        let fr = u - i0 as f64;
        let (mut sr, mut si) = (0f64, 0f64);
        for k in -half + 1..=half {
            let j = i0 + k;
            if j < 0 || j >= x.len() as i64 {
                continue;
            }
            let d = k as f64 - fr;
            let a = d * cutoff * PI;
            let sn = if a.abs() < 1e-9 { 1.0 } else { a.sin() / a };
            let w = 0.5 + 0.5 * (PI * d / half as f64).cos();
            let g = sn * w * cutoff;
            sr += x[j as usize].re as f64 * g;
            si += x[j as usize].im as f64 * g;
        }
        Complex32::new(sr as f32, si as f32)
    }

    fn refill(&mut self) {
        if self.done || self.c.frames.is_empty() {
            self.silence(0.001);
            return;
        }
        let f = self.c.frames[self.idx].clone();
        let w = f.width.min(W16);
        let mut x = build_ppdu(&spec_of(&f));
        let grid = grid_rate(w);
        if self.c.echo_gain_db > -90.0 && self.c.echo_delay_sec > 0.0 {
            let d = (self.c.echo_delay_sec * grid).round() as usize;
            let ph = self.rng.uniform() * 2.0 * PI;
            let g = Complex32::new(ph.cos() as f32, ph.sin() as f32)
                * 10f32.powf(self.c.echo_gain_db as f32 / 20.0);
            if d > 0 && d < x.len() {
                for i in (d..x.len()).rev() {
                    let v = x[i - d];
                    x[i] += g * v;
                }
            }
        }
        let pad = 64 + (self.rng.next_u32() & 7) as usize;
        let mut y0 = vec![Complex32::default(); pad];
        y0.extend_from_slice(&x);
        y0.extend(std::iter::repeat_n(Complex32::default(), 64));
        let x = y0;
        let half = if w >= W8 { 32 } else { 12 };
        let step = grid * (1.0 + self.c.clock_ppm * 1e-6) / self.c.rate;
        let frac = self.rng.uniform();
        let cutoff = (self.c.rate / grid).min(1.0);
        let ns = ((x.len() as f64 - half as f64 - 1.0) / step)
            .ceil()
            .max(0.0) as usize;
        let off = self.c.cfo_hz + f.cfo_hz;
        let amp = (self.c.amp * f.amp_scale) as f32;
        let wst = 2.0 * PI * off / self.c.rate;
        let direct = step == 1.0;
        for i in 0..ns {
            let s = if direct {
                x[i]
            } else {
                Self::interp(&x, (i as f64 - frac) * step, cutoff, half)
            };
            let p = self.ph + wst * i as f64;
            self.q
                .push_back(s * Complex32::new(p.cos() as f32, p.sin() as f32) * amp);
        }
        self.ph = (self.ph + wst * ns as f64) % (2.0 * PI);
        self.silence(f.gap_sec);
        self.idx += 1;
        if self.idx >= self.c.frames.len() {
            self.idx = 0;
            if !self.c.looping {
                self.done = true;
            }
        }
    }
}

impl Generator for HalowGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            if self.q.is_empty() {
                self.refill();
            }
            *o = self.q.pop_front().unwrap_or_default();
        }
        self.noise.add_noise(out, self.noise_pw);
    }
}

fn bss(bssid: [u8; 6], ssid: &str) -> BssSpec {
    BssSpec {
        bssid,
        ssid: ssid.into(),
        ..BssSpec::default()
    }
}

/// The networks of the test schedule (as the C++): a 1 MHz WPA3 network, a 2 MHz WPA2 one, a 4 MHz open one, one that sends only its
/// compressed SSID (MCS 10) and answers a probe, a data frame, a two-stream PPDU (SIG only); an 8 MHz network (S1G_LONG, MCS 2) from
/// 10 Msps and a 16 MHz one from 20 Msps.
pub fn test_schedule(rate: f64) -> Vec<GenFrame> {
    let mut v = Vec::new();
    let mut add =
        |psdu: Vec<u8>, width: usize, mcs: u32, cfo: f64, seed: u8, nss: usize, pre: Option<u8>| {
            v.push(GenFrame {
                psdu,
                width,
                mcs,
                cfo_hz: cfo,
                seed,
                nss,
                pre,
                ..GenFrame::default()
            })
        };
    let mut home = bss([0x24, 0x0A, 0xC4, 0x12, 0x34, 0x56], "HaLow-Home");
    (
        home.security,
        home.bw_ind,
        home.op_class,
        home.primary,
        home.ccf,
        home.op_width_mhz,
    ) = (WPA3_SAE, 0, 6, 3, 3, 1);
    home.timestamp = 1_000_000;
    let mut farm = bss([0x00, 0x15, 0x6D, 0xAA, 0xBB, 0x01], "Farm-Sensors");
    (
        farm.security,
        farm.bw_ind,
        farm.op_class,
        farm.primary,
        farm.ccf,
        farm.op_width_mhz,
    ) = (WPA2_PSK, 1, 7, 6, 6, 2);
    farm.interval_tu = 200;
    farm.timestamp = 2_000_000;
    let mut cam = bss([0x4C, 0x5E, 0x0C, 0x00, 0x11, 0x22], "OpenCam");
    (
        cam.security,
        cam.bw_ind,
        cam.op_class,
        cam.primary,
        cam.ccf,
        cam.op_width_mhz,
    ) = (OPEN, 2, 2, 4, 4, 4);
    cam.timestamp = 3_000_000;
    let mut meter = bss([0x02, 0x11, 0x22, 0x33, 0x44, 0x55], "Meter-Net");
    meter.full_ssid = false;
    (
        meter.security,
        meter.bw_ind,
        meter.op_class,
        meter.primary,
        meter.ccf,
        meter.op_width_mhz,
    ) = (WPA3_SAE, 0, 6, 7, 7, 1);
    meter.timestamp = 4_000_000;
    let sta = [0xB8, 0x27, 0xEB, 0x01, 0x02, 0x03];
    add(make_s1g_beacon(&home), W1, 0, 6e3, 0x5D, 1, None);
    add(make_s1g_beacon(&farm), W2, 0, -9e3, 0x5D, 1, None);
    add(make_s1g_beacon(&cam), W4, 0, 14e3, 0x5D, 1, None);
    add(make_s1g_beacon(&meter), W1, 10, -12e3, 0x2B, 1, None);
    add(make_probe_response(&meter, &sta), W2, 0, 4e3, 0x11, 1, None);
    add(
        make_data_frame(&home.bssid, &sta, 60),
        W2,
        0,
        -3e3,
        0x5D,
        1,
        None,
    );
    add(vec![0x5A; 90], W2, 3, 8e3, 0x5D, 2, None);
    if rate >= 10e6 - 1.0 {
        let mut lab = bss([0x8C, 0x1F, 0x64, 0x00, 0x08, 0x08], "Lab-8MHz");
        (
            lab.security,
            lab.bw_ind,
            lab.op_class,
            lab.primary,
            lab.ccf,
            lab.op_width_mhz,
        ) = (WPA3_SAE, 3, 4, 8, 8, 8);
        lab.timestamp = 5_000_000;
        add(make_s1g_beacon(&lab), W8, 2, -7e3, 0x5D, 1, Some(PRE_LONG));
    }
    if rate >= 20e6 - 1.0 {
        let mut wide = bss([0x8C, 0x1F, 0x64, 0x00, 0x16, 0x16], "Wide-16MHz");
        (
            wide.security,
            wide.bw_ind,
            wide.op_class,
            wide.primary,
            wide.ccf,
            wide.op_width_mhz,
        ) = (OPEN, 4, 5, 16, 16, 16);
        wide.timestamp = 6_000_000;
        add(make_s1g_beacon(&wide), W16, 1, 9e3, 0x5D, 1, None);
    }
    v
}
