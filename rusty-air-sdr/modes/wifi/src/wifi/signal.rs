// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi beacon test signal (port of wifi_gen.cpp and wifi_gen56.cpp). Nothing is transmitted: the samples only exist in memory. A
//! schedule of 802.11 frames, each sent as a DSSS PPDU (1 Mbit/s DBPSK or 2 Mbit/s DQPSK, Barker-11 at 11 Mchip/s, rectangular chips) or
//! a non-HT OFDM PPDU (6 or 12 Mbit/s), with gaps of silence, carrier offsets, a sample clock error and complex white noise.

use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

use super::chan::{BAND5, BAND6, block_centre_channel, valid_channel};
use super::elems::{Neighbor, short_ssid};
use super::ofdm;
use super::proto::{
    ApSpec, BARKER, OPEN, OWE, WPA2, WPA2_WPA3, WPA3, dsss_ppdu, make_beacon, make_data_frame,
    make_fils_discovery,
};
use crate::util::Noise;

pub const PHY_DSSS1: u8 = 0;
pub const PHY_OFDM6: u8 = 1;
pub const PHY_DSSS2_LONG: u8 = 2;
pub const PHY_DSSS2_SHORT: u8 = 3;
pub const PHY_OFDM12: u8 = 4;

const CHIP_RATE: f64 = 11e6;

#[derive(Clone, Debug)]
pub struct GenFrame {
    /// FCS included
    pub mpdu: Vec<u8>,
    pub gap_sec: f64,
    pub amp_scale: f64,
    pub cfo_hz: f64,
    pub bad_fcs: bool,
    pub phy: u8,
    pub off_hz: f64,
    pub dup_hz: Vec<f64>,
    pub scr_seed: u8,
}

impl GenFrame {
    pub fn new(mpdu: Vec<u8>, phy: u8, gap_sec: f64, cfo_hz: f64, amp_scale: f64) -> Self {
        GenFrame {
            mpdu,
            gap_sec,
            amp_scale,
            cfo_hz,
            bad_fcs: false,
            phy,
            off_hz: 0.,
            dup_hz: Vec::new(),
            scr_seed: 0x5D,
        }
    }
}

#[derive(Clone, Debug)]
pub struct GenConfig {
    pub rate: f64,
    /// signal to noise in 20 MHz; >= 99: no noise
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub amp: f64,
    pub lead_sec: f64,
    pub looped: bool,
    pub seed: u32,
    pub frames: Vec<GenFrame>,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            rate: 20e6,
            snr_db: 30.,
            cfo_hz: 0.,
            clock_ppm: 0.,
            amp: 0.25,
            lead_sec: 0.001,
            looped: true,
            seed: 1,
            frames: Vec::new(),
        }
    }
}

pub struct WifiGen {
    pub cfg: GenConfig,
    noise: Noise,
    q: Vec<Complex32>,
    q_pos: usize,
    idx: usize,
    done: bool,
    ph: f64,
    n_gen: u64,
}

fn cubic(w: &[Complex32], t: f64) -> Complex32 {
    let i = t.floor() as i64;
    let f = (t - i as f64) as f32;
    let at = |k: i64| {
        if k < 0 || k >= w.len() as i64 {
            Complex32::new(0., 0.)
        } else {
            w[k as usize]
        }
    };
    let (p0, p1, p2, p3) = (at(i - 1), at(i), at(i + 1), at(i + 2));
    let cr = |a0: f32, a1: f32, a2: f32, a3: f32| {
        0.5 * (2.0 * a1
            + f * ((a2 - a0)
                + f * ((2.0 * a0 - 5.0 * a1 + 4.0 * a2 - a3)
                    + f * (3.0 * a1 - a0 - 3.0 * a2 + a3))))
    };
    Complex32::new(
        cr(p0.re, p1.re, p2.re, p3.re),
        cr(p0.im, p1.im, p2.im, p3.im),
    )
}

impl WifiGen {
    pub fn new(cfg: GenConfig) -> Self {
        let mut g = WifiGen {
            noise: Noise::new(cfg.seed),
            cfg,
            q: Vec::new(),
            q_pos: 0,
            idx: 0,
            done: false,
            ph: 0.,
            n_gen: 0,
        };
        g.silence(g.cfg.lead_sec);
        g
    }

    /// Noise power per complex sample.
    pub fn noise_power(c: &GenConfig) -> f64 {
        if c.snr_db >= 99. {
            return 0.;
        }
        c.amp * c.amp / 10f64.powf(c.snr_db / 10.) * c.rate / 20e6
    }

    fn silence(&mut self, sec: f64) {
        let n = (sec * self.cfg.rate).round().max(0.) as usize;
        self.q
            .extend(std::iter::repeat_n(Complex32::new(0., 0.), n));
        self.n_gen += n as u64;
    }

    fn ofdm_frame(&mut self, fr: &GenFrame, mp: &[u8]) {
        let w = ofdm::tx_ppdu(mp, fr.scr_seed, fr.phy == PHY_OFDM12);
        let step = ofdm::RATE * (1. + self.cfg.clock_ppm * 1e-6) / self.cfg.rate;
        let ns = ((w.len() as f64 + 2.) / step).ceil() as usize;
        let amp = self.cfg.amp * fr.amp_scale;
        let mut pos = vec![fr.off_hz];
        pos.extend_from_slice(&fr.dup_hz);
        let fq: Vec<f64> = pos
            .iter()
            .map(|p| p + self.cfg.cfo_hz + fr.cfo_hz)
            .collect();
        for i in 0..ns {
            let t = i as f64 * step;
            let v = if t <= w.len() as f64 {
                cubic(&w, t)
            } else {
                Complex32::new(0., 0.)
            };
            let mut lo = Complex32::new(0., 0.);
            for f in &fq {
                let a = 2. * PI * (f * self.n_gen as f64 / self.cfg.rate).fract();
                lo += Complex32::new(a.cos() as f32, a.sin() as f32);
            }
            self.q.push(v * lo * amp as f32);
            self.n_gen += 1;
        }
    }

    fn dsss_frame(&mut self, fr: &GenFrame, mp: &[u8]) {
        let (short, two) = match fr.phy {
            PHY_DSSS2_LONG => (false, true),
            PHY_DSSS2_SHORT => (true, true),
            _ => (false, false),
        };
        let pp = dsss_ppdu(
            mp,
            if two { 2 } else { 1 },
            short,
            if short { 0x6C } else { 0x1B },
        );
        const KQ: [i32; 4] = [0, 3, 1, 2];
        const KP: [Complex32; 4] = [
            Complex32::new(1., 0.),
            Complex32::new(0., 1.),
            Complex32::new(-1., 0.),
            Complex32::new(0., -1.),
        ];
        let mut sym = Vec::with_capacity(pp.bits.len());
        let mut qt = 0i32;
        let mut i = 0;
        while i < pp.bits.len() {
            if i < pp.qpsk_from {
                if pp.bits[i] != 0 {
                    qt += 2;
                }
                i += 1;
            } else {
                let d0 = pp.bits[i] as usize;
                let d1 = pp.bits.get(i + 1).copied().unwrap_or(0) as usize;
                qt += KQ[d0 | d1 << 1];
                i += 2;
            }
            sym.push(KP[(qt & 3) as usize]);
        }
        let cps = CHIP_RATE * (1. + self.cfg.clock_ppm * 1e-6) / self.cfg.rate;
        let n_chips = sym.len() * 11;
        let ns = (n_chips as f64 / cps).ceil() as usize;
        let dph = 2. * PI * (self.cfg.cfo_hz + fr.cfo_hz + fr.off_hz) / self.cfg.rate;
        let amp = (self.cfg.amp * fr.amp_scale) as f32;
        for i in 0..ns {
            let k = (i as f64 * cps) as usize;
            let v = if k < n_chips {
                sym[k / 11] * BARKER[k % 11]
            } else {
                Complex32::new(0., 0.)
            };
            self.ph = (self.ph + dph) % (2. * PI);
            self.q.push(v * Complex32::from_polar(amp, self.ph as f32));
            self.n_gen += 1;
        }
    }

    fn refill(&mut self) {
        if self.q_pos > 0 {
            self.q.drain(..self.q_pos);
            self.q_pos = 0;
        }
        if self.done || self.cfg.frames.is_empty() {
            self.silence(0.001);
            return;
        }
        let fr = self.cfg.frames[self.idx].clone();
        let mut mp = fr.mpdu.clone();
        if fr.bad_fcs
            && let Some(b) = mp.last_mut()
        {
            *b ^= 0x10;
        }
        match fr.phy {
            PHY_OFDM6 | PHY_OFDM12 => self.ofdm_frame(&fr, &mp),
            _ => self.dsss_frame(&fr, &mp),
        }
        self.silence(fr.gap_sec);
        self.idx += 1;
        if self.idx >= self.cfg.frames.len() {
            self.idx = 0;
            if !self.cfg.looped {
                self.done = true;
            }
        }
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.q_pos >= self.q.len() {
                self.refill();
                continue;
            }
            let k = (out.len() - i).min(self.q.len() - self.q_pos);
            out[i..i + k].copy_from_slice(&self.q[self.q_pos..self.q_pos + k]);
            self.q_pos += k;
            i += k;
        }
        let p = Self::noise_power(&self.cfg);
        self.noise.add(out, p);
    }
}

/// Two APs on channel 6 ("RustyAirSDR-Home", WPA2, AVM; "RustyAirSDR-Cafe", WPA2/WPA3, Ubiquiti), a hidden open AP, a probe response and a data frame;
/// all DSSS at 1 Mbit/s.
pub fn test_schedule() -> Vec<GenFrame> {
    let home = ApSpec {
        bssid: [0x00, 0x04, 0x0E, 0x12, 0x34, 0x56],
        ssid: "RustyAirSDR-Home".into(),
        channel: 6,
        security: WPA2,
        tsf: 123456789,
        seq: 100,
        ..Default::default()
    };
    let cafe = ApSpec {
        bssid: [0xFC, 0xEC, 0xDA, 0xAB, 0xCD, 0xEF],
        ssid: "RustyAirSDR-Cafe".into(),
        channel: 6,
        security: WPA2_WPA3,
        tsf: 987654321,
        seq: 2000,
        ..Default::default()
    };
    let hidden = ApSpec {
        bssid: [0x02, 0x11, 0x22, 0x33, 0x44, 0x55],
        ssid: "secret".into(),
        hidden: true,
        channel: 6,
        security: OPEN,
        g_rates: false,
        interval: 200,
        ..Default::default()
    };
    let sta = [0x3A, 0x01, 0x02, 0x03, 0x04, 0x05];
    vec![
        GenFrame::new(make_beacon(&home, false, None), PHY_DSSS1, 0.002, 0., 1.0),
        GenFrame::new(make_beacon(&cafe, false, None), PHY_DSSS1, 0.002, 12e3, 0.6),
        GenFrame::new(
            make_data_frame(&home.bssid, &sta, 120),
            PHY_DSSS1,
            0.001,
            0.,
            1.0,
        ),
        GenFrame::new(
            make_beacon(&hidden, false, None),
            PHY_DSSS1,
            0.002,
            -8e3,
            0.8,
        ),
        GenFrame::new(
            make_beacon(&home, true, Some(&sta)),
            PHY_DSSS1,
            0.003,
            0.,
            1.0,
        ),
    ]
}

/// The 5 / 6 GHz scene on the primary 20 MHz `channel` of band 1 or 2: APs of every generation, a probe response and (6 GHz) FILS
/// discovery and an unsolicited probe response; the 5 GHz scene carries an RNR naming a co-located 6 GHz AP. All OFDM 6 Mbit/s.
pub fn test_schedule56(band: i32, channel: i32) -> Vec<GenFrame> {
    let channel = if valid_channel(band, channel) {
        channel
    } else if band == BAND5 {
        36
    } else {
        5
    };
    let b5 = band == BAND5;
    let mut a = ApSpec {
        bssid: [0x24, 0xA4, 0x3C, 0x50, 0x00, 0x01],
        band,
        channel,
        ssid: "RustyAirSDR-5G".into(),
        security: WPA2_WPA3,
        he: true,
        ht: b5,
        vht: b5,
        eht: !b5,
        width: if block_centre_channel(band, channel, 80) != 0 {
            80
        } else {
            20
        },
        streams: 2,
        bss_color: 17,
        twt: true,
        country: "DE I".into(),
        power_constraint: 3,
        tsf: 5000000,
        seq: 300,
        mdid: 0x1234,
        he6_reg: 0,
        ..Default::default()
    };
    if band == BAND6 {
        a.ssid = "RustyAirSDR-6E".into();
        a.security = WPA3;
        a.he6_dup = true;
        a.bssid = [0x24, 0xA4, 0x3C, 0x60, 0x00, 0x01];
    }
    let b = ApSpec {
        bssid: [0x00, 0x04, 0x0E, 0x77, 0x88, 0x99],
        band,
        channel,
        ssid: if b5 { "RustyAirSDR-Old" } else { "RustyAirSDR-6E-Open" }.into(),
        security: if b5 { WPA2 } else { OWE },
        ht: b5,
        he: !b5,
        width: 20,
        streams: if b5 { 3 } else { 1 },
        tsf: 777,
        seq: 40,
        bss_color: if b5 { -1 } else { 33 },
        ..Default::default()
    };
    let c = ApSpec {
        bssid: [0xFC, 0xEC, 0xDA, 0x12, 0x34, 0x56],
        band,
        channel,
        ssid: if b5 { "RustyAirSDR-ac" } else { "hidden6" }.into(),
        hidden: !b5,
        security: if b5 { WPA2 } else { WPA3 },
        ht: b5,
        vht: b5,
        he: !b5,
        width: if block_centre_channel(band, channel, 40) != 0 {
            40
        } else {
            20
        },
        streams: 4,
        tsf: 31337,
        seq: 9,
        ..Default::default()
    };
    if b5 {
        a.rnr.push(Neighbor {
            op_class: 131,
            channel: 5,
            bssid: Some([0x24, 0xA4, 0x3C, 0x60, 0x00, 0x01]),
            short_ssid: Some(short_ssid("RustyAirSDR-6E")),
            co_located: true,
            unsolicited_probe: true,
            same_ssid: true,
            ..Default::default()
        });
    }
    let sta = [0x3A, 0x01, 0x02, 0x03, 0x04, 0x05];
    let mut v = vec![
        GenFrame::new(make_beacon(&a, false, None), PHY_OFDM6, 0.0008, 0., 1.0),
        GenFrame::new(make_beacon(&b, false, None), PHY_OFDM6, 0.0008, 15e3, 0.7),
        GenFrame::new(make_beacon(&c, false, None), PHY_OFDM6, 0.0008, -20e3, 0.85),
        GenFrame::new(
            make_beacon(&a, true, Some(&sta)),
            PHY_OFDM6,
            0.0008,
            0.,
            1.0,
        ),
    ];
    if !b5 {
        v.push(GenFrame::new(
            make_fils_discovery(&a),
            PHY_OFDM6,
            0.0008,
            0.,
            1.0,
        ));
        v.push(GenFrame::new(
            make_beacon(&a, true, None),
            PHY_OFDM6,
            0.0008,
            0.,
            1.0,
        ));
    }
    v
}
