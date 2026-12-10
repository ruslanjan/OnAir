// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth Classic discovery receiver (port of btc_rx.cpp): a short FFT measures every 1 MHz channel (2402 + k MHz) inside the capture;
//! a channel that rises 10 dB over its floor is a burst (a run of five or more adjacent channels at once is wideband, Wi-Fi, and skipped;
//! the skirts of a strong narrow signal too). Each burst is mixed to 0 Hz, filtered and brought to 4 Msps, FM-discriminated at four sample
//! phases, and searched for an access code (libbtbb's sync word check, at most 2 bit errors). An inquiry response (GIAC with trailer)
//! decodes its FHS packet: address, class of device, clock. Receive only.

use rusty_air_sdr_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rustfft::Fft;
use std::f64::consts::PI;
use std::sync::Arc;

use super::proto::*;
use rusty_air_sdr_mode_halow::halow::phy::fft_plan;

mod demod;

const OUT: f64 = 4e6;
const CHAN_HZ: f64 = 1e6;
const BIN_SPAN: f64 = 450e3;
const THR_DB: f32 = 10.;
const MIN_BURST: f64 = 40e-6;
const CAP: f64 = 500e-6;
const MAX_BURST: f64 = 3.3e-3;
const WIDE_CHANNELS: usize = 5;
const DEV_MAX: usize = 400;
const RSSI_HIST: usize = 24;

struct Chan {
    k: i32,
    fb: f64,
    bins: Vec<usize>,
    floor: f32,
    state: u8,
    start: u64,
    last: u64,
    idle: i32,
}

#[derive(Clone, Debug, Default)]
pub struct Device {
    pub lap: u32,
    pub kind: String,
    pub has_fhs: bool,
    pub addr: String,
    pub vendor: String,
    pub cod: String,
    pub major: String,
    pub clk: u32,
    pub packets: u64,
    pub rssi: f32,
    pub rssi_hist: Vec<f32>,
    pub chans: u128,
    pub last_mhz: f64,
    pub first: f64,
    pub last: f64,
}

#[derive(Default, Clone, Copy)]
pub struct Counts {
    pub bursts: u64,
    pub bursts_wide: u64,
    pub ok: u64,
    pub bad: u64,
    pub giac_ids: u64,
    pub fhs: u64,
}

pub struct BtcReceiver {
    rate: f64,
    center: f64,
    n: usize,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    fbuf: Vec<Complex32>,
    fpos: usize,
    ch: Vec<Chan>,
    ring: Vec<Complex32>,
    mask: usize,
    total: u64,
    frames: u64,
    taps: Vec<f32>,
    pub devices: Vec<Device>,
    pub counts: Counts,
    pub cfo_hz: f64,
    pub snr_db: f32,
    level_acc: f64,
    level_n: usize,
    level: f32,
    last_good: f64,
    next_table: f64,
    dirty: bool,
}

impl Default for BtcReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl BtcReceiver {
    pub fn new() -> Self {
        Self::with_rate(super::RATE, 0.)
    }

    /// `center`: the capture's centre frequency (0: unknown, taken as 2441 MHz).
    pub fn with_rate(rate: f64, center: f64) -> Self {
        let mut n = 32;
        while n * 2 <= 256 && (n * 2) as f64 <= rate * 8e-6 {
            n *= 2;
        }
        let c = if center > 0. { center } else { 2441e6 };
        let mut ch = Vec::new();
        for k in 0..79 {
            let fb = 2402e6 + k as f64 * CHAN_HZ - c;
            if rate > 2. * CHAN_HZ * 1.2 && fb.abs() > rate / 2. - 0.6e6 {
                continue;
            }
            if rate <= 2. * CHAN_HZ * 1.2 && fb.abs() > 1. {
                continue;
            }
            let bins: Vec<usize> = (0..n)
                .filter(|&b| {
                    let f = (if b < n / 2 {
                        b as f64
                    } else {
                        b as f64 - n as f64
                    }) * rate
                        / n as f64;
                    (f - fb).abs() <= BIN_SPAN
                })
                .collect();
            if !bins.is_empty() {
                ch.push(Chan {
                    k,
                    fb,
                    bins,
                    floor: 0.,
                    state: 0,
                    start: 0,
                    last: 0,
                    idle: 0,
                });
            }
        }
        let mut rn = 1usize;
        while rn < (rate * 0.02) as usize && rn < 1 << 22 {
            rn <<= 1;
        }
        let l = ((3.3 * rate / 0.9e6).ceil() as usize).max(15) | 1;
        let l = l.min(257);
        let fc = 600e3 / rate;
        let mut taps: Vec<f64> = (0..l)
            .map(|i| {
                let m = i as f64 - (l - 1) as f64 / 2.;
                let s = if m == 0. {
                    2. * fc
                } else {
                    (2. * PI * fc * m).sin() / (PI * m)
                };
                s * (0.54 - 0.46 * (2. * PI * i as f64 / (l - 1) as f64).cos())
            })
            .collect();
        let sum: f64 = taps.iter().sum();
        taps.iter_mut().for_each(|t| *t /= sum);
        BtcReceiver {
            rate,
            center: c,
            n,
            fft: fft_plan(n, false),
            win: (0..n)
                .map(|i| (0.5 - 0.5 * (2. * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
                .collect(),
            fbuf: vec![Complex32::new(0., 0.); n],
            fpos: 0,
            ch,
            ring: vec![Complex32::new(0., 0.); rn],
            mask: rn - 1,
            total: 0,
            frames: 0,
            taps: taps.iter().rev().map(|&t| t as f32).collect(),
            devices: Vec::new(),
            counts: Counts::default(),
            cfo_hz: 0.,
            snr_db: 0.,
            level_acc: 0.,
            level_n: 0,
            level: -200.,
            last_good: -100.,
            next_table: 0.25,
            dirty: false,
        }
    }

    pub fn channels_covered(&self) -> usize {
        self.ch.len()
    }

    fn sec(&self) -> f64 {
        self.total as f64 / self.rate
    }

    fn tables(&self, out: &mut RxOutput) {
        let mut devs: Vec<&Device> = self.devices.iter().collect();
        devs.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: "btc_devices".into(),
            title: "Bluetooth Classic devices".into(),
            columns: [
                "LAP",
                "Kind",
                "Address",
                "Vendor",
                "Device class",
                "Packets",
                "Level",
                "Channels (MHz)",
                "First s",
                "Last s",
            ]
            .map(String::from)
            .to_vec(),
            rows: devs
                .iter()
                .map(|d| {
                    let ch: Vec<String> = (0..79)
                        .filter(|k| d.chans >> k & 1 != 0)
                        .map(|k| (2402 + k).to_string())
                        .collect();
                    vec![
                        lap_text(d.lap),
                        d.kind.clone(),
                        d.addr.clone(),
                        d.vendor.clone(),
                        d.cod.clone(),
                        d.packets.to_string(),
                        format!("{:.1}", d.rssi),
                        ch.join(" "),
                        format!("{:.1}", d.first),
                        format!("{:.1}", d.last),
                    ]
                })
                .collect(),
        });
        let c = &self.counts;
        let rows = [
            ("channels covered", self.ch.len() as u64),
            ("bursts", c.bursts),
            ("wideband bursts skipped", c.bursts_wide),
            ("access codes", c.ok),
            ("bursts without an access code", c.bad),
            ("inquiry ID packets", c.giac_ids),
            ("inquiry responses (FHS)", c.fhs),
        ];
        out.tables.push(TableOut {
            key: "btc_stats".into(),
            title: "Bluetooth Classic".into(),
            columns: ["Counter", "Value"].map(String::from).to_vec(),
            rows: rows
                .iter()
                .map(|(k, v)| vec![k.to_string(), v.to_string()])
                .collect(),
        });
    }
}

impl Receiver for BtcReceiver {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.ch.is_empty() {
            self.total += iq.len() as u64;
            return;
        }
        for &v in iq {
            let v = if v.re.abs() < 1e12 && v.im.abs() < 1e12 {
                v
            } else {
                Complex32::new(0., 0.)
            };
            self.ring[self.total as usize & self.mask] = v;
            self.total += 1;
            self.fbuf[self.fpos] = v;
            self.fpos += 1;
            if self.fpos == self.n {
                self.fpos = 0;
                self.frame(out);
            }
        }
        if self.level_n >= 4096 {
            self.level = (10. * (self.level_acc / self.level_n as f64).max(1e-20).log10()) as f32;
            self.level_acc = 0.;
            self.level_n = 0;
        }
        let t = self.sec();
        if t >= self.next_table {
            self.next_table = t + 0.25;
            if self.dirty {
                self.dirty = false;
                self.tables(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.sec() - self.last_good < 5.,
            level_db: self.level,
            snr_db: (self.counts.ok > 0).then_some(self.snr_db),
            text: if self.counts.ok == 0 {
                format!("watching {} channels", self.ch.len())
            } else {
                format!(
                    "{} devices, {} inquiry responses",
                    self.devices.len(),
                    self.counts.fhs
                )
            },
            decodes: self.counts.ok,
        }
    }
    fn reset(&mut self) {
        let (devs, counts) = (std::mem::take(&mut self.devices), self.counts);
        *self = Self::with_rate(self.rate, self.center);
        self.devices = devs;
        self.counts = counts;
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        let c = if center > 0. && c.is_finite() { c } else { 0. };
        if (c - self.center).abs() > 1. && !(c == 0. && self.center == 2441e6) {
            self.center = c;
            self.reset();
        }
    }
}
