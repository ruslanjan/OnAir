// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bluetooth Classic discovery receiver (port of btc_rx.cpp): a short FFT measures every 1 MHz channel (2402 + k MHz) inside the capture;
//! a channel that rises 10 dB over its floor is a burst (a run of five or more adjacent channels at once is wideband, Wi-Fi, and skipped;
//! the skirts of a strong narrow signal too). Each burst is mixed to 0 Hz, filtered and brought to 4 Msps, FM-discriminated at four sample
//! phases, and searched for an access code (libbtbb's sync word check, at most 2 bit errors). An inquiry response (GIAC with trailer)
//! decodes its FHS packet: address, class of device, clock. Receive only.

use onair_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rustfft::Fft;
use std::f64::consts::PI;
use std::sync::Arc;

use super::proto::*;
use onair_mode_halow::halow::phy::fft_plan;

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

    fn frame(&mut self, out: &mut RxOutput) {
        let n = self.n;
        let mut x = std::mem::take(&mut self.fbuf);
        let mut pw = 0f64;
        for i in 0..n {
            pw += x[i].norm_sqr() as f64;
            x[i] *= self.win[i];
        }
        self.level_acc += pw;
        self.level_n += n;
        self.fft.process(&mut x);
        let end = self.total;
        self.frames += 1;
        let learn = self.frames < 40;
        let p: Vec<f32> = self
            .ch
            .iter()
            .map(|q| {
                (q.bins.iter().map(|&b| x[b].norm_sqr() as f64).sum::<f64>() / (n * n) as f64)
                    as f32
            })
            .collect();
        self.fbuf = x;
        let thr = 10f32.powf(THR_DB / 10.);
        let nc = self.ch.len();
        let mut over = vec![false; nc];
        for c in 0..nc {
            if self.frames == 1 {
                self.ch[c].floor = p[c];
            }
            let fl = self.ch[c].floor;
            over[c] = !learn && fl > 0. && p[c] > fl * thr && p[c] > 1e-9;
        }
        let (mut wide, mut real_wide) = (vec![false; nc], vec![false; nc]);
        let mut c = 0;
        while c < nc {
            if !over[c] {
                c += 1;
                continue;
            }
            let mut e = c;
            while e + 1 < nc && over[e + 1] && self.ch[e + 1].k == self.ch[e].k + 1 {
                e += 1;
            }
            if e > c {
                let mut mx = c;
                for j in c..=e {
                    if p[j] > p[mx] {
                        mx = j;
                    }
                }
                let (mut lo, mut hi) = (mx, mx);
                while lo > c && p[lo - 1] >= p[mx] * 0.03 {
                    lo -= 1;
                }
                while hi < e && p[hi + 1] >= p[mx] * 0.03 {
                    hi += 1;
                }
                let is_wide = hi - lo + 1 >= WIDE_CHANNELS;
                for j in c..=e {
                    if is_wide || j != mx {
                        wide[j] = true;
                        real_wide[j] = is_wide;
                    }
                }
            }
            c = e + 1;
        }
        let cap = (CAP * self.rate) as u64;
        for c in 0..nc {
            if wide[c] {
                let q = &mut self.ch[c];
                if q.state == 1 {
                    q.state = 2;
                }
                if q.state == 0 {
                    q.state = 2;
                    if real_wide[c] && (c == 0 || !real_wide[c - 1]) {
                        self.counts.bursts_wide += 1;
                    }
                }
                q.idle = 0;
                continue;
            }
            let mut fire = None;
            let q = &mut self.ch[c];
            match q.state {
                0 => {
                    if over[c] {
                        q.state = 1;
                        q.start = end.saturating_sub(n as u64);
                        q.last = end;
                        q.idle = 0;
                    } else if !learn {
                        q.floor += 0.02 * (p[c] - q.floor);
                    } else {
                        q.floor = 0.8 * q.floor + 0.2 * p[c];
                    }
                }
                1 => {
                    if over[c] {
                        q.last = end;
                        q.idle = 0;
                        if q.last - q.start > cap {
                            fire = Some((q.start, q.start + cap));
                            q.state = 2;
                        }
                    } else {
                        q.idle += 1;
                        if q.idle >= 2 {
                            q.state = 0;
                            fire = Some((q.start, q.last));
                        }
                    }
                }
                _ => {
                    if !over[c] {
                        q.idle += 1;
                        if q.idle >= 3 {
                            q.state = 0;
                            q.idle = 0;
                            q.floor += 0.5 * (p[c] - q.floor);
                        }
                    } else {
                        q.idle = 0;
                    }
                }
            }
            if let Some((s0, s1)) = fire {
                self.burst(c, s0, s1, out);
            }
        }
    }

    fn burst(&mut self, ci: usize, s0: u64, s1: u64, out: &mut RxOutput) {
        let rate = self.rate;
        let dur = (s1 - s0) as f64 / rate;
        if !(MIN_BURST..=MAX_BURST).contains(&dur) {
            return;
        }
        let l = self.taps.len() as u64;
        let pre = (6e-6 * rate) as u64;
        let a = s0.saturating_sub(pre + l);
        let b = self.total.min(s1 + pre + l);
        if self.total - a > self.ring.len() as u64 || b <= a + 2 * l {
            return;
        }
        self.counts.bursts += 1;
        let (fb, k, floor) = (self.ch[ci].fb, self.ch[ci].k, self.ch[ci].floor);
        let len = (b - a) as usize;
        let w = -2. * PI * fb / rate;
        let m: Vec<Complex32> = (0..len)
            .map(|i| {
                let ph = w * i as f64;
                self.ring[(a as usize + i) & self.mask]
                    * Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        let step = rate / OUT;
        let mut y = Vec::new();
        let mut pos = 0f64;
        while pos + (l as f64) < len as f64 {
            let p = &m[pos as usize..];
            let mut s = Complex32::new(0., 0.);
            for (t, &h) in self.taps.iter().enumerate() {
                s += p[t] * h;
            }
            y.push(s);
            pos += step;
        }
        if y.len() < 8 * 4 + 72 * 4 {
            return;
        }
        let mut d = vec![0f32; y.len()];
        for i in 1..y.len() {
            d[i] = (y[i] * y[i - 1].conj()).arg();
        }
        let (e0, e1) = (12, y.len() - 12);
        let pw =
            y[e0..e1].iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / (e1 - e0).max(1) as f64;
        let rssi = (10. * pw.max(1e-20).log10()) as f32;
        let snr = (10. * (pw.max(1e-20) / (floor as f64).max(1e-20)).log10()) as f32;
        let mut best: Option<(AcHit, Vec<u8>, f64)> = None;
        for ph4 in 0..4 {
            let sv: Vec<f32> = (ph4..d.len().saturating_sub(3))
                .step_by(4)
                .map(|i| 0.25 * (d[i] + d[i + 1] + d[i + 2] + d[i + 3]))
                .collect();
            if sv.len() < 80 {
                continue;
            }
            let mean =
                sv[4..sv.len() - 4].iter().map(|&v| v as f64).sum::<f64>() / (sv.len() - 8) as f64;
            let bits: Vec<u8> = sv.iter().map(|&v| (v > mean as f32) as u8).collect();
            if let Some(h) = find_access_code(&bits, 0, 2)
                && best.as_ref().is_none_or(|b| h.errors < b.0.errors)
            {
                best = Some((h, bits, mean * OUT / (2. * PI)));
            }
        }
        let t = s0 as f64 / rate;
        let Some((h, bits, cfo)) = best else {
            self.counts.bad += 1;
            return;
        };
        self.counts.ok += 1;
        self.cfo_hz = cfo;
        self.snr_db = snr;
        self.last_good = t;
        let mhz = 2402. + k as f64;
        let fhs = if h.lap == GIAC && h.trailer {
            decode_fhs(&bits[h.pos + 72..])
        } else {
            None
        };
        self.note(&h, fhs, mhz, rssi, t, k, out);
    }

    fn note(
        &mut self,
        h: &AcHit,
        fhs: Option<Fhs>,
        mhz: f64,
        rssi: f32,
        t: f64,
        k: i32,
        out: &mut RxOutput,
    ) {
        let lap = fhs.map(|f| f.lap).unwrap_or(h.lap);
        let i = match self.devices.iter().position(|d| d.lap == lap) {
            Some(i) => i,
            None => {
                if self.devices.len() >= DEV_MAX {
                    let old = (0..self.devices.len())
                        .min_by(|&a, &b| self.devices[a].last.total_cmp(&self.devices[b].last))
                        .unwrap_or(0);
                    self.devices.remove(old);
                }
                self.devices.push(Device {
                    lap,
                    first: t,
                    ..Default::default()
                });
                self.devices.len() - 1
            }
        };
        let d = &mut self.devices[i];
        d.packets += 1;
        d.rssi = rssi;
        d.last = t;
        d.last_mhz = mhz;
        d.rssi_hist.push(rssi);
        if d.rssi_hist.len() > RSSI_HIST {
            d.rssi_hist.remove(0);
        }
        d.chans |= 1u128 << k;
        let ak = ac_kind(h.lap);
        let info;
        let mut dec;
        if let Some(f) = fhs {
            d.has_fhs = true;
            d.addr = bd_addr(&f);
            d.vendor = bd_vendor(&f);
            d.cod = cod_text(f.cod);
            d.major = cod_major(f.cod).into();
            d.clk = f.clk;
            d.kind = "discoverable device".into();
            self.counts.fhs += 1;
            info = format!("inquiry response: {}, {}", d.addr, d.cod);
            dec = Decode::new(super::ID, String::new())
                .field("address", &d.addr)
                .field("class_of_device", format!("{:06X}", f.cod))
                .field("device", &d.cod)
                .field("clock", f.clk);
            if !d.vendor.is_empty() {
                dec = dec.field("vendor", &d.vendor);
            }
        } else if !ak.is_empty() {
            d.kind = ak.into();
            self.counts.giac_ids += 1;
            info = format!("ID packet, {ak}");
            dec = Decode::new(super::ID, String::new());
        } else {
            if !d.has_fhs {
                d.kind = "device or piconet master".into();
            }
            info = format!("access code of LAP {}", lap_text(lap));
            dec = Decode::new(super::ID, String::new());
        }
        dec.summary = format!("{mhz:.0} MHz {info}");
        out.decodes.push(
            dec.field("lap", lap_text(lap))
                .field("kind", &d.kind)
                .field("mhz", format!("{mhz:.0}"))
                .field("bit_errors", h.errors)
                .field("rssi_dbfs", format!("{rssi:.1}"))
                .field("cfo_hz", format!("{:.0}", self.cfo_hz)),
        );
        self.dirty = true;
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
