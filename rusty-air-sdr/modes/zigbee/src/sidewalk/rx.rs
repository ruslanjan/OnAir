// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Sidewalk receiver: every 200 kHz grid channel inside the capture is mixed to 0 Hz and averaged down to 200 kHz; every
//! 0.25 s each channel's last 0.35 s are searched for GFSK frames (a frame is at most 55 ms, so 0.1 s is kept between searches
//! and frames found twice are dropped). Port of core/src/sidewalk/sidewalk_rx.cpp, streaming (the C++ re-mixed the whole buffer
//! each time). Payloads are encrypted: headers only.

use super::proto::{self, GRID_CHANNELS, MacInfo, RxFrame};
use crate::util::hex;
use rusty_air_sdr_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::f64::consts::PI;

type C64 = rustfft::num_complex::Complex<f64>;

const CH_RATE: f64 = 200_000.0;
const PROC_EVERY: usize = 50_000;
const KEEP: usize = 20_000;
const FIRST_PROC: usize = 70_000;
const GW_MAX: usize = 100;
const DEV_MAX: usize = 300;

struct Chan {
    grid: i32,
    off: f64,
    rot: C64,
    osc: C64,
    buf: Vec<Complex32>,
    frames: u64,
}

#[derive(Clone, Debug, Default)]
struct Gateway {
    gw: u64,
    pan: u64,
    hop_seed: u32,
    hop_seq: u16,
    cloud: u8,
    load: u8,
    beacons: u64,
    last_channel: i32,
    level: f32,
    last: f64,
}

#[derive(Clone, Debug, Default)]
struct Device {
    addr: u64,
    frames: u64,
    last_seq: u32,
    last_dst: String,
    level: f32,
    last: f64,
}

pub struct SidewalkReceiver {
    id: ModeId,
    rate: f64,
    center: Hz,
    running: bool,
    decim: usize,
    acc_n: usize,
    accs: Vec<C64>,
    chans: Vec<Chan>,
    /// Channel-rate samples so far, and the absolute index of each buffer's first sample.
    k: usize,
    buf_start: usize,
    next_proc: usize,
    seen: Vec<(usize, Vec<u8>, usize)>,
    gws: Vec<Gateway>,
    devs: Vec<Device>,
    ok: u64,
    level: f32,
    last_cfo: f32,
    last_good: f64,
    dirty: bool,
    next_table: f64,
}

impl SidewalkReceiver {
    pub fn new(id: ModeId, rate: f64) -> Self {
        let mut r = SidewalkReceiver {
            id,
            rate: if rate.is_finite() { rate } else { 0.0 },
            center: 0.0,
            running: false,
            decim: 1,
            acc_n: 0,
            accs: Vec::new(),
            chans: Vec::new(),
            k: 0,
            buf_start: 0,
            next_proc: FIRST_PROC,
            seen: Vec::new(),
            gws: Vec::new(),
            devs: Vec::new(),
            ok: 0,
            level: -200.0,
            last_cfo: 0.0,
            last_good: -100.0,
            dirty: false,
            next_table: 0.0,
        };
        r.build();
        r
    }

    /// The channels listened to: (grid number or -1, offset from the centre).
    pub fn channels_for(rate: f64, center: f64) -> Vec<(i32, f64)> {
        let ok =
            rate >= 2.0 * CH_RATE - 1.0 && (rate / CH_RATE - (rate / CH_RATE).round()).abs() < 1e-6;
        if !ok {
            return Vec::new();
        }
        let half = rate * 0.45;
        if center > 0.0 {
            (0..GRID_CHANNELS)
                .map(|c| (c, proto::channel_hz(c) - center))
                .filter(|(_, o)| o.abs() <= half)
                .collect()
        } else {
            let m = (half / CH_RATE) as i32;
            (-m..=m).map(|k| (-1, k as f64 * CH_RATE)).collect()
        }
    }

    fn build(&mut self) {
        let list = Self::channels_for(self.rate, self.center);
        self.running = !list.is_empty();
        self.decim = if self.running {
            (self.rate / CH_RATE).round() as usize
        } else {
            1
        };
        self.chans = list
            .into_iter()
            .map(|(grid, off)| Chan {
                grid,
                off,
                rot: C64::from_polar(1.0, -2.0 * PI * off / self.rate),
                osc: C64::new(1.0, 0.0),
                buf: Vec::new(),
                frames: 0,
            })
            .collect();
        self.accs = vec![C64::new(0.0, 0.0); self.chans.len()];
        self.acc_n = 0;
        self.k = 0;
        self.buf_start = 0;
        self.next_proc = FIRST_PROC;
        self.seen.clear();
    }

    fn sec(&self) -> f64 {
        self.k as f64 / CH_RATE
    }

    fn search(&mut self, out: &mut RxOutput) {
        let mut found: Vec<(usize, usize, RxFrame, f32)> = Vec::new();
        for (ci, c) in self.chans.iter().enumerate() {
            for f in proto::demodulate(&c.buf, CH_RATE) {
                let at = self.buf_start + f.sample;
                let dup = self
                    .seen
                    .iter()
                    .any(|(sc, p, sa)| *sc == ci && *p == f.phy.psdu && sa.abs_diff(at) < 4000);
                if dup {
                    continue;
                }
                self.seen.push((ci, f.phy.psdu.clone(), at));
                let n0 = f.sample;
                let n1 = c.buf.len().min(n0 + (f.phy.psdu.len() + 16) * 32);
                let pw: f64 = c.buf[n0.min(n1)..n1]
                    .iter()
                    .map(|v| v.norm_sqr() as f64)
                    .sum();
                let lvl = (10.0 * (pw / (n1 - n0.min(n1)).max(1) as f64 + 1e-12).log10()) as f32;
                found.push((at, ci, f, lvl));
            }
        }
        found.sort_by_key(|(at, ci, _, _)| (*at, *ci));
        for (at, ci, f, lvl) in found {
            self.accept(at, ci, &f, lvl, out);
        }
        let k = self.k;
        self.seen
            .retain(|(_, _, a)| k - a.min(&k) <= CH_RATE as usize);
        for c in self.chans.iter_mut() {
            if c.buf.len() > KEEP {
                c.buf.drain(..c.buf.len() - KEEP);
            }
        }
        self.buf_start = self.k - self.chans.first().map_or(0, |c| c.buf.len());
    }

    fn accept(&mut self, at: usize, ci: usize, f: &RxFrame, lvl: f32, out: &mut RxOutput) {
        let now = at as f64 / CH_RATE;
        let c = &mut self.chans[ci];
        c.frames += 1;
        let grid = c.grid;
        let mhz = (if self.center > 0.0 {
            self.center + c.off
        } else {
            c.off
        }) / 1e6;
        self.ok += 1;
        self.dirty = true;
        self.last_good = now;
        self.last_cfo = f.cfo_hz;
        let m: &MacInfo = &f.mac;
        let mut text = proto::describe(m);
        if grid >= 0 {
            text.push_str(&format!(" on channel {grid}"));
        }
        let mut d = Decode::new(self.id, text)
            .field("kind", proto::kind(m))
            .field("frequency_mhz", format!("{mhz:.1}"))
            .field("level_dbfs", format!("{lvl:.1}"))
            .field("cfo_hz", format!("{:.0}", f.cfo_hz))
            .field("fcs_variant", f.phy.crc_variant)
            .field("whitening_seed", format!("0x{:03X}", f.phy.seed))
            .field("length", f.phy.psdu.len());
        if grid >= 0 {
            d = d.field("channel", grid);
        }
        if m.ok && m.is_beacon {
            d = d
                .field("gateway", format!("{:010X}", m.gw_id))
                .field("pan", format!("{:010X}", m.pan_id))
                .field("hop_seed", format!("{:08X}", m.hop_seed))
                .field("hop_seq", m.hop_seq)
                .field("cloud_connection", m.cloud_conn)
                .field("load", m.load_ind);
        } else if m.ok {
            d = d
                .field(
                    "src",
                    format!("{}{:X}", if m.src_fmt != 0 { "" } else { "cloud " }, m.src),
                )
                .field(
                    "dst",
                    format!("{}{:X}", if m.dst_fmt != 0 { "" } else { "cloud " }, m.dst),
                )
                .field("seq", m.seq_num)
                .field("ack_request", m.ack_req)
                .field("payload_length", m.payload_len);
        } else {
            d = d.field("psdu", hex(&f.phy.psdu, " "));
        }
        out.decodes.push(d);
        if m.ok && m.is_beacon {
            let i = match self
                .gws
                .iter()
                .position(|g| g.gw == m.gw_id && g.pan == m.pan_id)
            {
                Some(i) => i,
                None => {
                    if self.gws.len() >= GW_MAX {
                        self.gws.remove(0);
                    }
                    self.gws.push(Gateway {
                        gw: m.gw_id,
                        pan: m.pan_id,
                        ..Gateway::default()
                    });
                    self.gws.len() - 1
                }
            };
            let g = &mut self.gws[i];
            g.hop_seed = m.hop_seed;
            g.hop_seq = m.hop_seq;
            g.cloud = m.cloud_conn;
            g.load = m.load_ind;
            g.beacons += 1;
            g.last_channel = grid;
            g.level = lvl;
            g.last = now;
        } else if m.ok && m.src_fmt != 0 {
            let i = match self.devs.iter().position(|x| x.addr == m.src) {
                Some(i) => i,
                None => {
                    if self.devs.len() >= DEV_MAX {
                        self.devs.remove(0);
                    }
                    self.devs.push(Device {
                        addr: m.src,
                        ..Device::default()
                    });
                    self.devs.len() - 1
                }
            };
            let x = &mut self.devs[i];
            x.frames += 1;
            x.last_seq = m.seq_num;
            x.last_dst = format!("{}{:X}", if m.dst_fmt != 0 { "" } else { "cloud " }, m.dst);
            x.level = lvl;
            x.last = now;
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        let s = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "gateways".into(),
            title: "Gateways (beacons)".into(),
            columns: s(&[
                "Gateway",
                "PAN",
                "Hop seed",
                "Hop seq",
                "Cloud",
                "Load",
                "Beacons",
                "Channel",
                "Level dBFS",
            ]),
            rows: self
                .gws
                .iter()
                .rev()
                .map(|g| {
                    vec![
                        format!("{:010X}", g.gw),
                        format!("{:010X}", g.pan),
                        format!("{:08X}", g.hop_seed),
                        g.hop_seq.to_string(),
                        g.cloud.to_string(),
                        g.load.to_string(),
                        g.beacons.to_string(),
                        if g.last_channel >= 0 {
                            g.last_channel.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", g.level),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "devices".into(),
            title: "Devices".into(),
            columns: s(&[
                "Address",
                "Frames",
                "Last seq",
                "Last destination",
                "Level dBFS",
            ]),
            rows: self
                .devs
                .iter()
                .rev()
                .map(|x| {
                    vec![
                        format!("{:X}", x.addr),
                        x.frames.to_string(),
                        x.last_seq.to_string(),
                        x.last_dst.clone(),
                        format!("{:.1}", x.level),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "Frames per channel".into(),
            columns: s(&["Channel", "MHz", "Frames"]),
            rows: self
                .chans
                .iter()
                .map(|c| {
                    vec![
                        if c.grid >= 0 {
                            c.grid.to_string()
                        } else {
                            String::new()
                        },
                        format!(
                            "{:.1}",
                            (if self.center > 0.0 {
                                self.center + c.off
                            } else {
                                c.off
                            }) / 1e6
                        ),
                        c.frames.to_string(),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for SidewalkReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        for x in iq {
            if x.re.is_finite() && x.im.is_finite() {
                p += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            }
        }
        self.level = (10.0 * (p / iq.len() as f64 + 1e-20).log10()) as f32;
        if !self.running {
            return;
        }
        let r = self.decim;
        for &x in iq {
            let x = if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                Complex32::new(0.0, 0.0)
            };
            let xd = C64::new(x.re as f64, x.im as f64);
            for (c, a) in self.chans.iter_mut().zip(self.accs.iter_mut()) {
                *a += xd * c.osc;
                c.osc *= c.rot;
            }
            self.acc_n += 1;
            if self.acc_n == r {
                self.acc_n = 0;
                for (c, a) in self.chans.iter_mut().zip(self.accs.iter_mut()) {
                    c.buf.push(Complex32::new(
                        (a.re / r as f64) as f32,
                        (a.im / r as f64) as f32,
                    ));
                    *a = C64::new(0.0, 0.0);
                    let n = c.osc.norm();
                    if n > 0.0 {
                        c.osc /= n;
                    }
                }
                self.k += 1;
                if self.k >= self.next_proc {
                    self.next_proc = self.k + PROC_EVERY;
                    self.search(out);
                }
            }
        }
        let now = self.sec();
        if now >= self.next_table {
            self.next_table = now + 0.25;
            if self.dirty {
                self.dirty = false;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let text = if !self.running {
            "the sample rate must be a multiple of 200 kHz, 400 kHz or more".into()
        } else if self.ok == 0 {
            format!("listening on {} channels", self.chans.len())
        } else {
            format!(
                "{} frames on {} channels, {} gateways, {} devices",
                self.ok,
                self.chans.len(),
                self.gws.len(),
                self.devs.len()
            )
        };
        RxStatus {
            locked: self.sec() - self.last_good < 5.0,
            level_db: self.level,
            snr_db: None,
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.build();
        self.last_good = -100.0;
        self.next_table = 0.0;
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        let c = if c.is_finite() && c > 0.0 { c } else { 0.0 };
        if c != self.center {
            self.center = c;
            self.build();
        }
    }
}
