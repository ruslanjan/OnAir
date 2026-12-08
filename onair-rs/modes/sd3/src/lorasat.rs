// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRa satellites (port of core/src/lorasat): LoRa frames from (and to) satellites on 137 - 440 MHz and 868 / 915 MHz. The LoRa
//! physical layer of the mesh crate with what a satellite adds: a Doppler shift of up to +-10 kHz at 436 MHz and +-20 kHz at 868
//! MHz, so the channel filter is widened by the largest shift of a pass, every spreading factor (and both common sync words) is
//! searched unless a preset says otherwise, and each good frame gives a point of the pass's Doppler curve.
//!
//! The presets are public knowledge only, written from what the operators and the community ground-station networks publish
//! (TinyGS, SatNOGS DB). NOTHING HERE WAS CHECKED AGAINST A REAL SIGNAL: every entry carries how sure we are.

use onair_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use onair_mode_mesh::phy::{
    ChanBuf, Channelizer, Demod, Params, RxFrame, TxFrame, auto_ldro, encode,
};
use onair_mode_wxsat::util::Rng;
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("lora_satellites");
pub const RATE: f64 = 1.0e6;
pub const DEFAULT_MHZ: f64 = 436.8;

/// How sure a preset is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Confidence {
    Uncertain,
    Plausible,
    Documented,
}

impl Confidence {
    pub fn name(self) -> &'static str {
        match self {
            Confidence::Documented => "documented",
            Confidence::Plausible => "plausible",
            Confidence::Uncertain => "uncertain",
        }
    }
}

/// A satellite / service setting.
#[derive(Clone, Copy, Debug)]
pub struct Preset {
    pub name: &'static str,
    pub mhz: f64,
    /// 0: unknown, the spreading factors are searched.
    pub sf: u32,
    pub bw_hz: f64,
    /// Sync word; None: 0x12 and 0x34 are tried.
    pub sync: Option<u8>,
    /// Ground devices transmit to the satellite: you hear the devices.
    pub uplink_only: bool,
    pub conf: Confidence,
}

const fn pr(
    name: &'static str,
    mhz: f64,
    sf: u32,
    bw_hz: f64,
    sync: Option<u8>,
    uplink_only: bool,
    conf: Confidence,
) -> Preset {
    Preset {
        name,
        mhz,
        sf,
        bw_hz,
        sync,
        uplink_only,
        conf,
    }
}

pub const PRESETS: &[Preset] = &[
    pr(
        "FOSSA Systems pico-satellites (FOSSASAT-1B / FOSSASAT-2 family)",
        436.8,
        11,
        125e3,
        Some(0x12),
        false,
        Confidence::Uncertain,
    ),
    pr(
        "FOSSASAT-2 family (second frequency)",
        436.2,
        11,
        125e3,
        Some(0x12),
        false,
        Confidence::Uncertain,
    ),
    pr(
        "Tianqi constellation (Guodian Gaoke) downlink",
        400.45,
        0,
        500e3,
        None,
        false,
        Confidence::Uncertain,
    ),
    pr(
        "Lacuna Space - uplink channel 868.1 (EU868)",
        868.1,
        0,
        125e3,
        Some(0x34),
        true,
        Confidence::Plausible,
    ),
    pr(
        "Lacuna Space - uplink channel 868.3 (EU868)",
        868.3,
        0,
        125e3,
        Some(0x34),
        true,
        Confidence::Plausible,
    ),
    pr(
        "Lacuna Space - uplink channel 868.5 (EU868)",
        868.5,
        0,
        125e3,
        Some(0x34),
        true,
        Confidence::Plausible,
    ),
    pr(
        "Space LoRaWAN uplinks, US915 sub-band 2 (903.9 - 905.3)",
        904.6,
        0,
        125e3,
        Some(0x34),
        true,
        Confidence::Uncertain,
    ),
    pr(
        "FOSSASAT (401.703 MHz, settings from issue #229)",
        401.703,
        11,
        125e3,
        None,
        false,
        Confidence::Plausible,
    ),
    pr(
        "137.055 MHz LoRa telemetry, SF8 / 41.7 kHz (issue #229)",
        137.055,
        8,
        125e3 / 3.0,
        Some(0x12),
        false,
        Confidence::Plausible,
    ),
    pr(
        "Generic 70 cm LoRa cubesat, SF10 / 125 kHz",
        437.4,
        10,
        125e3,
        Some(0x12),
        false,
        Confidence::Uncertain,
    ),
];

/// The preset within `tol_khz` of `mhz`.
pub fn nearest(mhz: f64, tol_khz: f64) -> Option<usize> {
    let mut best = None;
    let mut bd = tol_khz / 1e3;
    for (i, p) in PRESETS.iter().enumerate() {
        let d = (p.mhz - mhz).abs();
        if d <= bd {
            bd = d;
            best = Some(i);
        }
    }
    best
}

const GM: f64 = 3.986004418e14;
const RE: f64 = 6371e3;
const C: f64 = 299_792_458.0;

/// The largest Doppler shift at `mhz` of a satellite at `alt_km` (seen at 0 degrees elevation).
pub fn max_doppler_hz(mhz: f64, alt_km: f64) -> f64 {
    let r = RE + alt_km * 1e3;
    let v = (GM / r).sqrt();
    mhz * 1e6 * v * (RE / r) / C
}

/// The largest Doppler rate (straight overhead), Hz/s: an upper bound.
pub fn max_doppler_rate(mhz: f64, alt_km: f64) -> f64 {
    let r = RE + alt_km * 1e3;
    let v = (GM / r).sqrt();
    mhz * 1e6 / C * v * v / (alt_km * 1e3) * (RE / r)
}

fn bw_of(s: &str) -> Option<f64> {
    match s {
        "41.7" => Some(125e3 / 3.0),
        "62.5" => Some(62.5e3),
        "125" => Some(125e3),
        "250" => Some(250e3),
        "500" => Some(500e3),
        _ => None,
    }
}
fn bw_name(b: f64) -> &'static str {
    if b < 50e3 {
        "41.7"
    } else if b < 100e3 {
        "62.5"
    } else if b < 200e3 {
        "125"
    } else if b < 400e3 {
        "250"
    } else {
        "500"
    }
}

#[derive(Clone, Debug, PartialEq)]
struct Settings {
    follow_dial: bool,
    /// None: SF7 - SF12 searched.
    sf: Option<u32>,
    /// None: 125, 250 and 500 kHz searched.
    bw: Option<f64>,
    sync: Option<u8>,
    preamble: u32,
    /// 0: from the frequency (LEO at 600 km).
    doppler_max: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            follow_dial: true,
            sf: Some(11),
            bw: Some(125e3),
            sync: None,
            preamble: 8,
            doppler_max: 0.0,
        }
    }
}

/// One Doppler-rate hypothesis of a channel: the channel samples with a frequency ramp of `-rate` Hz/s from `nref` taken out.
struct Hyp {
    rate: f64,
    nref: i64,
    buf: ChanBuf,
    decs: Vec<Demod>,
}

struct Chan {
    ch: Channelizer,
    scratch: ChanBuf,
    /// Channel samples so far.
    n: i64,
    base: i64,
    bw: f64,
    hyps: Vec<Hyp>,
}

/// The Doppler rates tried for a frame of spreading factor `sf`: a demodulator follows a drift of up to about 0.4 bin over a
/// frame of some 50 symbols; beyond that the rate is taken out in steps (the rate of a pass is never positive).
fn rate_steps(sf: u32, bw: f64, max_rate: f64) -> Vec<f64> {
    let ts = (1u64 << sf) as f64 / bw;
    let tol = 0.4 / (50.0 * ts * ts);
    let step = 2.0 * tol;
    let k = (max_rate / step).ceil().clamp(0.0, 12.0) as usize;
    (0..=k).map(|i| -(i as f64) * step).collect()
}

#[derive(Clone, Debug)]
struct Point {
    t: f64,
    hz: f64,
    sf: u32,
    snr: f64,
}

pub struct LoraSatReceiver {
    rate: f64,
    cfg: Settings,
    dial_hz: f64,
    preset: Option<usize>,
    chans: Vec<Chan>,
    n_proc: i64,
    frames: Vec<RxFrame>,
    ok: u64,
    bad: u64,
    last_good: f64,
    last_cfo: f64,
    last_snr: f64,
    level: f32,
    dmax: f64,
    doppler: VecDeque<Point>,
    plan: String,
    dirty_table: bool,
    recent: VecDeque<(f64, Vec<u8>)>,
}

impl LoraSatReceiver {
    pub fn new(rate: f64) -> Self {
        let mut r = LoraSatReceiver {
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                RATE
            },
            cfg: Settings::default(),
            dial_hz: DEFAULT_MHZ * 1e6,
            preset: None,
            chans: Vec::new(),
            n_proc: 0,
            frames: Vec::new(),
            ok: 0,
            bad: 0,
            last_good: -1e9,
            last_cfo: 0.0,
            last_snr: 0.0,
            level: -200.0,
            dmax: 0.0,
            doppler: VecDeque::new(),
            plan: String::new(),
            dirty_table: false,
            recent: VecDeque::new(),
        };
        r.rebuild();
        r
    }

    fn rebuild(&mut self) {
        let mut bws: Vec<f64>;
        let sfs: Vec<u32>;
        let syncs: Vec<u8>;
        self.preset = if self.cfg.follow_dial {
            nearest(self.dial_hz / 1e6, 15.0)
        } else {
            None
        };
        let all_sf: Vec<u32> = (7..=12).collect();
        if let Some(p) = self.preset.map(|i| PRESETS[i]) {
            bws = vec![p.bw_hz];
            sfs = if p.sf > 0 { vec![p.sf] } else { all_sf };
            syncs = p.sync.map(|s| vec![s]).unwrap_or(vec![0x12, 0x34]);
        } else {
            bws = self
                .cfg
                .bw
                .map(|b| vec![b])
                .unwrap_or(vec![125e3, 250e3, 500e3]);
            sfs = self.cfg.sf.map(|s| vec![s]).unwrap_or(all_sf);
            syncs = self.cfg.sync.map(|s| vec![s]).unwrap_or(vec![0x12, 0x34]);
        }
        let mhz = self.dial_hz / 1e6;
        self.dmax = if self.cfg.doppler_max > 0.0 {
            self.cfg.doppler_max
        } else {
            1.15 * max_doppler_hz(if mhz > 1.0 { mhz } else { 436.0 }, 600.0) + 2e3
        };
        bws.retain(|&b| 2.0 * (b + 2.0 * self.dmax) <= self.rate * 1.001 || 2.2 * b <= self.rate);
        self.chans.clear();
        let max_rate = 1.1 * max_doppler_rate(if mhz > 1.0 { mhz } else { 436.0 }, 600.0);
        for &bw in &bws {
            let filt = (bw + 2.0 * self.dmax).min(0.5 * self.rate);
            let ch = Channelizer::new(self.rate, 0.0, filt);
            let fs = ch.out_rate();
            // every rate a spreading factor needs, each with the demodulators that need it
            let mut rates: Vec<f64> = Vec::new();
            for &sf in &sfs {
                for r in rate_steps(sf, bw, max_rate) {
                    if !rates.iter().any(|&x| (x - r).abs() < 1e-6) {
                        rates.push(r);
                    }
                }
            }
            let hyps = rates
                .iter()
                .map(|&rate| Hyp {
                    rate,
                    nref: 0,
                    buf: ChanBuf::default(),
                    decs: sfs
                        .iter()
                        .filter(|&&sf| {
                            rate_steps(sf, bw, max_rate)
                                .iter()
                                .any(|&x| (x - rate).abs() < 1e-6)
                        })
                        .map(|&sf| {
                            Demod::new(
                                Params {
                                    sf,
                                    bw_hz: bw,
                                    cr: 8,
                                    preamble: self.cfg.preamble,
                                    sync_word: syncs[0],
                                    more_sync: syncs[1..].to_vec(),
                                    ldro: auto_ldro(sf, bw),
                                    crc: true,
                                },
                                fs,
                            )
                        })
                        .collect(),
                })
                .collect();
            self.chans.push(Chan {
                ch,
                scratch: ChanBuf::default(),
                n: 0,
                base: self.n_proc,
                bw,
                hyps,
            });
        }
        self.plan = format!(
            "{}, SF {}, {} kHz, sync {}, channel filter for a Doppler shift of up to +-{:.1} kHz",
            self.preset
                .map(|i| PRESETS[i].name)
                .unwrap_or("manual settings"),
            sfs.iter()
                .map(|s| s.to_string())
                .collect::<Vec<_>>()
                .join("/"),
            bws.iter()
                .map(|&b| bw_name(b))
                .collect::<Vec<_>>()
                .join("/"),
            syncs
                .iter()
                .map(|s| format!("0x{s:02X}"))
                .collect::<Vec<_>>()
                .join("/"),
            self.dmax / 1e3
        );
    }

    fn now(&self) -> f64 {
        self.n_proc as f64 / self.rate
    }

    fn on_frame(&mut self, ci: usize, f: &RxFrame, sf: u32, rate: f64, out: &mut RxOutput) {
        let c = &self.chans[ci];
        let t =
            (c.base as f64 + f.start_sample * c.ch.decim() as f64 - c.ch.delay_in()) / self.rate;
        let bw = c.bw;
        let good = f.crc_ok || !f.hdr.crc;
        // the same frame from another Doppler-rate hypothesis
        let sym = (1u64 << sf) as f64 / bw;
        if self
            .recent
            .iter()
            .any(|(rt, p)| (rt - t).abs() < 2.0 * sym && (p == &f.payload || !good))
        {
            return;
        }
        if !good {
            // counted once, from the demodulator without a ramp (the others see every frame too)
            if rate == 0.0 {
                self.bad += 1;
            }
            return;
        }
        self.recent.push_back((t, f.payload.clone()));
        while self.recent.len() > 16 {
            self.recent.pop_front();
        }
        self.ok += 1;
        self.last_good = self.now();
        self.last_cfo = f.cfo_hz;
        self.last_snr = f.snr_db;
        self.doppler.push_back(Point {
            t,
            hz: f.cfo_hz,
            sf,
            snr: f.snr_db,
        });
        while self.doppler.len() > 600 {
            self.doppler.pop_front();
        }
        self.dirty_table = true;
        let text: String = f
            .payload
            .iter()
            .map(|&b| {
                if (32..127).contains(&b) {
                    b as char
                } else {
                    '.'
                }
            })
            .collect();
        let hex: String = f
            .payload
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect::<Vec<_>>()
            .join(" ");
        let mut d = Decode::new(
            ID,
            format!(
                "LoRa SF{sf} {} kHz, {} bytes, Doppler {:+.0} Hz: {}",
                bw_name(bw),
                f.payload.len(),
                f.cfo_hz,
                text
            ),
        )
        .field("time_s", format!("{t:.3}"))
        .field("sf", sf)
        .field("bw_khz", bw_name(bw))
        .field("cr", format!("4/{}", f.hdr.cr))
        .field("sync", format!("0x{:02X}", f.sync_word))
        .field("crc", if f.hdr.crc { "ok" } else { "none" })
        .field("doppler_hz", format!("{:.1}", f.cfo_hz))
        .field("doppler_rate_hz_s", format!("{rate:.0}"))
        .field("freq_hz", format!("{:.0}", self.dial_hz + f.cfo_hz))
        .field("snr_db", format!("{:.1}", f.snr_db))
        .field("corrected", f.corrected)
        .field("hex", hex)
        .field("text", text);
        if let Some(p) = self.preset {
            d = d.field("preset", PRESETS[p].name);
        }
        out.decodes.push(d);
    }
}

impl Receiver for LoraSatReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let clean: Vec<Complex32> = iq
            .iter()
            .map(|&x| {
                if x.re.is_finite() && x.im.is_finite() && x.norm_sqr() < 1e30 {
                    x
                } else {
                    Complex32::default()
                }
            })
            .collect();
        let p: f64 = clean.iter().map(|x| x.norm_sqr() as f64).sum::<f64>() / clean.len() as f64;
        self.level = (10.0 * (p + 1e-20).log10()) as f32;
        for ci in 0..self.chans.len() {
            let c = &mut self.chans[ci];
            c.scratch.clear();
            c.ch.process(&clean, &mut c.scratch);
            let fs = c.ch.out_rate();
            let new = c.scratch.at(0).to_vec();
            let n0 = c.n;
            c.n += new.len() as i64;
            for hi in 0..self.chans[ci].hyps.len() {
                let h = &mut self.chans[ci].hyps[hi];
                if h.rate == 0.0 {
                    h.buf.append(&new);
                } else {
                    let ramped: Vec<Complex32> = new
                        .iter()
                        .enumerate()
                        .map(|(k, &v)| {
                            let dt = (n0 + k as i64 - h.nref) as f64 / fs;
                            let ph = -std::f64::consts::PI * h.rate * dt * dt;
                            v * Complex32::from_polar(
                                1.0,
                                ph.rem_euclid(std::f64::consts::TAU) as f32,
                            )
                        })
                        .collect();
                    h.buf.append(&ramped);
                }
                let mut keep = h.buf.end();
                for di in 0..h.decs.len() {
                    let h = &mut self.chans[ci].hyps[hi];
                    self.frames.clear();
                    h.decs[di].process(&h.buf, &mut self.frames);
                    keep = keep.min(h.decs[di].oldest_needed());
                    let sf = h.decs[di].params().sf;
                    let (rate, nref) = (h.rate, h.nref);
                    let frames = std::mem::take(&mut self.frames);
                    for f in &frames {
                        // the ramp took rate * dt out of the carrier at the frame's start
                        let mut f2 = f.clone();
                        f2.cfo_hz += rate * (f.start_sample - nref as f64) / fs;
                        self.on_frame(ci, &f2, sf, rate, out);
                    }
                    self.frames = frames;
                }
                let h = &mut self.chans[ci].hyps[hi];
                h.buf.trim(keep);
                // start the ramp again while no frame is being received, before it runs out of the filter
                let n_now = n0 + new.len() as i64;
                let dt = (n_now - h.nref) as f64 / fs;
                if h.rate != 0.0 && (h.rate * dt).abs() > 2e3 && !h.decs.iter().any(|d| d.busy()) {
                    h.nref = n_now;
                }
            }
        }
        self.n_proc += iq.len() as i64;
        if self.dirty_table {
            self.dirty_table = false;
            out.tables.push(TableOut {
                key: "doppler".into(),
                title: "Doppler curve of the pass (one point per good frame)".into(),
                columns: ["time s", "Doppler Hz", "SF", "SNR dB"]
                    .iter()
                    .map(|s| s.to_string())
                    .collect(),
                rows: self
                    .doppler
                    .iter()
                    .rev()
                    .take(100)
                    .map(|p| {
                        vec![
                            format!("{:.2}", p.t),
                            format!("{:+.0}", p.hz),
                            p.sf.to_string(),
                            format!("{:.1}", p.snr),
                        ]
                    })
                    .collect(),
            });
        }
    }

    fn status(&self) -> RxStatus {
        let heard = self.ok > 0 && self.now() - self.last_good < 8.0;
        let mut text = if heard {
            format!("{} frames, Doppler {:+.0} Hz", self.ok, self.last_cfo)
        } else {
            "listening".into()
        };
        if self.bad > 0 {
            text += &format!(", {} CRC failed", self.bad);
        }
        text += &format!(" - {}", self.plan);
        if let Some(p) = self.preset {
            text += &format!(
                " (preset {}{})",
                PRESETS[p].conf.name(),
                if PRESETS[p].uplink_only {
                    ", uplink: ground devices"
                } else {
                    ""
                }
            );
        }
        RxStatus {
            locked: heard,
            level_db: self.level,
            snr_db: heard.then_some(self.last_snr as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.n_proc = 0;
        self.last_good = -1e9;
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool(
                "follow_dial",
                "Use the preset of the tuned frequency",
                self.cfg.follow_dial,
            ),
            Param::choice(
                "sf",
                "Spreading factor",
                &self.cfg.sf.map(|s| s.to_string()).unwrap_or("auto".into()),
                &["auto", "7", "8", "9", "10", "11", "12"],
            ),
            Param::choice(
                "bw",
                "Bandwidth kHz",
                self.cfg.bw.map(bw_name).unwrap_or("auto"),
                &["auto", "41.7", "62.5", "125", "250", "500"],
            ),
            Param::choice(
                "sync",
                "Sync word",
                &self
                    .cfg
                    .sync
                    .map(|s| format!("0x{s:02X}"))
                    .unwrap_or("auto".into()),
                &["auto", "0x12", "0x34"],
            ),
            Param::int(
                "preamble",
                "Preamble symbols",
                self.cfg.preamble as i64,
                6,
                65,
            ),
            Param::float(
                "doppler_max",
                "Largest Doppler shift Hz (0: from the frequency)",
                self.cfg.doppler_max,
                0.0,
                60e3,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Format(format!("\"{value}\": not valid for {key}"));
        let mut c = self.cfg.clone();
        match key {
            "follow_dial" => c.follow_dial = value.parse().map_err(|_| bad())?,
            "sf" => {
                c.sf = if value == "auto" {
                    None
                } else {
                    Some(
                        value
                            .parse::<u32>()
                            .ok()
                            .filter(|s| (5..=12).contains(s))
                            .ok_or_else(bad)?,
                    )
                }
            }
            "bw" => {
                c.bw = if value == "auto" {
                    None
                } else {
                    Some(bw_of(value).ok_or_else(bad)?)
                }
            }
            "sync" => {
                c.sync = match value {
                    "auto" => None,
                    v => Some(
                        u8::from_str_radix(v.trim_start_matches("0x"), 16).map_err(|_| bad())?,
                    ),
                }
            }
            "preamble" => {
                c.preamble = value
                    .parse::<u32>()
                    .ok()
                    .filter(|p| (6..=65).contains(p))
                    .ok_or_else(bad)?
            }
            "doppler_max" => {
                c.doppler_max = value
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && (0.0..=60e3).contains(v))
                    .ok_or_else(bad)?
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        if c != self.cfg {
            self.cfg = c;
            self.rebuild();
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        if f.is_finite() && f > 0.0 && (f - self.dial_hz).abs() > 1.0 {
            self.dial_hz = f;
            self.rebuild();
        }
    }
}

// ------------------------------------------------------------------ test signal

/// A pass in a straight line: Doppler = f v / c * (tca - t) / sqrt((t - tca)^2 + (d / v)^2).
#[derive(Clone, Copy, Debug)]
pub struct Pass {
    pub carrier_mhz: f64,
    pub speed: f64,
    pub closest_km: f64,
    pub tca: f64,
}

impl Pass {
    pub fn doppler(&self, t: f64) -> f64 {
        let a = self.closest_km * 1e3 / self.speed;
        let d = t - self.tca;
        self.carrier_mhz * 1e6 * (self.speed / C) * (-d) / (d * d + a * a).sqrt()
    }
    pub fn rate(&self, t: f64) -> f64 {
        let a = self.closest_km * 1e3 / self.speed;
        let d = t - self.tca;
        let u = d * d + a * a;
        -self.carrier_mhz * 1e6 * (self.speed / C) * a * a / (u * u.sqrt())
    }
}

/// Test signal settings.
#[derive(Clone, Debug)]
pub struct LoraSatGenCfg {
    pub sf: u32,
    pub bw_hz: f64,
    pub sync: u8,
    /// SNR of a frame in its bandwidth.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub period: f64,
    pub pass: Pass,
    /// Time of the pass at the start of the signal.
    pub pass_start: f64,
    /// The Doppler rate tilts each frame (off: the shift only).
    pub rate_on: bool,
    pub seed: u64,
}

impl Default for LoraSatGenCfg {
    fn default() -> Self {
        LoraSatGenCfg {
            sf: 11,
            bw_hz: 125e3,
            sync: 0x12,
            snr_db: 5.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            period: 3.0,
            pass: Pass {
                carrier_mhz: 436.8,
                speed: 7560.0,
                closest_km: 600.0,
                tca: 300.0,
            },
            pass_start: 200.0,
            rate_on: true,
            seed: 1,
        }
    }
}

/// LoRa beacons of a satellite pass over white noise: each frame at the pass's Doppler shift, tilted by its Doppler rate, the
/// symbol clock stretched with it. Nothing is transmitted: the samples only exist in memory or in a file.
pub struct LoraSatGen {
    c: LoraSatGenCfg,
    rate: f64,
    pos: u64,
    next_t: f64,
    n: u32,
    active: Vec<(TxFrame, f64)>,
    rng: Rng,
    sigma: f32,
    amp: f32,
    tmp: Vec<Complex32>,
}

impl LoraSatGen {
    pub fn new(rate: f64, c: LoraSatGenCfg) -> Self {
        let amp = 0.3f32;
        // SNR in the LoRa bandwidth: noise power in rate = n0 * rate, in bw = n0 * bw
        let n_bw = (amp * amp) as f64 / 10f64.powf(c.snr_db / 10.0);
        let sigma = (n_bw * rate / c.bw_hz / 2.0).sqrt() as f32;
        LoraSatGen {
            rate,
            pos: 0,
            next_t: 0.1,
            n: 0,
            active: Vec::new(),
            rng: Rng::new(c.seed),
            sigma,
            amp,
            tmp: Vec::new(),
            c,
        }
    }

    fn schedule(&mut self, until: f64) {
        while self.next_t <= until {
            let t = self.next_t;
            self.next_t += self.c.period;
            let p = Params {
                sf: self.c.sf,
                bw_hz: self.c.bw_hz,
                cr: 8,
                preamble: 8,
                sync_word: self.c.sync,
                more_sync: Vec::new(),
                ldro: auto_ldro(self.c.sf, self.c.bw_hz),
                crc: true,
            };
            let msg = format!("SAT-BCN #{:04} bat=3.{:02}V", self.n, 60 + self.n % 20);
            self.n += 1;
            let tp = self.c.pass_start + t;
            let dop = self.c.pass.doppler(tp);
            let frame = TxFrame {
                data: encode(&p, msg.as_bytes()),
                p,
                start_sec: t,
                freq_hz: self.c.cfo_hz + dop,
                sro_ppm: self.c.sro_ppm - 1e6 * dop / (self.c.pass.carrier_mhz * 1e6),
                amp: self.amp,
                phase0: self.rng.uniform(),
            };
            let rate = if self.c.rate_on {
                self.c.pass.rate(tp)
            } else {
                0.0
            };
            self.active.push((frame, rate));
        }
    }
}

impl Generator for LoraSatGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let t0 = self.pos as f64 / self.rate;
        let t1 = (self.pos + out.len() as u64) as f64 / self.rate;
        self.schedule(t1);
        for o in out.iter_mut() {
            *o = self.rng.cgauss(self.sigma);
        }
        self.tmp.resize(out.len(), Complex32::default());
        for (f, drift) in &self.active {
            if f.start_sec > t1 || f.end_sec() < t0 {
                continue;
            }
            self.tmp.fill(Complex32::default());
            f.render(&mut self.tmp, t0, self.rate);
            for (k, (o, v)) in out.iter_mut().zip(&self.tmp).enumerate() {
                let dt = t0 + k as f64 / self.rate - f.start_sec;
                // the Doppler rate: a frequency ramp through the frame
                let ph = std::f64::consts::PI * drift * dt * dt;
                *o += *v * Complex32::from_polar(1.0, ph as f32);
            }
        }
        self.active.retain(|(f, _)| f.end_sec() >= t1);
        self.pos += out.len() as u64;
    }
}
