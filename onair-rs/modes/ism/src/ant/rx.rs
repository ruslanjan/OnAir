// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ANT+ sensor monitor: a 650 kHz low-pass at 4 samples per bit, an FM discriminator smoothed over a bit, sync search by soft
//! correlation with the preamble and the ANT+ marker (or an alternating run for other networks), the widest eye over the known
//! bits, the 17 bytes, the CRC, then the profile pages and a table of sensors. Port of core/src/ant/ant_rx.cpp without the
//! telemetry history views and the saved sessions.

use super::proto::{self, FRAME_BYTES, Frame};
use crate::util::{Ddc, lowpass};
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

const OUT: f64 = 4e6; // demodulator rate: 4 samples per bit
const SPS: usize = 4;
const MEAN: usize = 24 * SPS; // the running mean the bits are sliced against: preamble and marker
const FRAME_BITS: i64 = FRAME_BYTES as i64 * 8;
const NEED: i64 = (FRAME_BITS + 2) * SPS as i64 + 8; // samples after the marker a candidate waits for
const HIST: i64 = 24 * SPS as i64 + 16; // samples kept before the oldest pending candidate
const SYNC_PLUS: u32 = 0xAAA6C5; // preamble 0xAA then 0xA6 0xC5
const DEV_MAX: usize = 64;
const CAND_MAX: usize = 4096;

#[derive(Clone, Debug, Default)]
struct Device {
    number: u16,
    typ: u8,
    trans: u8,
    marker: u16,
    frames: u64,
    period_sec: f64,
    rssi: f32,
    last_sec: f64,
    pairing: bool,
    pages_seen: u32,
    last_page: String,
    last_text: String,
    manufacturer: String,
    serial: Option<i64>,
    model: Option<i32>,
    battery: String,
    heart_rate: Option<i32>,
    rr_sec: Option<f64>,
    power_w: Option<i32>,
    cadence_rpm: Option<i32>,
    speed_kmh: Option<f64>,
    distance_m: Option<f64>,
    temperature_c: Option<f64>,
    last_cad: Option<(i32, i32)>,
    last_spd: Option<(i32, i32)>,
    thr: f64,
}

pub struct AntReceiver {
    mode: ModeId,
    rate: f64,
    ddc: Option<Ddc>,
    tmp: Vec<Complex32>,
    prev_y: Complex32,
    boxv: [f64; SPS],
    box_pos: usize,
    box_sum: f64,
    mean_buf: Vec<f64>,
    mean_pos: usize,
    mean_sum: f64,
    pw_buf: Vec<f64>,
    pw_pos: usize,
    pw_sum: f64,
    noise_floor: f64,
    fb: Vec<f32>,
    pb: Vec<f32>,
    base: i64,
    g: i64,
    skip_until: i64,
    skip_until_pkt: i64,
    cands: VecDeque<(i64, bool)>,
    any_net: bool,
    wheel_mm: f64,
    devices: Vec<Device>,
    ok: u64,
    bad: u64,
    hits: u64,
    snr_avg: Option<f32>,
    cfo_hz: f64,
    level_db: f32,
    last_good: f64,
    changed: bool,
}

impl AntReceiver {
    pub fn new(mode: ModeId, rate: f64) -> AntReceiver {
        let mut r = AntReceiver {
            mode,
            rate,
            ddc: None,
            tmp: Vec::with_capacity(4),
            prev_y: Complex32::default(),
            boxv: [0.0; SPS],
            box_pos: 0,
            box_sum: 0.0,
            mean_buf: vec![0.0; MEAN],
            mean_pos: 0,
            mean_sum: 0.0,
            pw_buf: vec![0.0; MEAN],
            pw_pos: 0,
            pw_sum: 0.0,
            noise_floor: 1e30,
            fb: Vec::new(),
            pb: Vec::new(),
            base: 0,
            g: -1,
            skip_until: 0,
            skip_until_pkt: 0,
            cands: VecDeque::new(),
            any_net: true,
            wheel_mm: 2096.0,
            devices: Vec::new(),
            ok: 0,
            bad: 0,
            hits: 0,
            snr_avg: None,
            cfo_hz: 0.0,
            level_db: -200.0,
            last_good: -1e9,
            changed: true,
        };
        r.rebuild();
        r
    }

    fn rebuild(&mut self) {
        // whole multiples of 4 Msps only (the mode runs at 4 Msps)
        let dec = (self.rate / OUT).round();
        self.ddc = if self.rate.is_finite() && dec >= 1.0 && (dec * OUT - self.rate).abs() < 1.0 {
            let l = ((6.5 * self.rate / 1e6).ceil() as usize).max(15) | 1;
            Some(Ddc::new(
                self.rate,
                0.0,
                dec as usize,
                lowpass(l, 650e3 / self.rate),
            ))
        } else {
            None
        };
        self.prev_y = Complex32::default();
        self.boxv = [0.0; SPS];
        self.box_pos = 0;
        self.box_sum = 0.0;
        self.mean_buf.iter_mut().for_each(|v| *v = 0.0);
        self.mean_pos = 0;
        self.mean_sum = 0.0;
        self.pw_buf.iter_mut().for_each(|v| *v = 0.0);
        self.pw_pos = 0;
        self.pw_sum = 0.0;
        self.noise_floor = 1e30;
        self.fb.clear();
        self.pb.clear();
        self.base = 0;
        self.g = -1;
        self.skip_until = 0;
        self.skip_until_pkt = 0;
        self.cands.clear();
        self.changed = true;
    }

    fn at(&self, k: i64) -> f32 {
        let i = k - self.base;
        if i < 0 || i as usize >= self.fb.len() {
            0.0
        } else {
            self.fb[i as usize]
        }
    }

    fn now(&self) -> f64 {
        (self.g + 1) as f64 / OUT
    }

    fn demod(&mut self, y: Complex32) {
        let z = y * self.prev_y.conj();
        self.prev_y = y;
        let f_hz = (z.im as f64).atan2(z.re as f64) * (OUT / (2.0 * PI));
        self.box_sum += f_hz - self.boxv[self.box_pos];
        self.boxv[self.box_pos] = f_hz;
        self.box_pos = (self.box_pos + 1) % SPS;
        let s = self.box_sum / SPS as f64;
        self.mean_sum += s - self.mean_buf[self.mean_pos];
        self.mean_buf[self.mean_pos] = s;
        self.mean_pos = (self.mean_pos + 1) % MEAN;
        let pw = y.norm_sqr() as f64;
        self.pw_sum += pw - self.pw_buf[self.pw_pos];
        self.pw_buf[self.pw_pos] = pw;
        self.pw_pos = (self.pw_pos + 1) % MEAN;
        let p_avg = self.pw_sum / MEAN as f64;
        if self.g >= MEAN as i64 {
            if p_avg < self.noise_floor {
                self.noise_floor = p_avg;
            } else {
                // creeps up so that a louder band later is not stuck below
                self.noise_floor += (p_avg - self.noise_floor) * 2e-7;
            }
        }
        self.fb.push(s as f32);
        self.pb.push(pw as f32);
        self.g += 1;
        let g = self.g;
        // a sync pattern only counts with a signal under it
        if g >= self.skip_until
            && g >= MEAN as i64
            && p_avg > 6.0 * self.noise_floor
            && self.cands.len() < CAND_MAX
        {
            // the ANT+ sync: correlation of the 24 smoothed bit values with the known pattern
            let mut v = [0f32; 24];
            let mut m = 0f32;
            for k in 0..24 {
                v[k] = self.at(g - (23 - k as i64) * SPS as i64);
                m += v[k];
            }
            m /= 24.0;
            let (mut dot, mut en) = (0f32, 0f32);
            for k in 0..24 {
                let d = v[k] - m;
                dot += if (SYNC_PLUS >> (23 - k)) & 1 != 0 {
                    d
                } else {
                    -d
                };
                en += d.abs();
            }
            if en > 24.0 * 20e3 && dot > 0.72 * en {
                self.cands.push_back((g, true));
                self.skip_until = g + SPS as i64;
                self.hits += 1;
            } else if self.any_net {
                // another network: a clean alternating run of 9 bits (the preamble and the marker's first bit)
                let m9 = v[..9].iter().sum::<f32>() / 9.0;
                let (mut d9, mut e9) = (0f32, 0f32);
                for (k, &x) in v[..9].iter().enumerate() {
                    let d = x - m9;
                    d9 += if k & 1 != 0 { d } else { -d };
                    e9 += d.abs();
                }
                if e9 > 9.0 * 40e3 && d9.abs() > 0.8 * e9 {
                    self.cands.push_back((g, false));
                    self.skip_until = g + SPS as i64;
                }
            }
        }
    }

    fn process_cands(&mut self, out: &mut RxOutput) {
        let end = self.base + self.fb.len() as i64;
        while let Some(&(at, plus)) = self.cands.front() {
            if at + NEED >= end {
                break;
            }
            self.cands.pop_front();
            if at < self.skip_until_pkt {
                continue;
            }
            self.decode(at, plus, out);
        }
        let keep_from = self.cands.front().map_or(end, |c| c.0) - HIST;
        if keep_from - self.base > 65536 {
            let drop = (keep_from - self.base) as usize;
            self.fb.drain(..drop);
            self.pb.drain(..drop);
            self.base += drop as i64;
        }
    }

    fn decode(&mut self, at: i64, plus: bool, out: &mut RxOutput) {
        let sps = SPS as i64;
        // the known 24 bits: the preamble and marker (for a foreign network the marker bits come from the hard decision)
        let mut known = SYNC_PLUS;
        if !plus {
            let mut m = 0f64;
            let mut n = 0;
            for k in 0..24 {
                let p = at - (23 - k) * sps;
                if p >= self.base {
                    m += self.at(p) as f64;
                    n += 1;
                }
            }
            m /= n.max(1) as f64;
            known = 0;
            for k in 0..24 {
                let p = at - (23 - k) * sps;
                known = known << 1 | u32::from(p >= self.base && self.at(p) as f64 > m);
            }
        }
        // the sample phase with the widest eye over the known bits
        let (mut best, mut best_eye, mut m1b, mut m0b) = (-1i64, f64::MIN, 0.0, 0.0);
        for d in -3..=3 {
            let c = at + d;
            if c - 23 * sps < self.base {
                continue;
            }
            let (mut m1, mut m0, mut n1, mut n0) = (0f64, 0f64, 0, 0);
            for k in 0..24 {
                let v = self.at(c - (23 - k) * sps) as f64;
                if (known >> (23 - k)) & 1 != 0 {
                    m1 += v;
                    n1 += 1;
                } else {
                    m0 += v;
                    n0 += 1;
                }
            }
            if n1 == 0 || n0 == 0 {
                continue;
            }
            m1 /= n1 as f64;
            m0 /= n0 as f64;
            if m1 - m0 > best_eye {
                best_eye = m1 - m0;
                best = c;
                m1b = m1;
                m0b = m0;
            }
        }
        if best < 0 || best_eye < 2.0 * 50e3 {
            return; // no eye: noise that happened to match
        }
        let thr = (m1b + m0b) / 2.0;
        let dev = (m1b - m0b) / 2.0;
        let mut var = 0f64;
        for k in 0..24 {
            let want = if (known >> (23 - k)) & 1 != 0 {
                m1b
            } else {
                m0b
            };
            let v = self.at(best - (23 - k) * sps) as f64 - want;
            var += v * v;
        }
        var /= 24.0;
        // the marker (its two bytes were among the known bits) and the 15 bytes after it; the sync match tolerates a wrong bit,
        // so try one bit later and earlier too and keep the one whose CRC passes
        let mut found: Option<(Frame, bool, i64)> = None;
        for shift in [0i64, 1, -1] {
            let ms = best - 15 * sps + shift * sps;
            if ms - 8 * sps < self.base {
                continue;
            }
            let mut raw = [0u8; FRAME_BYTES];
            for (j, r) in raw.iter_mut().enumerate() {
                for b in 0..8 {
                    if self.at(ms + (8 * j as i64 + b) * sps) as f64 > thr {
                        *r |= 0x80 >> b;
                    }
                }
            }
            let (t, len_ok) = proto::parse_frame(&raw);
            if shift == 0 || (len_ok && t.crc_ok) {
                found = Some((t, len_ok, ms));
            }
            if len_ok && t.crc_ok {
                break;
            }
        }
        let Some((f, len_ok, marker_start)) = found else {
            return;
        };
        if !len_ok {
            return;
        }
        if f.crc_ok && plus && !f.ant_plus() {
            return; // a sync-like pattern in another network's bits
        }
        if f.crc_ok && !f.ant_plus() && !self.any_net {
            return;
        }
        if !f.crc_ok {
            if plus {
                self.bad += 1;
            }
            return;
        }
        if !plus && !f.ant_plus() && f.marker == 0 {
            return;
        }
        let p_end = marker_start + FRAME_BITS * sps;
        self.skip_until_pkt = p_end;
        self.skip_until = self.skip_until.max(p_end);
        let (mut pw, mut np) = (0f64, 0);
        let mut k = self.base.max(marker_start - 8 * sps);
        while k < p_end && k < self.base + self.pb.len() as i64 {
            pw += self.pb[(k - self.base) as usize] as f64;
            np += 1;
            k += 1;
        }
        let rssi = (10.0 * (pw / np.max(1) as f64 + 1e-20).log10()) as f32;
        let snr = if var > 0.0 {
            (10.0 * (dev * dev / var).log10()) as f32
        } else {
            40.0
        };
        self.accept(&f, rssi, snr, thr, marker_start as f64 / OUT, out);
    }

    fn accept(&mut self, f: &Frame, rssi: f32, snr: f32, thr: f64, sec: f64, out: &mut RxOutput) {
        self.ok += 1;
        self.last_good = sec;
        self.level_db = rssi;
        self.snr_avg = Some(match self.snr_avg {
            None => snr,
            Some(s) => 0.8 * s + 0.2 * snr,
        });
        let r = proto::decode_payload(f.typ(), &f.payload);
        let pos = self.devices.iter().position(|d| {
            d.number == f.device_number && d.typ == f.typ() && d.trans == f.trans_type
        });
        let idx = match pos {
            Some(i) => i,
            None => {
                if self.devices.len() >= DEV_MAX
                    && let Some((i, _)) = self
                        .devices
                        .iter()
                        .enumerate()
                        .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                {
                    self.devices.remove(i);
                }
                self.devices.push(Device {
                    number: f.device_number,
                    typ: f.typ(),
                    trans: f.trans_type,
                    marker: f.marker,
                    thr,
                    ..Default::default()
                });
                self.devices.len() - 1
            }
        };
        let wheel_m = self.wheel_mm / 1000.0;
        let d = &mut self.devices[idx];
        d.frames += 1;
        if d.last_sec > 0.0 && sec - d.last_sec > 0.05 && sec - d.last_sec < 5.0 {
            d.period_sec = if d.period_sec > 0.0 {
                0.9 * d.period_sec + 0.1 * (sec - d.last_sec)
            } else {
                sec - d.last_sec
            };
        }
        d.rssi = rssi;
        d.last_sec = sec;
        d.thr = 0.7 * d.thr + 0.3 * thr;
        d.pairing |= f.pairing();
        if let Some(p) = r.page.filter(|&p| p < 32) {
            d.pages_seen |= 1 << p;
        }
        d.last_page = r.page_name.clone();
        d.last_text = r.text.clone();
        if let Some(m) = r.manufacturer {
            let n = proto::manufacturer_name(m);
            d.manufacturer = if n.is_empty() {
                format!("manufacturer {m}")
            } else {
                n.to_string()
            };
        }
        if r.serial.is_some() {
            d.serial = r.serial;
        }
        if r.model.is_some() {
            d.model = r.model;
        }
        if let Some(st) = r.battery_status {
            d.battery = match r.battery_pct {
                Some(p) => format!("{p}% {}", proto::battery_status_name(st)),
                None => proto::battery_status_name(st).to_string(),
            };
        }
        match f.typ() {
            proto::HEART_RATE => {
                if let Some(h) = r.heart_rate.filter(|&h| h > 0) {
                    d.heart_rate = Some(h);
                }
                if r.rr_interval_sec.is_some() {
                    d.rr_sec = r.rr_interval_sec;
                }
            }
            proto::BIKE_POWER => {
                if r.inst_power_w.is_some() {
                    d.power_w = r.inst_power_w;
                }
                if r.inst_cadence_rpm.is_some() {
                    d.cadence_rpm = r.inst_cadence_rpm;
                }
            }
            proto::BIKE_SPEED_CADENCE | proto::BIKE_SPEED | proto::BIKE_CADENCE => {
                let delta = |now: (i32, i32), last: Option<(i32, i32)>| {
                    last.map(|(lt, lr)| {
                        (
                            (now.0 - lt).rem_euclid(65536),
                            (now.1 - lr).rem_euclid(65536),
                        )
                    })
                };
                if let (Some(t), Some(n)) = (r.cadence_event_time, r.cadence_revs) {
                    if let Some((dt, dr)) = delta((t, n), d.last_cad)
                        && dt > 0
                        && dr > 0
                        && dr < 50
                    {
                        d.cadence_rpm =
                            Some((dr as f64 * 60.0 * 1024.0 / dt as f64).round() as i32);
                    }
                    d.last_cad = Some((t, n));
                }
                if let (Some(t), Some(n)) = (r.speed_event_time, r.speed_revs) {
                    if let Some((dt, dr)) = delta((t, n), d.last_spd)
                        && dt > 0
                        && dr > 0
                        && dr < 200
                    {
                        d.speed_kmh = Some(dr as f64 * wheel_m * 1024.0 / dt as f64 * 3.6);
                    }
                    d.last_spd = Some((t, n));
                }
            }
            proto::STRIDE_SDM => {
                if let Some(v) = r.sdm_speed_ms {
                    d.speed_kmh = Some(v * 3.6);
                }
                if r.sdm_distance_m.is_some() {
                    d.distance_m = r.sdm_distance_m;
                }
                if r.sdm_cadence_spm.is_some() {
                    d.cadence_rpm = r.sdm_cadence_spm;
                }
            }
            proto::ENVIRONMENT if r.temperature_c.is_some() => {
                d.temperature_c = r.temperature_c;
            }
            _ => {}
        }
        // each sensor has its own carrier error: the receiver reports the median over the sensors heard
        let mut t: Vec<f64> = self.devices.iter().map(|d| d.thr).collect();
        t.sort_by(f64::total_cmp);
        let n = t.len();
        self.cfo_hz = if n % 2 == 1 {
            t[n / 2]
        } else {
            0.5 * (t[n / 2 - 1] + t[n / 2])
        };
        let d = &self.devices[idx];
        let type_name = proto::device_type_name(f.typ());
        let network = if f.ant_plus() {
            "ANT+".to_string()
        } else {
            format!("marker {:04X}", f.marker)
        };
        let mut dec = Decode::new(
            self.mode,
            format!(
                "{type_name} {}: {}: {}",
                f.device_number, r.page_name, r.text
            ),
        )
        .field("model", type_name)
        .field("id", f.device_number)
        .field("device_type", f.typ())
        .field("trans_type", f.trans_type)
        .field("network", network)
        .field("pairing", f.pairing())
        .field("page", &r.page_name)
        .field("text", &r.text);
        if let Some(h) = d.heart_rate {
            dec = dec.field("heart_rate_bpm", h);
        }
        if let Some(v) = r.rr_interval_sec {
            dec = dec.field("rr_ms", format!("{:.0}", v * 1000.0));
        }
        if let Some(p) = r.inst_power_w {
            dec = dec.field("power_w", p);
        }
        if let Some(c) = d.cadence_rpm {
            dec = dec.field("cadence_rpm", c);
        }
        if let Some(s) = d.speed_kmh {
            dec = dec.field("speed_kmh", format!("{s:.1}"));
        }
        if let Some(t) = r.temperature_c {
            dec = dec.field("temperature_c", format!("{t:.2}"));
        }
        if !d.manufacturer.is_empty() {
            dec = dec.field("manufacturer", &d.manufacturer);
        }
        if let Some(s) = d.serial {
            dec = dec.field("serial", s);
        }
        if !d.battery.is_empty() {
            dec = dec.field("battery", &d.battery);
        }
        dec = dec
            .field("rssi_db", format!("{rssi:.1}"))
            .field("snr_db", format!("{snr:.1}"))
            .field("cfo_khz", format!("{:.1}", thr / 1e3))
            .field("time_s", format!("{sec:.4}"))
            .field(
                "hex",
                proto::build_frame(f)
                    .iter()
                    .map(|b| format!("{b:02X}"))
                    .collect::<String>(),
            );
        out.decodes.push(dec);
        self.changed = true;
    }

    fn tables(&self, out: &mut RxOutput) {
        let now = self.now();
        let col = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let opt = |v: Option<String>| v.unwrap_or_default();
        let mut ds: Vec<&Device> = self.devices.iter().collect();
        ds.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        out.tables.push(TableOut {
            key: "sensors".into(),
            title: "ANT+ sensors".into(),
            columns: col(&[
                "Device",
                "Type",
                "Trans",
                "Network",
                "Frames",
                "Period s",
                "RSSI dB",
                "Value",
                "Manufacturer",
                "Serial",
                "Battery",
                "Last page",
                "Age s",
            ]),
            rows: ds
                .iter()
                .map(|d| {
                    let value = if let Some(h) = d.heart_rate {
                        format!("{h} bpm")
                    } else if let Some(p) = d.power_w {
                        format!("{p} W")
                    } else if let Some(s) = d.speed_kmh {
                        format!("{s:.1} km/h")
                    } else if let Some(t) = d.temperature_c {
                        format!("{t:.1} C")
                    } else {
                        opt(d.cadence_rpm.map(|c| format!("{c} rpm")))
                    };
                    vec![
                        d.number.to_string(),
                        proto::device_type_name(d.typ).to_string(),
                        d.trans.to_string(),
                        if d.marker == proto::ANT_PLUS_MARKER {
                            "ANT+".into()
                        } else {
                            format!("{:04X}", d.marker)
                        },
                        d.frames.to_string(),
                        format!("{:.3}", d.period_sec),
                        format!("{:.1}", d.rssi),
                        value,
                        d.manufacturer.clone(),
                        opt(d.serial.map(|s| s.to_string())),
                        d.battery.clone(),
                        format!("{}: {}", d.last_page, d.last_text),
                        format!("{:.0}", now - d.last_sec),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for AntReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let Some(mut ddc) = self.ddc.take() else {
            return;
        };
        for &x in iq {
            self.tmp.clear();
            ddc.process(&[x], &mut self.tmp);
            if let Some(&y) = self.tmp.first() {
                self.demod(y);
                if self
                    .cands
                    .front()
                    .is_some_and(|c| c.0 + NEED < self.base + self.fb.len() as i64)
                    || self.fb.len() > 2 * 65536
                {
                    self.process_cands(out);
                }
            }
        }
        self.ddc = Some(ddc);
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.now() - self.last_good < 5.0,
            level_db: self.level_db,
            snr_db: self.snr_avg,
            text: if self.ddc.is_none() {
                "needs a sample rate of 4 Msps (or a multiple)".into()
            } else {
                format!(
                    "{} sensors; {} frames, {} CRC failed, {} sync hits, carrier {:+.1} kHz",
                    self.devices.len(),
                    self.ok,
                    self.bad,
                    self.hits,
                    self.cfo_hz / 1e3
                )
            },
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool(
                "any_network",
                "Other ANT networks too (not only ANT+)",
                self.any_net,
            ),
            Param::float(
                "wheel_mm",
                "Wheel circumference, mm",
                self.wheel_mm,
                1000.0,
                3000.0,
            ),
            Param::bool("clear", "Clear the sensor list", false),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bool_of = |v: &str| match v {
            "true" => Ok(true),
            "false" => Ok(false),
            _ => Err(Error::Format(format!("\"{v}\": not true or false"))),
        };
        match key {
            "any_network" => {
                self.any_net = bool_of(value)?;
                Ok(())
            }
            "wheel_mm" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\": not a number")))?;
                if !(1000.0..=3000.0).contains(&v) {
                    return Err(Error::Format(format!("{v}: outside 1000 - 3000 mm")));
                }
                self.wheel_mm = v;
                Ok(())
            }
            "clear" => {
                if bool_of(value)? {
                    self.devices.clear();
                    self.ok = 0;
                    self.bad = 0;
                    self.changed = true;
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, _center: f64, _offset: f64) {}
}
