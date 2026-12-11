// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ISM sensors receiver: the front end, a Decode per new reading, and the tables of devices seen and of unknown bursts.
//! Port of the device bookkeeping of core/src/ism/ism_rx.cpp (handle()).

use super::front::{Found, FrontEnd};
use super::proto::{Field, Guess, Reading, classify};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};

const DEV_MAX: usize = 200;
const RAW_MAX: usize = 50;
const HIST_MAX: usize = 64;

#[derive(Clone, Debug)]
struct Device {
    model: String,
    kind: &'static str,
    id: String,
    channel: i32,
    channel_name: String,
    fields: Vec<Field>,
    battery: i32,
    mic: &'static str,
    freq_hz: f64,
    snr_db: f32,
    fsk: bool,
    last_sec: f64,
    count: u64,
    hist_name: String,
    hist: Vec<f32>,
}

#[derive(Clone, Debug)]
struct Raw {
    sec: f64,
    freq_hz: f64,
    snr_db: f32,
    fsk: bool,
    dev_hz: f32,
    pulses: usize,
    guess: Guess,
}

/// The receiver of the ISM sensors and Sub-GHz sensors modes.
pub struct IsmReceiver {
    mode: ModeId,
    rate: f64,
    thr_db: f32,
    narrow_retry: bool,
    fe: FrontEnd,
    center: f64,
    offset: f64,
    devices: Vec<Device>,
    raws: Vec<Raw>,
    decodes: u64,
    bad: u64,
    last_snr: Option<f32>,
    level_acc: f64,
    level_n: u64,
    level_db: f32,
    found: Vec<Found>,
    changed: bool,
}

impl IsmReceiver {
    pub fn new(mode: ModeId, rate: f64) -> IsmReceiver {
        IsmReceiver {
            mode,
            rate,
            thr_db: 13.0,
            narrow_retry: true,
            fe: FrontEnd::new(rate, 13.0),
            center: 0.0,
            offset: 0.0,
            devices: Vec::new(),
            raws: Vec::new(),
            decodes: 0,
            bad: 0,
            last_snr: None,
            level_acc: 0.0,
            level_n: 0,
            level_db: -120.0,
            found: Vec::new(),
            changed: false,
        }
    }

    fn rebuild(&mut self) {
        self.fe = FrontEnd::new(self.rate, self.thr_db);
        self.fe.narrow_retry = self.narrow_retry;
    }

    fn abs_hz(&self, off: f64) -> f64 {
        self.center + self.offset + off
    }

    fn handle(&mut self, mut f: Found, out: &mut RxOutput) {
        let fabs = self.abs_hz(f.offset_hz);
        if f.readings.is_empty() {
            if f.train.p.len() < 8 {
                return;
            }
            self.raws.insert(
                0,
                Raw {
                    sec: f.sec,
                    freq_hz: fabs,
                    snr_db: f.snr_db,
                    fsk: f.train.fsk,
                    dev_hz: f.dev_hz,
                    pulses: f.train.p.len(),
                    guess: classify(&f.train),
                },
            );
            self.raws.truncate(RAW_MAX);
            self.bad += 1;
            self.changed = true;
            return;
        }
        let readings = std::mem::take(&mut f.readings);
        for r in readings {
            let pos = self.devices.iter().position(|q| {
                q.model == r.model
                    && q.id == r.id
                    && q.channel == r.channel
                    && q.channel_name == r.channel_name
            });
            let fresh = pos.is_none();
            let mut d = match pos {
                Some(i) => self.devices.remove(i),
                None => Device {
                    model: r.model.clone(),
                    kind: r.kind,
                    id: r.id.clone(),
                    channel: r.channel,
                    channel_name: r.channel_name.clone(),
                    fields: Vec::new(),
                    battery: -1,
                    mic: r.mic,
                    freq_hz: 0.0,
                    snr_db: 0.0,
                    fsk: false,
                    last_sec: f64::NEG_INFINITY,
                    count: 0,
                    hist_name: r
                        .fields
                        .iter()
                        .find(|x| x.text.is_empty() && !x.unit.is_empty())
                        .map(|x| x.name.clone())
                        .unwrap_or_default(),
                    hist: Vec::new(),
                },
            };
            let same = !fresh
                && d.fields.len() == r.fields.len()
                && d.fields
                    .iter()
                    .zip(&r.fields)
                    .all(|(a, b)| a.value == b.value && a.text == b.text);
            let dup = same && f.sec - d.last_sec < 2.0;
            d.fields = r.fields.clone();
            d.battery = r.battery;
            d.mic = r.mic;
            d.kind = r.kind;
            d.freq_hz = fabs;
            d.snr_db = f.snr_db;
            d.fsk = f.train.fsk;
            d.last_sec = f.sec;
            if !dup {
                d.count += 1;
                if let Some(v) = r.fields.iter().find(|x| x.name == d.hist_name) {
                    d.hist.push(v.value as f32);
                    if d.hist.len() > HIST_MAX {
                        d.hist.remove(0);
                    }
                }
                self.decodes += 1;
                self.last_snr = Some(f.snr_db);
                out.decodes.push(self.decode_of(&r, fabs, &f));
            }
            self.devices.insert(0, d);
            self.devices.truncate(DEV_MAX);
            self.changed = true;
        }
    }

    fn decode_of(&self, r: &Reading, fabs: f64, f: &Found) -> Decode {
        let ch = r.channel_text();
        let mut s = format!("{} {}", r.model, r.id);
        if !ch.is_empty() {
            s += &format!(" ch {ch}");
        }
        let ft = r.fields_text();
        if !ft.is_empty() {
            s += &format!(": {ft}");
        }
        let mut d = Decode::new(self.mode, s)
            .field("model", &r.model)
            .field("type", r.kind)
            .field("id", &r.id);
        if !ch.is_empty() {
            d = d.field("channel", ch);
        }
        if r.battery >= 0 {
            d = d.field("battery", if r.battery == 1 { "ok" } else { "low" });
        }
        if !r.mic.is_empty() {
            d = d.field("integrity", r.mic);
        }
        for x in &r.fields {
            d = d.field(x.name.clone(), x.show());
        }
        d.field("modulation", if f.train.fsk { "FSK" } else { "OOK" })
            .field("frequency_mhz", format!("{:.4}", fabs / 1e6))
            .field("snr_db", format!("{:.1}", f.snr_db))
            .field("time_s", format!("{:.3}", f.sec))
    }

    fn tables(&self, out: &mut RxOutput) {
        let now = self.fe.time_sec();
        let rows = self
            .devices
            .iter()
            .map(|d| {
                let ch = if !d.channel_name.is_empty() {
                    d.channel_name.clone()
                } else if d.channel >= 0 {
                    d.channel.to_string()
                } else {
                    String::new()
                };
                vec![
                    d.model.clone(),
                    d.kind.to_owned(),
                    d.id.clone(),
                    ch,
                    match d.battery {
                        1 => "ok".to_owned(),
                        0 => "low".to_owned(),
                        _ => String::new(),
                    },
                    d.fields
                        .iter()
                        .map(|x| format!("{} {}", x.name, x.show()))
                        .collect::<Vec<_>>()
                        .join(", "),
                    d.count.to_string(),
                    format!("{:.4}", d.freq_hz / 1e6),
                    format!("{:.1}", d.snr_db),
                    if d.fsk { "FSK" } else { "OOK" }.to_owned(),
                    d.mic.to_owned(),
                    format!("{:.0}", (now - d.last_sec).max(0.0)),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "devices".into(),
            title: "Devices seen".into(),
            columns: [
                "Model",
                "Type",
                "ID",
                "Channel",
                "Battery",
                "Last reading",
                "Count",
                "MHz",
                "SNR dB",
                "Mod",
                "Check",
                "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let raws = self
            .raws
            .iter()
            .map(|r| {
                vec![
                    format!("{:.3}", r.sec),
                    format!("{:.4}", r.freq_hz / 1e6),
                    if r.fsk {
                        format!("FSK {:.0} kHz", r.dev_hz / 1e3)
                    } else {
                        "OOK".into()
                    },
                    r.guess.code.to_owned(),
                    r.pulses.to_string(),
                    format!("{:.0}", r.guess.short_us),
                    format!("{:.0}", r.guess.long_us),
                    format!("{:.0}", r.guess.gap_us),
                    format!("{:.1}", r.snr_db),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "unknown".into(),
            title: "Unknown bursts".into(),
            columns: [
                "Time s",
                "MHz",
                "Modulation",
                "Line code",
                "Pulses",
                "Short us",
                "Long us",
                "Gap us",
                "SNR dB",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: raws,
        });
    }
}

impl Receiver for IsmReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        for v in iq {
            let p = v.norm_sqr() as f64;
            if p.is_finite() {
                self.level_acc += p;
                self.level_n += 1;
            }
        }
        if self.level_n as f64 > self.rate * 0.25 {
            self.level_db =
                (10.0 * (self.level_acc / self.level_n as f64).max(1e-20).log10()) as f32;
            self.level_acc = 0.0;
            self.level_n = 0;
        }
        let mut found = std::mem::take(&mut self.found);
        found.clear();
        self.fe.feed(iq, &mut found);
        for f in found.drain(..) {
            self.handle(f, out);
        }
        self.found = found;
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.fe.time_sec();
        let recent = self.devices.iter().any(|d| now - d.last_sec < 10.0);
        RxStatus {
            locked: recent,
            level_db: self.level_db,
            snr_db: self.last_snr,
            text: format!(
                "{} devices, {} bursts, {} unknown, noise {:.0} dB",
                self.devices.len(),
                self.fe.bursts,
                self.bad,
                self.fe.noise_db()
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        // the devices seen stay (as in the C++); the detector learns the floor again
        self.rebuild();
        self.changed = true;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "threshold_db",
                "Detection threshold (dB over the floor)",
                self.thr_db as f64,
                8.0,
                25.0,
            ),
            Param::bool(
                "narrow_retry",
                "Retry weak bursts with narrower filters",
                self.narrow_retry,
            ),
            Param::bool("clear", "Clear the device list", false),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if let Some(p) = self.params().into_iter().find(|p| p.key == key) {
            p.kind.check(value)?;
        }
        match key {
            "threshold_db" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\"")))?;
                self.thr_db = v as f32;
                self.rebuild();
                Ok(())
            }
            "narrow_retry" => {
                self.narrow_retry = value == "true";
                self.fe.narrow_retry = self.narrow_retry;
                Ok(())
            }
            "clear" => {
                if value == "true" {
                    self.devices.clear();
                    self.raws.clear();
                    self.changed = true;
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let (c, o) = (
            if center.is_finite() { center } else { 0.0 },
            if offset.is_finite() { offset } else { 0.0 },
        );
        if c != self.center || o != self.offset {
            self.center = c;
            self.offset = o;
            self.rebuild();
        }
    }
}
