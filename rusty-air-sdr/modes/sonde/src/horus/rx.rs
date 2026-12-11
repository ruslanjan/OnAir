// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Horus receiver: one channel at 12 kHz. Every half second the averaged spectrum gives the four 4FSK tones (four peaks
//! evenly spaced) and the RTTY pair (the two strongest within 1.3 kHz); both demodulators run all the time, so a payload that
//! sends binary and RTTY in turn is decoded in both. The payloads table keeps each callsign's last position and ascent rate.

use std::collections::VecDeque;

use rusty_air_sdr_core::{Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus, TableOut};

use super::modem::{Deframer, Fsk4Demod, RttyDemod, ToneEstimator};
use super::proto::*;
use super::{ID, RATE};
use crate::util::clean;

const EST_EVERY: u64 = (RATE as u64) / 2;
const MAX_PAYLOADS: usize = 64;

struct Payload {
    callsign: String,
    last: Packet,
    max_alt: f64,
    packets: u64,
    heard_t: f64,
    /// (receiver time, altitude) of the last minutes, for the ascent rate
    track: VecDeque<(f64, f64)>,
    ascent: Option<f64>,
}

pub struct HorusRx {
    tables: Tables,
    ids_text: String,
    est: ToneEstimator,
    fsk: Fsk4Demod,
    def: Deframer,
    rtty: RttyDemod,
    n: u64,
    packets: Vec<Packet>,
    recent: VecDeque<(String, u32, u8)>,
    payloads: Vec<Payload>,
    frames_ok: u64,
    last_t: f64,
    last_text: String,
    snr_db: Option<f32>,
    level_db: f32,
}

impl Default for HorusRx {
    fn default() -> Self {
        Self::new()
    }
}

impl HorusRx {
    pub fn new() -> HorusRx {
        HorusRx {
            tables: Tables::default(),
            ids_text: DEFAULT_IDS.into(),
            est: ToneEstimator::new(RATE),
            fsk: Fsk4Demod::new(RATE, 100.0),
            def: Deframer::default(),
            rtty: RttyDemod::new(RATE),
            n: 0,
            packets: Vec::new(),
            recent: VecDeque::new(),
            payloads: Vec::new(),
            frames_ok: 0,
            last_t: -1e9,
            last_text: String::new(),
            snr_db: None,
            level_db: -200.0,
        }
    }

    fn t(&self) -> f64 {
        self.n as f64 / RATE
    }

    fn update_tones(&mut self) {
        let max_hz = 0.40 * RATE;
        let f = self.est.peaks(4, 80.0, max_hz);
        if f.len() == 4 {
            let gap = (f[3] - f[0]) / 3.0;
            let worst = (0..3)
                .map(|i| (f[i + 1] - f[i] - gap).abs())
                .fold(0.0, f64::max);
            if worst < 0.25 * gap {
                // four evenly spaced tones; a fresh set only when they moved (retuning costs a symbol)
                let old = self.fsk.tones();
                let moved = !self.fsk.has_tones()
                    || (0..4).any(|i| (f[i] - old[i]).abs() > 0.25 * self.est.bin_hz() + 1.5);
                if moved {
                    self.fsk.set_tones([f[0], f[1], f[2], f[3]]);
                }
            }
        }
        let g = self.est.peaks(2, 80.0, max_hz);
        if g.len() == 2 && g[1] - g[0] < 1300.0 {
            let (lo, hi) = self.rtty.tones();
            if !self.rtty.has_tones() || (g[0] - lo).abs() > 3.0 || (g[1] - hi).abs() > 3.0 {
                self.rtty.set_tones(g[0], g[1]);
            }
        }
    }

    fn feed(&mut self, x: &[Complex32]) {
        self.est.push(x);
        let (def, tables, packets) = (&mut self.def, &self.tables, &mut self.packets);
        let first = packets.len();
        self.fsk.process(x, |s, e| def.push(s, e, tables, packets));
        let f = self.fsk.tones();
        for p in &mut self.packets[first..] {
            if let Some(s) = self.est.snr_db(f[0] - 150.0, f[3] + 150.0) {
                p.snr_db = s;
            }
        }
        let mid = self.packets.len();
        self.rtty.process(x, &mut self.packets);
        let (lo, hi) = self.rtty.tones();
        for p in &mut self.packets[mid..] {
            if let Some(s) = self.est.snr_db(lo - 150.0, hi + 150.0) {
                p.snr_db = s;
            }
        }
    }

    fn handle(&mut self, p: Packet, out: &mut RxOutput) {
        let key = (p.callsign.clone(), p.seq, p.kind);
        if self.recent.contains(&key) {
            return;
        }
        self.recent.push_back(key);
        if self.recent.len() > 16 {
            self.recent.pop_front();
        }
        let t = self.t();
        self.frames_ok += 1;
        self.last_t = t;
        self.snr_db = Some(p.snr_db);
        let kind = match p.kind {
            1 => "Horus Binary v1".to_string(),
            2 => "Horus Binary v2".to_string(),
            _ => format!("RTTY {} baud {}N2", p.baud, p.rtty_bits),
        };
        let has_pos = p.lat != 0.0 || p.lon != 0.0;
        // the payloads table
        let i = match self.payloads.iter().position(|q| q.callsign == p.callsign) {
            Some(i) => i,
            None => {
                if self.payloads.len() >= MAX_PAYLOADS {
                    let old = (0..self.payloads.len())
                        .min_by(|&a, &b| {
                            self.payloads[a]
                                .heard_t
                                .total_cmp(&self.payloads[b].heard_t)
                        })
                        .unwrap_or(0);
                    self.payloads.remove(old);
                }
                self.payloads.push(Payload {
                    callsign: p.callsign.clone(),
                    last: p.clone(),
                    max_alt: p.alt_m,
                    packets: 0,
                    heard_t: t,
                    track: VecDeque::new(),
                    ascent: None,
                });
                self.payloads.len() - 1
            }
        };
        let q = &mut self.payloads[i];
        q.packets += 1;
        q.heard_t = t;
        q.max_alt = q.max_alt.max(p.alt_m);
        q.track.push_back((t, p.alt_m));
        while q.track.front().is_some_and(|&(t0, _)| t - t0 > 180.0) || q.track.len() > 200 {
            q.track.pop_front();
        }
        // the climb rate: against the oldest point at least 10 s back in the last three minutes
        q.ascent = q
            .track
            .iter()
            .find(|&&(t0, _)| t - t0 >= 10.0)
            .map(|&(t0, a0)| (p.alt_m - a0) / (t - t0));
        q.last = p.clone();
        let ascent = q.ascent;
        let mut d = Decode::new(
            ID,
            format!(
                "{} #{} {:02}:{:02}:{:02} {:.5}, {:.5} {:.0} m",
                p.callsign, p.seq, p.hour, p.minute, p.second, p.lat, p.lon, p.alt_m
            ),
        )
        .field("Type", &kind)
        .field("Callsign", &p.callsign);
        if p.payload_id >= 0 {
            d = d.field("Payload ID", p.payload_id);
        }
        d = d
            .field("Sequence", p.seq)
            .field(
                "Time",
                format!("{:02}:{:02}:{:02}", p.hour, p.minute, p.second),
            )
            .field("Latitude", format!("{:.5}", p.lat))
            .field("Longitude", format!("{:.5}", p.lon))
            .field("Altitude (m)", format!("{:.0}", p.alt_m));
        if let Some(a) = ascent {
            d = d.field("Ascent (m/s)", format!("{a:.1}"));
        }
        if p.kind != 0 {
            d = d
                .field("Speed (km/h)", p.speed_kmh)
                .field("Satellites", p.sats)
                .field("Temperature (C)", p.temp_c)
                .field("Battery (V)", format!("{:.2}", p.batt_v))
                .field("Golay corrections", p.corrected);
        }
        for (k, v) in &p.custom {
            d = d.field(k, v);
        }
        d = d
            .field("Sentence", &p.sentence)
            .field("SNR (dB in 3 kHz)", format!("{:.1}", p.snr_db));
        if has_pos {
            d = d.at(p.lat, p.lon);
        }
        self.last_text = format!("{} {kind} #{} {:.0} m", p.callsign, p.seq, p.alt_m);
        out.decodes.push(d);
        out.tables.push(self.table());
    }

    pub fn table(&self) -> TableOut {
        let cols = [
            "Callsign",
            "Type",
            "Lat",
            "Lon",
            "Alt (m)",
            "Max alt (m)",
            "Ascent (m/s)",
            "Speed (km/h)",
            "Sats",
            "Temp (C)",
            "Battery (V)",
            "Packets",
            "Time",
            "SNR (dB)",
        ];
        let rows = self
            .payloads
            .iter()
            .map(|q| {
                let p = &q.last;
                let opt = |v: i32, none: i32| {
                    if v == none {
                        String::new()
                    } else {
                        v.to_string()
                    }
                };
                vec![
                    q.callsign.clone(),
                    match p.kind {
                        1 => "Binary v1".into(),
                        2 => "Binary v2".into(),
                        _ => format!("RTTY {}", p.baud),
                    },
                    format!("{:.5}", p.lat),
                    format!("{:.5}", p.lon),
                    format!("{:.0}", p.alt_m),
                    format!("{:.0}", q.max_alt),
                    q.ascent.map_or(String::new(), |a| format!("{a:.1}")),
                    opt(p.speed_kmh, -1),
                    opt(p.sats, -1),
                    opt(p.temp_c, -128),
                    if p.batt_v >= 0.0 {
                        format!("{:.2}", p.batt_v)
                    } else {
                        String::new()
                    },
                    q.packets.to_string(),
                    format!("{:02}:{:02}:{:02}", p.hour, p.minute, p.second),
                    format!("{:.1}", p.snr_db),
                ]
            })
            .collect();
        TableOut {
            key: "payloads".into(),
            title: "Horus payloads".into(),
            columns: cols.iter().map(|s| (*s).to_string()).collect(),
            rows,
        }
    }
}

impl Receiver for HorusRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let x: Vec<Complex32> = iq.iter().map(|&v| clean(v)).collect();
        if !x.is_empty() {
            let p: f32 = x.iter().map(|v| v.norm_sqr()).sum::<f32>() / x.len() as f32;
            self.level_db = 10.0 * (p + 1e-20).log10();
        }
        // in pieces that end on the half seconds, so the tone updates fall on the same samples whatever the block size
        let mut i = 0;
        while i < x.len() {
            let to_next = (EST_EVERY - self.n % EST_EVERY) as usize;
            let m = to_next.min(x.len() - i);
            self.feed(&x[i..i + m]);
            i += m;
            self.n += m as u64;
            if self.n.is_multiple_of(EST_EVERY) && self.est.primed() {
                self.update_tones();
            }
        }
        let packets = std::mem::take(&mut self.packets);
        for p in packets {
            self.handle(p, out);
        }
    }

    fn status(&self) -> RxStatus {
        let locked = self.t() - self.last_t < 30.0;
        let text = if locked {
            self.last_text.clone()
        } else if self.fsk.has_tones() {
            let f = self.fsk.tones();
            format!(
                "4FSK tones at {:.0} .. {:.0} Hz, waiting for a packet",
                f[0], f[3]
            )
        } else {
            "searching".into()
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: self.snr_db.filter(|_| locked),
            text,
            decodes: self.frames_ok,
        }
    }

    fn reset(&mut self) {
        self.est.reset();
        self.fsk.reset();
        self.def.reset();
        self.rtty.reset();
        self.n = 0;
        self.packets.clear();
        self.last_t = -1e9;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::text(
            "ids",
            "Payload IDs (\"id, callsign\" per line)",
            &self.ids_text,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "ids" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let (ids, bad) = parse_id_list(value);
        if bad > 0 {
            return Err(Error::Format(format!(
                "{bad} lines are not \"id, callsign\""
            )));
        }
        self.tables.ids = ids;
        self.ids_text = value.chars().take(100_000).collect();
        Ok(())
    }
}
