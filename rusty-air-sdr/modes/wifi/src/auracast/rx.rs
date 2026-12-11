// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Auracast receiver, port of the announcement side of core/src/auracast/auracast_rx.cpp: every 2 MHz BLE channel inside the capture
//! (16 Msps at 2440 MHz: channels 2434..2446 MHz) is mixed down, filtered and taken to 4 Msps, then searched for the advertising access
//! address and for the periodic-advertising access addresses learnt from the announcements. A Broadcast Audio Announcement (AUX_ADV_IND
//! with UUID 0x1852 or 0x1856) makes a table row and gives the periodic train's SyncInfo; the AUX_SYNC_IND packets of that train give
//! the BASE (codec, program, language, BIS count) and the BIGInfo. Only CRC-checked extended PDUs are used. The audio streams (BIG) are
//! not followed and no Broadcast Code is used: the audio column says why there is no sound.

use super::proto::*;
use crate::ble::demod::{Demod, Packet, validate_with};
use crate::ble::proto::{ADV_ACCESS, ADV_CRC_INIT, addr_text, channel_mhz};
use rusty_air_sdr_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::f64::consts::PI;

mod handle;

const OUT: f64 = 4e6;
const MAX_BROADCASTS: usize = 64;

#[derive(Clone, Copy)]
struct SyncAddr {
    aa: u32,
    crc: u32,
    /// The broadcast row; None for the advertising address.
    bc: Option<usize>,
}

struct Chan {
    idx: i32,
    step: (f64, f64),
    lo: (f64, f64),
    lo_count: u32,
    hist: Vec<Complex32>,
    hp: usize,
    phase: usize,
    demod: Demod,
    y: Vec<Complex32>,
}

#[derive(Clone, Debug, Default)]
pub struct Broadcast {
    pub adv_a: [u8; 6],
    pub sid: i32,
    pub address: String,
    pub broadcast_id: Option<u32>,
    pub name: String,
    pub public: bool,
    pub encrypted: bool,
    pub standard_quality: bool,
    pub high_quality: bool,
    pub program: String,
    pub language: String,
    pub base: Option<Base>,
    pub sync: Option<SyncInfo>,
    pub big_info: Option<Vec<u8>>,
    pub big_encrypted: bool,
    pub big_phy: i32,
    pub rssi: f32,
    pub channel: i32,
    pub first: f64,
    pub last: f64,
    pub announcements: u64,
    pub periodics: u64,
}

impl Broadcast {
    /// Why there is no sound (the BIG is not followed here); the C++ wording.
    pub fn audio_status(&self) -> &'static str {
        if self.encrypted || self.big_encrypted {
            "audio not received (encrypted broadcast: metadata only)"
        } else if self.big_info.is_some() && self.big_phy == 2 {
            "audio not received (the audio streams use the long-range radio mode, which is not built in)"
        } else if self.big_info.is_some() {
            "audio not received (the audio streams are not followed in this build)"
        } else {
            "audio not received (no audio stream information yet)"
        }
    }
    fn codec(&self) -> String {
        let Some(s) = self.base.as_ref().and_then(|b| b.subgroups.first()) else {
            return String::new();
        };
        let mut t = match s.coding_format {
            0x06 => "LC3".to_string(),
            0xFF => format!("vendor {:04X}:{:04X}", s.company_id, s.vendor_codec),
            c => format!("format 0x{c:02X}"),
        };
        if s.sampling_hz > 0 {
            t += &format!(" {} kHz", s.sampling_hz as f64 / 1000.);
        }
        if s.frame_ms > 0. {
            t += &format!(" {} ms", s.frame_ms);
        }
        if s.octets > 0 {
            t += &format!(" {} octets", s.octets);
        }
        t
    }
    fn quality(&self) -> &'static str {
        match (self.standard_quality, self.high_quality) {
            (true, true) => "standard, high",
            (true, false) => "standard",
            (false, true) => "high",
            _ => "",
        }
    }
}

pub struct AuracastReceiver {
    rate: f64,
    center: f64,
    taps: Vec<f32>,
    decim: usize,
    chans: Vec<Chan>,
    aas: Vec<SyncAddr>,
    pkts: Vec<Packet>,
    pub table: Vec<Broadcast>,
    n_in: u64,
    good: u64,
    level: f32,
    snr_avg: f32,
    last_good: f64,
    next_table: f64,
    dirty: bool,
}

impl Default for AuracastReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl AuracastReceiver {
    pub fn new() -> Self {
        Self::with_rate(super::RATE, super::CENTER)
    }

    /// `rate`: a multiple of 4 MHz, at least 8 MHz (otherwise no channel is listened to).
    pub fn with_rate(rate: f64, center: f64) -> Self {
        let mut r = AuracastReceiver {
            rate,
            center,
            taps: Vec::new(),
            decim: 1,
            chans: Vec::new(),
            aas: vec![SyncAddr {
                aa: ADV_ACCESS,
                crc: ADV_CRC_INIT,
                bc: None,
            }],
            pkts: Vec::new(),
            table: Vec::new(),
            n_in: 0,
            good: 0,
            level: -200.,
            snr_avg: 0.,
            last_good: -1e9,
            next_table: 0.25,
            dirty: false,
        };
        r.init();
        r
    }

    /// The RF channels listened to.
    pub fn channels(&self) -> Vec<i32> {
        self.chans.iter().map(|c| c.idx).collect()
    }

    fn init(&mut self) {
        self.chans.clear();
        self.n_in = 0;
        let d = (self.rate / OUT).round();
        if !(self.rate.is_finite() && d >= 2. && (d * OUT - self.rate).abs() < 1. && d <= 16.) {
            return;
        }
        self.decim = d as usize;
        let n = (2. * self.rate / 1e6) as usize | 1;
        self.taps = crate::util::lowpass(n, 1.5e6 / self.rate);
        let aas: Vec<u32> = self.aas.iter().map(|a| a.aa).collect();
        for ch in 0..40 {
            let off = channel_mhz(ch) * 1e6 - self.center;
            if off.abs() > self.rate / 2. - 0.75e6 {
                continue;
            }
            let w = -2. * PI * off / self.rate;
            self.chans.push(Chan {
                idx: ch,
                step: (w.cos(), w.sin()),
                lo: (1., 0.),
                lo_count: 0,
                hist: vec![Complex32::default(); 2 * n],
                hp: 0,
                phase: 0,
                demod: Demod::new(&aas),
                y: Vec::new(),
            });
        }
    }

    fn sec(&self) -> f64 {
        if self.rate > 0. {
            self.n_in as f64 / self.rate
        } else {
            0.
        }
    }

    fn feed(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let n = self.taps.len();
        let aas = self.aas.clone();
        let mut pkts = std::mem::take(&mut self.pkts);
        let mut got: Vec<(i32, Packet)> = Vec::new();
        for c in &mut self.chans {
            c.y.clear();
            for &v in x {
                let v = crate::util::finite(v);
                let (lr, li) = c.lo;
                let m = Complex32::new(
                    (v.re as f64 * lr - v.im as f64 * li) as f32,
                    (v.re as f64 * li + v.im as f64 * lr) as f32,
                );
                c.lo = (lr * c.step.0 - li * c.step.1, lr * c.step.1 + li * c.step.0);
                c.lo_count += 1;
                if c.lo_count >= 1024 {
                    let a = (c.lo.0 * c.lo.0 + c.lo.1 * c.lo.1).sqrt();
                    c.lo = if a > 0. {
                        (c.lo.0 / a, c.lo.1 / a)
                    } else {
                        (1., 0.)
                    };
                    c.lo_count = 0;
                }
                c.hist[c.hp] = m;
                c.hist[c.hp + n] = m;
                c.hp = if c.hp + 1 == n { 0 } else { c.hp + 1 };
                c.phase += 1;
                if c.phase == self.decim {
                    c.phase = 0;
                    let w = &c.hist[c.hp..c.hp + n];
                    let mut s = Complex32::default();
                    for (t, &h) in self.taps.iter().zip(w) {
                        s += h * *t;
                    }
                    c.y.push(s);
                }
            }
            let idx = c.idx;
            pkts.clear();
            let y = std::mem::take(&mut c.y);
            c.demod.process(
                &y,
                &mut |b| {
                    let crc = aas.get(b.aa_idx)?.crc;
                    validate_with(b, &[idx], crc, |p| parse_ext(p).is_some())
                },
                &mut pkts,
            );
            c.y = y;
            got.extend(pkts.drain(..).map(|p| (idx, p)));
        }
        self.pkts = pkts;
        self.n_in += x.len() as u64;
        got.sort_by_key(|g| g.1.at);
        for (ch, p) in got {
            self.handle(ch, &p, out);
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        out.tables.push(TableOut {
            key: "auracast_broadcasts".into(),
            title: "Auracast broadcasts".into(),
            columns: [
                "Address",
                "SID",
                "Name",
                "Broadcast ID",
                "Public",
                "Encrypted",
                "Quality",
                "Program",
                "Language",
                "Codec",
                "BIS",
                "Delay ms",
                "Sync ms",
                "BIGInfo",
                "Audio",
                "Level",
                "Channel",
                "Announcements",
                "Periodic",
                "First s",
                "Last s",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .table
                .iter()
                .map(|b| {
                    vec![
                        b.address.clone(),
                        b.sid.to_string(),
                        b.name.clone(),
                        b.broadcast_id
                            .map(|i| format!("{i:06X}"))
                            .unwrap_or_default(),
                        if b.public { "yes" } else { "" }.into(),
                        if b.encrypted || b.big_encrypted {
                            "yes"
                        } else {
                            ""
                        }
                        .into(),
                        b.quality().into(),
                        b.program.clone(),
                        b.language.clone(),
                        b.codec(),
                        b.base
                            .as_ref()
                            .map(|x| x.num_bis().to_string())
                            .unwrap_or_default(),
                        b.base
                            .as_ref()
                            .map(|x| format!("{:.1}", x.presentation_delay_us as f64 / 1000.))
                            .unwrap_or_default(),
                        b.sync
                            .map(|s| format!("{:.2}", s.interval_ms()))
                            .unwrap_or_default(),
                        match (&b.big_info, b.big_encrypted) {
                            (Some(_), true) => "encrypted".into(),
                            (Some(_), false) => "yes".into(),
                            _ => String::new(),
                        },
                        b.audio_status().into(),
                        format!("{:.1}", b.rssi),
                        b.channel.to_string(),
                        b.announcements.to_string(),
                        b.periodics.to_string(),
                        format!("{:.1}", b.first),
                        format!("{:.1}", b.last),
                    ]
                })
                .collect(),
        });
        let mut rows = vec![
            vec!["Extended PDUs".to_string(), self.good.to_string()],
            vec!["Channels listened".into(), self.chans.len().to_string()],
        ];
        let bad: u64 = self.chans.iter().map(|c| c.demod.bad).sum();
        rows.push(vec!["CRC failed".into(), bad.to_string()]);
        out.tables.push(TableOut {
            key: "auracast_stats".into(),
            title: "Auracast packets".into(),
            columns: ["Counter", "Value"].map(String::from).to_vec(),
            rows,
        });
    }
}

impl Receiver for AuracastReceiver {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.level = crate::util::power_db(&iq[..iq.len().min(4096)]);
        for x in iq.chunks(4096) {
            self.feed(x, out);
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
            snr_db: (self.good > 0).then_some(self.snr_avg),
            text: if self.chans.is_empty() {
                "the sample rate must be a multiple of 4 MHz, 8 MHz or more".into()
            } else if self.table.is_empty() {
                format!("no broadcast yet ({} channels)", self.chans.len())
            } else {
                format!(
                    "{} broadcast{} on {} channels",
                    self.table.len(),
                    if self.table.len() == 1 { "" } else { "s" },
                    self.chans.len()
                )
            },
            decodes: self.good,
        }
    }
    fn reset(&mut self) {
        self.aas.truncate(1);
        for (i, b) in self.table.iter().enumerate() {
            if let Some(s) = b.sync
                && !self.aas.iter().any(|a| a.aa == s.aa)
            {
                self.aas.push(SyncAddr {
                    aa: s.aa,
                    crc: s.crc_init,
                    bc: Some(i),
                });
            }
        }
        self.init();
        self.next_table = 0.25;
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        let c = if center > 0. && c.is_finite() {
            c
        } else {
            super::CENTER
        };
        if (c - self.center).abs() > 1. {
            self.center = c;
            self.reset();
        }
    }
}
