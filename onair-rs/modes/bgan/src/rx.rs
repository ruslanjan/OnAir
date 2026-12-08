// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The BGAN receiver: finds every carrier of a wide capture, gives each a channel and a demodulator at
//! the symbol rate its width suggests, and tells a GMR-2 class (IsatPhone type) carrier by its spectrum
//! lines. Output: the carrier table, the primary bearers announced, the signalling of each carrier and
//! one decode per broadcast PDU (repeats are held back).

use crate::demod::BearerDemod;
use crate::detect::{CarrierDetector, DetectorConfig};
use crate::phy::{BEARERS, subtype_name};
use crate::sig::{
    CarrierSig, describe_beam_type, describe_satellite, fbearer_type_name, return_bearer_type_name,
};
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_dsp::{Mixer, Resampler};
use rustfft::FftPlanner;
use std::collections::{BTreeMap, HashMap};

/// The symbol rates a carrier of this occupied width can be, widest evidence first.
fn rates_for_width(w: f64) -> Vec<i32> {
    if w > 6000.0 && w < 16000.0 {
        vec![8400]
    } else if (24000.0..62000.0).contains(&w) {
        vec![33600]
    } else if (62000.0..130000.0).contains(&w) {
        vec![84000]
    } else if (130000.0..=225000.0).contains(&w) {
        vec![168000, 151200]
    } else {
        Vec::new()
    }
}

/// The lines of filtered OQPSK in the squared signal at +-Rs/2 around twice the carrier: GMR-2 (135.4167 ksym/s).
fn gmr2_lines(x: &[Complex32], fs: f64) -> bool {
    let mut n = 1usize << 13;
    while n > x.len() && n > 256 {
        n >>= 1;
    }
    if n < 2048 || fs < 2.1 * 135_416.7 || x.len() < n {
        return false;
    }
    let tail = &x[x.len() - n..];
    let mut s: Vec<Complex32> = tail
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let w = 0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / (n - 1) as f64).cos();
            v * v * w as f32
        })
        .collect();
    FftPlanner::new().plan_fft_forward(n).process(&mut s);
    let m: Vec<f32> = s.iter().map(|v| v.norm_sqr()).collect();
    if m.iter().any(|v| !v.is_finite()) {
        return false;
    }
    let mut tmp = m.clone();
    tmp.select_nth_unstable_by(n / 2, |a, b| a.total_cmp(b));
    let med = tmp[n / 2] + 1e-20;
    let sep1 = (135_416.67 / (fs / n as f64)).round() as i64;
    let tol = ((600.0 / (fs / n as f64)) as i64).max(2);
    let (mut best, mut best_i) = (0f32, 0i64);
    for (i, &v) in m.iter().enumerate() {
        if v > best {
            best = v;
            best_i = i as i64;
        }
    }
    if best < 14.0 * med {
        return false;
    }
    let nn = n as i64;
    for sep in [sep1, 2 * sep1] {
        for d in [sep, -sep] {
            for e in -tol..=tol {
                let j = ((best_i + d + e) % nn + nn) % nn;
                if m[j as usize] > 5.0 * med {
                    return true;
                }
            }
        }
    }
    false
}

/// One row of the carrier table.
#[derive(Clone, Debug, Default)]
pub struct CarrierRow {
    pub id: i32,
    /// Absolute, 0 when the radio frequency is not known.
    pub freq_hz: f64,
    pub offset_hz: f64,
    pub width_hz: f64,
    pub snr_db: f32,
    /// 0 not identified, 1 BGAN forward bearer, 2 GMR-2 class carrier.
    pub kind: i32,
    /// 0 searching, 1 frame sync, 2 signalling decoded.
    pub state: i32,
    pub bearer: String,
    pub subtype: String,
    pub cfo_hz: f64,
    pub cn0_dbhz: f64,
    pub frames: u64,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
    pub load: f32,
    pub structure_only: bool,
    pub spot_beam: i32,
    pub beam_type: i32,
    pub plmn: String,
    pub satellite: String,
    pub sig: Option<CarrierSig>,
}

struct Chan {
    id: i32,
    offset_hz: f64,
    width_hz: f64,
    snr_db: f32,
    rates: Vec<i32>,
    rate_idx: usize,
    rate_since: f64,
    last_carrier: f64,
    mixer: Mixer,
    resampler: Resampler,
    out_rate: f64,
    demod: Option<BearerDemod>,
    tail: Vec<Complex32>,
    gmr_check_age: u32,
    gmr_votes: u32,
    gmr: bool,
    work: Vec<Complex32>,
    out: Vec<Complex32>,
}

impl Chan {
    fn new(
        id: i32,
        rate: f64,
        offset_hz: f64,
        width_hz: f64,
        snr_db: f32,
        rates: Vec<i32>,
        now: f64,
    ) -> Self {
        // the rate stays at 2 bandwidths or more, a power-of-two decimation (as the C++ channeliser)
        let bw = (width_hz * 1.25).max(6000.0);
        let mut d = 1.0;
        while rate / (2.0 * d) >= 2.0 * bw * (1.0 - 1e-9) {
            d *= 2.0;
        }
        let out_rate = rate / d;
        let mut c = Chan {
            id,
            offset_hz,
            width_hz,
            snr_db,
            rate_idx: 0,
            rate_since: now,
            last_carrier: now,
            mixer: Mixer::new(rate, -offset_hz),
            resampler: Resampler::with_passband(rate, out_rate, 0.7),
            out_rate,
            demod: None,
            tail: Vec::new(),
            gmr_check_age: 0,
            gmr_votes: 0,
            gmr: false,
            work: Vec::new(),
            out: Vec::new(),
            rates,
        };
        c.demod = BearerDemod::new(out_rate, c.rates[0]);
        c
    }
}

/// The Inmarsat BGAN receiver.
pub struct BganReceiver {
    rate: f64,
    center_hz: f64,
    max_carriers: usize,
    every_pdu: bool,
    decode_all: bool,
    det: CarrierDetector,
    chans: Vec<Chan>,
    archive: Vec<CarrierRow>,
    beams: BTreeMap<i32, (f64, String)>,
    recent: HashMap<(i32, String), f64>,
    next_publish: f64,
    decodes: u64,
    status_text: String,
    locked: bool,
    best_snr: Option<f32>,
}

impl BganReceiver {
    pub fn new() -> Self {
        let rate = crate::RATE;
        BganReceiver {
            rate,
            center_hz: 0.0,
            max_carriers: 8,
            every_pdu: false,
            decode_all: true,
            det: CarrierDetector::new(DetectorConfig {
                rate,
                bin_hz: 500.0,
                search_sec: 1.0,
                slices: 32,
                threshold_db: 3.0,
                hold_sec: 8.0,
                dc_exclude_hz: 3000.0,
                edge_fraction: 0.48,
                max_width_hz: 260_000.0,
            }),
            chans: Vec::new(),
            archive: Vec::new(),
            beams: BTreeMap::new(),
            recent: HashMap::new(),
            next_publish: 0.5,
            decodes: 0,
            status_text: "searching".into(),
            locked: false,
            best_snr: None,
        }
    }

    /// The carrier table as rows (live channels and earlier ones), by frequency.
    pub fn rows(&self) -> Vec<CarrierRow> {
        let mut rows = self.archive.clone();
        for c in &self.chans {
            let r = self.row_for(c);
            match rows
                .iter_mut()
                .find(|a| r.freq_hz != 0.0 && (a.freq_hz - r.freq_hz).abs() < 3000.0)
            {
                Some(a) => *a = r,
                None => rows.push(r),
            }
        }
        rows.sort_by(|a, b| {
            a.freq_hz
                .total_cmp(&b.freq_hz)
                .then(a.offset_hz.total_cmp(&b.offset_hz))
        });
        rows
    }

    fn row_for(&self, c: &Chan) -> CarrierRow {
        let mut r = CarrierRow {
            id: c.id,
            offset_hz: c.offset_hz,
            width_hz: c.width_hz,
            freq_hz: if self.center_hz != 0.0 {
                self.center_hz + c.offset_hz
            } else {
                0.0
            },
            snr_db: c.snr_db,
            load: -1.0,
            spot_beam: -1,
            beam_type: -1,
            ..Default::default()
        };
        if let Some(d) = &c.demod {
            let st = d.status();
            r.state = st.state;
            if let Ok(b) = usize::try_from(st.bearer) {
                r.bearer = BEARERS[b].name.into();
            }
            if st.subtype >= 0 {
                r.subtype = subtype_name(st.subtype).into();
            }
            r.cfo_hz = st.cfo_hz;
            r.cn0_dbhz = st.cn0_dbhz;
            r.frames = st.frames;
            r.blocks_ok = st.blocks_ok;
            r.blocks_bad = st.blocks_bad;
            r.load = st.occupancy;
            r.structure_only = st.structure_only;
            r.kind = i32::from(st.state >= 1 && st.bearer >= 0);
            let s = &st.sig;
            r.spot_beam = if s.beam_spot >= 0 {
                s.beam_spot
            } else {
                s.spot_beam
            };
            r.beam_type = s.beam_type;
            if let Some(p) = s.plmns.first() {
                r.plmn = p.text();
            }
            if let Some(sat) = s.sats.first() {
                r.satellite = describe_satellite(sat.lon_deg);
            }
            if s.have_bb {
                r.sig = Some(s.clone());
            }
        }
        if r.kind == 0 && c.gmr {
            r.kind = 2;
            r.bearer = "GMR-2 class (IsatPhone type)".into();
        }
        r
    }

    fn archive_row(&mut self, r: CarrierRow) {
        if let Some(a) = self
            .archive
            .iter_mut()
            .find(|a| r.freq_hz != 0.0 && (a.freq_hz - r.freq_hz).abs() < 3000.0)
        {
            if r.state >= a.state {
                *a = r;
            }
            return;
        }
        self.archive.push(r);
        if self.archive.len() > 300 {
            self.archive.remove(0);
        }
    }

    /// After a search: follow the carriers, open channels for new ones, close the gone ones.
    fn plan(&mut self) {
        let now = self.det.now();
        let groups = self.groups();
        for c in &mut self.chans {
            for g in &groups {
                if (g.0 - c.offset_hz).abs() < 0.5 * g.1 + 2000.0 {
                    if g.1 > c.width_hz {
                        c.width_hz = g.1;
                    }
                    c.snr_db = g.2;
                    c.last_carrier = now;
                }
            }
        }
        let mut i = 0;
        while i < self.chans.len() {
            if now - self.chans[i].last_carrier > 20.0 {
                let c = self.chans.remove(i);
                let r = self.row_for(&c);
                self.archive_row(r);
            } else {
                i += 1;
            }
        }
        for &(off, w, snr, id) in &groups {
            if self.chans.len() >= self.max_carriers {
                break;
            }
            if self
                .chans
                .iter()
                .any(|c| (c.offset_hz - off).abs() < 0.5 * w + 2000.0)
            {
                continue;
            }
            let rates = rates_for_width(w);
            if rates.is_empty() {
                continue;
            }
            let mut c = Chan::new(id, self.rate, off, w, snr, rates, now);
            if let Some(d) = &mut c.demod {
                d.set_decode_all(self.decode_all);
            }
            self.chans.push(c);
        }
        // a wide carrier that has not locked on one rate: try the other one
        for c in &mut self.chans {
            if c.rates.len() < 2 || c.demod.as_ref().is_some_and(|d| d.status().state != 0) {
                continue;
            }
            if now - c.rate_since > 4.0 {
                c.rate_idx = (c.rate_idx + 1) % c.rates.len();
                c.rate_since = now;
                c.demod = BearerDemod::new(c.out_rate, c.rates[c.rate_idx]);
                if let Some(d) = &mut c.demod {
                    d.set_decode_all(self.decode_all);
                }
            }
        }
    }

    /// One carrier can show as several regions (the DC gap of the detector, dips in a wide flat carrier):
    /// regions that nearly touch are one. Returns (offset, width, snr, id).
    fn groups(&self) -> Vec<(f64, f64, f32, i32)> {
        let mut v: Vec<_> = self.det.carriers().iter().filter(|c| c.confirmed).collect();
        v.sort_by(|a, b| a.offset_hz.total_cmp(&b.offset_hz));
        let lo_of = |c: &crate::detect::DetectedCarrier| c.offset_hz - c.width_hz / 2.0;
        let hi_of = |c: &crate::detect::DetectedCarrier| c.offset_hz + c.width_hz / 2.0;
        let mut out = Vec::new();
        let mut i = 0;
        while i < v.len() {
            // a chain of pieces that together look like one wide carrier
            let (lo, mut hi) = (lo_of(v[i]), hi_of(v[i]));
            let mut best = i;
            let mut j = i + 1;
            while j < v.len() {
                let (l2, h2) = (lo_of(v[j]), hi_of(v[j]));
                if l2 - hi >= 30000.0 || h2 - lo > 225_000.0 {
                    break;
                }
                hi = hi.max(h2);
                if hi - lo >= 130_000.0 {
                    best = j;
                }
                j += 1;
            }
            let mut last = i;
            if best > i {
                last = best;
            } else {
                // otherwise only regions that nearly touch are one
                while last + 1 < v.len() {
                    let gap = lo_of(v[last + 1]) - hi_of(v[last]);
                    let span = hi_of(v[last + 1]) - lo_of(v[i]);
                    if gap >= 5000.0 || span > 235_000.0 {
                        break;
                    }
                    last += 1;
                }
            }
            let (mut left, mut right, mut snr) = (lo_of(v[i]), hi_of(v[i]), v[i].snr_db);
            for c in &v[i..=last] {
                left = left.min(lo_of(c));
                right = right.max(hi_of(c));
                snr = snr.max(c.snr_db);
            }
            out.push((0.5 * (left + right), right - left, snr, v[i].id));
            i = last + 1;
        }
        out
    }

    fn channelize(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let center = self.center_hz;
        let now = self.det.now();
        for c in &mut self.chans {
            c.work.clear();
            c.work.extend_from_slice(x);
            c.mixer.process_in_place(&mut c.work);
            let mut o = std::mem::take(&mut c.out);
            c.resampler.process(&c.work, &mut o);
            let Some(d) = c.demod.as_mut() else {
                c.out = o;
                continue;
            };
            d.feed(&o);
            let searching = d.status().state == 0;
            if c.rates.len() >= 2 && searching {
                c.tail.extend_from_slice(&o);
                if c.tail.len() > 40000 {
                    c.tail.drain(..c.tail.len() - 16384);
                }
            }
            c.out = o;
            let lines = d.take_lines();
            for l in lines {
                // hold back a repeat of the same content (the frame number aside) for 30 s
                let key_text: String = strip_frame(&l);
                let key = (c.id, key_text);
                if !self.every_pdu && self.recent.get(&key).is_some_and(|&t| now - t < 30.0) {
                    continue;
                }
                self.recent.insert(key, now);
                let mut dec = Decode::new(crate::ID, l.clone());
                if center != 0.0 {
                    dec = dec.field("MHz", format!("{:.4}", (center + c.offset_hz) / 1e6));
                } else {
                    dec = dec.field("offset Hz", format!("{:.0}", c.offset_hz));
                }
                let st = d.status();
                if let Ok(b) = usize::try_from(st.bearer) {
                    dec = dec.field("bearer", BEARERS[b].name);
                }
                let s = &st.sig;
                if s.rnc >= 0 {
                    dec = dec.field("RNC", s.rnc);
                }
                if s.spot_beam >= 0 {
                    dec = dec.field("spot", s.spot_beam);
                }
                if s.beam_type >= 0 {
                    dec = dec.field("beam", describe_beam_type(s.beam_type));
                }
                if let Some(p) = s.plmns.first() {
                    dec = dec.field("network", p.text());
                }
                if let Some(sat) = s.sats.first() {
                    dec = dec.field("satellite", describe_satellite(sat.lon_deg));
                }
                out.decodes.push(dec);
                self.decodes += 1;
            }
            if c.rates.len() >= 2 && searching && c.tail.len() >= 16384 {
                c.gmr_check_age += 1;
                if c.gmr_check_age >= 8 {
                    c.gmr_check_age = 0;
                    if gmr2_lines(&c.tail, c.out_rate) {
                        c.gmr_votes = (c.gmr_votes + 1).min(8);
                    } else {
                        c.gmr_votes = c.gmr_votes.saturating_sub(1);
                    }
                    c.gmr = c.gmr_votes >= 3;
                    c.tail.clear();
                }
            }
        }
        if self.recent.len() > 4096 {
            self.recent.retain(|_, t| now - *t < 30.0);
        }
    }

    fn publish(&mut self, out: &mut RxOutput) {
        let rows = self.rows();
        for c in &self.chans {
            if let Some(d) = &c.demod {
                for (spot, p) in &d.status().sig.primaries {
                    if self.beams.len() < 512 || self.beams.contains_key(spot) {
                        self.beams
                            .insert(*spot, (p.mhz, fbearer_type_name(p.fb_type).to_string()));
                    }
                }
            }
        }
        let (mut bearers, mut gmr) = (0, 0);
        let mut sats: Vec<String> = Vec::new();
        let mut nets: Vec<String> = Vec::new();
        let mut decoded = false;
        let (mut ok, mut bad) = (0u64, 0u64);
        for r in &rows {
            bearers += i32::from(r.kind == 1);
            gmr += i32::from(r.kind == 2);
            decoded |= r.state == 2;
            ok += r.blocks_ok;
            bad += r.blocks_bad;
            if !r.satellite.is_empty() && !sats.contains(&r.satellite) {
                sats.push(r.satellite.clone());
            }
            if !r.plmn.is_empty() && !nets.contains(&r.plmn) {
                nets.push(r.plmn.clone());
            }
        }
        self.locked = decoded;
        self.best_snr = rows.iter().map(|r| r.snr_db).reduce(f32::max);
        let mut text = format!("{} carriers, {} BGAN bearers", rows.len(), bearers);
        if gmr > 0 {
            text += &format!(", {gmr} GMR-2 class");
        }
        if !sats.is_empty() {
            text += &format!(", {}", sats.join(", "));
        }
        if !nets.is_empty() {
            text += &format!(", network {}", nets.join(", "));
        }
        text += &format!(", FEC blocks {ok} good / {bad} bad");
        self.status_text = text;

        let dash = |s: &str| {
            if s.is_empty() {
                "-".to_string()
            } else {
                s.to_string()
            }
        };
        let state_text = |s: i32| match s {
            2 => "decoded",
            1 => "frame sync",
            _ => "searching",
        };
        let freq = |r: &CarrierRow| {
            if r.freq_hz > 0.0 {
                format!("{:.4}", r.freq_hz / 1e6)
            } else {
                format!("{:+.1} kHz", r.offset_hz / 1e3)
            }
        };
        out.tables.push(TableOut {
            key: "carriers".into(),
            title: "BGAN carriers".into(),
            columns: [
                "MHz",
                "Bearer",
                "State",
                "C/N0",
                "Spot",
                "Beam",
                "Satellite",
                "Network",
                "Load",
            ]
            .map(String::from)
            .to_vec(),
            rows: rows
                .iter()
                .map(|r| {
                    vec![
                        freq(r),
                        match r.kind {
                            1 => format!("{} {}", r.bearer, r.subtype),
                            2 => r.bearer.clone(),
                            _ if r.structure_only => "frame structure only".into(),
                            _ => "not identified".into(),
                        },
                        state_text(r.state).into(),
                        if r.cn0_dbhz > 0.0 {
                            format!("{:.1}", r.cn0_dbhz)
                        } else {
                            "-".into()
                        },
                        if r.spot_beam >= 0 {
                            r.spot_beam.to_string()
                        } else {
                            "-".into()
                        },
                        match r.beam_type {
                            0 => "global".into(),
                            1 => "regional".into(),
                            2 => "narrow".into(),
                            _ => "-".into(),
                        },
                        dash(&r.satellite),
                        dash(&r.plmn),
                        if r.load >= 0.0 {
                            format!("{:.0}%", r.load * 100.0)
                        } else {
                            "-".into()
                        },
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "beams".into(),
            title: "Primary bearers announced".into(),
            columns: ["Spot", "MHz", "Bearer"].map(String::from).to_vec(),
            rows: self
                .beams
                .iter()
                .map(|(s, (mhz, b))| vec![s.to_string(), format!("{mhz:.4}"), b.clone()])
                .collect(),
        });
        out.tables.push(TableOut {
            key: "signalling".into(),
            title: "What each carrier broadcasts".into(),
            columns: [
                "MHz",
                "RNC",
                "BCT",
                "Frame",
                "Return MHz",
                "Return bearer",
                "Reserved slots",
                "Connections",
                "PDUs bcast/conn/addr/bad",
                "GPS time",
                "System information",
            ]
            .map(String::from)
            .to_vec(),
            rows: rows
                .iter()
                .filter_map(|r| r.sig.as_ref().map(|s| (r, s)))
                .map(|(r, s)| {
                    vec![
                        freq(r),
                        s.rnc.to_string(),
                        s.bct_id.to_string(),
                        s.frame_no.to_string(),
                        if s.return_mhz > 0.0 {
                            format!("{:.4}", s.return_mhz)
                        } else {
                            "-".into()
                        },
                        if s.return_bearer >= 0 {
                            return_bearer_type_name(s.return_bearer).into()
                        } else {
                            "-".into()
                        },
                        if s.sched_slots_sum > 0 {
                            format!("{}/{}", s.sched_reserved_sum, s.sched_slots_sum)
                        } else {
                            "-".into()
                        },
                        s.connections_listed.to_string(),
                        format!(
                            "{}/{}/{}/{}",
                            s.broadcast_pdus, s.connection_pdus, s.addressed_pdus, s.bad_pdus
                        ),
                        s.utc.map_or("-".into(), |u| {
                            format!(
                                "{:04}-{:02}-{:02} {:02}:{:02}:{:02}",
                                u[0], u[1], u[2], u[3], u[4], u[5]
                            )
                        }),
                        dash(&s.sys_info_index),
                    ]
                })
                .collect(),
        });
    }
}

/// The line without its frame number (a new frame number alone is not news).
fn strip_frame(l: &str) -> String {
    let mut out = Vec::new();
    let mut skip = false;
    for w in l.split(' ') {
        if skip {
            skip = false;
            continue;
        }
        if w == "frame" {
            skip = true;
            continue;
        }
        out.push(w);
    }
    out.join(" ")
}

impl Default for BganReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Receiver for BganReceiver {
    fn mode(&self) -> ModeId {
        crate::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            // segments end at the detector's search boundaries, so the plan is made at the same sample
            // whatever the block size
            let n = self.det.to_period_end().max(1).min(iq.len() - i);
            let seg = &iq[i..i + n];
            if self.det.feed(seg) {
                self.plan();
            }
            self.channelize(seg, out);
            i += n;
            if self.det.now() >= self.next_publish {
                self.next_publish = self.det.now() + 0.5;
                self.publish(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.locked,
            level_db: self.det.floor_db() as f32,
            snr_db: self.best_snr,
            text: self.status_text.clone(),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let chans = std::mem::take(&mut self.chans);
        for c in &chans {
            let r = self.row_for(c);
            self.archive_row(r);
        }
        self.det.reset();
        self.next_publish = 0.5;
        self.recent.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::int(
                "max_carriers",
                "Carriers demodulated at once",
                self.max_carriers as i64,
                1,
                16,
            ),
            Param::bool(
                "every_pdu",
                "Log every broadcast PDU (not only changes)",
                self.every_pdu,
            ),
            Param::bool(
                "decode_all",
                "Decode every FEC block (off: only the first of each frame)",
                self.decode_all,
            ),
            Param::text("clear", "Clear results (type yes)", ""),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Unsupported(format!("bad value \"{value}\" for {key}"));
        let parse_bool = |v: &str| match v {
            "true" | "1" | "on" | "yes" => Ok(true),
            "false" | "0" | "off" | "no" => Ok(false),
            _ => Err(bad()),
        };
        match key {
            "max_carriers" => {
                let n: usize = value.trim().parse().map_err(|_| bad())?;
                if !(1..=16).contains(&n) {
                    return Err(bad());
                }
                self.max_carriers = n;
                while self.chans.len() > n {
                    let c = self.chans.pop().expect("non-empty");
                    let r = self.row_for(&c);
                    self.archive_row(r);
                }
            }
            "every_pdu" => self.every_pdu = parse_bool(value)?,
            "decode_all" => {
                self.decode_all = parse_bool(value)?;
                for c in &mut self.chans {
                    if let Some(d) = &mut c.demod {
                        d.set_decode_all(self.decode_all);
                    }
                }
            }
            "clear" => {
                if value.trim() == "yes" {
                    self.archive.clear();
                    self.beams.clear();
                    self.recent.clear();
                    for c in &mut self.chans {
                        if let Some(d) = &mut c.demod {
                            d.reset();
                        }
                    }
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        self.center_hz = if f.is_finite() { f } else { 0.0 };
    }
}
