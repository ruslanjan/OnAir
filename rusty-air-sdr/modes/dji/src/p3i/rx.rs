// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! PilotAware P3i receiver (port of `core/src/p3i/p3i_rx.cpp`). Input: 307.2 ksps (8 samples per bit) centred on 869.525 MHz.
//! Low-pass (+-28 kHz), FM discriminator, integrate over one bit at every sample position. The 32 bits "AA AA b4 2b" are hunted
//! at every phase (both polarities, up to 2 errors); the best phase of a group of matches reads the 31 bytes after the sync,
//! then the net ID, length, seed, CRC-8 and the payload's own checks decide. Frame facts: the public SoftRF source
//! (Linar Yusupov, GPL-3.0-or-later).

use super::proto;
use super::{ID, RATE};
use crate::util::{RefPos, clean, fmt_lat, fmt_lon, power_db};
use rusty_air_sdr_core::{
    Complex32, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::ComplexFir;
use std::collections::{HashMap, VecDeque};

const SPS: usize = 8;
const RING: usize = 4096;
const BITS: usize = proto::AFTER_SYNC * 8;
const PAT: u32 = 0xAAAA_B42B;
const TAPS: usize = 97;
const NOISE_BLOCK: usize = 4096;
const MAX_AIRCRAFT: usize = 500;

#[derive(Clone, Debug, Default)]
struct Aircraft {
    pkt: proto::Packet,
    level_db: f32,
    packets: u64,
    last_seen: f64,
}

pub struct P3iReceiver {
    lp: ComplexFir,
    prev: Complex32,
    n: i64,
    dring: [f32; SPS],
    s: f32,
    dsum: f32,
    d256: [f32; 256],
    rawring: Vec<f32>,
    mring: Vec<f32>,
    sring: Vec<f32>,
    pring: Vec<f32>,
    reg: [u32; SPS],
    grp_open: bool,
    grp_n0: i64,
    best_n: i64,
    best_err: u32,
    best_conf: f32,
    best_inv: bool,
    jobs: VecDeque<(i64, bool)>,
    inhibit_until: i64,
    blk_sum: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    nf: f64,
    // results
    reference: RefPos,
    expiry_s: f64,
    aircraft: HashMap<u32, Aircraft>,
    ok: u64,
    bad: u64,
    syncs: u64,
    level_ema: f32,
    level_init: bool,
    last_good: f64,
    last_sync: f64,
    next_table: f64,
    table_dirty: bool,
}

impl Default for P3iReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl P3iReceiver {
    pub fn new() -> Self {
        let fc = 28000.0 / RATE;
        let mut taps: Vec<f64> = (0..TAPS)
            .map(|i| {
                let m = i as f64 - (TAPS - 1) as f64 / 2.0;
                let s = if m == 0.0 {
                    2.0 * fc
                } else {
                    (std::f64::consts::TAU * fc * m).sin() / (std::f64::consts::PI * m)
                };
                s * (0.54 - 0.46 * (std::f64::consts::TAU * i as f64 / (TAPS - 1) as f64).cos())
            })
            .collect();
        let sum: f64 = taps.iter().sum();
        taps.iter_mut().for_each(|t| *t /= sum);
        P3iReceiver {
            lp: ComplexFir::new(taps.iter().map(|&t| t as f32).collect()),
            prev: Complex32::new(1.0, 0.0),
            n: 0,
            dring: [0.0; SPS],
            s: 0.0,
            dsum: 0.0,
            d256: [0.0; 256],
            rawring: vec![0.0; RING],
            mring: vec![0.0; RING],
            sring: vec![0.0; RING],
            pring: vec![0.0; RING],
            reg: [0; SPS],
            grp_open: false,
            grp_n0: 0,
            best_n: 0,
            best_err: 99,
            best_conf: 0.0,
            best_inv: false,
            jobs: VecDeque::new(),
            inhibit_until: 0,
            blk_sum: 0.0,
            blk_n: 0,
            blocks: VecDeque::new(),
            nf: 0.0,
            reference: RefPos(None),
            expiry_s: 120.0,
            aircraft: HashMap::new(),
            ok: 0,
            bad: 0,
            syncs: 0,
            level_ema: 0.0,
            level_init: false,
            last_good: -1e9,
            last_sync: -1e9,
            next_table: 1.0,
            table_dirty: false,
        }
    }

    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }

    fn on_frame(&mut self, end_n: i64, inv: bool, out: &mut RxOutput) {
        let m = RING as i64 - 1;
        let mut f = [0u8; proto::AFTER_SYNC];
        let off = self.mring[(end_n & m) as usize];
        for k in 0..BITS {
            let q = ((end_n + (SPS * (k + 1)) as i64) & m) as usize;
            if (self.rawring[q] - off > 0.0) != inv {
                f[k >> 3] |= 0x80 >> (k & 7);
            }
        }
        let (a, b) = (end_n - 127, end_n + (SPS * BITS) as i64);
        let pw: f64 = (a..=b)
            .map(|i| f64::from(self.pring[(i & m) as usize]))
            .sum::<f64>()
            / (b - a + 1) as f64;
        let tn = self.now();
        self.syncs += 1;
        self.last_sync = tn;
        let Some(p) = proto::parse_frame(&f) else {
            self.bad += 1;
            return;
        };
        self.ok += 1;
        self.last_good = tn;
        let lvl = if self.nf > 0.0 {
            (10.0 * (pw.max(1e-12) / self.nf).log10()) as f32
        } else {
            0.0
        };
        self.level_ema = if self.level_init {
            self.level_ema * 0.8 + lvl * 0.2
        } else {
            lvl
        };
        self.level_init = true;
        if self.aircraft.len() >= MAX_AIRCRAFT
            && !self.aircraft.contains_key(&p.icao)
            && let Some(old) = self
                .aircraft
                .iter()
                .min_by(|x, y| x.1.last_seen.total_cmp(&y.1.last_seen))
                .map(|x| *x.0)
        {
            self.aircraft.remove(&old);
        }
        let a = self.aircraft.entry(p.icao).or_default();
        a.pkt = p.clone();
        a.level_db = lvl;
        a.packets += 1;
        a.last_seen = tn;
        self.table_dirty = true;
        let mut d = Decode::new(
            ID,
            format!(
                "P3i {:06X} {} {} {} m {} kt {} deg",
                p.icao,
                fmt_lat(p.lat),
                fmt_lon(p.lon),
                p.alt_m,
                p.speed_kt,
                p.track_deg
            ),
        )
        .field("icao", format!("{:06X}", p.icao))
        .field("lat", format!("{:.5}", p.lat))
        .field("lon", format!("{:.5}", p.lon))
        .field("altitude_m", p.alt_m)
        .field("speed_kt", p.speed_kt)
        .field("track_deg", p.track_deg)
        .field("aircraft_type", format!("0x{:02X}", p.ac_type))
        .field("level_db", format!("{lvl:.1}"));
        if let Some((km, br)) = self.reference.range(p.lat, p.lon) {
            d = d
                .field("distance_km", format!("{km:.1}"))
                .field("bearing_deg", format!("{br:.0}"));
        }
        out.decodes.push(d.at(p.lat, p.lon));
    }

    fn step(&mut self, x: Complex32, out: &mut RxOutput) {
        let m = RING as i64 - 1;
        let acc = self.lp.process_sample(x);
        let pw = acc.norm_sqr();
        let z = acc * self.prev.conj();
        self.prev = acc;
        let d = z.im.atan2(z.re);
        let p = (self.n & (SPS as i64 - 1)) as usize;
        self.s += d - self.dring[p];
        self.dring[p] = d;
        // DC (carrier offset) from the last 32 bits, which the preamble and sync word keep balanced
        let q = (self.n & 255) as usize;
        self.dsum += d - self.d256[q];
        self.d256[q] = d;
        if self.n & 0xFFFF == 0 {
            // the running sums again from scratch now and then (float drift)
            self.s = self.dring.iter().sum();
            self.dsum = self.d256.iter().sum();
        }
        let off = self.dsum * SPS as f32 / 256.0;
        let v = self.s - off;
        let r = (self.n & m) as usize;
        self.rawring[r] = self.s;
        self.mring[r] = off;
        self.sring[r] = v;
        self.pring[r] = pw;
        self.blk_sum += f64::from(pw);
        self.blk_n += 1;
        if self.blk_n >= NOISE_BLOCK {
            self.blocks.push_back(self.blk_sum / self.blk_n as f64);
            self.blk_sum = 0.0;
            self.blk_n = 0;
            if self.blocks.len() > 64 {
                self.blocks.pop_front();
            }
            self.nf = self.blocks.iter().cloned().fold(f64::INFINITY, f64::min);
        }
        let reg = &mut self.reg[p];
        *reg = (*reg << 1) | u32::from(v > 0.0);
        let reg = *reg;
        if self.n >= self.inhibit_until && self.n > 64 {
            let (e0, e1) = ((reg ^ PAT).count_ones(), (reg ^ !PAT).count_ones());
            let e = e0.min(e1);
            if e <= 2 {
                let conf: f32 = (0..32)
                    .map(|k| self.sring[((self.n - (SPS * k) as i64) & m) as usize].abs())
                    .sum();
                if !self.grp_open {
                    self.grp_open = true;
                    self.grp_n0 = self.n;
                    self.best_err = 99;
                    self.best_conf = 0.0;
                }
                if e < self.best_err || (e == self.best_err && conf > self.best_conf) {
                    self.best_err = e;
                    self.best_conf = conf;
                    self.best_n = self.n;
                    self.best_inv = e1 < e0;
                }
            }
        }
        if self.grp_open && self.n >= self.grp_n0 + SPS as i64 {
            self.grp_open = false;
            self.jobs.push_back((self.best_n, self.best_inv));
            self.inhibit_until = self.best_n + (SPS * BITS) as i64;
        }
        while let Some(&(end_n, inv)) = self.jobs.front() {
            if self.n < end_n + (SPS * BITS) as i64 {
                break;
            }
            self.jobs.pop_front();
            self.on_frame(end_n, inv, out);
        }
        self.n += 1;
    }

    fn table(&mut self, out: &mut RxOutput) {
        let tn = self.now();
        let before = self.aircraft.len();
        let exp = self.expiry_s;
        self.aircraft.retain(|_, a| tn - a.last_seen <= exp);
        if !self.table_dirty && before == self.aircraft.len() {
            return;
        }
        self.table_dirty = false;
        let mut v: Vec<&Aircraft> = self.aircraft.values().collect();
        v.sort_by(|a, b| b.last_seen.total_cmp(&a.last_seen));
        let rows = v
            .iter()
            .map(|a| {
                let p = &a.pkt;
                let (dist, brg) = match self.reference.range(p.lat, p.lon) {
                    Some((k, b)) => (format!("{k:.1}"), format!("{b:.0}")),
                    None => (String::new(), String::new()),
                };
                vec![
                    format!("{:06X}", p.icao),
                    format!("0x{:02X}", p.ac_type),
                    format!("{:.5}", p.lat),
                    format!("{:.5}", p.lon),
                    p.alt_m.to_string(),
                    p.speed_kt.to_string(),
                    p.track_deg.to_string(),
                    dist,
                    brg,
                    a.packets.to_string(),
                    format!("{:.1}", a.level_db),
                    format!("{:.0}", tn - a.last_seen),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "p3i_aircraft".into(),
            title: "PilotAware P3i aircraft".into(),
            columns: [
                "ICAO", "Type", "Lat", "Lon", "Alt m", "kt", "Track", "Dist km", "Brg", "Pkts",
                "dB", "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for P3iReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.step(clean(x), out);
            if self.now() >= self.next_table {
                self.next_table += 1.0;
                self.table(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let tn = self.now();
        let state = if tn - self.last_good < 5.0 {
            2
        } else if tn - self.last_sync < 5.0 {
            1
        } else {
            0
        };
        let text = if !self.aircraft.is_empty() {
            format!(
                "{} aircraft, {} packets ({} failed checks)",
                self.aircraft.len(),
                self.ok,
                self.bad
            )
        } else if state >= 1 {
            "signal, no packet yet".into()
        } else {
            "listening on 869.525 MHz".into()
        };
        RxStatus {
            locked: state == 2,
            level_db: power_db(self.nf),
            snr_db: self.level_init.then_some(self.level_ema),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        let keep = (
            self.reference,
            self.expiry_s,
            std::mem::take(&mut self.aircraft),
            self.ok,
            self.bad,
            self.syncs,
        );
        *self = P3iReceiver::new();
        (
            self.reference,
            self.expiry_s,
            self.aircraft,
            self.ok,
            self.bad,
            self.syncs,
        ) = keep;
        for a in self.aircraft.values_mut() {
            a.last_seen = 0.0;
        }
    }

    fn params(&self) -> Vec<Param> {
        vec![
            self.reference.param(),
            Param::int(
                "expiry",
                "Aircraft kept after the last packet (s)",
                self.expiry_s as i64,
                10,
                3600,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            RefPos::KEY => self.reference = RefPos::parse(value)?,
            "expiry" => {
                self.params()[1].kind.check(value)?;
                self.expiry_s = value.trim().parse::<f64>().unwrap_or(120.0);
            }
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        self.table_dirty = true;
        Ok(())
    }
}
