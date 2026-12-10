// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FLARM receiver (port of `core/src/flarm/flarm_rx.cpp`). Input: 800 ksps centred on 868.3 MHz, so 868.2 and 868.4 MHz lie at
//! -100 / +100 kHz. Each channel is mixed to 0 Hz and low-passed; a chip value is the energy at +50 kHz minus the energy at
//! -50 kHz over the last chip (8 samples), the noncoherent detector of orthogonal FSK. A pair of chips is a data bit (second
//! chip above the first = 1), so the carrier offset needs no threshold. The 32 sync bits are hunted at every phase and chip
//! parity; the best phase of a match collects 26 bytes; the CRC (with Chase decoding of the 6 weakest bits) and the V6 parity
//! decide. V6 packets are decrypted with the key of the packet time (64 s steps): the computer's clock at the first sample plus
//! the sample time, or the time set in the settings for a recording.
//!
//! Privacy: an aircraft counts only when a second packet of the same address agrees with the first; aircraft that set the
//! no-track or stealth flag (or an anonymous address) are only counted, through a salted hash in memory, never shown.

use super::proto::{self, V6};
use super::{ID, RATE};
use crate::util::{RefPos, clean, fmt_lat, fmt_lon, power_db};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::ComplexFir;
use std::collections::{HashMap, HashSet, VecDeque};
use std::hash::BuildHasher;

mod frames;

const SPS: usize = 8;
const RING: usize = 1024;
const DATA_CHIPS: i64 = (proto::FRAME_BYTES * 16) as i64;
const NOISE_BLOCK: usize = 16000;
const NOISE_BLOCKS: usize = 250;
const MAX_AIRCRAFT: usize = 500;
const MAX_HASHES: usize = 10_000;

#[derive(Clone, Copy, Debug, Default)]
struct Cand {
    p: usize,
    k0: i64,
    inv: bool,
    err: u32,
    score: f32,
}

struct Chan {
    /// e^(-j 2 pi f n / RATE) for the eight n of a period (f = -+100 kHz).
    lo: [Complex32; 8],
    lp: ComplexFir,
    n: i64,
    t1: [Complex32; SPS],
    t0: [Complex32; SPS],
    b1: Complex32,
    b0: Complex32,
    soft: Vec<[f32; RING]>,
    reg: [[u32; 2]; SPS],
    pw: Vec<f32>,
    pw_acc: f32,
    blk_sum: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    nf: Option<f64>,
    last_energy_n: i64,
    grp_open: bool,
    grp_n0: i64,
    best: Cand,
    jobs: VecDeque<Cand>,
    done_k0: VecDeque<i64>,
}

/// e^(j pi n / 8): 50 kHz at 800 ksps.
fn lo50(n: usize) -> Complex32 {
    let a = std::f64::consts::PI * n as f64 / 8.0;
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

impl Chan {
    fn new(idx: usize) -> Chan {
        let f = if idx == 1 { 100e3 } else { -100e3 };
        let lo = std::array::from_fn(|n| {
            let a = -std::f64::consts::TAU * f * n as f64 / RATE;
            Complex32::new(a.cos() as f32, a.sin() as f32)
        });
        Chan {
            lo,
            lp: ComplexFir::new(rusty_air_sdr_dsp::fir::lowpass_taps(0.15, 0.1)),
            n: 0,
            t1: [Complex32::default(); SPS],
            t0: [Complex32::default(); SPS],
            b1: Complex32::default(),
            b0: Complex32::default(),
            soft: vec![[0.0; RING]; SPS],
            reg: [[0; 2]; SPS],
            pw: vec![0.0; RING],
            pw_acc: 0.0,
            blk_sum: 0.0,
            blk_n: 0,
            blocks: VecDeque::new(),
            nf: None,
            last_energy_n: -1_000_000_000_000,
            grp_open: false,
            grp_n0: 0,
            best: Cand::default(),
            jobs: VecDeque::new(),
            done_k0: VecDeque::new(),
        }
    }
}

#[derive(Clone, Debug)]
struct Aircraft {
    p: V6,
    first: bool,
    channel: usize,
    level_db: f64,
    packets: u64,
    last_seen: f64,
    pos: Option<(f64, f64)>,
}

#[derive(Clone, Debug)]
struct Pending {
    t: f64,
    flagged: bool,
    ac_type: u8,
    lat19: u32,
    lon20: u32,
    /// The packet itself, only for one that is not flagged.
    p: Option<V6>,
    level: f64,
    ch: usize,
}

pub struct FlarmReceiver {
    ch: [Chan; 2],
    n_in: i64,
    unix_start: Option<f64>,
    unix_set: bool,
    reference: RefPos,
    expiry_s: f64,
    aircraft: HashMap<u32, Aircraft>,
    pending: HashMap<u64, Vec<Pending>>,
    private: HashSet<u64>,
    newer: HashSet<u64>,
    salt: std::collections::hash_map::RandomState,
    ok: u64,
    bad: u64,
    syncs: u64,
    newer_packets: u64,
    other_type: u64,
    private_packets: u64,
    level_ema: f32,
    level_init: bool,
    next_table: f64,
    table_dirty: bool,
}

impl Default for FlarmReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl FlarmReceiver {
    pub fn new() -> Self {
        FlarmReceiver {
            ch: [Chan::new(0), Chan::new(1)],
            n_in: 0,
            unix_start: None,
            unix_set: false,
            reference: RefPos(None),
            expiry_s: 60.0,
            aircraft: HashMap::new(),
            pending: HashMap::new(),
            private: HashSet::new(),
            newer: HashSet::new(),
            salt: std::collections::hash_map::RandomState::new(),
            ok: 0,
            bad: 0,
            syncs: 0,
            newer_packets: 0,
            other_type: 0,
            private_packets: 0,
            level_ema: 0.0,
            level_init: false,
            next_table: 1.0,
            table_dirty: false,
        }
    }

    /// Sets the unix time of the first sample (a recording, the tests); the computer's clock is then not used.
    pub fn set_unix_start(&mut self, t: f64) {
        self.unix_start = Some(t);
        self.unix_set = true;
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }

    fn unix_now(&self) -> f64 {
        self.unix_start.unwrap_or(0.0) + self.now()
    }

    fn hash_id(&self, id: u32) -> u64 {
        self.salt.hash_one(id)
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
        let mut v: Vec<(&u32, &Aircraft)> = self.aircraft.iter().collect();
        v.sort_by(|a, b| b.1.last_seen.total_cmp(&a.1.last_seen).then(a.0.cmp(b.0)));
        let rows = v
            .iter()
            .map(|(_, a)| {
                let (sp, tr, cl) = proto::unpack_velocity(&a.p);
                let (lat, lon, dist, brg) = match a.pos {
                    Some((la, lo)) => {
                        let (k, b) = self.reference.range(la, lo).unwrap_or_default();
                        (
                            format!("{la:.5}"),
                            format!("{lo:.5}"),
                            format!("{k:.1}"),
                            format!("{b:.0}"),
                        )
                    }
                    None => Default::default(),
                };
                vec![
                    format!("{:06X}", a.p.addr),
                    proto::addr_type_name(a.p.addr_type).to_string(),
                    proto::aircraft_type_name(a.p.aircraft_type).to_string(),
                    lat,
                    lon,
                    a.p.alt.to_string(),
                    format!("{:.0}", sp * 3.6),
                    format!("{tr:.0}"),
                    format!("{cl:.1}"),
                    dist,
                    brg,
                    if a.channel == 1 { "868.4" } else { "868.2" }.to_string(),
                    a.packets.to_string(),
                    format!("{:.1}", a.level_db),
                    format!("{:.0}", tn - a.last_seen),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "flarm_aircraft".into(),
            title: "FLARM aircraft".into(),
            columns: [
                "ID", "Addr", "Type", "Lat", "Lon", "Alt m", "km/h", "Track", "Climb", "Dist km",
                "Brg", "MHz", "Pkts", "dB", "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for FlarmReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.unix_start.is_none() && !iq.is_empty() {
            let wall = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs_f64())
                .unwrap_or(0.0);
            self.unix_start = Some(wall - self.now());
        }
        for &x in iq {
            let x = clean(x);
            self.step_chan(0, x, out);
            self.step_chan(1, x, out);
            self.n_in += 1;
            if self.now() >= self.next_table {
                self.next_table += 1.0;
                self.table(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let energy = self
            .ch
            .iter()
            .any(|c| c.n - c.last_energy_n < (5.0 * RATE) as i64);
        let nfs: Vec<f64> = self.ch.iter().filter_map(|c| c.nf).collect();
        let nf = if nfs.is_empty() {
            0.0
        } else {
            nfs.iter().sum::<f64>() / nfs.len() as f64
        };
        let with_pos = self.aircraft.values().filter(|a| a.pos.is_some()).count();
        let mut text = if !self.aircraft.is_empty() {
            format!(
                "{} aircraft ({with_pos} with position), {} packets",
                self.aircraft.len(),
                self.ok
            )
        } else if energy {
            "energy on a channel, no good packet lately".into()
        } else {
            "listening on 868.2 and 868.4 MHz".into()
        };
        if self.newer_packets > 0 {
            text += &format!(
                ", newer protocol {} packets from {} devices (not decoded)",
                self.newer_packets,
                self.newer.len()
            );
        }
        if !self.private.is_empty() {
            text += &format!(", {} aircraft asked not to be tracked", self.private.len());
        }
        if self.reference.0.is_none() && !self.aircraft.is_empty() {
            text += "; set the receiver position for positions";
        }
        RxStatus {
            locked: !self.aircraft.is_empty(),
            level_db: power_db(nf),
            snr_db: self.level_init.then_some(self.level_ema),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.ch = [Chan::new(0), Chan::new(1)];
        let t = self.now();
        for a in self.aircraft.values_mut() {
            a.last_seen -= t;
        }
        self.pending.clear();
        if self.unix_set {
            self.unix_start = self.unix_start.map(|u| u + t);
        } else {
            self.unix_start = None;
        }
        self.n_in = 0;
        self.next_table = 1.0;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            self.reference.param(),
            Param::text(
                "unix_start",
                "Unix time of the first sample (empty: the computer's clock; for recordings)",
                &if self.unix_set {
                    format!("{:.0}", self.unix_start.unwrap_or(0.0))
                } else {
                    String::new()
                },
            ),
            Param::int(
                "expiry",
                "Aircraft kept after the last packet (s)",
                self.expiry_s as i64,
                5,
                3600,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            RefPos::KEY => self.reference = RefPos::parse(value)?,
            "unix_start" => {
                let v = value.trim();
                if v.is_empty() {
                    self.unix_set = false;
                    self.unix_start = None;
                } else {
                    let t: f64 = v
                        .parse()
                        .ok()
                        .filter(|t: &f64| t.is_finite() && (0.0..4.0e9).contains(t))
                        .ok_or_else(|| Error::Format(format!("not a unix time: \"{v}\"")))?;
                    self.set_unix_start(t - self.now());
                }
            }
            "expiry" => {
                self.params()[2].kind.check(value)?;
                self.expiry_s = value.trim().parse::<f64>().unwrap_or(60.0);
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        self.table_dirty = true;
        Ok(())
    }
}
