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
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_dsp::ComplexFir;
use std::collections::{HashMap, HashSet, VecDeque};
use std::hash::BuildHasher;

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
            lp: ComplexFir::new(onair_dsp::fir::lowpass_taps(0.15, 0.1)),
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

    fn on_frame(
        &mut self,
        chan: usize,
        f: &[u8; proto::FRAME_BYTES],
        level: f64,
        out: &mut RxOutput,
    ) {
        let typ = proto::packet_type(f);
        let id = proto::packet_addr(f);
        if typ == 2 {
            self.newer_packets += 1;
            if self.newer.len() < MAX_HASHES {
                self.newer.insert(self.hash_id(id));
            }
            return;
        }
        if typ != 0 {
            self.other_type += 1;
            return;
        }
        // the key needs the time (64 s steps); the neighbouring step near a boundary
        let ts0 = self.unix_now().max(0.0) as u32;
        let mut cands = vec![ts0];
        let frac = ts0 & 63;
        if frac >= 52 {
            cands.push(ts0.wrapping_add(64));
        }
        if frac < 12 {
            cands.push(ts0.wrapping_sub(64));
        }
        let d: Vec<V6> = cands
            .iter()
            .filter_map(|&ts| proto::decode_v6(f, ts).ok())
            .collect();
        if d.is_empty() {
            self.bad += 1;
            return;
        }
        // A wrong key still passes the parity half of the time, and garbage can set any flag: an aircraft counts only when a
        // second packet of the same address follows within a minute and agrees with the first (type, flags, rough position).
        let tn = self.now();
        let h = self.hash_id(id);
        let dmod = |a: u32, b: u32, m: u32| {
            let d = a.wrapping_sub(b) & m;
            d.min((m + 1) - d)
        };
        let near = |q: &V6, ac: u8, fl: bool, la: u32, lo: u32| {
            q.private() == fl
                && q.aircraft_type == ac
                && dmod(la, q.lat19, 0x7FFFF) < 4000
                && dmod(lo, q.lon20, 0xFFFFF) < 4000
        };
        if let Some(a) = self.aircraft.get(&id) {
            let (ac, la, lo) = (a.p.aircraft_type, a.p.lat19, a.p.lon20);
            if let Some(q) = d
                .iter()
                .find(|q| !q.private() && near(q, ac, false, la, lo))
            {
                let q = q.clone();
                self.apply(q, tn, chan, level, out);
                return;
            }
        }
        if self.private.contains(&h) {
            if d.iter().any(|q| q.private()) {
                self.private_packets += 1;
            }
            return;
        }
        self.pending
            .retain(|_, v| v.first().is_some_and(|p| tn - p.t <= 60.0));
        if let Some(pv) = self.pending.get(&h) {
            let hit = d.iter().find_map(|q| {
                pv.iter()
                    .find(|pd| near(q, pd.ac_type, pd.flagged, pd.lat19, pd.lon20))
                    .map(|pd| (q.clone(), pd.clone()))
            });
            if let Some((q, first)) = hit {
                self.pending.remove(&h);
                if q.private() {
                    self.private_packets += 2;
                    if self.private.len() < MAX_HASHES {
                        self.private.insert(h);
                    }
                    return;
                }
                if let Some(fp) = first.p {
                    self.apply(fp, first.t, first.ch, first.level, out);
                }
                self.apply(q, tn, chan, level, out);
                return;
            }
        }
        if self.pending.len() >= MAX_HASHES {
            self.pending.clear();
        }
        let v = d
            .into_iter()
            .map(|q| Pending {
                t: tn,
                flagged: q.private(),
                ac_type: q.aircraft_type,
                lat19: q.lat19,
                lon20: q.lon20,
                level,
                ch: chan,
                p: (!q.private()).then_some(q),
            })
            .collect();
        self.pending.insert(h, v);
    }

    fn apply(&mut self, p: V6, tnow: f64, chan: usize, level: f64, out: &mut RxOutput) {
        self.ok += 1;
        if self.aircraft.len() >= MAX_AIRCRAFT
            && !self.aircraft.contains_key(&p.addr)
            && let Some(old) = self
                .aircraft
                .iter()
                .min_by(|x, y| x.1.last_seen.total_cmp(&y.1.last_seen))
                .map(|x| *x.0)
        {
            self.aircraft.remove(&old);
        }
        let pos = self.reference.0.and_then(|(rl, ro)| {
            let (la, lo) = proto::unpack_position(p.lat19, p.lon20, rl, ro);
            // farther away is an alias of the 19 / 20 bit position, not an aircraft
            let (km, br) = crate::util::great_circle(rl, ro, la, lo);
            (km < 600.0).then_some((la, lo, km, br))
        });
        let a = self.aircraft.entry(p.addr).or_insert(Aircraft {
            p: p.clone(),
            first: true,
            channel: chan,
            level_db: level,
            packets: 0,
            last_seen: tnow,
            pos: None,
        });
        a.first = a.packets == 0;
        a.p = p.clone();
        a.channel = chan;
        a.level_db = level;
        a.packets += 1;
        a.last_seen = a.last_seen.max(tnow);
        a.pos = pos.map(|x| (x.0, x.1));
        self.table_dirty = true;
        self.level_ema = if self.level_init {
            0.9 * self.level_ema + 0.1 * level as f32
        } else {
            level as f32
        };
        self.level_init = true;
        let (sp, tr, cl) = proto::unpack_velocity(&p);
        let mut s = format!(
            "FLARM {:06X} {} {} m {:.0} km/h {:.0} deg {:+.1} m/s",
            p.addr,
            proto::aircraft_type_name(p.aircraft_type),
            p.alt,
            sp * 3.6,
            tr,
            cl
        );
        if let Some((la, lo, _, _)) = pos {
            s = format!("{s} {} {}", fmt_lat(la), fmt_lon(lo));
        }
        let mut d = Decode::new(ID, s)
            .field("id", format!("{:06X}", p.addr))
            .field("address_type", proto::addr_type_name(p.addr_type))
            .field("aircraft_type", proto::aircraft_type_name(p.aircraft_type))
            .field("altitude_m", p.alt)
            .field("speed_kmh", format!("{:.0}", sp * 3.6))
            .field("track_deg", format!("{tr:.0}"))
            .field("climb_ms", format!("{cl:.1}"))
            .field("airborne", p.airborne)
            .field("channel_mhz", if chan == 1 { "868.4" } else { "868.2" })
            .field("level_db", format!("{level:.1}"));
        if let Some((la, lo, km, br)) = pos {
            d = d
                .field("lat", format!("{la:.5}"))
                .field("lon", format!("{lo:.5}"))
                .field("distance_km", format!("{km:.1}"))
                .field("bearing_deg", format!("{br:.0}"))
                .at(la, lo);
        }
        out.decodes.push(d);
    }

    fn try_job(&mut self, c: usize, cd: Cand, out: &mut RxOutput) {
        let m = RING as i64 - 1;
        let ch = &self.ch[c];
        let soft = &ch.soft[cd.p];
        let chip = |k: i64| soft[(k & m) as usize];
        let mut raw = [0u8; proto::FRAME_BYTES];
        let nb = (DATA_CHIPS / 2) as usize;
        for i in 0..nb {
            let (a, b) = (
                chip(cd.k0 + 1 + 2 * i as i64),
                chip(cd.k0 + 2 + 2 * i as i64),
            );
            let bit = u8::from(b > a) ^ u8::from(cd.inv);
            raw[i >> 3] = (raw[i >> 3] << 1) | bit;
        }
        let mut f = [0u8; proto::FRAME_BYTES];
        let mut ok = false;
        for pass in 0..2 {
            for i in 0..proto::FRAME_BYTES {
                f[i] = if pass == 1 { !raw[i] } else { raw[i] };
            }
            if proto::check_crc(&f) {
                ok = true;
                break;
            }
        }
        // Chase decoding: the 6 bits with the smallest chip difference are the likely errors; the 63 ways of flipping them are
        // tried in the order of their summed margins, the first the CRC accepts is taken. The V6 parity and the two-packet
        // agreement still stand behind it.
        if !ok {
            const L: usize = 6;
            let mut wi = [usize::MAX; L];
            let mut wr = [f32::INFINITY; L];
            for i in 0..nb {
                let r = (chip(cd.k0 + 2 + 2 * i as i64) - chip(cd.k0 + 1 + 2 * i as i64)).abs();
                if r.is_nan() || r >= wr[L - 1] {
                    continue;
                }
                let mut j = L - 1;
                while j > 0 && wr[j - 1] > r {
                    wr[j] = wr[j - 1];
                    wi[j] = wi[j - 1];
                    j -= 1;
                }
                wr[j] = r;
                wi[j] = i;
            }
            let mut order: Vec<usize> = (1..1 << L).collect();
            let cost =
                |mk: usize| -> f32 { (0..L).filter(|j| mk >> j & 1 != 0).map(|j| wr[j]).sum() };
            order.sort_by(|&x, &y| cost(x).total_cmp(&cost(y)));
            'outer: for &mk in &order {
                for pass in 0..2 {
                    for i in 0..proto::FRAME_BYTES {
                        f[i] = if pass == 1 { !raw[i] } else { raw[i] };
                    }
                    for j in 0..L {
                        if mk >> j & 1 != 0 && wi[j] != usize::MAX {
                            f[wi[j] >> 3] ^= 0x80 >> (wi[j] & 7);
                        }
                    }
                    if proto::check_crc(&f) {
                        ok = true;
                        break 'outer;
                    }
                }
            }
        }
        // level over the packet: chip powers of the sync and data, over the noise floor
        let k_end = cd.k0 + DATA_CHIPS;
        let mut pwr = 0.0f64;
        for k in cd.k0 - 31..=k_end {
            pwr += f64::from(ch.pw[(k & m) as usize]);
        }
        pwr /= ((k_end - cd.k0 + 32) * SPS as i64) as f64;
        let nf = ch.nf.unwrap_or(1e-12);
        let snr = 10.0 * ((pwr - nf).max(nf * 0.01) / nf).log10();
        if ok {
            self.on_frame(c, &f, snr, out);
        } else if cd.err <= 1 {
            self.bad += 1;
        }
    }

    fn step_chan(&mut self, c: usize, x: Complex32, out: &mut RxOutput) {
        let m = RING as i64 - 1;
        let ch = &mut self.ch[c];
        let s = ch.lp.process_sample(x * ch.lo[(ch.n & 7) as usize]);
        let p = (ch.n & 7) as usize;
        let k = ch.n >> 3;
        let pwr = s.norm_sqr();
        ch.pw_acc = if p == 0 { pwr } else { ch.pw_acc + pwr };
        if p == 7 {
            ch.pw[(k & m) as usize] = ch.pw_acc;
        }
        ch.blk_sum += f64::from(pwr);
        ch.blk_n += 1;
        if ch.blk_n >= NOISE_BLOCK {
            let mean = ch.blk_sum / ch.blk_n as f64;
            ch.blocks.push_back(mean);
            if ch.blocks.len() > NOISE_BLOCKS {
                ch.blocks.pop_front();
            }
            if ch.blocks.len() >= 3 {
                let mut v: Vec<f64> = ch.blocks.iter().copied().collect();
                v.sort_by(f64::total_cmp);
                ch.nf = Some((v[v.len() / 10] * 1.05).max(1e-12));
            }
            if ch.nf.is_some_and(|nf| mean > 1.6 * nf) {
                ch.last_energy_n = ch.n;
            }
            ch.blk_sum = 0.0;
            ch.blk_n = 0;
        }
        // chip value: energy at +50 kHz minus energy at -50 kHz over the last 8 samples
        let ph16 = (ch.n & 15) as usize;
        let n1 = s * lo50((16 - ph16) & 15);
        let n0 = s * lo50(ph16);
        ch.b1 += n1 - ch.t1[p];
        ch.b0 += n0 - ch.t0[p];
        ch.t1[p] = n1;
        ch.t0[p] = n0;
        if ch.n & 1023 == 0 {
            ch.b1 = ch.t1.iter().sum();
            ch.b0 = ch.t0.iter().sum();
        }
        let sv = ch.b1.norm_sqr() - ch.b0.norm_sqr();
        ch.soft[p][(k & m) as usize] = sv;
        let prev_chip = ch.soft[p][((k - 1) & m) as usize];
        let r = &mut ch.reg[p][(k & 1) as usize];
        *r = (*r << 1) | u32::from(sv > prev_chip);
        let e = (*r ^ proto::SYNC_WORD).count_ones();
        let ei = 32 - e;
        if ch.n > 400 && (e <= 2 || ei <= 2) && !ch.done_k0.iter().any(|&d| (d - k).abs() <= 6) {
            let sp = &ch.soft[p];
            let score: f32 = (0..32i64)
                .map(|j| {
                    (sp[((k - 2 * j) & m) as usize] - sp[((k - 2 * j - 1) & m) as usize]).abs()
                })
                .sum();
            let cd = Cand {
                p,
                k0: k,
                inv: ei < e,
                err: e.min(ei),
                score,
            };
            if !ch.grp_open {
                ch.grp_open = true;
                ch.grp_n0 = ch.n;
                ch.best = cd;
            } else if score > ch.best.score {
                ch.best = cd;
            }
        }
        if ch.grp_open && ch.n >= ch.grp_n0 + 24 {
            ch.grp_open = false;
            self.syncs += 1;
            ch.jobs.push_back(ch.best);
            ch.done_k0.push_back(ch.best.k0);
            while ch.done_k0.len() > 8 {
                ch.done_k0.pop_front();
            }
        }
        while let Some(&j) = self.ch[c].jobs.front() {
            if self.ch[c].n < 8 * (j.k0 + DATA_CHIPS) + j.p as i64 + 1 {
                break;
            }
            self.ch[c].jobs.pop_front();
            self.try_job(c, j, out);
        }
        self.ch[c].n += 1;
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
