// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ADS-L receiver: traffic, status and ground uplink on 868.2, 868.4 MHz (M-band) and 869.525 MHz (O-band LDR and HDR), every channel
//! inside the capture at once.
//!
//! Per channel (as the C++ receiver): mix, resample to a whole number of samples per chip, low-pass; the chip value is integrated over one
//! chip at every sampling phase (the FM discriminator for the O-band, the energy at +50 kHz minus that at -50 kHz for the M-band); the
//! sync word is hunted at every phase. Manchester needs no threshold (a pair of chips is a bit); the O-band thresholds against the mean of
//! the last 32 chips. The best phase of a group of sync hits is read: the parity (CRC-24 or Reed-Solomon), a repair of the four weakest
//! bits plus one free bit for Traffic packets, then the packet.

use super::proto::*;
use crate::common::Channelizer;
use onair_core::{Complex32, Decode, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use onair_dsp::ComplexFir;
use onair_dsp::fir::{Window, lowpass_taps_with};
use std::collections::{HashMap, VecDeque};

pub const RATE: f64 = 2_000_000.0;
pub const DEFAULT_CENTER: f64 = 868.875e6;
const MAX_SPS: usize = 8;
/// Chips kept; a 255 byte Manchester packet is 4096.
const RING: usize = 8192;
const DC_CHIPS: i64 = 32;
const MAX_AIRCRAFT: usize = 500;

/// e^{j pi n / 8}: +50 kHz at 800 ksps.
fn lo16(n: usize) -> Complex32 {
    let a = std::f32::consts::PI * (n & 15) as f32 / 8.0;
    Complex32::new(a.cos(), a.sin())
}

#[derive(Clone, Copy, Debug, Default)]
struct Cand {
    p: usize,
    k0: i64,
    inv: bool,
    err: u32,
    score: f32,
    dc: f32,
    need: usize,
}

struct Chan {
    band: Band,
    on: bool,
    sps: usize,
    work_rate: f64,
    kd: f32,
    chz: Channelizer,
    lp: ComplexFir,
    buf: Vec<Complex32>,
    buf2: Vec<Complex32>,
    prev: Complex32,
    n: i64,
    dring: [f32; MAX_SPS],
    t1: [Complex32; MAX_SPS],
    t0: [Complex32; MAX_SPS],
    b1: Complex32,
    b0: Complex32,
    s: f32,
    soft: Vec<f32>,
    pw: Vec<f32>,
    pw_acc: f32,
    reg: [[u32; 2]; MAX_SPS],
    dc_sum: [f32; MAX_SPS],
    blk_sum: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    nf: f64,
    grp_open: bool,
    grp_n0: i64,
    best: Cand,
    jobs: VecDeque<Cand>,
    done_k0: VecDeque<i64>,
}

impl Chan {
    fn new(band: Band, offset: f64) -> Chan {
        let (pass, stop, sps) = match band {
            Band::M0 | Band::M1 => (85e3, 140e3, 8),
            Band::Ldr => (32e3, 60e3, 8),
            Band::Hdr => (130e3, 210e3, 4),
        };
        let work_rate = band.chip_rate() * sps as f64;
        let taps = lowpass_taps_with(
            ((pass + stop) / 2.0 / work_rate) as f32,
            ((stop - pass) / work_rate) as f32,
            Window::Kaiser { atten_db: 50.0 },
        );
        Chan {
            band,
            on: false,
            sps,
            work_rate,
            kd: (work_rate / (2.0 * std::f64::consts::PI * band.deviation())) as f32,
            chz: Channelizer::new(RATE, work_rate, offset, None),
            lp: ComplexFir::new(taps),
            buf: Vec::new(),
            buf2: Vec::new(),
            prev: Complex32::new(1.0, 0.0),
            n: 0,
            dring: [0.0; MAX_SPS],
            t1: [Complex32::default(); MAX_SPS],
            t0: [Complex32::default(); MAX_SPS],
            b1: Complex32::default(),
            b0: Complex32::default(),
            s: 0.0,
            soft: vec![0.0; sps * RING],
            pw: vec![0.0; RING],
            pw_acc: 0.0,
            reg: [[0; 2]; MAX_SPS],
            dc_sum: [0.0; MAX_SPS],
            blk_sum: 0.0,
            blk_n: 0,
            blocks: VecDeque::new(),
            nf: 0.0,
            grp_open: false,
            grp_n0: 0,
            best: Cand::default(),
            jobs: VecDeque::new(),
            done_k0: VecDeque::new(),
        }
    }

    fn at(&self, p: usize, k: i64) -> f32 {
        self.soft[p * RING + (k.rem_euclid(RING as i64)) as usize]
    }

    fn set(&mut self, p: usize, k: i64, v: f32) {
        self.soft[p * RING + (k.rem_euclid(RING as i64)) as usize] = v;
    }

    fn chips_per_bit(&self) -> i64 {
        if self.band.manchester() { 2 } else { 1 }
    }

    fn read_byte(&self, cd: &Cand, idx: usize, margin: Option<&mut [f32]>) -> u8 {
        let mut v = 0u8;
        let mut m = [0f32; 8];
        for i in 0..8 {
            let base = cd.k0 + 1 + (idx * 8 + i) as i64 * self.chips_per_bit();
            let (mut bit, mg) = if self.band.manchester() {
                let (a, b) = (self.at(cd.p, base), self.at(cd.p, base + 1));
                ((b > a) as u8, (b - a).abs())
            } else {
                let a = self.at(cd.p, base) - cd.dc;
                ((a > 0.0) as u8, a.abs())
            };
            if cd.inv {
                bit ^= 1;
            }
            v = v << 1 | bit;
            m[i] = mg;
        }
        if let Some(out) = margin {
            out[..8].copy_from_slice(&m);
        }
        v
    }

    fn header_bytes(&self) -> usize {
        if self.band == Band::Ldr {
            LDR_HEADER.len()
        } else {
            1
        }
    }

    /// SNR of a packet in dB (power over the noise floor).
    fn packet_level(&self, cd: &Cand, bytes: usize) -> f64 {
        let k_end = cd.k0 + (bytes * 8) as i64 * self.chips_per_bit();
        let (mut p, mut cnt) = (0.0, 0.0);
        let mut k = cd.k0 - 16;
        while k <= k_end {
            p += self.pw[k.rem_euclid(RING as i64) as usize] as f64;
            cnt += 1.0;
            k += 1;
        }
        p /= cnt * self.sps as f64;
        let nf = if self.nf > 0.0 { self.nf } else { 1e-12 };
        10.0 * ((p - nf).max(nf * 0.01) / nf).log10()
    }
}

/// A good packet as found by a channel.
struct Found {
    t: f64,
    band: Band,
    snr: f64,
    fixed: usize,
    parsed: Parsed,
}

#[derive(Clone, Debug, Default)]
struct Aircraft {
    amt: u8,
    addr: u32,
    last: Traffic,
    band: Option<Band>,
    via_uplink: bool,
    status: Option<Status>,
    packets: u32,
    snr: f64,
    first: f64,
    seen: f64,
}

pub struct AdslRx {
    center: f64,
    offset: f64,
    ch: Vec<Chan>,
    samples: u64,
    aircraft: HashMap<u32, Aircraft>,
    expiry: f64,
    next_table: u64,
    decodes: u64,
    bad: u64,
    last_good: f64,
    last_snr: f32,
    counts: [u64; 4],
    rebuild: bool,
}

impl Default for AdslRx {
    fn default() -> Self {
        Self::new()
    }
}

impl AdslRx {
    pub fn new() -> AdslRx {
        let mut r = AdslRx {
            center: DEFAULT_CENTER,
            offset: 0.0,
            ch: Vec::new(),
            samples: 0,
            aircraft: HashMap::new(),
            expiry: 60.0,
            next_table: 0,
            decodes: 0,
            bad: 0,
            last_good: -1e9,
            last_snr: 0.0,
            counts: [0; 4],
            rebuild: true,
        };
        r.setup();
        r
    }

    fn setup(&mut self) {
        self.rebuild = false;
        let tuned = self.center + self.offset;
        self.ch = BANDS
            .iter()
            .map(|&b| {
                let off = b.freq() - tuned;
                let mut c = Chan::new(b, off);
                let pass = match b {
                    Band::M0 | Band::M1 => 85e3,
                    Band::Ldr => 32e3,
                    Band::Hdr => 130e3,
                };
                c.on = off.abs() + pass < 0.49 * RATE;
                c
            })
            .collect();
    }

    fn now(&self) -> f64 {
        self.samples as f64 / RATE
    }

    fn process_chan(c: &mut Chan, x: &[Complex32], found: &mut Vec<Found>, bad: &mut u64) {
        let mut y = std::mem::take(&mut c.buf);
        c.chz.process(x, &mut y);
        let mut z = std::mem::take(&mut c.buf2);
        c.lp.process(&y, &mut z);
        let sps = c.sps;
        let mask = 0xFF_FFFFu32;
        let block_len = (c.work_rate * 0.02) as usize;
        let tone = c.band.manchester() && sps == 8;
        let sync = c.band.sync();
        for &s in z.iter() {
            let p = (c.n % sps as i64) as usize;
            let k = c.n / sps as i64;
            let pwr = s.norm_sqr();
            c.pw_acc = if p == 0 { pwr } else { c.pw_acc + pwr };
            if p == sps - 1 {
                c.pw[k.rem_euclid(RING as i64) as usize] = c.pw_acc;
            }
            c.blk_sum += pwr as f64;
            c.blk_n += 1;
            if c.blk_n >= block_len {
                let mean = c.blk_sum / c.blk_n as f64;
                c.blocks.push_back(mean);
                if c.blocks.len() > 250 {
                    c.blocks.pop_front();
                }
                if c.blocks.len() >= 3 {
                    let mut v: Vec<f64> = c.blocks.iter().copied().collect();
                    v.sort_by(|a, b| a.total_cmp(b));
                    c.nf = (v[v.len() / 10] * 1.05).max(1e-12);
                }
                c.blk_sum = 0.0;
                c.blk_n = 0;
            }
            if tone {
                // the energy at +50 kHz minus that at -50 kHz over one chip: the noncoherent detector of the h = 1 GFSK
                let ph = (c.n & 15) as usize;
                let n1 = s * lo16(16 - ph);
                let nn0 = s * lo16(ph);
                c.b1 += n1 - c.t1[p];
                c.b0 += nn0 - c.t0[p];
                c.t1[p] = n1;
                c.t0[p] = nn0;
                if c.n & 1023 == 0 {
                    c.b1 = c.t1.iter().take(sps).sum();
                    c.b0 = c.t0.iter().take(sps).sum();
                }
                c.s = c.b1.norm_sqr() - c.b0.norm_sqr();
            } else {
                let q = s * c.prev.conj();
                let d = q.im.atan2(q.re) * c.kd;
                c.s += d - c.dring[p];
                c.dring[p] = d;
            }
            c.prev = s;
            if !c.s.is_finite() {
                c.s = 0.0;
                c.b1 = Complex32::default();
                c.b0 = Complex32::default();
                c.t1 = [Complex32::default(); MAX_SPS];
                c.t0 = [Complex32::default(); MAX_SPS];
                c.dring = [0.0; MAX_SPS];
            }
            c.set(p, k, c.s);
            let (rg, dc) = if c.band.manchester() {
                let bit = (c.s > c.at(p, k - 1)) as u32;
                let r = &mut c.reg[p][(k & 1) as usize];
                *r = (*r << 1 | bit) & mask;
                (*r, 0.0)
            } else {
                c.dc_sum[p] += c.s - c.at(p, k - DC_CHIPS);
                if !c.dc_sum[p].is_finite() {
                    c.dc_sum[p] = 0.0;
                }
                let dc = c.dc_sum[p] / DC_CHIPS as f32;
                let r = &mut c.reg[p][0];
                *r = (*r << 1 | (c.s > dc) as u32) & mask;
                (*r, dc)
            };
            let e = (rg ^ sync).count_ones();
            let ei = SYNC_BITS - e;
            if c.n > 400 && (e <= 2 || ei <= 2) {
                let cpb = c.chips_per_bit();
                let dup = c.done_k0.iter().any(|&q| (q - k).abs() <= 3 * cpb);
                if !dup {
                    let mut score = 0.0;
                    for j in 0..SYNC_BITS as i64 {
                        score += if c.band.manchester() {
                            (c.at(p, k - 2 * j) - c.at(p, k - 2 * j - 1)).abs()
                        } else {
                            (c.at(p, k - j) - dc).abs()
                        };
                    }
                    let cd = Cand {
                        p,
                        k0: k,
                        inv: ei < e,
                        err: e.min(ei),
                        score,
                        dc,
                        need: 0,
                    };
                    if !c.grp_open {
                        c.grp_open = true;
                        c.grp_n0 = c.n;
                        c.best = cd;
                    } else if score > c.best.score {
                        c.best = cd;
                    }
                }
            }
            if c.grp_open && c.n >= c.grp_n0 + 3 * sps as i64 {
                c.grp_open = false;
                let mut j = c.best;
                j.need = if c.band == Band::Ldr {
                    LDR_HEADER.len() + TRAFFIC_NET_BYTES
                } else {
                    1 + TRAFFIC_NET_BYTES.max(STATUS_NET_BYTES)
                };
                if c.jobs.len() < 64 {
                    c.jobs.push_back(j);
                }
                c.done_k0.push_back(j.k0);
                while c.done_k0.len() > 8 {
                    c.done_k0.pop_front();
                }
            }
            while let Some(j) = c.jobs.front().copied() {
                let end_chip = j.k0 + (j.need * 8) as i64 * c.chips_per_bit() + 1;
                if c.n < sps as i64 * end_chip + j.p as i64 + 1 {
                    break;
                }
                if c.band != Band::Ldr && j.need <= 1 + TRAFFIC_NET_BYTES {
                    // the length byte is in: wait for all of a longer packet
                    let len = c.read_byte(&j, 0, None) as usize;
                    if len > TRAFFIC_NET_BYTES {
                        if let Some(f) = c.jobs.front_mut() {
                            f.need = 1 + len;
                        }
                        continue;
                    }
                }
                c.jobs.pop_front();
                let t = c.n as f64 / c.work_rate;
                match Self::try_job(c, &j) {
                    Some(mut f) => {
                        f.t = t;
                        found.push(f);
                    }
                    None if j.err <= 1 => *bad += 1,
                    None => {}
                }
            }
            c.n += 1;
        }
        c.buf = y;
        c.buf2 = z;
    }

    fn try_net(c: &Chan, cd: &Cand, start: usize, n: usize, snr: f64) -> Option<Found> {
        let mut net = vec![0u8; n];
        let mut margin = vec![0f32; n * 8];
        for i in 0..n {
            net[i] = c.read_byte(cd, start + i, Some(&mut margin[8 * i..8 * i + 8]));
        }
        let mut fixed = check_parity(&mut net);
        let mut repaired = false;
        if fixed.is_none() && n == TRAFFIC_NET_BYTES {
            let mut order: Vec<usize> = (0..n * 8).collect();
            order.sort_by(|&a, &b| margin[a].total_cmp(&margin[b]).then(a.cmp(&b)));
            fixed = correct_crc(&mut net, &order[..4]);
            repaired = fixed.is_some_and(|f| f > 0);
        }
        let fixed = fixed?;
        let q = parse_network(&net);
        if matches!(q.kind, Kind::Bad | Kind::Reserved) {
            return None;
        }
        Some(Found {
            t: 0.0,
            band: c.band,
            snr,
            fixed: if repaired { fixed.max(1) } else { fixed },
            parsed: q,
        })
    }

    fn try_job(c: &Chan, cd: &Cand) -> Option<Found> {
        let hb = c.header_bytes();
        let snr = c.packet_level(cd, hb + 32);
        if c.band == Band::Ldr {
            return Self::try_net(c, cd, LDR_HEADER.len(), TRAFFIC_NET_BYTES, snr);
        }
        let len = c.read_byte(cd, 0, None) as usize;
        // the length byte itself has no parity: fall back on the usual sizes
        let mut cands = Vec::new();
        if len >= 8 {
            cands.push(len);
        }
        if len != TRAFFIC_NET_BYTES {
            cands.push(TRAFFIC_NET_BYTES);
        }
        if len != STATUS_NET_BYTES {
            cands.push(STATUS_NET_BYTES);
        }
        cands
            .into_iter()
            .find_map(|n| Self::try_net(c, cd, 1, n, snr))
    }

    fn on_packet(&mut self, f: Found, out: &mut RxOutput) {
        let q = &f.parsed;
        let trusted = f.fixed == 0;
        self.counts[f.band as usize] += 1;
        self.last_good = f.t;
        self.last_snr = f.snr as f32;
        let common = |d: Decode| {
            d.field("band", f.band.name())
                .field("snr_db", format!("{:.1}", f.snr))
                .field("corrected", f.fixed.to_string())
                .field("time_s", format!("{:.4}", f.t))
                .field("version", q.version.to_string())
                .field("signed", if q.signature { "yes" } else { "no" })
        };
        match q.kind {
            Kind::Traffic | Kind::Uplink => {
                let uplink = q.kind == Kind::Uplink;
                for t in &q.targets {
                    let key = (t.amt as u32) << 24 | (t.addr & 0xFFFFFF);
                    // a repaired packet can only add to an aircraft already known
                    if !trusted && !self.aircraft.contains_key(&key) {
                        continue;
                    }
                    if !self.aircraft.contains_key(&key) && self.aircraft.len() >= MAX_AIRCRAFT {
                        continue;
                    }
                    let a = self.aircraft.entry(key).or_insert_with(|| Aircraft {
                        amt: t.amt,
                        addr: t.addr,
                        first: f.t,
                        ..Aircraft::default()
                    });
                    a.last = t.clone();
                    a.band = Some(f.band);
                    a.via_uplink = uplink;
                    a.packets += 1;
                    a.snr = f.snr;
                    a.seen = f.t;
                    let mut s = format!(
                        "ADS-L {}{} {:06X} {}",
                        if uplink { "uplink: " } else { "" },
                        amt_name(t.amt),
                        t.addr,
                        category_name(t.category)
                    );
                    if let Some(al) = t.alt_m {
                        s += &format!(" {al} m");
                    }
                    if let Some(v) = t.speed_ms {
                        s += &format!(" {:.0} km/h", v * 3.6);
                    }
                    if let Some(c) = t.climb_ms {
                        s += &format!(" {c:+.1} m/s");
                    }
                    if t.emergency >= 2 {
                        s += &format!(" EMERGENCY: {}", emergency_name(t.emergency));
                    }
                    let mut d = Decode::new(super::ID, s)
                        .field("address", format!("{:06X}", t.addr))
                        .field("address_type", amt_name(t.amt))
                        .field("category", category_name(t.category))
                        .field(
                            "flight_state",
                            ["undefined", "ground", "airborne", "reserved"]
                                [t.flight_state as usize & 3],
                        )
                        .field("emergency", emergency_name(t.emergency))
                        .field("relay", if t.relay { "yes" } else { "no" })
                        .field("nic", t.nic.to_string());
                    if let Some(al) = t.alt_m {
                        d = d.field("alt_m", al.to_string());
                    }
                    if let Some(v) = t.speed_ms {
                        d = d.field("speed_kmh", format!("{:.1}", v * 3.6));
                    }
                    if let Some(c) = t.climb_ms {
                        d = d.field("climb_ms", format!("{c:.2}"));
                    }
                    if let Some(tr) = t.track_deg {
                        d = d.field("track_deg", format!("{tr:.1}"));
                    }
                    if let Some((la, lo)) = t.pos {
                        d = d.at(la, lo);
                    }
                    self.decodes += 1;
                    out.decodes.push(common(d));
                }
            }
            Kind::Status => {
                let key = (q.amt as u32) << 24 | (q.addr & 0xFFFFFF);
                if let Some(a) = self.aircraft.get_mut(&key) {
                    a.status = Some(q.status.clone());
                    a.seen = f.t;
                }
                let st = &q.status;
                let d = Decode::new(
                    super::ID,
                    format!(
                        "ADS-L status {} {:06X}: version {}",
                        amt_name(q.amt),
                        q.addr,
                        st.max_version
                    ),
                )
                .field("address", format!("{:06X}", q.addr))
                .field("address_type", amt_name(q.amt))
                .field("max_version", st.max_version.to_string())
                .field("m_rx", st.m_rx.to_string())
                .field("ldr_rx", st.ldr_rx.to_string())
                .field("hdr_rx", st.hdr_rx.to_string())
                .field("transponder", st.xpdr.to_string());
                self.decodes += 1;
                out.decodes.push(common(d));
            }
            Kind::Encrypted => {
                self.decodes += 1;
                out.decodes.push(common(Decode::new(
                    super::ID,
                    format!("ADS-L encrypted packet (key index {})", q.key_index),
                )));
            }
            _ => {
                let what = match q.typ {
                    TYPE_FISB => "FIS-B",
                    TYPE_REMOTE_ID => "remote ID",
                    _ => "other",
                };
                self.decodes += 1;
                out.decodes.push(common(Decode::new(
                    super::ID,
                    format!(
                        "ADS-L {what} packet (type {}) from {} {:06X}",
                        q.typ,
                        amt_name(q.amt),
                        q.addr
                    ),
                )));
            }
        }
    }

    fn tables(&mut self, out: &mut RxOutput) {
        let now = self.now();
        let ex = self.expiry;
        self.aircraft.retain(|_, a| now - a.seen <= ex);
        let mut v: Vec<&Aircraft> = self.aircraft.values().collect();
        v.sort_by(|a, b| b.seen.total_cmp(&a.seen));
        let rows = v
            .iter()
            .take(300)
            .map(|a| {
                let t = &a.last;
                vec![
                    format!("{:06X}", a.addr),
                    amt_name(a.amt).to_string(),
                    category_name(t.category).to_string(),
                    t.pos.map(|p| format!("{:.5}", p.0)).unwrap_or_default(),
                    t.pos.map(|p| format!("{:.5}", p.1)).unwrap_or_default(),
                    t.alt_m.map(|x| x.to_string()).unwrap_or_default(),
                    t.speed_ms
                        .map(|x| format!("{:.0}", x * 3.6))
                        .unwrap_or_default(),
                    t.climb_ms.map(|x| format!("{x:+.1}")).unwrap_or_default(),
                    t.track_deg.map(|x| format!("{x:.0}")).unwrap_or_default(),
                    a.band.map(|b| b.name()).unwrap_or("").to_string()
                        + if a.via_uplink { " (uplink)" } else { "" },
                    a.status
                        .as_ref()
                        .map(|s| format!("v{}", s.max_version))
                        .unwrap_or_default(),
                    a.packets.to_string(),
                    format!("{:.1}", a.snr),
                    format!("{:.0}", now - a.seen),
                    format!("{:.0}", now - a.first),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "adsl_aircraft".into(),
            title: "ADS-L aircraft".into(),
            columns: [
                "Address",
                "Type",
                "Category",
                "Lat",
                "Lon",
                "Alt m",
                "km/h",
                "Climb m/s",
                "Track",
                "Band",
                "Status",
                "Packets",
                "SNR",
                "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for AdslRx {
    fn mode(&self) -> onair_core::ModeId {
        super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.rebuild {
            self.setup();
        }
        for chunk in iq.chunks(32768) {
            let mut found = Vec::new();
            let mut bad = 0;
            for c in self.ch.iter_mut().filter(|c| c.on) {
                Self::process_chan(c, chunk, &mut found, &mut bad);
            }
            self.bad += bad;
            found.sort_by(|a, b| {
                a.t.total_cmp(&b.t)
                    .then((a.band as u8).cmp(&(b.band as u8)))
            });
            for f in found {
                self.on_packet(f, out);
            }
            self.samples += chunk.len() as u64;
            if self.samples >= self.next_table {
                self.next_table = self.samples + RATE as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let on: Vec<&str> = self
            .ch
            .iter()
            .filter(|c| c.on)
            .map(|c| c.band.name())
            .collect();
        let nf = self
            .ch
            .iter()
            .filter(|c| c.on && c.nf > 0.0)
            .map(|c| c.nf)
            .fold(0.0, f64::max);
        RxStatus {
            locked: self.now() - self.last_good < 30.0,
            level_db: if nf > 0.0 {
                (10.0 * nf.log10()) as f32
            } else {
                -120.0
            },
            snr_db: (self.decodes > 0).then_some(self.last_snr),
            text: format!(
                "{} aircraft; packets M0 {} M1 {} LDR {} HDR {}, {} bad; channels: {}",
                self.aircraft.len(),
                self.counts[0],
                self.counts[1],
                self.counts[2],
                self.counts[3],
                self.bad,
                if on.is_empty() {
                    "none in the capture".to_string()
                } else {
                    on.join(", ")
                }
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.rebuild = true;
        self.samples = 0;
        self.next_table = 0;
        self.aircraft.clear();
        self.last_good = -1e9;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::float(
            "expiry",
            "Forget aircraft after (s)",
            self.expiry,
            5.0,
            3600.0,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "expiry" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .ok()
                    .filter(|v: &f64| v.is_finite())
                    .ok_or_else(|| {
                        onair_core::Error::Format(format!("\"{value}\" is not a number"))
                    })?;
                self.expiry = v.clamp(5.0, 3600.0);
                Ok(())
            }
            _ => Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }

    fn set_tuning(&mut self, center: onair_core::Hz, offset: onair_core::Hz) {
        if center.is_finite()
            && offset.is_finite()
            && (center != self.center || offset != self.offset)
        {
            self.center = center;
            self.offset = offset;
            self.rebuild = true;
        }
    }
}
