// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SBAS L1 (WAAS, EGNOS, MSAS, GAGAN, SDCM, BDSBAS, KASS): the geostationary
//! satellites found and tracked by their own search (no GPS lock first), the
//! 500 symbol/s convolutionally coded 250-bit messages with their CRC, and
//! the message content. Ported from core/src/sbas and the SBAS parts of
//! core/src/gnss (gnss_msg.cpp, gnss_track.cpp sbasLayer, gnss_sim.cpp).

pub mod msg;
#[cfg(test)]
mod tests;

use crate::dgps::rtcm::ecef_to_geodetic;
use crate::dsss::{self, CHIPS, FS, SigGen};
use crate::fec;
use crate::front::Front;
use crate::util::Rng;
use msg::{MSG_BITS, Network, PREAMBLES};
use onair_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::collections::BTreeMap;

pub const ID: ModeId = ModeId("sbas");
pub const L1_HZ: f64 = 1_575.42e6;
const WINDOW: usize = 1200;
const MARGIN: usize = 24;

/// The symbol and message layer of one channel: the symbol edges (pairs of
/// code periods), then a Viterbi over the last 1200 symbols every 500, both
/// pairings of the symbols into bits and both polarities, preamble and CRC.
#[derive(Default)]
pub struct SbasLayer {
    ecount: u64,
    prev_i: f32,
    have_prev: bool,
    pair_amp: [f64; 2],
    hist_n: u32,
    bit_sync: bool,
    sync_phase: u64,
    sync_epoch: u64,
    sym: Vec<f32>,
    sym_base: u64,
    sym_count: u64,
    last_window_at: u64,
    pair_offset: Option<u64>,
    last_msg_sym: Option<u64>,
    sym_acc: f32,
    sym_half: Option<u32>,
    frame_sync: bool,
    bad_in_row: u32,
    pub frames_ok: u32,
    pub frames_bad: u32,
}

impl SbasLayer {
    /// One prompt (in-phase) value; returns the messages found.
    pub fn push(&mut self, i: f32, out: &mut Vec<[u8; MSG_BITS]>) {
        let e = self.ecount;
        self.ecount += 1;
        if !self.bit_sync {
            // the sum of two epochs has the most power when both lie in one symbol
            if self.have_prev {
                let s = f64::from(self.prev_i + i);
                self.pair_amp[(e % 2) as usize] += s * s;
                self.hist_n += 1;
            }
            self.prev_i = i;
            self.have_prev = true;
            if self.hist_n >= 1000 {
                let (a, b) = (self.pair_amp[1], self.pair_amp[0]);
                if (a - b).abs() > 0.12 * a.max(b) {
                    self.bit_sync = true;
                    self.sync_phase = if a > b { 0 } else { 1 };
                    self.sync_epoch = e;
                    self.sym.clear();
                    self.sym_base = 0;
                    self.sym_count = 0;
                    self.last_window_at = 0;
                    self.pair_offset = None;
                    self.last_msg_sym = None;
                    self.sym_half = None;
                }
                self.pair_amp = [0.0; 2];
                self.hist_n = 0;
            }
            return;
        }
        if e % 2 == self.sync_phase {
            if self.sym_half == Some(2) {
                self.sym.push(self.sym_acc);
                self.sym_count += 1;
                if self.sym.len() > 4000 {
                    self.sym.drain(..2000);
                    self.sym_base += 2000;
                }
            }
            self.sym_acc = 0.0;
            self.sym_half = Some(0);
        }
        if let Some(h) = self.sym_half.as_mut() {
            self.sym_acc += i;
            *h += 1;
        }
        if !self.frame_sync && e - self.sync_epoch > 6000 {
            self.bit_sync = false;
            self.pair_amp = [0.0; 2];
            self.hist_n = 0;
            self.have_prev = false;
            return;
        }
        if self.sym_count - self.last_window_at < 500 || self.sym.len() < WINDOW + 2 {
            return;
        }
        self.last_window_at = self.sym_count;
        let start = self.sym.len() - WINDOW - 1;
        let m = self.sym[start..]
            .iter()
            .map(|v| f64::from(v.abs()))
            .sum::<f64>()
            / (WINDOW + 1) as f64
            + 1e-9;
        let mut any = false;
        for o in 0..2u64 {
            let off = self.pair_offset.unwrap_or(o);
            let mut a0 = self.sym_base + start as u64;
            if a0 % 2 != off {
                a0 += 1;
            }
            let rel = (a0 - self.sym_base) as usize;
            let win: Vec<f32> = self.sym[rel..rel + WINDOW]
                .iter()
                .map(|&v| (f64::from(v) / m) as f32)
                .collect();
            for (pos, bits) in find_messages(&win) {
                any = true;
                let at = a0 + 2 * pos as u64;
                if self.last_msg_sym.is_some_and(|l| at <= l) {
                    continue;
                }
                if let (Some(l), true) = (self.last_msg_sym, self.frame_sync) {
                    let missed = ((at - l) / 500).saturating_sub(1);
                    self.frames_bad += missed as u32;
                }
                self.last_msg_sym = Some(at);
                self.frames_ok += 1;
                self.frame_sync = true;
                out.push(bits);
            }
            if any {
                self.pair_offset = Some(off);
            }
            if self.pair_offset.is_some() {
                break;
            }
        }
        if !any && self.frame_sync {
            if self
                .last_msg_sym
                .is_some_and(|l| self.sym_base + self.sym.len() as u64 - l > 2000)
            {
                self.frames_bad += 1;
                self.bad_in_row += 1;
                if self.bad_in_row >= 3 {
                    self.frame_sync = false;
                    self.pair_offset = None;
                    self.bad_in_row = 0;
                }
            }
        } else if any {
            self.bad_in_row = 0;
        }
    }
}

/// Messages in a window of soft symbols (2 per bit): (bit position, bits).
pub fn find_messages(soft: &[f32]) -> Vec<(usize, [u8; MSG_BITS])> {
    let mut res = Vec::new();
    let n = soft.len() / 2;
    if n < MSG_BITS + 2 * MARGIN {
        return res;
    }
    let b = fec::viterbi(soft, None, None);
    for pol in 0..2u8 {
        let d: Vec<u8> = b.iter().map(|&x| x ^ pol).collect();
        for p in MARGIN..=n - MARGIN - MSG_BITS {
            let v = fec::bits_u32(&d, p, 8) as u8;
            if !PREAMBLES.contains(&v) {
                continue;
            }
            let m = &d[p..p + MSG_BITS];
            if msg::crc_ok(m) {
                let mut a = [0u8; MSG_BITS];
                a.copy_from_slice(m);
                res.push((p, a));
            }
        }
        if !res.is_empty() {
            break;
        }
    }
    res
}

fn all_prns() -> Vec<(u8, [u8; CHIPS])> {
    (120..=158u8)
        .filter_map(|p| Some((p, dsss::sbas_code(p)?)))
        .collect()
}

pub struct SbasRx {
    front: Front,
    layers: BTreeMap<u8, SbasLayer>,
    net: Network,
    msgs: Vec<[u8; MSG_BITS]>,
    decodes: u64,
    last_msg_sample: Option<u64>,
    next_table: u64,
}

impl Default for SbasRx {
    fn default() -> Self {
        Self::new()
    }
}

impl SbasRx {
    pub fn new() -> Self {
        SbasRx {
            front: Front::new(all_prns(), 10, 10_000.0, 4.0, 8, 100, L1_HZ),
            layers: BTreeMap::new(),
            net: Network::default(),
            msgs: Vec::new(),
            decodes: 0,
            last_msg_sample: None,
            next_table: FS as u64,
        }
    }

    fn handle(&mut self, prn: u8, cn0: f64, doppler: f64, out: &mut RxOutput) {
        for m in std::mem::take(&mut self.msgs) {
            let t = msg::message_type(&m);
            let text = self.net.add(prn, &m);
            let mut d = Decode::new(ID, format!("PRN {prn} type {t}: {text}"))
                .field("prn", prn)
                .field("service", msg::service_of(prn))
                .field("type", t)
                .field("type_name", msg::type_name(t))
                .field("cn0_dbhz", format!("{cn0:.1}"))
                .field("doppler_hz", format!("{doppler:.0}"));
            if t == 9
                && let Some(n) = self.net.geos.get(&prn).and_then(|g| g.nav)
            {
                let (lat, lon, h) = ecef_to_geodetic(n.pos[0], n.pos[1], n.pos[2]);
                d = d
                    .field(
                        "geo_ecef_m",
                        format!("{:.0} {:.0} {:.0}", n.pos[0], n.pos[1], n.pos[2]),
                    )
                    .field("geo_height_km", format!("{:.0}", h / 1000.0))
                    .at(lat, lon);
            }
            out.decodes.push(d);
            self.decodes += 1;
            self.last_msg_sample = Some(self.front.samples);
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        let sats = self
            .front
            .channels
            .iter()
            .map(|c| {
                let l = self.layers.get(&c.prn);
                let g = self.net.geos.get(&c.prn);
                vec![
                    c.prn.to_string(),
                    msg::service_of(c.prn).to_string(),
                    if c.cn0.is_finite() {
                        format!("{:.1}", c.cn0)
                    } else {
                        "-".into()
                    },
                    format!("{:.0}", c.doppler()),
                    match l {
                        Some(l) if l.frame_sync => "messages",
                        Some(l) if l.bit_sync => "symbol sync",
                        _ if c.pulled_in() => "tracking",
                        _ => "pull-in",
                    }
                    .to_string(),
                    g.map_or(0, |g| g.messages).to_string(),
                    l.map_or(0, |l| l.frames_bad).to_string(),
                    g.map_or("-".into(), |g| g.last_type.to_string()),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "sbas_sats".into(),
            title: "SBAS satellites".into(),
            columns: [
                "PRN",
                "Service",
                "C/N0 (dB-Hz)",
                "Doppler (Hz)",
                "State",
                "Messages",
                "Missed",
                "Last type",
            ]
            .map(String::from)
            .to_vec(),
            rows: sats,
        });
        let mut fast = Vec::new();
        let mut geo = Vec::new();
        let mut iono = Vec::new();
        for g in self.net.geos.values() {
            for (slot, f) in g.fast.iter().enumerate() {
                if f.valid && (!g.mask_valid || slot < g.slot_bit.len()) {
                    fast.push(vec![
                        g.prn.to_string(),
                        (slot + 1).to_string(),
                        g.slot_name(slot),
                        format!("{:+.3}", f.prc_m),
                        msg::udre_text(f.udrei),
                        f.iodf.to_string(),
                        f.iodp.to_string(),
                    ]);
                }
            }
            let nav = g.nav.map_or("-".into(), |n| {
                let (lat, lon, h) = ecef_to_geodetic(n.pos[0], n.pos[1], n.pos[2]);
                format!("{lat:.2} {lon:.2}, {:.0} km, URA {}", h / 1000.0, n.ura)
            });
            let utc = g.utc.map_or("-".into(), |u| {
                format!("week {}, TOW {} s, leap {} s", u.wn, u.tow, u.dt_ls)
            });
            geo.push(vec![
                g.prn.to_string(),
                msg::service_of(g.prn).to_string(),
                g.messages.to_string(),
                if g.mask_valid {
                    format!("{} (IODP {})", g.slot_bit.len(), g.iodp)
                } else {
                    "-".into()
                },
                nav,
                utc,
                g.almanac.len().to_string(),
                g.long_term.len().to_string(),
            ]);
            for (band, b) in g.iono.iter().enumerate() {
                let v: Vec<(f32, u8)> = b
                    .values
                    .iter()
                    .flatten()
                    .copied()
                    .filter(|&(_, e)| e < 15)
                    .collect();
                if !b.mask_valid {
                    continue;
                }
                let (mn, mx) = v
                    .iter()
                    .fold((f32::MAX, f32::MIN), |(a, c), &(d, _)| (a.min(d), c.max(d)));
                let mean = v.iter().map(|x| x.0).sum::<f32>() / v.len().max(1) as f32;
                iono.push(vec![
                    g.prn.to_string(),
                    band.to_string(),
                    b.n_igp.to_string(),
                    v.len().to_string(),
                    if v.is_empty() {
                        "-".into()
                    } else {
                        format!("{mn:.2} / {mean:.2} / {mx:.2}")
                    },
                    format!("{} of {}", b.blocks_seen.count_ones(), b.n_igp.div_ceil(15)),
                ]);
            }
        }
        if !geo.is_empty() {
            out.tables.push(TableOut {
                key: "sbas_geo".into(),
                title: "SBAS services".into(),
                columns: [
                    "PRN",
                    "Service",
                    "Messages",
                    "PRN mask",
                    "GEO position",
                    "Time",
                    "Almanac",
                    "Long-term",
                ]
                .map(String::from)
                .to_vec(),
                rows: geo,
            });
        }
        if !fast.is_empty() {
            out.tables.push(TableOut {
                key: "sbas_fast".into(),
                title: "Fast corrections".into(),
                columns: [
                    "GEO",
                    "Slot",
                    "Satellite",
                    "PRC (m)",
                    "UDRE",
                    "IODF",
                    "IODP",
                ]
                .map(String::from)
                .to_vec(),
                rows: fast,
            });
        }
        if !iono.is_empty() {
            out.tables.push(TableOut {
                key: "sbas_iono".into(),
                title: "Ionospheric grid".into(),
                columns: [
                    "GEO",
                    "Band",
                    "Grid points",
                    "Values",
                    "Delay min / mean / max (m)",
                    "Blocks",
                ]
                .map(String::from)
                .to_vec(),
                rows: iono,
            });
        }
    }
}

impl Receiver for SbasRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        // in pieces of at most one table period, so the tables come on time
        for piece in iq.chunks(65_536) {
            self.front.process(piece);
            let live: Vec<u8> = self.front.channels.iter().map(|c| c.prn).collect();
            self.layers.retain(|p, _| live.contains(p));
            for k in 0..self.front.channels.len() {
                let c = &mut self.front.channels[k];
                let prompts = std::mem::take(&mut c.prompts);
                let (prn, cn0, dop) = (c.prn, c.cn0, c.doppler());
                let layer = self.layers.entry(prn).or_default();
                for &p in &prompts {
                    layer.push(p, &mut self.msgs);
                }
                if !self.msgs.is_empty() {
                    self.handle(prn, cn0, dop, out);
                }
            }
            if self.front.samples >= self.next_table {
                self.next_table = self.front.samples + FS as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let locked = self
            .last_msg_sample
            .is_some_and(|t| self.front.samples - t < 5 * FS as u64);
        let best = self
            .front
            .channels
            .iter()
            .map(|c| c.cn0)
            .filter(|v| v.is_finite())
            .fold(f64::NAN, f64::max);
        let text = if locked {
            let masks = self.net.geos.values().filter(|g| g.mask_valid).count();
            format!(
                "{} satellites tracked, {} messages, {masks} with a PRN mask, best {best:.0} dB-Hz",
                self.front.channels.len(),
                self.net.total
            )
        } else if !self.front.channels.is_empty() {
            format!(
                "tracking {} satellites, best {best:.0} dB-Hz, no message yet",
                self.front.channels.len()
            )
        } else {
            format!("searching (PRN {})", self.front.search_prn)
        };
        RxStatus {
            locked,
            level_db: self.front.level_db,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.front.reset();
        self.layers.clear();
        self.net = Network::default();
        self.last_msg_sample = None;
        self.next_table = FS as u64;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::float(
            "doppler_range",
            "Doppler search (Hz)",
            self.front.range_hz(),
            500.0,
            20_000.0,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "doppler_range" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        self.params()[0].kind.check(value)?;
        self.front
            .set_range_hz(value.trim().parse().unwrap_or(10_000.0));
        Ok(())
    }
}

// ------------------------------------------------------------------ test signal

/// One satellite of the test signal.
#[derive(Clone, Copy, Debug)]
pub struct GenSat {
    pub prn: u8,
    pub doppler_hz: f64,
    pub cn0_db: f64,
}

#[derive(Clone, Debug)]
pub struct GenOptions {
    pub sats: Vec<GenSat>,
    /// Sample clock error of the receiver, ppm.
    pub clock_ppm: f64,
    /// The second of the week of the first message.
    pub start_s: u64,
    pub seed: u64,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            sats: vec![
                GenSat {
                    prn: 123,
                    doppler_hz: 1800.0,
                    cn0_db: 45.0,
                },
                GenSat {
                    prn: 127,
                    doppler_hz: -2300.0,
                    cn0_db: 43.0,
                },
                GenSat {
                    prn: 128,
                    doppler_hz: 650.0,
                    cn0_db: 41.0,
                },
            ],
            clock_ppm: 0.0,
            start_s: 345_595,
            seed: 1,
        }
    }
}

/// Noise power of the test signal per sample.
pub const GEN_NOISE_VAR: f32 = 0.02;

/// The 250 bits of message m of a satellite: a fixed rotation of types, plausible
/// content for the types the decoder reads and random bits for the others.
pub fn gen_message(prn: u8, m: u64) -> [u8; MSG_BITS] {
    let t = msg::TYPES[(m % 16) as usize];
    let mut r = Rng::new(u64::from(prn) * 1_000_003 + m);
    let mut d = [0u8; 212];
    for v in d.iter_mut() {
        *v = r.bit();
    }
    msg::synth_data(prn, m, t, &mut d);
    msg::build_message(m, t, &d)
}

struct SatState {
    prn: u8,
    sig: SigGen,
    m: u64,
    syms: Vec<u8>,
    enc: u32,
}

pub struct SbasGen {
    sats: Vec<SatState>,
    noise: Rng,
}

impl Default for SbasGen {
    fn default() -> Self {
        Self::new(GenOptions::default())
    }
}

impl SbasGen {
    pub fn new(o: GenOptions) -> Self {
        let sats = o
            .sats
            .iter()
            .enumerate()
            .filter_map(|(k, s)| {
                let code = dsss::sbas_code(s.prn)?;
                let amp = dsss::amp_for_cn0(s.cn0_db, f64::from(GEN_NOISE_VAR));
                let mut st = SatState {
                    prn: s.prn,
                    sig: SigGen::new(
                        &code,
                        L1_HZ,
                        s.doppler_hz,
                        o.clock_ppm,
                        amp,
                        211.0 * (k + 1) as f64,
                    ),
                    m: o.start_s,
                    syms: Vec::new(),
                    enc: 0,
                };
                // the encoder state after the previous message
                let prev = gen_message(s.prn, o.start_s.wrapping_sub(1));
                let mut tmp = Vec::new();
                st.enc = fec::conv_encode(&prev, 0, &mut tmp);
                st.load();
                Some(st)
            })
            .collect();
        SbasGen {
            sats,
            noise: Rng::new(o.seed),
        }
    }
}

impl SatState {
    fn load(&mut self) {
        let b = gen_message(self.prn, self.m);
        self.syms.clear();
        self.enc = fec::conv_encode(&b, self.enc, &mut self.syms);
    }
}

impl Generator for SbasGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let s = (GEN_NOISE_VAR / 2.0).sqrt();
        for o in out.iter_mut() {
            let (a, b) = self.noise.gauss2();
            let mut x = Complex32::new(a * s, b * s);
            for st in self.sats.iter_mut() {
                let k = ((st.sig.epoch % 1000) / 2) as usize;
                let sign = if st.syms.get(k).copied().unwrap_or(0) != 0 {
                    -1.0
                } else {
                    1.0
                };
                let (z, wrapped) = st.sig.next(sign);
                x += z;
                if wrapped && st.sig.epoch % 1000 == 0 {
                    st.m += 1;
                    st.load();
                }
            }
            *o = x;
        }
    }
}
