// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAWS receiver. The C++ (`core/src/kaws/kaws_live.cpp`) cuts the stream into UTC slot windows from the computer clock and searches each window
//! once per profile; this port searches the stream continuously instead (it does not need a UTC-accurate clock, and recordings and test signals work):
//! the woven-lattice detector of `rusty_air_sdr_kaws` runs over short windows for the single-unit profiles P2..P5 and over longer windows for P1 (two units) and
//! P0 (ten units). A detection becomes a hit; when enough samples have arrived the hit is decoded with each profile that fits (P5, P4, P3, P2 for a
//! single unit), the first block tells the message length, and a whole burst is decoded and its blocks go to the reassembly. Messages that are complete
//! (CRC-16 per block, CRC-24 for data frames) become decodes; repeats of the same message within 20 minutes are dropped.

use super::dsp::{BASE_RATE, Front, to_c};
use super::frame::{self, FrameType, Reassembly};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_kaws::cplx::C;
use rusty_air_sdr_kaws::{lattice, link, profile};

pub const ID: ModeId = ModeId("kaws");

/// Samples of noise kept in front of a burst for the decoder's noise estimate and the detector's noise percentile.
const PRE: usize = 4200;
const POST: usize = 1500;
/// The timing search around a hit when it is decoded.
const REFINE: usize = 1300;
/// Longest stretch of baseband kept (the longest burst, P0, is about 102 s).
const MAX_BUF: usize = 260 * 2400;
const REPEAT_WINDOW: f64 = 1200.0;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Group {
    Single,
    P1,
    P0,
}

impl Group {
    const ALL: [Group; 3] = [Group::Single, Group::P1, Group::P0];
    fn index(self) -> usize {
        self as usize
    }
    fn candidates(self) -> &'static [usize] {
        match self {
            Group::Single => &[5, 4, 3, 2],
            Group::P1 => &[1],
            Group::P0 => &[0],
        }
    }
    /// Search window length (samples) per detector run.
    fn window(self) -> usize {
        match self {
            Group::Single => 4800,
            Group::P1 => 12_000,
            Group::P0 => 12_000,
        }
    }
    fn offsets(self) -> Vec<usize> {
        let p = match self {
            Group::Single => 3,
            Group::P1 => 1,
            Group::P0 => 0,
        };
        link::layout(&profile::PROFILES[p], 1).unit_offsets
    }
}

#[derive(Debug)]
struct Hit {
    tau: u64,
    group: Group,
    next: usize,
    found: Option<(usize, usize)>,
}

struct Delivered {
    hash: u64,
    t: f64,
}

pub struct KawsRx {
    front: Front,
    tmp: Vec<Complex32>,
    buf: Vec<C>,
    base: u64,
    cursor: [u64; 3],
    offsets: [Vec<usize>; 3],
    hits: Vec<Hit>,
    busy_until: u64,
    reasm: Reassembly,
    done: Vec<Delivered>,
    status: RxStatus,
    last_good: Option<u64>,
    blocks_ok: [u64; 8],
    blocks_bad: u64,
    detections: u64,
    level: f32,
}

impl Default for KawsRx {
    fn default() -> Self {
        Self::new()
    }
}

fn burst_len(p: usize, n: usize) -> usize {
    link::layout(&profile::PROFILES[p], n.max(1)).total
}

impl KawsRx {
    pub fn new() -> Self {
        KawsRx {
            front: Front::new(),
            tmp: Vec::new(),
            buf: Vec::new(),
            base: 0,
            cursor: [0; 3],
            offsets: [
                Group::Single.offsets(),
                Group::P1.offsets(),
                Group::P0.offsets(),
            ],
            hits: Vec::new(),
            busy_until: 0,
            reasm: Reassembly::default(),
            done: Vec::new(),
            status: RxStatus::default(),
            last_good: None,
            blocks_ok: [0; 8],
            blocks_bad: 0,
            detections: 0,
            level: -120.0,
        }
    }

    fn end(&self) -> u64 {
        self.base + self.buf.len() as u64
    }

    fn slice(&self, from: u64, to: u64) -> &[C] {
        let a = from.saturating_sub(self.base) as usize;
        let b = (to.saturating_sub(self.base) as usize).min(self.buf.len());
        &self.buf[a.min(b)..b]
    }

    fn detect(&mut self) {
        for g in Group::ALL {
            let gi = g.index();
            let last = *self.offsets[gi].last().unwrap_or(&0);
            let w = g.window();
            loop {
                let ws = self.cursor[gi].max(self.base);
                let need = w + last + lattice::UNIT_LEN + 400;
                if self.end() < ws + need as u64 {
                    self.cursor[gi] = ws;
                    break;
                }
                let x = self.slice(ws, ws + need as u64);
                let det = lattice::detect(x, &self.offsets[gi], 0, w - 1);
                self.cursor[gi] = ws + w as u64;
                if det.stat >= link::detect_threshold(self.offsets[gi].len())
                    && det.tau.is_finite()
                    && det.tau >= 0.0
                {
                    let tau = ws + det.tau as u64;
                    if tau < self.busy_until {
                        continue;
                    }
                    // a unit seen from two windows, or a side peak of it: the decoder searches +-REFINE around the first hit
                    if self
                        .hits
                        .iter()
                        .any(|h| h.group == g && h.tau.abs_diff(tau) < lattice::UNIT_LEN as u64)
                    {
                        continue;
                    }
                    self.detections += 1;
                    log::debug!("kaws: lattice {g:?} at {tau} stat {:.1}", det.stat);
                    self.hits.push(Hit {
                        tau,
                        group: g,
                        next: 0,
                        found: None,
                    });
                }
            }
        }
    }

    /// Decode a burst of `n` blocks of profile `p` whose first unit is near `tau`; None while samples are missing.
    fn try_burst(&self, p: usize, n: usize, tau: u64) -> Option<link::RxResult> {
        let from = tau.saturating_sub(PRE as u64).max(self.base);
        let to = tau + (burst_len(p, n) + POST) as u64;
        if self.end() < to {
            return None;
        }
        let x = self.slice(from, to);
        let at = (tau - from) as usize;
        let lo = at.saturating_sub(REFINE);
        let hi = (at + REFINE).min(x.len().saturating_sub(lattice::UNIT_LEN + 1));
        let pr = &profile::PROFILES[p];
        if x.len() < 12_000 || hi < lo {
            return Some(link::RxResult::default());
        }
        let mut r = link::rx_burst(pr, n, x, lo, hi, pr.est_awgn_db);
        r.tau += from as f64;
        Some(r)
    }

    fn work_hits(&mut self, out: &mut RxOutput) {
        let mut i = 0;
        while i < self.hits.len() {
            let tau = self.hits[i].tau;
            if tau < self.busy_until && self.hits[i].found.is_none() {
                self.hits.remove(i);
                continue;
            }
            let mut finished = false;
            if let Some((p, n)) = self.hits[i].found {
                match self.try_burst(p, n, tau) {
                    None => {}
                    Some(r) => {
                        self.deliver_burst(p, &r, out);
                        finished = true;
                    }
                }
            } else {
                let cands = self.hits[i].group.candidates();
                loop {
                    let k = self.hits[i].next;
                    if k >= cands.len() {
                        finished = true;
                        break;
                    }
                    let p = cands[k];
                    let Some(r) = self.try_burst(p, 1, tau) else {
                        break;
                    };
                    self.hits[i].next += 1;
                    if !r.sync {
                        continue;
                    }
                    let pr = &profile::PROFILES[p];
                    let Some((bits, it)) = r.blocks.first() else {
                        continue;
                    };
                    if *it < 0 {
                        continue;
                    }
                    let Some((_, index, payload)) = frame::parse_block(pr.k, bits) else {
                        continue;
                    };
                    let usable = pr.k - frame::BLOCK_OVERHEAD;
                    let mut nb = 1usize;
                    if index == 0 {
                        let bits = frame::expected_message_bits(&payload);
                        if bits > 0 {
                            nb = bits.div_ceil(usable).clamp(1, blocks_per_burst(p));
                        }
                    }
                    let tau_r = r.tau.max(0.0) as u64;
                    if nb == 1 {
                        self.deliver_burst(p, &r, out);
                        finished = true;
                    } else {
                        self.hits[i].found = Some((p, nb));
                        self.hits[i].tau = tau_r;
                    }
                    break;
                }
            }
            if finished {
                self.hits.remove(i);
            } else {
                i += 1;
            }
        }
    }

    fn deliver_burst(&mut self, p: usize, r: &link::RxResult, out: &mut RxOutput) {
        if !r.sync {
            return;
        }
        let pr = &profile::PROFILES[p];
        let tau = r.tau.max(0.0) as u64;
        let n = r.blocks.len();
        let mut touched = Vec::new();
        let mut last_good = None;
        for (b, (bits, it)) in r.blocks.iter().enumerate() {
            if *it >= 0
                && let Some(id) = self.reasm.on_block(pr.k, bits)
            {
                last_good = Some(b);
                self.blocks_ok[p] += 1;
                if !touched.contains(&id) {
                    touched.push(id);
                }
            }
        }
        if let Some(lg) = last_good {
            self.blocks_bad += r.blocks[..lg].iter().filter(|b| b.1 < 0).count() as u64;
        } else {
            return;
        }
        self.busy_until = self.busy_until.max(tau + burst_len(p, n) as u64);
        self.last_good = Some(self.end());
        self.status.snr_db = Some(r.snr_db as f32);
        self.status.text = format!(
            "P{p} {}: SNR {:.1} dB, offset {:+.1} Hz, lattice {:.1}",
            pr.name, r.snr_db, r.delta_hz, r.stat
        );
        let t = self.end() as f64 / BASE_RATE;
        for id in touched {
            let Some(m) = self.reasm.message(id) else {
                continue;
            };
            self.reasm.forget(id);
            self.deliver(&m, p, r, id, t, out);
        }
    }

    fn deliver(
        &mut self,
        m: &[u8],
        p: usize,
        r: &link::RxResult,
        id: u8,
        t: f64,
        out: &mut RxOutput,
    ) {
        self.done.retain(|d| t - d.t <= REPEAT_WINDOW);
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for &b in m {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x100_0000_01b3);
        }
        if self.done.iter().any(|d| d.hash == h) {
            return;
        }
        self.done.push(Delivered { hash: h, t });
        let pname = format!("P{p} {}", profile::PROFILES[p].name);
        let snr = format!("{:.1}", r.snr_db);
        let off = format!("{:+.1}", r.delta_hz);
        let d = match frame::frame_type_of(m) {
            Some(FrameType::Chat) => {
                let Some(c) = frame::decode_chat(m) else {
                    return;
                };
                let to = if c.first_message {
                    c.to.clone()
                } else {
                    format!("#{:06X}", c.to_hash)
                };
                Decode::new(ID, format!("{} > {}: {}", c.from, to, c.text))
                    .field("type", "chat")
                    .field("from", &c.from)
                    .field("to", &to)
                    .field("text", &c.text)
                    .field("seq", c.seq)
            }
            Some(FrameType::BeaconShort) => {
                let Some(b) = frame::decode_beacon_short(m) else {
                    return;
                };
                let dbm = -40.0 + 0.5 * f64::from(b.power_step);
                let mut d = Decode::new(ID, format!("beacon {} {} {dbm:.1} dBm", b.call, b.grid))
                    .field("type", "beacon")
                    .field("call", &b.call)
                    .field("grid", &b.grid)
                    .field("eirp_dbm", format!("{dbm:.1}"));
                if let Some((la, lo)) = frame::grid_center(&b.grid) {
                    d = d.at(la, lo);
                }
                d
            }
            Some(FrameType::BeaconFull) => {
                let Some(b) = frame::decode_beacon_full(m) else {
                    return;
                };
                let dbm = -40.0 + 0.5 * f64::from(b.power_step);
                Decode::new(
                    ID,
                    format!(
                        "beacon {} {} {:.4} {:.4} {dbm:.1} dBm {}",
                        b.call, b.grid, b.lat, b.lon, b.text
                    ),
                )
                .field("type", "beacon_full")
                .field("call", &b.call)
                .field("grid", &b.grid)
                .field("eirp_dbm", format!("{dbm:.1}"))
                .field("text", &b.text)
                .at(b.lat, b.lon)
            }
            Some(FrameType::Data) => {
                let Some(bytes) = frame::decode_data(m) else {
                    return;
                };
                let hex: String = bytes.iter().take(32).map(|b| format!("{b:02x}")).collect();
                Decode::new(ID, format!("data {} bytes", bytes.len()))
                    .field("type", "data")
                    .field("bytes", bytes.len())
                    .field("hex", hex)
            }
            None => return,
        };
        self.status.decodes += 1;
        out.decodes.push(
            d.field("profile", pname)
                .field("snr_db", snr)
                .field("offset_hz", off)
                .field("msg_id", id),
        );
    }

    fn trim(&mut self) {
        let mut keep = self.end().saturating_sub(MAX_BUF as u64);
        let mut want = self.end();
        for c in self.cursor {
            want = want.min(c);
        }
        for h in &self.hits {
            want = want.min(h.tau.saturating_sub(PRE as u64));
        }
        keep = keep.max(want.min(self.end()));
        if keep > self.base {
            let k = ((keep - self.base) as usize).min(self.buf.len());
            self.buf.drain(..k);
            self.base += k as u64;
            let base = self.base;
            self.hits.retain(|h| h.tau >= base);
            for c in self.cursor.iter_mut() {
                *c = (*c).max(base);
            }
        }
    }

    fn table(&self, out: &mut RxOutput) {
        let rows = (0..6)
            .map(|p| {
                vec![
                    format!("P{p}"),
                    profile::PROFILES[p].name.to_string(),
                    self.blocks_ok[p].to_string(),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "kaws_profiles".into(),
            title: format!(
                "KAWS blocks (lattice detections {}, bad blocks {})",
                self.detections, self.blocks_bad
            ),
            columns: vec!["Profile".into(), "Name".into(), "Blocks OK".into()],
            rows,
        });
    }
}

/// Blocks a sender puts in one burst (blocksPerSlot of `kaws_sched.cpp`).
pub fn blocks_per_burst(p: usize) -> usize {
    let Some(pr) = profile::PROFILES.get(p) else {
        return 1;
    };
    if pr.slot_s == 0 || p <= 1 {
        return 1;
    }
    let block_s = (pr.block_symbols() * pr.symbol_samples() * pr.reps) as f64 / BASE_RATE;
    let room = f64::from(pr.slot_s) - 1.5 - 3.0 - 3.5 - 1.0;
    ((room / block_s + 1e-9).floor() as usize).max(1)
}

impl Receiver for KawsRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut tmp = std::mem::take(&mut self.tmp);
        self.front.process(iq, &mut tmp);
        if !tmp.is_empty() {
            let p = tmp.iter().map(|v| v.norm_sqr()).sum::<f32>() / tmp.len() as f32;
            if p.is_finite() {
                self.level = 0.9 * self.level + 0.1 * (10.0 * p.max(1e-12).log10());
            }
        }
        self.buf.extend(tmp.iter().map(|&v| to_c(v)));
        self.tmp = tmp;
        let before = self.status.decodes;
        self.detect();
        self.work_hits(out);
        self.trim();
        self.status.locked = self
            .last_good
            .is_some_and(|g| self.end().saturating_sub(g) < 300 * 2400);
        self.status.level_db = self.level;
        if self.status.decodes != before {
            self.table(out);
        }
    }

    fn status(&self) -> RxStatus {
        self.status.clone()
    }

    fn reset(&mut self) {
        let decodes = self.status.decodes;
        *self = KawsRx::new();
        self.status.decodes = decodes;
    }
}
