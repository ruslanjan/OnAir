// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The TETRA DMO receiver (a port of `tetradmo_rx.cpp`): complex baseband at 72 kHz (4 samples per symbol), root raised
//! cosine filter, the differential symbol at every sample. The DSB is found by the differential correlation against
//! its 38-bit training sequence, which needs no carrier recovery; the rotation of that correlator gives the frequency
//! error. A found DSB is demodulated and its SCH/S and SCH/H decoded. With the slot clock of a good DSB, the following
//! slots are read for normal bursts (22-bit training): SCH/F and STCH signalling, and the traffic bursts, which are
//! counted (the speech codec is not part of this port; encrypted calls are listed, never decoded).

use super::ID;
use super::proto::*;
use crate::common::clean;
use onair_core::{Complex32, Decode, Receiver, RxOutput, RxStatus, TableOut};
use onair_mode_dmr::tetra::phy::{
    BSCH, SCH_F, SCH_HD, SPS, TRAIN_N, TRAIN_P, TRAIN_Y, decode_channel, dibit_phase, rrc,
    scrambler_init,
};
use std::collections::HashMap;
use std::f64::consts::PI;

pub const RATE: f64 = 72_000.0;
const BUF: usize = 1 << 15;
const MASK: u64 = (BUF - 1) as u64;
const BURST_LAST_SYM: i64 = 235;
const TRAIN_LAST_SYM: i64 = 126;
const AFTER_TRAIN: u64 = ((BURST_LAST_SYM - TRAIN_LAST_SYM) * SPS as i64 + 8) as u64;
const DSB_THRESH: f64 = 0.80;
const DNB_THRESH: f64 = 0.72;
const SLOT_S: u64 = 1020;
const SYNC_HOLD: u64 = (RATE * 1.5) as u64;
const LOCK_SEC: f64 = 5.0;
const MIN_LEVEL: f64 = 1e-9;
const REPEAT_SEC: f64 = 2.0;
const MAX_CALLS: usize = 100;

fn corr_taps(bits: &[u8]) -> Vec<Complex32> {
    bits.chunks(2)
        .map(|d| {
            let p = f64::from(dibit_phase(d[0], d[1])) * PI / 4.0;
            Complex32::new(p.cos() as f32, -p.sin() as f32)
        })
        .collect()
}

#[derive(Clone, Debug)]
struct Call {
    src: u32,
    dest: u32,
    mni: u32,
    comm: u32,
    group: bool,
    encrypted: bool,
    e2e: bool,
    circuit: u32,
    priority: u32,
    start: f64,
    last: f64,
    traffic: u64,
    active: bool,
}

pub struct DmoRx {
    rrc: Vec<f32>,
    hist: Vec<Complex32>,
    hpos: usize,
    y: Vec<Complex32>,
    d: Vec<Complex32>,
    n: u64,
    cy: Vec<Complex32>,
    cn: Vec<Complex32>,
    cp: Vec<Complex32>,
    power: f64,
    burst_power: f64,
    last_dsb: f64,
    // slot clock
    timed: bool,
    next_train: u64,
    slot: u32,
    frame: u32,
    misses: u64,
    // the call on air
    dcc: Option<u32>,
    comm_type: u32,
    ai_state: u32,
    setup_known: bool,
    e2e: bool,
    call: Option<usize>,
    calls: Vec<Call>,
    // hunt
    hunt_active: bool,
    hunt_best: f64,
    hunt_at: u64,
    hunt_end: u64,
    hunt_ph: f64,
    // counters
    dsb_n: u64,
    dnb_n: u64,
    sch_ok: u64,
    bad: u64,
    traffic: u64,
    cfo_hz: f64,
    recent: HashMap<(u32, u32, u32, u32), f64>,
    decodes: u64,
    calls_dirty: bool,
    out: Vec<Decode>,
}

impl Default for DmoRx {
    fn default() -> Self {
        Self::new()
    }
}

impl DmoRx {
    pub fn new() -> DmoRx {
        let rrc = rrc(SPS, 6);
        let l = rrc.len();
        DmoRx {
            rrc,
            hist: vec![Complex32::new(0.0, 0.0); 2 * l],
            hpos: 0,
            y: vec![Complex32::new(0.0, 0.0); BUF],
            d: vec![Complex32::new(0.0, 0.0); BUF],
            n: 0,
            cy: corr_taps(&TRAIN_Y),
            cn: corr_taps(&TRAIN_N),
            cp: corr_taps(&TRAIN_P),
            power: 0.0,
            burst_power: 0.0,
            last_dsb: -1e9,
            timed: false,
            next_train: 0,
            slot: 1,
            frame: 1,
            misses: 0,
            dcc: None,
            comm_type: 0,
            ai_state: 0,
            setup_known: false,
            e2e: false,
            call: None,
            calls: Vec::new(),
            hunt_active: false,
            hunt_best: 0.0,
            hunt_at: 0,
            hunt_end: 0,
            hunt_ph: 0.0,
            dsb_n: 0,
            dnb_n: 0,
            sch_ok: 0,
            bad: 0,
            traffic: 0,
            cfo_hz: 0.0,
            recent: HashMap::new(),
            decodes: 0,
            calls_dirty: false,
            out: Vec::new(),
        }
    }

    fn time(&self) -> f64 {
        self.n as f64 / RATE
    }
    fn d_at(&self, i: u64) -> Complex32 {
        self.d[(i & MASK) as usize]
    }
    fn y_at(&self, i: u64) -> Complex32 {
        self.y[(i & MASK) as usize]
    }

    fn corr_at(&self, c: &[Complex32], last: u64) -> (f64, f64) {
        let m = c.len() as u64;
        let mut sum = Complex32::new(0.0, 0.0);
        let mut e = 0f64;
        for (k, t) in c.iter().enumerate() {
            let v = self.d_at(last.wrapping_sub((m - 1 - k as u64) * SPS as u64));
            sum += v * t;
            e += f64::from(v.norm());
        }
        let ph = f64::from(sum.im.atan2(sum.re));
        if e > 0.0 {
            (f64::from(sum.norm()) / e, ph)
        } else {
            (0.0, ph)
        }
    }

    fn llr_bits(&self, last: u64, rot: f64, sym0: i64, count: usize) -> Vec<f32> {
        let de = Complex32::new(rot.cos() as f32, -rot.sin() as f32);
        let mut out = Vec::with_capacity(2 * count);
        for k in 0..count as i64 {
            let off = (sym0 + k - TRAIN_LAST_SYM) * SPS as i64;
            let v = self.d_at(last.wrapping_add_signed(off)) * de;
            out.push(-v.im); // bit 1: the negative phase steps
            out.push(-v.re); // bit 2: the steps beyond +-pi/2
        }
        let e: f64 = out.iter().map(|&x| f64::from(x) * f64::from(x)).sum();
        let g = if e > 0.0 {
            (2.0 / (e / out.len() as f64).sqrt()) as f32
        } else {
            1.0
        };
        out.iter_mut().for_each(|x| *x *= g);
        out
    }

    fn body_power(&self, last: u64) -> f64 {
        (0..18)
            .map(|k| f64::from(self.y_at(last.wrapping_sub(k * SPS as u64)).norm_sqr()))
            .sum::<f64>()
            / 18.0
    }

    fn end_call(&mut self) {
        if let Some(i) = self.call.take()
            && let Some(c) = self.calls.get_mut(i)
        {
            c.active = false;
            let c = c.clone();
            let dur = (c.last - c.start).max(0.0);
            let d = Decode::new(
                ID,
                format!(
                    "TETRA DMO {} call {} -> {}, MNI {}, {}{}: {} traffic bursts, {:.1} s",
                    if c.group { "group" } else { "individual" },
                    c.src,
                    c.dest,
                    mni_text(c.mni),
                    comm_name(c.comm),
                    if c.e2e {
                        ", end-to-end encrypted"
                    } else if c.encrypted {
                        ", air interface encrypted"
                    } else {
                        ", clear"
                    },
                    c.traffic,
                    dur
                ),
            )
            .field("type", "call")
            .field("src", c.src)
            .field("dest", c.dest)
            .field("mni", mni_text(c.mni))
            .field("group", c.group)
            .field("encrypted", c.encrypted)
            .field("e2e", c.e2e)
            .field("comm", comm_name(c.comm))
            .field("circuit_mode", c.circuit)
            .field("priority", c.priority)
            .field("traffic_bursts", c.traffic)
            .field("duration_s", format!("{dur:.2}"));
            self.emit(d);
            self.calls_dirty = true;
        }
        self.dcc = None;
        self.setup_known = false;
        self.e2e = false;
    }

    fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        if self.out.len() < 256 {
            self.out.push(d);
        }
    }

    fn start_call(&mut self, m: &DmMessage) {
        let now = self.time();
        let enc = self.ai_state != 0 || (m.setup_known && m.e2e_encrypted);
        if let Some(i) = self.call
            && let Some(c) = self.calls.get_mut(i)
            && c.src == m.src
            && c.dest == m.dest
            && c.mni == m.mni
        {
            c.last = now;
            c.encrypted |= enc;
            if m.setup_known {
                c.e2e = m.e2e_encrypted;
                c.group = m.group_call;
            }
            return;
        }
        self.end_call();
        if self.calls.len() >= MAX_CALLS {
            self.calls.remove(0);
        }
        self.calls.push(Call {
            src: m.src,
            dest: m.dest,
            mni: m.mni,
            comm: self.comm_type,
            group: if m.setup_known { m.group_call } else { true },
            encrypted: enc,
            e2e: m.setup_known && m.e2e_encrypted,
            circuit: m.circuit_mode,
            priority: m.priority,
            start: now,
            last: now,
            traffic: 0,
            active: true,
        });
        self.call = Some(self.calls.len() - 1);
        self.calls_dirty = true;
    }

    fn handle_message(&mut self, burst: &str, m: &DmMessage, frame: u32, slot: u32) {
        let t = m.message_type;
        let now = self.time();
        let key = (t, m.src, m.dest, m.mni);
        let fresh = self.recent.get(&key).is_none_or(|&l| now - l > REPEAT_SEC);
        self.recent.retain(|_, l| now - *l <= REPEAT_SEC);
        if self.recent.len() < 256 {
            self.recent.insert(key, now);
        }
        if fresh {
            let enc = self.ai_state != 0 || (m.setup_known && m.e2e_encrypted);
            let d = Decode::new(ID, format!("TETRA DMO {}", describe(m)))
                .field("type", dm_name(t))
                .field("burst", burst)
                .field("src", m.src)
                .field("dest", m.dest)
                .field("mni", mni_text(m.mni))
                .field("frame", frame)
                .field("slot", slot)
                .field("comm", comm_name(self.comm_type))
                .field("encrypted", enc)
                .field("cfo_hz", format!("{:.0}", self.cfo_hz));
            self.emit(d);
        }
        let setup = t == DM_SETUP || t == DM_SETUP_PRES;
        if setup || t == DM_CONNECT_ACK || t == DM_OCCUPIED {
            self.dcc = Some(dcc_init(m.mni, m.src));
            if setup {
                self.setup_known = true;
                self.e2e = m.e2e_encrypted;
            }
            self.start_call(m);
        } else if t == DM_RELEASE || t == DM_TX_CEASED {
            self.end_call();
        }
    }

    fn decode_dsb(&mut self, last: u64, rot: f64) {
        let sb = self.llr_bits(last, rot, SB_AT as i64 / 2 + 1, 60);
        let bk = self.llr_bits(last, rot, BKN2_AT as i64 / 2 + 1, 108);
        let z = scrambler_init(0, 0, 0);
        let Some(s60) = decode_channel(&sb, BSCH, z) else {
            self.bad += 1;
            return;
        };
        let Some(ss) = parse_sync_s(&s60) else {
            self.bad += 1;
            return;
        };
        self.burst_power = self.body_power(last);
        self.dsb_n += 1;
        self.last_dsb = self.time();
        // the rotation per symbol is the frequency error
        self.cfo_hz = rot / (2.0 * PI) * (RATE / SPS as f64);
        self.comm_type = ss.comm_type;
        self.ai_state = ss.ai_enc_state;
        self.timed = true;
        self.misses = 0;
        self.next_train = last + SLOT_S;
        self.slot = ss.slot + 1;
        self.frame = ss.frame;
        if self.slot > 4 {
            self.slot = 1;
            self.frame = if ss.frame >= 18 { 1 } else { ss.frame + 1 };
        }
        match decode_channel(&bk, SCH_HD, z).and_then(|h| parse_sync_h(&h)) {
            Some(m) => {
                self.sch_ok += 1;
                self.handle_message("DSB", &m, ss.frame, ss.slot);
            }
            None => self.bad += 1,
        }
    }

    fn dmac(&mut self, t: &[u8], frame: u32, slot: u32) {
        let Some(d) = parse_dmac_data(t, self.comm_type) else {
            return;
        };
        if d.null_pdu || d.msg.message_type == DM_SETUP || d.msg.message_type == DM_SETUP_PRES {
            return; // a set-up is read on a DSB, where its dependent elements are decoded
        }
        self.handle_message("DNB", &d.msg, frame, slot);
    }

    fn traffic_burst(&mut self) {
        self.traffic += 1;
        if let Some(i) = self.call
            && let Some(c) = self.calls.get_mut(i)
        {
            c.traffic += 1;
            c.last = self.n as f64 / RATE;
        }
    }

    fn decode_dnb(&mut self, last: u64, rot: f64, two: bool, frame: u32, slot: u32) {
        self.dnb_n += 1;
        let Some(dcc) = self.dcc else {
            self.bad += 1;
            return;
        };
        let b1 = self.llr_bits(last, rot, BKN1_AT as i64 / 2 + 1, 108);
        let b2 = self.llr_bits(last, rot, BKN2_AT as i64 / 2 + 1, 108);
        if !two {
            let f: Vec<f32> = b1.iter().chain(b2.iter()).copied().collect();
            if let Some(t) = decode_channel(&f, SCH_F, dcc) {
                self.sch_ok += 1;
                self.dmac(&t, frame, slot);
                return;
            }
            self.traffic_burst();
        } else {
            if let Some(t) = decode_channel(&b1, SCH_HD, dcc) {
                self.sch_ok += 1;
                self.dmac(&t, frame, slot);
            }
            if let Some(t) = decode_channel(&b2, SCH_HD, dcc) {
                self.sch_ok += 1;
                self.dmac(&t, frame, slot);
            } else {
                self.traffic_burst();
            }
        }
    }

    fn slot_tick(&mut self) {
        let (mut best_m, mut best_rot, mut two, mut best) = (0.0, 0.0, false, 0u64);
        for di in -2i64..=2 {
            let t = self.next_train.wrapping_add_signed(di);
            let (a, pa) = self.corr_at(&self.cn, t);
            let (b, pb) = self.corr_at(&self.cp, t);
            if a > best_m {
                (best_m, best_rot, two, best) = (a, pa, false, t);
            }
            if b > best_m {
                (best_m, best_rot, two, best) = (b, pb, true, t);
            }
        }
        if best_m >= DNB_THRESH && self.body_power(best) > 0.3 * self.burst_power {
            self.misses = 0;
            let (f, s) = (self.frame, self.slot);
            self.decode_dnb(best, best_rot, two, f, s);
            self.next_train = best + SLOT_S;
        } else {
            self.next_train += SLOT_S;
            self.misses += 1;
            if self.misses > SYNC_HOLD / SLOT_S {
                self.timed = false;
                self.end_call();
            }
        }
        self.slot += 1;
        if self.slot > 4 {
            self.slot = 1;
            self.frame += 1;
            if self.frame > 18 {
                self.frame = 1;
            }
        }
    }

    fn sample(&mut self, v: Complex32) {
        let l = self.rrc.len();
        self.hist[self.hpos] = v;
        self.hist[self.hpos + l] = v;
        self.hpos = (self.hpos + 1) % l;
        let mut s = Complex32::new(0.0, 0.0);
        for (h, t) in self.hist[self.hpos..self.hpos + l]
            .iter()
            .zip(self.rrc.iter())
        {
            s += h * *t;
        }
        let n = self.n;
        self.y[(n & MASK) as usize] = s;
        let dv = s * self.y_at(n.wrapping_sub(SPS as u64)).conj();
        self.d[(n & MASK) as usize] = dv;
        self.power += (f64::from(s.norm_sqr()) - self.power) * 0.002;
        if self.timed && n + 1 >= self.next_train + AFTER_TRAIN + 4 {
            self.n += 1;
            self.slot_tick();
            return;
        }
        // the DSB hunt: at every sample, then the best of the next few samples
        if n >= 1024 && self.power > MIN_LEVEL {
            let (m, ph) = self.corr_at(&self.cy, n);
            if m > DSB_THRESH {
                if !self.hunt_active || m > self.hunt_best {
                    self.hunt_best = m;
                    self.hunt_at = n;
                    self.hunt_ph = ph;
                }
                if !self.hunt_active {
                    self.hunt_active = true;
                    self.hunt_end = n + 8;
                }
            }
        }
        if self.hunt_active && n >= self.hunt_end && n >= self.hunt_at + AFTER_TRAIN + 4 {
            self.hunt_active = false;
            let (a, p) = (self.hunt_at, self.hunt_ph);
            self.decode_dsb(a, p);
        }
        self.n += 1;
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "calls".into(),
            title: "TETRA DMO calls".into(),
            columns: [
                "Source",
                "Destination",
                "MNI",
                "Kind",
                "Encryption",
                "Traffic bursts",
                "Duration (s)",
                "State",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .calls
                .iter()
                .rev()
                .map(|c| {
                    vec![
                        c.src.to_string(),
                        c.dest.to_string(),
                        mni_text(c.mni),
                        if c.group { "group" } else { "individual" }.into(),
                        if c.e2e {
                            "end-to-end"
                        } else if c.encrypted {
                            "air interface"
                        } else {
                            "clear"
                        }
                        .into(),
                        c.traffic.to_string(),
                        format!("{:.1}", (c.last - c.start).max(0.0)),
                        if c.active { "on air" } else { "ended" }.into(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for DmoRx {
    fn mode(&self) -> onair_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.sample(clean(x));
        }
        out.decodes.append(&mut self.out);
        if self.calls_dirty {
            self.calls_dirty = false;
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        let locked = self.time() - self.last_dsb < LOCK_SEC;
        let active = self.calls.iter().filter(|c| c.active).count();
        let text = format!(
            "{}, {} DSB, {} DNB, {} traffic bursts, {} bad{}{}",
            if locked { "locked" } else { "listening" },
            self.dsb_n,
            self.dnb_n,
            self.traffic,
            self.bad,
            if active > 0 {
                format!(", {active} call on air")
            } else {
                String::new()
            },
            if locked {
                format!(", {}, CFO {:.0} Hz", comm_name(self.comm_type), self.cfo_hz)
            } else {
                String::new()
            }
        );
        RxStatus {
            locked,
            level_db: crate::common::db(self.power) as f32,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        *self = DmoRx::new();
    }
}
