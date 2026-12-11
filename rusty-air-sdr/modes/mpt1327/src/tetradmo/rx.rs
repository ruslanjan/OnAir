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
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_mode_dmr::tetra::phy::{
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

mod calls;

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
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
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
