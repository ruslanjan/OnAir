// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LR-FHSS receiver. Port of core/src/lrfhss/lrfhss_rx.cpp.
//!
//! The input rate is Np x 488.28125 Hz (Np = 1024, 2048 or 4096: 0.5, 1 or 2 Msps), so one symbol is Np samples and one FFT
//! bin is one symbol rate. A ring keeps the last 0.8 s. Every Np samples an FFT updates a smoothed power per bin; a bin group
//! that stays above a per-bin noise floor is a carrier candidate. After 144 symbols the window of the candidate is mixed to
//! its carrier and cut into 1/16-symbol sums: sliding sums over one symbol are integrate-and-dump values, and the phase step
//! between two of them half a symbol apart is the GMSK bit. The squared steps have a line at the symbol rate whose phase is
//! the carrier error and whose position is the timing. The 32-bit sync word is correlated in both polarities and the header
//! is decoded (CRC-8). The header names the hop sequence, so every payload fragment's carrier is known; its time is found by
//! fitting one inter-hop gap to the energy edges of all fragments, and the soft symbols go to the payload decoder (CRC-16).
//! Everything runs per sample, so any block split gives the same decodes.

use super::proto::{self, HDR_SYMS, Header, PAY_HOP_SYMS, SYM_RATE, SYNC_WORD};
use crate::util::hex;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_mode_mesh::proto::decode_lorawan;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

mod detect;
mod packet;

type C32 = Complex32;
type C64 = rustfft::num_complex::Complex<f64>;

const KCH: usize = 16;
const PRE: i64 = 26;
const WIN_SYMS: i64 = 170;
const TRIGGER: i64 = 144;
const DET: f32 = 1.6;
const WARM: i64 = 48;
const ALPHA: f32 = 1.0 / 16.0;
const ODD: f64 = 244.140625;
const MAX_PKTS: usize = 16;
const ROWS_MAX: usize = 200;

#[derive(Clone, Copy, Default)]
struct Trk {
    k: usize,
    b0: i64,
    b_last: i64,
    missed: i32,
    evaluated: bool,
    matched: bool,
    best: f32,
    f0: f64,
}

struct HdrFound {
    h: Header,
    t: f64,
    f: f64,
    snr: f32,
    level: f32,
}

struct Rep {
    idx: u8,
    t: f64,
}

#[derive(Clone, Default)]
struct Frag {
    ok: bool,
    r0: i64,
    l: usize,
    z: Vec<C32>,
    pe: Vec<f64>,
    pt: f32,
    mu: f64,
    cmin: f64,
    cmax: f64,
    smin: i64,
    smax: i64,
    sbest: i64,
}

struct Pkt {
    h: Header,
    n_grid: usize,
    nf: usize,
    headers_max: usize,
    pos: Vec<i32>,
    reps: Vec<Rep>,
    anchor_t: f64,
    anchor_f: f64,
    anchor_idx: u8,
    f_centre: f64,
    t_end: f64,
    gap: f64,
    gap_sig: f64,
    next_frag: usize,
    frags: Vec<Frag>,
    snr: f32,
    level: f32,
}

struct Seen {
    phy: Vec<u8>,
    fc: f64,
    t: f64,
}

struct Row {
    sec: f64,
    freq: f64,
    level: f32,
    seq_id: u32,
    cr: u8,
    ocw: u32,
    headers: usize,
    len: usize,
    hops: String,
    summary: String,
    hex: String,
}

fn make_z(w: &[C32]) -> Vec<C32> {
    let n = w.len();
    if n < KCH {
        return Vec::new();
    }
    let nz = n - KCH + 1;
    let mut z = Vec::with_capacity(nz);
    let mut s = C64::new(0.0, 0.0);
    for v in &w[..KCH] {
        s += C64::new(v.re as f64, v.im as f64);
    }
    z.push(C32::new(s.re as f32, s.im as f32));
    for m in 1..nz {
        let a = w[m + KCH - 1];
        let b = w[m - 1];
        s += C64::new(a.re as f64 - b.re as f64, a.im as f64 - b.im as f64);
        z.push(C32::new(s.re as f32, s.im as f32));
    }
    z
}

fn step_of(z: &[C32], m: usize) -> C32 {
    z[m] * z[m - KCH].conj()
}

fn cr_name(cr: u8) -> &'static str {
    match cr {
        0 => "1/3",
        1 => "2/3",
        2 => "1/2",
        _ => "5/6",
    }
}

/// Mean of the strongest `q` values (partially sorts `v`).
fn top_mean(v: &mut [f32], q: usize) -> f64 {
    let q = q.clamp(1, v.len().max(1));
    if v.is_empty() {
        return 0.0;
    }
    if q < v.len() {
        v.select_nth_unstable_by(q, |a, b| b.total_cmp(a));
    }
    v[..q].iter().map(|&x| x as f64).sum::<f64>() / q as f64
}

pub struct LrfhssReceiver {
    id: ModeId,
    rate: f64,
    running: bool,
    /// Operating channel width to accept (kHz), 0: any.
    ocw_khz: u32,
    np: usize,
    d: usize,
    fs_o: f64,
    ring: Vec<C32>,
    ring_len: i64,
    n_out: i64,
    wr: usize,
    fft: Option<Arc<dyn Fft<f32>>>,
    fbuf: Vec<C32>,
    scratch: Vec<C32>,
    s: Vec<f32>,
    nb: Vec<f32>,
    ev: Vec<f32>,
    tv: Vec<f32>,
    noise: f64,
    trks: Vec<Trk>,
    pkts: Vec<Pkt>,
    recent: Vec<Seen>,
    rows: Vec<Row>,
    pending: Vec<Decode>,
    ok: u64,
    /// The lock: packets with a good CRC, held for seconds of input.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    bad: u64,
    last_snr: f32,
    level: f32,
}

impl LrfhssReceiver {
    pub fn new(id: ModeId, rate: f64) -> Self {
        let mut r = LrfhssReceiver {
            id,
            rate,
            running: false,
            ocw_khz: 0,
            np: 0,
            d: 0,
            fs_o: 0.0,
            ring: Vec::new(),
            ring_len: 0,
            n_out: 0,
            wr: 0,
            fft: None,
            fbuf: Vec::new(),
            scratch: Vec::new(),
            s: Vec::new(),
            nb: Vec::new(),
            ev: Vec::new(),
            tv: Vec::new(),
            noise: 1.0,
            trks: Vec::new(),
            pkts: Vec::new(),
            recent: Vec::new(),
            rows: Vec::new(),
            pending: Vec::new(),
            ok: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(30.0),
            bad: 0,
            last_snr: 0.0,
            level: -200.0,
        };
        r.reset_state();
        r
    }

    fn reset_state(&mut self) {
        self.trks.clear();
        self.pkts.clear();
        self.recent.clear();
        self.n_out = 0;
        self.wr = 0;
        self.np = [1024usize, 2048, 4096]
            .into_iter()
            .find(|&n| (self.rate - n as f64 * SYM_RATE).abs() < 1e-6 * self.rate)
            .unwrap_or(0);
        self.running = self.np > 0;
        if !self.running {
            return;
        }
        let np = self.np;
        self.d = np / KCH;
        self.fs_o = np as f64 * SYM_RATE;
        let n_blk = (0.8 * self.fs_o / np as f64).ceil() as i64;
        self.ring_len = n_blk * np as i64;
        self.ring = vec![C32::new(0.0, 0.0); self.ring_len as usize];
        let fft = FftPlanner::new().plan_fft_forward(np);
        self.scratch = vec![C32::new(0.0, 0.0); fft.get_inplace_scratch_len()];
        self.fft = Some(fft);
        self.fbuf = vec![C32::new(0.0, 0.0); np];
        self.s = vec![0.0; np];
        self.nb = vec![0.0; np];
        self.ev = vec![0.0; np];
        self.tv = vec![0.0; np];
        self.noise = 1.0;
    }

    fn push_out(&mut self, v: C32) {
        self.ring[self.wr] = v;
        self.wr += 1;
        if self.wr == self.ring_len as usize {
            self.wr = 0;
        }
        self.n_out += 1;
        if self.n_out % self.np as i64 == 0 {
            self.block(self.n_out / self.np as i64 - 1);
        }
    }
}

const OCW_CHOICES: &[&str] = &["auto", "137", "336", "1523"];

impl Receiver for LrfhssReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.lock_hold.count(self.ok, iq.len() as f64 / self.rate.max(1.0));
        if iq.is_empty() {
            return;
        }
        let mut pw = 0f64;
        for x in iq {
            if x.re.is_finite() && x.im.is_finite() {
                pw += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            }
        }
        self.level = (10.0 * (pw / iq.len() as f64 + 1e-20).log10()) as f32;
        if !self.running {
            return;
        }
        let before = self.ok;
        for &x in iq {
            let v = if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                C32::new(0.0, 0.0)
            };
            self.push_out(v);
        }
        out.decodes.append(&mut self.pending);
        if self.ok != before {
            self.table(out);
        }
    }

    fn status(&self) -> RxStatus {
        let text = if !self.running {
            "LR-FHSS needs 0.5, 1 or 2 Msps".to_string()
        } else if self.ok == 0 && self.bad == 0 {
            format!("searching, {} packets in progress", self.pkts.len())
        } else {
            format!("{} packets ({} payload CRC failed)", self.ok, self.bad)
        };
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: self.level,
            snr_db: (self.ok > 0).then_some(self.last_snr),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.rows.clear();
        self.pending.clear();
        self.ok = 0;
        self.bad = 0;
        self.reset_state();
    }

    fn params(&self) -> Vec<Param> {
        let v = if self.ocw_khz == 0 {
            "auto".to_string()
        } else {
            self.ocw_khz.to_string()
        };
        vec![Param::choice(
            "ocw",
            "Operating channel width kHz",
            &v,
            OCW_CHOICES,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "ocw" => {
                self.ocw_khz = match value {
                    "auto" | "0" => 0,
                    v => match v.parse::<u32>() {
                        Ok(k) if (30..=1600).contains(&k) => k,
                        _ => {
                            return Err(Error::Format(format!("\"{value}\": not a channel width")));
                        }
                    },
                };
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
