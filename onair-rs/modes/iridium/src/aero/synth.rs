// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat Aero test signal (port of aero_gen.cpp): P channels carrying system tables, logons and ACARS uplinks to six aircraft
//! over the Gulf and the Indian Ocean, plus position reports from the aircraft (sent as downlinks on the same channels so the map has
//! something to show; a real P channel carries uplinks only). The C++ sends five of the six reports as ADS-C, which this port does not
//! decode, so here every aircraft sends the ARINC 702 text "POS" report. The aircraft fly 20 times faster than real.
//! Channels relative to the tuned frequency: 10500 bit/s at -50 kHz, 1200 bit/s at +150 kHz, 600 bit/s at +100 kHz, each with
//! its own small carrier offset and a slow drift.

use super::demod::Modulator;
use super::phy::{FrameEncoder, frame_format, header, su_set_crc};
use super::su::{self, Acars, Logon, Su};
use crate::util::Noise;
use onair_core::{Complex32 as C, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub struct Plane {
    pub aes: u32,
    pub reg: &'static str,
    pub flight: &'static str,
}

pub const PLANES: [Plane; 6] = [
    Plane {
        aes: 0x896411,
        reg: "A6-EUA",
        flight: "EK0501",
    },
    Plane {
        aes: 0x8963A2,
        reg: "A6-ETA",
        flight: "EY0234",
    },
    Plane {
        aes: 0x06A1C3,
        reg: "A7-BAB",
        flight: "QR0960",
    },
    Plane {
        aes: 0x800B21,
        reg: "VT-ANA",
        flight: "AI0995",
    },
    Plane {
        aes: 0x76CC45,
        reg: "9V-SMF",
        flight: "SQ0495",
    },
    Plane {
        aes: 0x70C072,
        reg: "A4O-SA",
        flight: "WY0601",
    },
];

pub const SCRIPT: [(usize, &str, &str); 12] = [
    (0, "H1", "WX OMDB 071300Z 32012KT CAVOK 35/17 Q1008 NOSIG"),
    (2, "5Z", "/DOH OPS GATE C12 STAND 214 ETA 1415Z PAX CONX 38"),
    (4, "SA", "0EV142652V"),
    (3, "_d", ""),
    (
        5,
        "H1",
        "ATIS OOMS INFO D 1350Z RWY 08 ILS EXP 04012KT 9999 FEW030 33/21 Q1006",
    ),
    (
        1,
        "H1",
        "WX VOMM 071330Z 09008KT 6000 HZ SCT020 31/26 Q1004 VABB 071330Z 27010KT 3000 HZ NSC 30/24 Q1005",
    ),
    (0, "5Z", "/EK OPS PLS ADVISE FUEL REMAINING ON ARR DXB"),
    (
        4,
        "H1",
        "FREE TEXT CREW REST AREA RESET DONE NO FURTHER ACTION MX CONTROL SIN",
    ),
    (2, "SA", "0LS1405K2"),
    (
        3,
        "H1",
        "ROUTE AMDT AFTER RASKI DCT PRA L301 THEN AS FILED TO VOMM",
    ),
    (1, "5Z", "/AUH OPS NEW STAND 63 ARR BELT 4"),
    (5, "_d", ""),
];

pub const GES: i32 = 5;

/// (lat, lon, track deg, knots, altitude ft)
const ROUTES: [(f64, f64, f64, f64, i32); 6] = [
    (25.60, 56.80, 105.0, 480.0, 37000),
    (24.10, 60.20, 95.0, 470.0, 39000),
    (23.20, 64.10, 125.0, 490.0, 35000),
    (20.50, 66.20, 300.0, 460.0, 33000),
    (14.80, 71.90, 290.0, 485.0, 38000),
    (22.30, 59.60, 140.0, 450.0, 36000),
];
const TIME_SCALE: f64 = 20.0;
const START_SEC: f64 = 12.0 * 3600.0 + 50.0 * 60.0;

pub fn route_at(i: usize, t: f64) -> (f64, f64) {
    let r = ROUTES[i % 6];
    let nm = r.3 * t * TIME_SCALE / 3600.0;
    let a = r.2.to_radians();
    let lat = r.0 + nm * a.cos() / 60.0;
    let lon = r.1 + nm * a.sin() / (60.0 * lat.to_radians().cos());
    (lat, lon)
}

/// The text POS report aircraft `i` sends at stream time t (report number n).
pub fn position_report(i: usize, t: f64, n: usize) -> Acars {
    let p = &PLANES[i % 6];
    let r = ROUTES[i % 6];
    let (lat, lon) = route_at(i, t);
    let sim = START_SEC + t * TIME_SCALE;
    let (la, lo) = (lat.abs(), lon.abs());
    let (lad, lod) = (la as i32, lo as i32);
    let lam = (((la - lad as f64) * 600.0).round() as i32).min(599);
    let lom = (((lo - lod as f64) * 600.0).round() as i32).min(599);
    let s = (sim % 86400.0) as i32;
    let s2 = ((sim + 900.0) % 86400.0) as i32;
    let text = format!(
        "#M1BPOS{}{:02}{:03}{}{:03}{:03},PARAR,{:02}{:02}{:02},{:03},TOTOX,{:02}{:02}{:02},ORMAR,M47,28030,450",
        if lat < 0.0 { 'S' } else { 'N' },
        lad,
        lam,
        if lon < 0.0 { 'W' } else { 'E' },
        lod,
        lom,
        s / 3600,
        s / 60 % 60,
        s % 60,
        r.4 / 100,
        s2 / 3600,
        s2 / 60 % 60,
        s2 % 60
    );
    Acars {
        aes_id: p.aes,
        ges_id: GES,
        uplink: false,
        mode: "2".into(),
        registration: p.reg.into(),
        flight: p.flight.into(),
        msg_no: format!("M{:02}{}", n % 100, (b'A' + (n % 26) as u8) as char),
        block_id: ((b'1' + (n % 9) as u8) as char).to_string(),
        label: "H1".into(),
        text,
        crc_ok: true,
        ..Default::default()
    }
}

const TAPS: usize = 8;
const PHASES: usize = 1024;

fn interp_table() -> Vec<f32> {
    let mut tab = vec![0f32; TAPS * PHASES];
    let fc = 0.35;
    for p in 0..PHASES {
        let frac = p as f64 / PHASES as f64;
        let mut sum = 0.0;
        let mut row = [0f64; TAPS];
        for k in 0..TAPS {
            let x = k as f64 - 3.0 - frac;
            let s = if x.abs() < 1e-12 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * x).sin() / (PI * x)
            };
            let w = if x.abs() >= 4.0 {
                0.0
            } else {
                0.42 + 0.5 * (PI * x / 4.0).cos() + 0.08 * (2.0 * PI * x / 4.0).cos()
            };
            row[k] = s * w;
            sum += s * w;
        }
        for k in 0..TAPS {
            tab[p * TAPS + k] = (row[k] / sum) as f32;
        }
    }
    tab
}

#[derive(Clone, Copy, Debug)]
pub struct GenConfig {
    /// 1 = 600, 2 = 1200, 4 = 10500 bit/s
    pub mask: u32,
    pub seed: u64,
    /// Eb/N0 per channel bit, dB
    pub ebn0_db: f64,
    /// no built-in carrier offsets and drift
    pub clean: bool,
    pub cfo_hz: f64,
    pub drift_hz_per_s: f64,
    pub sro_ppm: f64,
    /// > 0: the noise level the Eb/N0 refers to (per component), and no noise is added (the caller adds it)
    pub ref_sigma: f64,
    /// where the loop of uplink messages and position reports starts
    pub first_script: usize,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            mask: 7,
            seed: 1,
            ebn0_db: 12.0,
            clean: false,
            cfo_hz: 0.0,
            drift_hz_per_s: 0.0,
            sro_ppm: 0.0,
            ref_sigma: 0.0,
            first_script: 0,
        }
    }
}

struct Chan {
    idx: usize,
    rate: u32,
    base_hz: f64,
    own_cfo: f64,
    drift_amp: f64,
    fs_g: f64,
    amp: f64,
    enc: FrameEncoder,
    modu: Modulator,
    inp: Vec<C>,
    in_base: i64,
    pos: f64,
    step: f64,
    phase: f64,
    frame_no: u64,
    frame_secs: f64,
    queue: VecDeque<Su>,
    next_msg: f64,
    next_pos: f64,
    pos_no: usize,
    script: usize,
    table_part: i32,
    next_logon: usize,
    next_logon_at: f64,
    next_cycle_at: f64,
    rng: Noise,
}

/// What the generator sent (for the tests).
#[derive(Default)]
pub struct Sent {
    pub messages: Vec<(usize, f64, Acars)>,
    pub logons: Vec<(usize, f64, Logon)>,
}

pub struct AeroGen {
    id: ModeId,
    rate: f64,
    cfg: GenConfig,
    sigma: f64,
    noise: Noise,
    ch: Vec<Chan>,
    tab: Vec<f32>,
    tmp: Vec<C>,
    out_count: u64,
    pub record: bool,
    pub sent: Sent,
}

/// (bit, rate, offset from the tuned frequency, own carrier offset, drift amplitude)
pub const CHANNELS: [(u32, u32, f64, f64, f64); 3] = [
    (4, 10500, -50e3, 1830.0, 40.0),
    (2, 1200, 150e3, -2460.0, 30.0),
    (1, 600, 100e3, 970.0, 25.0),
];

impl AeroGen {
    pub fn new(id: ModeId, rate: f64, cfg: GenConfig) -> AeroGen {
        let ebn0 = 10f64.powf(cfg.ebn0_db / 10.0);
        let mut ch = Vec::new();
        let mut s = 0.0;
        for &(bit, r, off, cfo, drift) in &CHANNELS {
            if cfg.mask & bit == 0 {
                continue;
            }
            let Some(f) = frame_format(r) else { continue };
            let n = ch.len();
            let fs_g = if r == 10500 {
                8.0 * r as f64
            } else {
                16.0 * r as f64
            };
            let amp = (ebn0 * r as f64 * 2.0 / rate).sqrt();
            s += amp;
            ch.push(Chan {
                idx: n,
                rate: r,
                base_hz: off,
                own_cfo: if cfg.clean { 0.0 } else { cfo },
                drift_amp: if cfg.clean { 0.0 } else { drift },
                fs_g,
                amp,
                enc: FrameEncoder::new(f),
                modu: Modulator::new(r, fs_g, cfg.sro_ppm),
                inp: Vec::new(),
                in_base: 0,
                pos: 3.0,
                step: fs_g / rate,
                phase: 0.0,
                frame_no: 0,
                frame_secs: f.total_bits() as f64 / r as f64,
                queue: VecDeque::new(),
                next_msg: 3.0 + n as f64,
                next_pos: 4.5 + n as f64,
                pos_no: n * 2 + cfg.first_script,
                script: n * 5 + cfg.first_script,
                table_part: 0,
                next_logon: n * 3,
                next_logon_at: 1.0,
                next_cycle_at: 600.0,
                rng: Noise::new(cfg.seed.wrapping_mul(1000).wrapping_add(r as u64)),
            });
        }
        let sigma = if cfg.ref_sigma > 0.0 {
            cfg.ref_sigma
        } else {
            (0.85 / (1.6 * s + 4.0)).min(0.12)
        };
        for c in ch.iter_mut() {
            c.amp *= sigma;
        }
        AeroGen {
            id,
            rate,
            cfg,
            sigma,
            noise: Noise::new(cfg.seed.wrapping_mul(7919).wrapping_add(13)),
            ch,
            tab: interp_table(),
            tmp: Vec::new(),
            out_count: 0,
            record: false,
            sent: Sent::default(),
        }
    }

    pub fn sigma(&self) -> f64 {
        self.sigma
    }

    /// (rate, offset from the tuned frequency) of each channel
    pub fn channels(&self) -> Vec<(u32, f64)> {
        self.ch.iter().map(|c| (c.rate, c.base_hz)).collect()
    }

    fn schedule(&mut self, k: usize) {
        let rec = self.record;
        let c = &mut self.ch[k];
        let t = c.frame_no as f64 * c.frame_secs;
        if c.rate == 10500 || c.frame_no.is_multiple_of(4) {
            // the C++ cycles the GES channel parts (0..3) only; the satellite id and P/R control parts are sent too here
            let s = su::system_table_su(GES, c.table_part);
            c.table_part = (c.table_part + 1) % 6;
            c.queue.push_back(s);
        }
        let mut logons = Vec::new();
        if c.next_logon < 6 + c.idx * 3 && t >= c.next_logon_at {
            logons.push((PLANES[c.next_logon % 6].aes, true));
            c.next_logon += 1;
            c.next_logon_at = t + 2.5;
        } else if t >= c.next_cycle_at {
            let aes = PLANES[(t / 600.0) as usize % 6].aes;
            logons.push((aes, false));
            logons.push((aes, true));
            c.next_cycle_at = t + 600.0;
        }
        for (aes, on) in logons {
            c.queue.push_back(su::logon_su(aes, GES, on));
            if rec {
                self.sent.logons.push((
                    c.idx,
                    t,
                    Logon {
                        aes_id: aes,
                        ges_id: GES,
                        logon: on,
                    },
                ));
            }
        }
        if t >= c.next_msg {
            let (pl, label, text) = SCRIPT[c.script % SCRIPT.len()];
            c.script += 1;
            let p = &PLANES[pl];
            let m = Acars {
                aes_id: p.aes,
                ges_id: GES,
                uplink: true,
                mode: "2".into(),
                registration: p.reg.into(),
                flight: p.flight.into(),
                label: label.into(),
                block_id: ((b'A' + (c.script % 26) as u8) as char).to_string(),
                text: text.into(),
                crc_ok: true,
                ..Default::default()
            };
            c.queue.extend(su::acars_to_sus(&m));
            if rec {
                self.sent.messages.push((c.idx, t, m));
            }
            c.next_msg = t + match c.rate {
                10500 => 6.0,
                1200 => 12.0,
                _ => 20.0,
            };
        }
        if t >= c.next_pos {
            let m = position_report(c.pos_no % 6, t, c.pos_no / 6);
            c.pos_no += 1;
            c.queue.extend(su::acars_to_sus(&m));
            if rec {
                self.sent.messages.push((c.idx, t, m));
            }
            c.next_pos = t + match c.rate {
                10500 => 4.0,
                1200 => 9.0,
                _ => 16.0,
            };
        }
        // a backlog that never drains (should not happen) is cut, so memory stays bounded
        while c.queue.len() > 4096 {
            c.queue.pop_front();
        }
    }

    fn frame_bytes(&mut self, k: usize) -> Vec<u8> {
        self.schedule(k);
        let c = &mut self.ch[k];
        let Some(f) = frame_format(c.rate) else {
            return Vec::new();
        };
        let bb = su::block_bytes(c.rate);
        let mut out = Vec::with_capacity(f.info_bytes());
        while out.len() < f.info_bytes() {
            let mut take = Vec::new();
            while take.len() < bb / 12 {
                match c.queue.pop_front() {
                    Some(s) => take.push(s),
                    None => break,
                }
            }
            out.extend(su::build_block(&take, c.rate));
        }
        out.truncate(f.info_bytes());
        if out.len() != f.info_bytes() {
            out = vec![0; f.info_bytes()];
            for s in out.chunks_exact_mut(12) {
                for b in s[..10].iter_mut() {
                    *b = c.rng.next_u32() as u8;
                }
                su_set_crc(s);
            }
        }
        out
    }

    fn refill(&mut self, k: usize, need: usize) {
        while self.ch[k].modu.queued_bits() < need {
            let bytes = self.frame_bytes(k);
            let c = &mut self.ch[k];
            let bits = c.enc.frame(
                &bytes,
                header(1, 0, (c.frame_no >> 4) as u16, c.frame_no as u16),
            );
            c.frame_no += 1;
            c.modu.push_bits(&bits);
        }
    }

    fn gen_block(&mut self, k: usize, n: usize, o: (f64, f64), rot: (f64, f64)) {
        // the modulator samples the whole block needs, made first, so the loop below has no branch
        loop {
            let c = &self.ch[k];
            let last = (c.pos + c.step * n as f64).floor() as i64;
            if last + 5 - c.in_base <= c.inp.len() as i64 {
                break;
            }
            let add = 2048;
            let need = (add as f64 / (c.fs_g / c.rate as f64)) as usize + 64;
            self.refill(k, need);
            let c = &mut self.ch[k];
            let old = c.inp.len();
            c.inp.resize(old + add, C::new(0.0, 0.0));
            c.modu.generate(&mut c.inp[old..]);
        }
        let c = &mut self.ch[k];
        let amp = c.amp as f32;
        let (mut or, mut oi) = (o.0 as f32 * amp, o.1 as f32 * amp);
        let (rr, ri) = (rot.0 as f32, rot.1 as f32);
        for j in 0..n {
            let i0 = c.pos.floor() as i64;
            let ph = (((c.pos - i0 as f64) * PHASES as f64) as usize).min(PHASES - 1);
            let h = &self.tab[ph * TAPS..ph * TAPS + TAPS];
            let st = (i0 - 3 - c.in_base) as usize;
            let x = &c.inp[st..st + TAPS];
            let (mut re, mut im) = (0f32, 0f32);
            for q in 0..TAPS {
                re += h[q] * x[q].re;
                im += h[q] * x[q].im;
            }
            self.tmp[j] += C::new(re * or - im * oi, re * oi + im * or);
            let nr = or * rr - oi * ri;
            oi = or * ri + oi * rr;
            or = nr;
            c.pos += c.step;
        }
        let keep = c.pos.floor() as i64 - 8 - c.in_base;
        if keep > 4096 {
            c.inp.drain(..keep as usize);
            c.in_base += keep;
        }
    }
}

impl Generator for AeroGen {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn generate(&mut self, out: &mut [C]) {
        out.iter_mut().for_each(|v| *v = C::new(0.0, 0.0));
        let n = out.len();
        for k in 0..self.ch.len() {
            let mut done = 0;
            while done < n {
                let m = (n - done).min(256);
                let t = (self.out_count + done as u64) as f64 / self.rate;
                let c = &self.ch[k];
                let f = c.base_hz
                    + c.own_cfo
                    + self.cfg.cfo_hz
                    + self.cfg.drift_hz_per_s * t
                    + c.drift_amp * (2.0 * PI * t / 300.0).sin();
                let w = 2.0 * PI * f / self.rate;
                let o = (c.phase.cos(), c.phase.sin());
                self.tmp.clear();
                self.tmp.resize(m, C::new(0.0, 0.0));
                self.gen_block(k, m, o, (w.cos(), w.sin()));
                for i in 0..m {
                    out[done + i] += self.tmp[i];
                }
                let c = &mut self.ch[k];
                c.phase = (c.phase + w * m as f64) % (2.0 * PI);
                done += m;
            }
        }
        if self.cfg.ref_sigma <= 0.0 {
            self.noise.add_sigma(out, self.sigma);
        }
        self.out_count += n as u64;
    }
}
