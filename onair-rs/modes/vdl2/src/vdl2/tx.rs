// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The VDL Mode 2 test signal (the C++ `vdl2_gen.cpp`): aircraft around London and one ground station per channel. Ground stations
//! send ground station information frames (XID); aircraft establish the link (XID), then send ACARS free text, ADS-C reports, label 16
//! positions, X.25 call requests and CLNP data, FANS-1/A CPDLC envelopes and acknowledgements; the ground answers most I frames.
//! Bursts on one channel never overlap.

use super::acars::{adsc_basic_group, adsc_earth_ref_group, adsc_flight_id_group, adsc_text};
use super::frame::{self, CTRL_XID, PREAMBLE, control_i};
use super::rx::{DEFAULT_CENTER, RATE, europe};
use crate::common::{Rng, add_noise};
use crate::d8psk::{PulseTable, SYMBOL_RATE, Wave};
use onair_core::{Complex32, Generator, ModeId};
use onair_vdl2::avlc::Addr;
use std::f64::consts::PI;

const REGS: [&str; 24] = [
    "G-EUUA", "D-AIBC", "F-HBXA", "EI-DVM", "A6-EDA", "HB-JNA", "PH-BXA", "SE-ROA", "OO-SNA",
    "9H-QAA", "TC-JJA", "OE-LBA", "G-XLEA", "D-ABYA", "F-GZNA", "EC-MXV", "LN-RKA", "OY-KBA",
    "SP-LRA", "CS-TUA", "I-ADJA", "OH-LWA", "N784AV", "C-FIVA",
];
const FLIGHTS: [&str; 24] = [
    "BA0117", "LH0400", "AF1680", "EI0154", "EK0002", "LX0318", "KL1001", "SK0525", "SN2093",
    "KM0101", "TK1980", "OS0451", "BA0015", "LH0716", "AF0084", "IB3166", "DY1302", "SK1415",
    "LO0281", "TP1351", "AZ0201", "AY1331", "AV0121", "AC0855",
];
const DEST: [&str; 8] = [
    "OMDB", "KJFK", "LFPG", "EDDF", "EHAM", "LEMD", "LIRF", "EGLL",
];

/// Settings of the test signal.
#[derive(Clone, Debug)]
pub struct Options {
    pub aircraft: usize,
    pub seed: u64,
    /// Es/N0 of a burst at full level, dB (100 or more: no noise).
    pub snr_db: f64,
    /// Carrier offset of every burst, Hz.
    pub cfo_hz: f64,
    /// Sample clock error, ppm.
    pub clock_ppm: f64,
    /// More (> 1) or fewer messages.
    pub rate_factor: f64,
    pub channels: Vec<f64>,
    pub center: f64,
    /// Spread of the aircraft levels (dB below full) and carrier offsets (Hz).
    pub level_spread_db: f64,
    pub cfo_spread_hz: f64,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            aircraft: 6,
            seed: 1,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            rate_factor: 1.0,
            channels: europe(),
            center: DEFAULT_CENTER,
            level_spread_db: 6.0,
            cfo_spread_hz: 300.0,
        }
    }
}

/// One burst on the air.
#[derive(Clone, Debug)]
pub struct TxBurst {
    pub t: f64,
    pub chan: usize,
    pub frames: Vec<Vec<u8>>,
    pub level_db: f64,
    pub car_off: f64,
}

struct Air {
    icao: u32,
    reg: String,
    flight: String,
    chan: usize,
    lat: f64,
    lon: f64,
    trk: f64,
    kt: f64,
    alt: i32,
    level_db: f64,
    car_off: f64,
    step: u32,
    ns: u8,
    nr: u8,
    msg: u32,
    blk: u32,
}

struct Gs {
    addr: u32,
    lat: f64,
    lon: f64,
    airports: &'static str,
    car_off: f64,
}

/// kind 0 aircraft, 1 ground station, 2 a reply already built
struct Ev {
    t: f64,
    kind: u8,
    who: usize,
    frames: Vec<Vec<u8>>,
}

/// The traffic model: bursts in time order.
pub struct Traffic {
    o: Options,
    rng: Rng,
    air: Vec<Air>,
    gs: Vec<Gs>,
    busy: Vec<f64>,
    q: Vec<Ev>,
    held: Vec<TxBurst>,
}

impl Traffic {
    pub fn new(o: Options) -> Traffic {
        let mut rng = Rng::new(o.seed.max(1));
        let nc = o.channels.len().max(1);
        let mut gs = Vec::new();
        let mut q = Vec::new();
        const AP: [&str; 6] = [
            "EGLL EGKK",
            "EGSS EGGW",
            "EGLC",
            "EGKK",
            "EGLL",
            "EGLL EGLC EGKK",
        ];
        for c in 0..nc {
            gs.push(Gs {
                addr: 0x10A000 + c as u32 * 0x123,
                lat: 51.47 + 0.3 * (c as f64 * 1.3).sin(),
                lon: -0.45 + 0.5 * (c as f64 * 1.7).cos(),
                airports: AP[c % 6],
                car_off: rng.range(-40.0, 40.0),
            });
            q.push(Ev {
                t: rng.range(0.05, 1.0),
                kind: 1,
                who: c,
                frames: Vec::new(),
            });
        }
        let na = o.aircraft.clamp(1, 24);
        let mut air = Vec::new();
        for i in 0..na {
            air.push(Air {
                icao: 0x400000 + ((i as u32 * 0x1F3D7) % 0x3FFFFF) + 0x1234,
                reg: REGS[i].into(),
                flight: FLIGHTS[i].into(),
                chan: (i + nc - 1) % nc,
                lat: 51.47 + rng.range(-1.2, 1.2),
                lon: -0.45 + rng.range(-2.0, 2.0),
                trk: rng.range(0.0, 360.0),
                kt: rng.range(380.0, 480.0),
                alt: 25000 + rng.below(13) as i32 * 1000,
                level_db: -rng.range(0.0, o.level_spread_db.max(1e-6)),
                car_off: rng.range(-o.cfo_spread_hz, o.cfo_spread_hz + 1e-9),
                step: 0,
                ns: 0,
                nr: 0,
                msg: 0,
                blk: 0,
            });
            q.push(Ev {
                t: rng.range(0.2, 2.5) / o.rate_factor.max(0.1),
                kind: 0,
                who: i,
                frames: Vec::new(),
            });
        }
        Traffic {
            busy: vec![0.0; nc],
            o,
            rng,
            air,
            gs,
            q,
            held: Vec::new(),
        }
    }

    fn pop(&mut self) -> Ev {
        let i = self
            .q
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.t.total_cmp(&b.1.t))
            .map(|x| x.0)
            .unwrap_or(0);
        self.q.swap_remove(i)
    }

    fn air_addr(a: &Air, resp: bool) -> Addr {
        Addr {
            addr: a.icao,
            kind: 1,
            status: resp as u8,
        }
    }
    fn gs_addr(&self, c: usize, resp: bool) -> Addr {
        Addr {
            addr: self.gs[c].addr,
            kind: 4,
            status: resp as u8,
        }
    }

    fn acars(&mut self, i: usize, label: &str, payload: &str) -> Vec<u8> {
        let gs = self.gs_addr(self.air[i].chan, false);
        let a = &mut self.air[i];
        let blk = b'0' + (a.blk % 10) as u8;
        a.blk += 1;
        let text = format!("M{:02}A{}{payload}", a.msg % 100, a.flight);
        a.msg += 1;
        let ctl = control_i(a.ns, a.nr, false);
        a.ns = (a.ns + 1) & 7;
        frame::frame(
            gs,
            Self::air_addr(a, false),
            ctl,
            &frame::acars_info(&a.reg, label, blk, &text, 0x15, b'2', true),
        )
    }

    fn aircraft_event(&mut self, i: usize, t: f64) -> Vec<Vec<u8>> {
        let kind = if self.air[i].step == 0 {
            0
        } else {
            1 + (self.air[i].step - 1) % 7
        };
        self.air[i].step += 1;
        let gs = self.gs_addr(self.air[i].chan, false);
        let mut frames = Vec::new();
        let (lat, lon, alt, icao) = (
            self.air[i].lat,
            self.air[i].lon,
            self.air[i].alt,
            self.air[i].icao,
        );
        match kind {
            0 => {
                let a = &self.air[i];
                frames.push(frame::frame(
                    gs,
                    Self::air_addr(a, false),
                    CTRL_XID | 0x10,
                    &frame::xid_aircraft_le(lat, lon, alt, DEST[(icao % 8) as usize]),
                ));
            }
            1 => {
                let b = format!(
                    "#DFB/FUEL {}/ETA {:02}{:02}/WX REQ {}",
                    120 + icao % 50,
                    (t / 60.0) as i32 % 24,
                    t as i32 % 60,
                    DEST[(icao % 8) as usize]
                );
                frames.push(self.acars(i, "H1", &b));
            }
            2 => {
                let a = &self.air[i];
                let mut g = adsc_basic_group(lat, lon, alt, t % 3600.0);
                g.extend(adsc_flight_id_group(&a.flight));
                g.extend(adsc_earth_ref_group(a.trk, a.kt, 0));
                let txt = adsc_text("LHRCAYA", &a.reg.clone(), &g);
                frames.push(self.acars(i, "B6", &txt));
            }
            3 => {
                let b = format!(
                    "{} {:.3},{} {:.3},{},6, 290",
                    if lat < 0.0 { 'S' } else { 'N' },
                    lat.abs(),
                    if lon < 0.0 { 'W' } else { 'E' },
                    lon.abs(),
                    alt
                );
                frames.push(self.acars(i, "16", &b));
            }
            4 => {
                let a = &mut self.air[i];
                let ctl = control_i(a.ns, a.nr, false);
                a.ns = (a.ns + 1) & 7;
                frames.push(frame::frame(
                    gs,
                    Self::air_addr(a, false),
                    ctl,
                    &frame::x25_call_request(1, "", ""),
                ));
            }
            5 => {
                let src = [
                    0x47,
                    0x00,
                    0x27,
                    0x81,
                    0x41,
                    0x43,
                    0x41,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    (icao >> 16) as u8,
                    (icao >> 8) as u8,
                    icao as u8,
                    0,
                    0,
                    0,
                    0x01,
                ];
                let dst = [
                    0x47, 0x00, 0x27, 0x41, 0x47, 0x42, 0x52, 0, 0, 0, 0, 0, 0, 0x10, 0xA0, 0x00,
                    0, 0, 0, 0x21,
                ];
                let user: Vec<u8> = (0..18).map(|_| self.rng.below(256) as u8).collect();
                let a = &mut self.air[i];
                let ctl = control_i(a.ns, a.nr, false);
                a.ns = (a.ns + 1) & 7;
                frames.push(frame::frame(
                    gs,
                    Self::air_addr(a, false),
                    ctl,
                    &frame::x25_clnp_data(1, a.ns, a.nr, &src, &dst, &user),
                ));
            }
            6 => {
                let hex: String = (0..24)
                    .map(|_| format!("{:X}", self.rng.below(16)))
                    .collect();
                let reg = self.air[i].reg.clone();
                frames.push(self.acars(i, "AA", &format!("/LHRCAYA.AT1.{reg}{hex}")));
            }
            _ => {
                let a = &self.air[i];
                frames.push(frame::frame(
                    gs,
                    Self::air_addr(a, true),
                    0x01 | ((a.nr & 7) << 5),
                    &[],
                ));
                frames.push(self.acars(i, "H1", "#DFB/STATUS OK"));
            }
        }
        if (1..7).contains(&kind) && self.rng.below(100) < 70 {
            self.air[i].nr = (self.air[i].nr + 1) & 7;
            let a = &self.air[i];
            let gsa = self.gs_addr(a.chan, false);
            let mut r = Vec::new();
            if kind == 1 && self.rng.below(2) == 1 {
                let up = format!(
                    "WX {} 24012KT 9999 FEW030 18/09 Q1015",
                    DEST[(a.icao % 8) as usize]
                );
                let blk = b'A' + (a.msg % 20) as u8;
                r.push(frame::frame(
                    Self::air_addr(a, false),
                    gsa,
                    control_i(0, a.ns, false),
                    &frame::acars_info(&a.reg, "C1", blk, &up, 0x15, b'2', true),
                ));
            } else {
                r.push(frame::frame(
                    Self::air_addr(a, false),
                    self.gs_addr(a.chan, true),
                    0x01 | ((a.ns & 7) << 5),
                    &[],
                ));
            }
            let rt = t + 0.05 + self.rng.range(0.0, 0.1);
            self.q.push(Ev {
                t: rt,
                kind: 2,
                who: i,
                frames: r,
            });
        }
        frames
    }

    fn make(&mut self) -> TxBurst {
        let e = self.pop();
        let mut b = TxBurst {
            t: e.t,
            chan: 0,
            frames: Vec::new(),
            level_db: 0.0,
            car_off: 0.0,
        };
        match e.kind {
            0 => {
                let dt = self.rng.range(3.5, 8.5) / self.o.rate_factor.max(0.1);
                {
                    let a = &mut self.air[e.who];
                    let d = a.kt * dt / 3600.0;
                    a.lat += d / 60.0 * (a.trk * PI / 180.0).cos();
                    a.lon += d / 60.0 * (a.trk * PI / 180.0).sin() / (a.lat * PI / 180.0).cos();
                }
                self.q.push(Ev {
                    t: e.t + dt,
                    kind: 0,
                    who: e.who,
                    frames: Vec::new(),
                });
                b.frames = self.aircraft_event(e.who, e.t);
                let a = &self.air[e.who];
                b.chan = a.chan;
                b.level_db = a.level_db;
                b.car_off = a.car_off;
            }
            1 => {
                let next = e.t + self.rng.range(6.0, 10.0) / self.o.rate_factor.max(0.25);
                self.q.push(Ev {
                    t: next,
                    kind: 1,
                    who: e.who,
                    frames: Vec::new(),
                });
                let g = &self.gs[e.who];
                b.chan = e.who;
                b.frames.push(frame::frame(
                    Addr {
                        addr: 0xFFFFFF,
                        kind: 7,
                        status: 0,
                    },
                    self.gs_addr(e.who, false),
                    CTRL_XID,
                    &frame::xid_gsif(g.lat, g.lon, g.airports),
                ));
                b.car_off = g.car_off;
            }
            _ => {
                let a = &self.air[e.who];
                b.chan = a.chan;
                b.frames = e.frames;
                b.car_off = self.gs[a.chan].car_off;
            }
        }
        let bits = frame::burst_bits(&crate::common::hdlc_bits(&b.frames)).len();
        let dur = (3 + 16 + bits.div_ceil(3) + 2) as f64 / SYMBOL_RATE;
        b.t =
            e.t.max(self.busy[b.chan] + 0.002 + self.rng.range(0.0, 0.01));
        self.busy[b.chan] = b.t + dur;
        b
    }

    /// The next burst in time order.
    pub fn next_burst(&mut self) -> TxBurst {
        while self.held.len() < 12 {
            let b = self.make();
            self.held.push(b);
        }
        let i = self
            .held
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.t.total_cmp(&b.1.t))
            .map(|x| x.0)
            .unwrap_or(0);
        self.held.swap_remove(i)
    }
}

/// The generator.
pub struct Vdl2Gen {
    o: Options,
    fs_eff: f64,
    amp0: f64,
    sigma: f32,
    traffic: Traffic,
    noise: Rng,
    next: TxBurst,
    waves: Vec<Wave>,
    pos: i64,
    table: PulseTable,
    /// Every frame sent so far, with its time and channel (for the tests).
    pub sent: Vec<(f64, f64, Vec<u8>)>,
    pub keep_log: bool,
}

impl Vdl2Gen {
    pub fn new(o: Options) -> Vdl2Gen {
        let amp0 = 0.08;
        let psig = amp0 * amp0 * 0.85;
        let sigma = if o.snr_db >= 99.0 {
            0.0
        } else {
            (psig / 10f64.powf(o.snr_db / 10.0) * (RATE / SYMBOL_RATE) / 2.0).sqrt() as f32
        };
        let mut traffic = Traffic::new(o.clone());
        let next = traffic.next_burst();
        Vdl2Gen {
            fs_eff: RATE * (1.0 + o.clock_ppm * 1e-6),
            noise: Rng::new(77 + o.seed),
            o,
            amp0,
            sigma,
            traffic,
            next,
            waves: Vec::new(),
            pos: 0,
            table: PulseTable::new(),
            sent: Vec::new(),
            keep_log: false,
        }
    }
}

impl Generator for Vdl2Gen {
    fn mode(&self) -> ModeId {
        super::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        out.fill(Complex32::default());
        add_noise(out, self.sigma, &mut self.noise);
        let t_end = (self.pos + out.len() as i64) as f64 / self.fs_eff + 0.01;
        while self.next.t < t_end {
            let b = std::mem::replace(&mut self.next, self.traffic.next_burst());
            let bits = frame::burst_bits(&crate::common::hdlc_bits(&b.frames));
            let mut w = Wave::new(&PREAMBLE, &bits);
            w.start = b.t * self.fs_eff;
            let f = self
                .o
                .channels
                .get(b.chan)
                .copied()
                .unwrap_or(self.o.center);
            w.car_hz = f - self.o.center + b.car_off + self.o.cfo_hz;
            w.amp = self.amp0 * 10f64.powf(b.level_db / 20.0);
            w.phase = self.noise.below(6283) as f64 / 1000.0;
            if self.keep_log {
                for fr in &b.frames {
                    self.sent.push((b.t, f, fr.clone()));
                }
            }
            self.waves.push(w);
        }
        for w in &self.waves {
            w.render(&self.table, out, self.pos, self.fs_eff);
        }
        self.pos += out.len() as i64;
        let (pos, fs) = (self.pos as f64, self.fs_eff);
        self.waves.retain(|w| w.end_sample(fs) >= pos);
    }
}
