// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium test signal (port of `core/src/iridium/iridium_gen.cpp`): the satellites of a simple Iridium constellation model
//! (66 satellites, 6 planes, 780 km, 86.4 degrees) seen from Dubai, each sending ring alerts (IRA) on the simplex channels,
//! broadcast (IBC) and sync (ISY) bursts on its broadcast channel, pager messages (MSG), ACARS and SafetyCast in short burst
//! data (IDA) and voice-like traffic bursts, with the Doppler shift and rate of its pass. DQPSK at 25 ksym/s, root raised cosine 0.4.

use super::frame::{build_ibc, build_ida, build_ira, build_isy, build_msg_parts, build_voice_like};
use super::phy::{
    PREAMBLE_LONG, PREAMBLE_SHORT, RRC_ALPHA, SYMBOL_RATE, UW_LEN, burst_symbols, channel_hz,
};
use super::sbd::{build_sbd_acars, build_sbd_safetycast, split_ida};
use crate::util::{Noise, lagrange4, rrc_taps};
use onair_core::{Complex32 as C, Generator, ModeId};
use std::f64::consts::PI;
use std::sync::OnceLock;

const OS: usize = 32; // samples per symbol of the shaped baseband
const FSB: f64 = SYMBOL_RATE * OS as f64;
const S2: f32 = std::f32::consts::FRAC_1_SQRT_2;
const PT: [C; 4] = [
    C::new(S2, S2),
    C::new(-S2, S2),
    C::new(-S2, -S2),
    C::new(S2, -S2),
];

/// 2026-10-07 12:00:00 UTC: Iridium time of the generator's first sample.
pub const SYNTH_EPOCH: f64 = 1_791_374_400.0;

fn tx_taps() -> &'static Vec<f32> {
    static T: OnceLock<Vec<f32>> = OnceLock::new();
    T.get_or_init(|| {
        let g = (OS as f32).sqrt();
        rrc_taps(OS as f64, RRC_ALPHA, 5)
            .into_iter()
            .map(|v| v * g)
            .collect()
    })
}

/// One burst for tests and the generator.
#[derive(Clone, Debug)]
pub struct TestBurst {
    pub bits: Vec<u8>,
    pub downlink: bool,
    pub preamble: usize,
    pub start_sec: f64,
    pub freq_hz: f64,
    pub doppler_rate: f64,
    pub amplitude: f32,
    pub phase: f64,
}

struct Shaped {
    s: Vec<C>,
    delay: usize,
    ts: f64,
    f: f64,
    dr: f64,
    phase: f64,
}

impl Shaped {
    fn end_sec(&self) -> f64 {
        self.ts + (self.s.len() - self.delay) as f64 / FSB
    }
}

fn shape(b: &TestBurst) -> Shaped {
    let sym = burst_symbols(&b.bits, b.downlink, b.preamble);
    let h = tx_taps();
    let l = h.len();
    let mut s = vec![C::default(); sym.len() * OS + l];
    for (k, &q) in sym.iter().enumerate() {
        let p = PT[q as usize] * b.amplitude;
        for i in 0..l {
            s[k * OS + i] += p * h[i];
        }
    }
    Shaped {
        s,
        delay: (l - 1) / 2,
        ts: b.start_sec,
        f: b.freq_hz,
        dr: b.doppler_rate,
        phase: b.phase,
    }
}

fn render(sh: &Shaped, t0: f64, dt: f64, out: &mut [C]) {
    let t_beg = sh.ts - sh.delay as f64 / FSB;
    let t_end = sh.ts + (sh.s.len() as f64 - 3.0 - sh.delay as f64) / FSB;
    let i0 = (((t_beg - t0) / dt).ceil() as i64).max(0);
    let i1 = (((t_end - t0) / dt).floor() as i64).min(out.len() as i64 - 1);
    if i1 < i0 {
        return;
    }
    let tau0 = t0 + i0 as f64 * dt - sh.ts;
    let phi0 = sh.phase + 2.0 * PI * (sh.f * tau0 + 0.5 * sh.dr * tau0 * tau0);
    let mut ph = (phi0.cos(), phi0.sin());
    let a = 2.0 * PI * (sh.f * dt + sh.dr * tau0 * dt + 0.5 * sh.dr * dt * dt);
    let mut step = (a.cos(), a.sin());
    let c = 2.0 * PI * sh.dr * dt * dt;
    let chirp = (c.cos(), c.sin());
    let du = dt * FSB;
    let mut u = tau0 * FSB + sh.delay as f64;
    let s = &sh.s;
    for i in i0..=i1 {
        let k = u as i64;
        let x = (u - k as f64) as f32;
        let v = if k >= 1 && (k as usize) + 2 < s.len() {
            let k = k as usize;
            let w = lagrange4(x);
            s[k - 1] * w[0] + s[k] * w[1] + s[k + 1] * w[2] + s[k + 2] * w[3]
        } else if k >= 0 && (k as usize) + 1 < s.len() {
            s[k as usize] * (1.0 - x) + s[k as usize + 1] * x
        } else {
            C::default()
        };
        out[i as usize] += v * C::new(ph.0 as f32, ph.1 as f32);
        ph = (ph.0 * step.0 - ph.1 * step.1, ph.0 * step.1 + ph.1 * step.0);
        step = (
            step.0 * chirp.0 - step.1 * chirp.1,
            step.0 * chirp.1 + step.1 * chirp.0,
        );
        if (i - i0) & 4095 == 4095 {
            let m = (ph.0 * ph.0 + ph.1 * ph.1).sqrt();
            ph = (ph.0 / m, ph.1 / m);
            let m = (step.0 * step.0 + step.1 * step.1).sqrt();
            step = (step.0 / m, step.1 / m);
        }
        u += du;
    }
}

/// Renders bursts into a buffer (adds to it); sample i is at t0 + i / (rate (1 + sro_ppm 1e-6)).
pub fn render_bursts(bursts: &[TestBurst], rate: f64, t0: f64, out: &mut [C], sro_ppm: f64) {
    let dt = 1.0 / (rate * (1.0 + sro_ppm * 1e-6));
    for b in bursts {
        render(&shape(b), t0, dt, out);
    }
}

// ---------------------------------------------------------------- constellation model
const RE: f64 = 6378.137;
const MU: f64 = 398_600.441_8;
const ALT_KM: f64 = 780.0;
const WE: f64 = 7.292_115_9e-5;
const CLIGHT: f64 = 299_792.458;
const OBS_LAT: f64 = 25.2048;
const OBS_LON: f64 = 55.2708;
const RAAN0: f64 = OBS_LON - 2.0 * 31.6 - 3.0;

type V3 = [f64; 3];
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn sat_ecef(p: i32, s: i32, t: f64) -> V3 {
    let a = RE + ALT_KM;
    let n = (MU / (a * a * a)).sqrt();
    let raan = (RAAN0 + p as f64 * 31.6).to_radians();
    let inc = 86.4f64.to_radians();
    let u = (s as f64 * 360.0 / 11.0 + p as f64 * 360.0 / 22.0).to_radians() + n * t;
    let x = a * (raan.cos() * u.cos() - raan.sin() * u.sin() * inc.cos());
    let y = a * (raan.sin() * u.cos() + raan.cos() * u.sin() * inc.cos());
    let z = a * u.sin() * inc.sin();
    let th = WE * t;
    [x * th.cos() + y * th.sin(), -x * th.sin() + y * th.cos(), z]
}
fn observer() -> V3 {
    let (la, lo) = (OBS_LAT.to_radians(), OBS_LON.to_radians());
    [
        RE * la.cos() * lo.cos(),
        RE * la.cos() * lo.sin(),
        RE * la.sin(),
    ]
}
fn range_km(p: i32, s: i32, t: f64) -> f64 {
    norm(sub(sat_ecef(p, s, t), observer()))
}
fn elevation(p: i32, s: i32, t: f64) -> f64 {
    let o = observer();
    let r = sub(sat_ecef(p, s, t), o);
    (dot(r, o) / (norm(r) * norm(o))).asin().to_degrees()
}

/// A satellite of the model as seen from the observer.
#[derive(Clone, Copy, Debug, Default)]
pub struct SkySat {
    pub id: i32,
    pub lat: f64,
    pub lon: f64,
    pub alt_km: f64,
    pub elev_deg: f64,
    pub doppler_hz: f64,
    pub doppler_rate: f64,
}

/// All satellites above `min_elev` seen from Dubai at time t (seconds of the model), highest first.
pub fn sky(t: f64, min_elev: f64, carrier_hz: f64) -> Vec<SkySat> {
    let mut v = Vec::new();
    for p in 0..6 {
        for s in 0..11 {
            let el = elevation(p, s, t);
            if el < min_elev {
                continue;
            }
            let e = sat_ecef(p, s, t);
            let dop = |tt: f64| {
                -carrier_hz * (range_km(p, s, tt + 0.5) - range_km(p, s, tt - 0.5)) / CLIGHT
            };
            v.push(SkySat {
                id: 2 + p * 16 + s,
                elev_deg: el,
                lat: e[2].atan2(e[0].hypot(e[1])).to_degrees(),
                lon: e[1].atan2(e[0]).to_degrees(),
                alt_km: norm(e) - RE,
                doppler_hz: dop(t),
                doppler_rate: (dop(t + 1.0) - dop(t - 1.0)) / 2.0,
            });
        }
    }
    v.sort_by(|a, b| {
        b.elev_deg
            .partial_cmp(&a.elev_deg)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    v
}

/// The start time in the model for this seed and number of satellites.
pub fn sky_start(seed: u32, n_sats: usize) -> f64 {
    let period = 2.0 * PI * ((RE + ALT_KM).powi(3) / MU).sqrt();
    let base = (seed % 64) as f64 * 97.0;
    let (mut best_t, mut best_n) = (base, 0usize);
    let mut t = base;
    while t < base + period {
        let n = [0.0, 30.0, 60.0]
            .iter()
            .map(|d| sky(t + d, 3.0, 1626e6).len())
            .min()
            .unwrap_or(0);
        if n >= n_sats {
            return t;
        }
        if n > best_n {
            best_n = n;
            best_t = t;
        }
        t += 5.0;
    }
    best_t
}

fn destination(lat: f64, lon: f64, d_km: f64, brg: f64) -> (f64, f64) {
    let (p1, l1, d) = (lat.to_radians(), lon.to_radians(), d_km / RE);
    let p2 = (p1.sin() * d.cos() + p1.cos() * d.sin() * brg.cos()).asin();
    let l2 = l1 + (brg.sin() * d.sin() * p1.cos()).atan2(d.cos() - p1.sin() * p2.sin());
    let mut lon2 = l2.to_degrees();
    lon2 -= 360.0 * (lon2 / 360.0).round();
    (p2.to_degrees(), lon2)
}

/// 48 spot beams in rings around the sub-point (3, 9, 15, 21 beams): a stand-in for the real beam pattern.
fn beam_centre(s: &SkySat, heading: f64, beam: i32) -> (f64, f64) {
    const CNT: [i32; 4] = [3, 9, 15, 21];
    const RAD: [f64; 4] = [300.0, 900.0, 1500.0, 2100.0];
    let (mut ring, mut idx) = (0usize, beam);
    while ring < 3 && idx >= CNT[ring] {
        idx -= CNT[ring];
        ring += 1;
    }
    let brg = heading + 2.0 * PI * idx as f64 / CNT[ring] as f64 + ring as f64 * 0.3;
    destination(s.lat, s.lon, RAD[ring], brg)
}

pub const PAGER_TEXTS: [&str; 4] = [
    "MEET AT GATE 4 AT 1530 BRING PASSPORTS",
    "CALL OFFICE ASAP RE SHIPMENT 2231. CUSTOMS NEED THE INVOICE AND THE PACKING LIST BEFORE 1700 TODAY",
    "WX DXB 34C WIND 330/12 VIS 8KM NOSIG",
    "ETA PORT RASHID 0600 LT. CREW 14 ALL WELL. REQUEST FRESH WATER 40T AND PROVISIONS ON ARRIVAL. MASTER",
];
pub const PAGER_RIC: [i32; 4] = [1234567, 2201844, 3349120, 3410002];
/// (registration, label, block id, text, from the aircraft, flight)
pub const ACARS: [(&str, &str, u8, &str, bool, &str); 3] = [
    (
        "A6-EDA",
        "RA",
        b'A',
        "WX DXB 34C WIND 330/12KT VIS 10KM NOSIG QNH 1006",
        false,
        "",
    ),
    (
        "A6-BLK",
        "H1",
        b'2',
        "#M1BPOSN25123E056456,PARAR,125000,370,TOTOX,130000,ORMAR",
        true,
        "EK0501",
    ),
    (
        "A7-BCA",
        "RA",
        b'C',
        "REVISED ETA 1645Z FUEL ON BOARD CONFIRM",
        false,
        "",
    ),
];
pub const SAFETYCAST_TEXT: &str = "NAVAREA IX 231/26\r\nPERSIAN GULF. DREDGING OPERATIONS IN PROGRESS NEAR 25-34N 056-24E. VESSELS KEEP CLEAR";

/// Configuration of the test signal.
#[derive(Clone, Debug)]
pub struct GenConfig {
    /// Es/N0 of a burst from a satellite at the zenith, dB (lower satellites up to 4 dB less).
    pub esn0_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    /// Satellites sending at once, 1 to 4.
    pub n_sats: usize,
    pub seed: u32,
    pub voice: bool,
    pub doppler: bool,
    pub sbd: bool,
    /// Centre of the band the output covers, Hz.
    pub centre_hz: f64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            esn0_db: 24.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            n_sats: 3,
            seed: 0,
            voice: true,
            doppler: true,
            sbd: true,
            centre_hz: 1626.25e6,
        }
    }
}

struct Slot {
    t0: f64,
    t1: f64,
    f: f64,
}

pub struct IridiumGen {
    id: ModeId,
    rate: f64,
    cfg: GenConfig,
    t_start: f64,
    rng: Noise,
    noise: Noise,
    sigma: f64,
    amp: f32,
    dt: f64,
    duplex: Vec<i32>,
    produced: u64,
    next_frame: i64,
    msg_idx: usize,
    msg_parts: Vec<Vec<u8>>,
    ida_parts: Vec<Vec<u8>>,
    ida_ctr: i32,
    ida_ch: i32,
    ida_sat: i32,
    ida_down: bool,
    sbd_idx: usize,
    busy: Vec<Slot>,
    pend: Vec<Shaped>,
}

impl IridiumGen {
    pub fn new(id: ModeId, rate: f64, cfg: GenConfig) -> IridiumGen {
        let esn0 = 10f64.powf(cfg.esn0_db / 10.0);
        let k = (esn0 * SYMBOL_RATE * 2.0 / rate).sqrt();
        let sigma = 0.08f64.min(0.15 / k);
        let duplex = (0..240)
            .filter(|&ch| (channel_hz(ch) - cfg.centre_hz).abs() < 0.45 * rate - 45e3)
            .collect();
        IridiumGen {
            id,
            rate,
            t_start: sky_start(cfg.seed, cfg.n_sats.clamp(1, 4)),
            rng: Noise::new(cfg.seed as u64 * 7919 + 17),
            noise: Noise::new(cfg.seed as u64 + 21),
            sigma,
            amp: (sigma * k) as f32,
            dt: 1.0 / (rate * (1.0 + cfg.sro_ppm * 1e-6)),
            duplex,
            produced: 0,
            next_frame: 0,
            msg_idx: 0,
            msg_parts: Vec::new(),
            ida_parts: Vec::new(),
            ida_ctr: 0,
            ida_ch: 0,
            ida_sat: -1,
            ida_down: true,
            sbd_idx: 0,
            busy: Vec::new(),
            pend: Vec::new(),
            cfg,
        }
    }

    fn in_band(&self, f: f64) -> bool {
        f.abs() < 0.45 * self.rate - 25e3
    }

    fn sat_amp(&self, s: &SkySat) -> f32 {
        (self.amp as f64 * 10f64.powf(-4.0 * (1.0 - s.elev_deg.to_radians().sin()) / 20.0)) as f32
    }

    /// False when the burst would collide with one already scheduled.
    fn add(
        &mut self,
        bits: Vec<u8>,
        downlink: bool,
        preamble: usize,
        ts: f64,
        f_abs: f64,
        s: &SkySat,
        amp: f32,
    ) -> bool {
        let (fd, dr) = if self.cfg.doppler {
            (s.doppler_hz, s.doppler_rate)
        } else {
            (0.0, 0.0)
        };
        let f_rel = f_abs + fd + self.cfg.cfo_hz - self.cfg.centre_hz;
        if !self.in_band(f_rel) {
            return false;
        }
        let dur = (preamble + UW_LEN + bits.len() / 2 + 2) as f64 / SYMBOL_RATE;
        if self
            .busy
            .iter()
            .any(|q| ts < q.t1 + 0.0008 && q.t0 < ts + dur + 0.0008 && (q.f - f_rel).abs() < 45e3)
        {
            return false;
        }
        self.busy.push(Slot {
            t0: ts,
            t1: ts + dur,
            f: f_rel,
        });
        let b = TestBurst {
            bits,
            downlink,
            preamble,
            start_sec: ts,
            freq_hz: f_rel,
            doppler_rate: dr,
            amplitude: amp,
            phase: (self.rng.next_u32() & 0xffff) as f64 * (2.0 * PI / 65536.0),
        };
        self.pend.push(shape(&b));
        true
    }

    fn schedule_frame(&mut self, fno: i64) {
        let t = fno as f64 * 0.09;
        self.busy.retain(|q| q.t1 >= t - 0.01);
        let mut skyv = sky(self.t_start + t, 1.0, 1626e6);
        skyv.truncate(self.cfg.n_sats.clamp(1, 4));
        skyv.sort_by_key(|s| s.id);
        let ahead = sky(self.t_start + t + 1.0, -90.0, 1626e6);
        // pager messages from the first satellite, a part every 5 frames, on simplex access 11
        if let Some(s) = skyv.first().copied()
            && fno % 5 == 0
        {
            if self.msg_parts.is_empty() {
                let m = self.msg_idx % 4;
                self.msg_parts =
                    build_msg_parts(PAGER_RIC[m], (self.msg_idx % 64) as i32, PAGER_TEXTS[m]);
                self.msg_idx += 1;
            }
            let amp = self.sat_amp(&s);
            let bits = self.msg_parts[0].clone();
            if self.add(
                bits,
                true,
                PREAMBLE_LONG,
                t + 0.0002,
                channel_hz(250),
                &s,
                amp,
            ) {
                self.msg_parts.remove(0);
            }
        }
        // short burst data: ACARS and SafetyCast as IDA fragments, one a frame in the second downlink slot
        if self.cfg.sbd && !skyv.is_empty() && !self.duplex.is_empty() {
            if self.ida_parts.is_empty() && fno % 25 == 0 {
                let i = self.sbd_idx % 4;
                self.ida_down = i == 3 || !ACARS[i].4;
                let pk = if i == 3 {
                    build_sbd_safetycast(
                        1,
                        31,
                        "09",
                        1,
                        SAFETYCAST_TEXT,
                        (self.sbd_idx % 256) as u8,
                        false,
                    )
                } else {
                    let a = ACARS[i];
                    build_sbd_acars(a.0, a.1, a.2, a.3, a.4, a.5, i == 1)
                };
                self.ida_parts = split_ida(&pk);
                self.ida_ctr = 0;
                self.ida_ch = self.duplex[(self.sbd_idx * 53 + 7) % self.duplex.len()];
                self.ida_sat = skyv[0].id;
                self.sbd_idx += 1;
            }
            if !self.ida_parts.is_empty() {
                match skyv.iter().find(|q| q.id == self.ida_sat).copied() {
                    None => self.ida_parts.clear(),
                    Some(s) => {
                        let more = self.ida_parts.len() > 1;
                        let amp = self.sat_amp(&s);
                        let bits = build_ida(&self.ida_parts[0], self.ida_ctr, more);
                        let ch = channel_hz(self.ida_ch);
                        if self.add(
                            bits,
                            self.ida_down,
                            PREAMBLE_SHORT,
                            t + 0.0558 + 0.00828,
                            ch,
                            &s,
                            amp,
                        ) {
                            self.ida_parts.remove(0);
                            self.ida_ctr = (self.ida_ctr + 1) % 8;
                        }
                    }
                }
            }
        }
        for (j, s) in skyv.iter().enumerate() {
            let amp = self.sat_amp(s);
            let mut heading = 0.0;
            for q in &ahead {
                if q.id == s.id {
                    heading = ((q.lon - s.lon) * s.lat.to_radians().cos()).atan2(q.lat - s.lat);
                }
            }
            let beam = ((fno + 13 * s.id as i64) % 48) as i32;
            let (mut lat, mut lon, mut alt) = (s.lat, s.lon, s.alt_km);
            if fno % 2 == 0 {
                (lat, lon) = beam_centre(s, heading, beam);
                alt = 0.0;
            }
            let mut tmsi = Vec::new();
            if self.rng.next_u32() % 100 < 15 {
                let np = 1 + self.rng.next_u32() % 2;
                for _ in 0..np {
                    tmsi.push(self.rng.next_u32());
                }
            }
            const RA_CH: [i32; 4] = [246, 243, 240, 249];
            let bits = build_ira(s.id, beam, lat, lon, alt, &tmsi);
            self.add(
                bits,
                true,
                PREAMBLE_LONG,
                t + 0.0002,
                channel_hz(RA_CH[j & 3]),
                s,
                amp,
            );
            if !self.duplex.is_empty() {
                let bc = self.duplex[(s.id as usize * 37) % self.duplex.len()];
                let t_dl = t + 0.0558;
                let bits = if fno % 2 == 0 {
                    build_ibc(s.id, beam, SYNTH_EPOCH + t_dl)
                } else {
                    build_isy()
                };
                self.add(bits, true, PREAMBLE_SHORT, t_dl, channel_hz(bc), s, amp);
                if self.cfg.voice {
                    for slot in 1..4 {
                        if self.rng.next_u32() % 100 >= 40 {
                            continue;
                        }
                        let ch = self.duplex[self.rng.next_u32() as usize % self.duplex.len()];
                        let bits = build_voice_like(&mut self.rng);
                        self.add(
                            bits,
                            true,
                            PREAMBLE_SHORT,
                            t_dl + slot as f64 * 0.00828,
                            channel_hz(ch),
                            s,
                            amp,
                        );
                    }
                }
            }
        }
    }

    /// Fill `out` with the next samples (bursts plus noise).
    pub fn fill(&mut self, out: &mut [C]) {
        out.fill(C::default());
        let n = out.len() as u64;
        let t0 = self.produced as f64 * self.dt;
        let t1 = (self.produced + n) as f64 * self.dt;
        while (self.next_frame as f64) * 0.09 < t1 + 0.1 {
            let f = self.next_frame;
            self.schedule_frame(f);
            self.next_frame += 1;
        }
        let mut i = 0;
        while i < self.pend.len() {
            if self.pend[i].ts - 0.001 < t1 {
                render(&self.pend[i], t0, self.dt, out);
            }
            if self.pend[i].end_sec() < t1 {
                self.pend.swap_remove(i);
            } else {
                i += 1;
            }
        }
        self.noise.add_sigma(out, self.sigma);
        self.produced += n;
    }

    /// Noise sigma per component (for SNR figures).
    pub fn sigma(&self) -> f64 {
        self.sigma
    }
}

impl Generator for IridiumGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [C]) {
        self.fill(out);
    }
}
