// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GPS L1 C/A test signal: a simulated sky of satellites seen from a known
//! place, each with its own ephemeris, full LNAV message (subframes 1 to 3,
//! subframe 4 page 18 with the ionosphere and UTC, dummy pages otherwise),
//! the orbit's delay and Doppler, the troposphere and the Klobuchar
//! ionosphere, at a C/N0 that follows the elevation, in white noise.
//!
//! The orbit here is computed by the generator's own arrangement of the
//! IS-GPS-200 model (inertial node, then the earth's rotation), not by the
//! receiver's code, so a mistake in one shows in the test.

use crate::acq::FS;
use crate::codes::{CA_LEN, ca_code_f32};
use crate::nav::{
    C, CHIP_RATE, Ephemeris, F_REL, GPS_PI, Iono, L1_HZ, MU, OMEGA_E, Utc, encode_ephemeris,
    encode_page18, encode_subframe, klobuchar, lla_to_ecef, put_bits, quantise, tlm_how,
    troposphere,
};
use onair_core::{Complex32, Generator, ModeId};

/// The simulated week (2026-12-06 .. 12).
pub const SIM_WEEK: u16 = 2448;
/// Reference time of every ephemeris and clock.
const TOE: f64 = 201_600.0;

/// What the simulated sky looks like.
#[derive(Clone, Debug)]
pub struct SimConfig {
    pub seed: u64,
    pub lat: f64,
    pub lon: f64,
    pub height: f64,
    /// GPS time of week of the first sample. The default puts the start of
    /// subframe 1 three seconds after it, in the frame whose subframe 4 is page 18.
    pub start_tow: f64,
    /// C/N0 of a satellite at the zenith, dB-Hz (low ones are 6 dB weaker).
    pub cn0_top: f64,
    /// Noise power per complex sample.
    pub noise_power: f64,
    /// Radio frequency error at L1, Hz.
    pub cfo_hz: f64,
    /// Sample clock error, parts per million.
    pub sro_ppm: f64,
    pub max_sats: usize,
    /// Elevation mask of the simulated satellites, degrees.
    pub min_el: f64,
}

impl Default for SimConfig {
    fn default() -> Self {
        SimConfig {
            seed: 1,
            lat: 54.6872,
            lon: 25.2797,
            height: 140.0,
            start_tow: 200_007.0,
            cn0_top: 47.0,
            noise_power: 0.04,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            max_sats: 9,
            min_el: 10.0,
        }
    }
}

/// A satellite of the simulation (public for the tests).
#[derive(Clone, Debug)]
pub struct SimSat {
    pub eph: Ephemeris,
    pub cn0: f64,
    pub el: f64,
    pub az: f64,
}

struct Chan {
    sat: SimSat,
    words: [[u32; 10]; 3],
    /// The code three times over, times the amplitude.
    code3: Vec<f32>,
    // running state over one segment: code phase (chips << 32 from the start of
    // the code period the segment began in) and its step, the chip where the
    // data bit changes and the bits before and after it
    phase: u64,
    step: u64,
    edge: u64,
    bits: [f32; 2],
    /// Carrier phase and its step per sample (turns << 32).
    cphase: u32,
    cstep: u32,
    sf_cache: (i64, [u8; 300]),
}

/// 65536 samples of a unit Gaussian (inverse of the normal distribution at
/// evenly spaced probabilities), picked by random 16 bit indexes.
static GAUSS: std::sync::LazyLock<Vec<f32>> = std::sync::LazyLock::new(|| {
    (0..65_536)
        .map(|k| inv_normal((f64::from(k) + 0.5) / 65_536.0) as f32)
        .collect()
});

/// The inverse of the standard normal distribution (Acklam's rational
/// approximation, relative error below 1.2e-9).
#[allow(clippy::excessive_precision)]
fn inv_normal(p: f64) -> f64 {
    const A: [f64; 6] = [
        -3.969683028665376e1,
        2.209460984245205e2,
        -2.759285104469687e2,
        1.383577518672690e2,
        -3.066479806614716e1,
        2.506628277459239,
    ];
    const B: [f64; 5] = [
        -5.447609879822406e1,
        1.615858368580409e2,
        -1.556989798598866e2,
        6.680131188771972e1,
        -1.328068155288572e1,
    ];
    const C: [f64; 6] = [
        -7.784894002430293e-3,
        -3.223964580411365e-1,
        -2.400758277161838,
        -2.549732539343734,
        4.374664141464968,
        2.938163982698783,
    ];
    const D: [f64; 4] = [
        7.784695709041462e-3,
        3.224671290700398e-1,
        2.445134137142996,
        3.754408661907416,
    ];
    let tail = |q: f64| {
        (((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5])
            / ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1.0)
    };
    if p < 0.02425 {
        tail((-2.0 * p.ln()).sqrt())
    } else if p > 1.0 - 0.02425 {
        -tail((-2.0 * (1.0 - p).ln()).sqrt())
    } else {
        let q = p - 0.5;
        let r = q * q;
        (((((A[0] * r + A[1]) * r + A[2]) * r + A[3]) * r + A[4]) * r + A[5]) * q
            / (((((B[0] * r + B[1]) * r + B[2]) * r + B[3]) * r + B[4]) * r + 1.0)
    }
}

/// exp(+j 2 pi k / 4096).
static CARRIER: std::sync::LazyLock<Vec<Complex32>> = std::sync::LazyLock::new(|| {
    (0..4096)
        .map(|k| {
            let a = 2.0 * std::f64::consts::PI * f64::from(k) / 4096.0;
            Complex32::new(a.cos() as f32, a.sin() as f32)
        })
        .collect()
});

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn u(&mut self) -> f64 {
        ((self.next() >> 11) as f64 + 0.5) / 9_007_199_254_740_992.0
    }
    fn r(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.u()
    }
}

/// The generator's own orbit: position in the inertial frame of the week
/// start, then turned by the earth's rotation (IS-GPS-200 arranged differently).
fn sim_position(e: &Ephemeris, t: f64) -> ([f64; 3], f64) {
    let a = e.sqrt_a * e.sqrt_a;
    let n = (MU / (a * a * a)).sqrt() + e.dn;
    let tk = t - e.toe;
    let m = e.m0 + n * tk;
    // Kepler by fixed-point steps (e < 0.03: 12 steps reach 1e-18), then one Newton step
    let mr = m - 2.0 * GPS_PI * (m / (2.0 * GPS_PI) + 0.5).floor();
    let mut ea = mr;
    for _ in 0..12 {
        ea = mr + e.e * ea.sin();
    }
    ea -= (ea - e.e * ea.sin() - mr) / (1.0 - e.e * ea.cos());
    let nu =
        2.0 * ((1.0 + e.e).sqrt() * (ea / 2.0).sin()).atan2((1.0 - e.e).sqrt() * (ea / 2.0).cos());
    let phi = nu + e.omega;
    let u = phi + e.cus * (2.0 * phi).sin() + e.cuc * (2.0 * phi).cos();
    let r = a * (1.0 - e.e * ea.cos()) + e.crs * (2.0 * phi).sin() + e.crc * (2.0 * phi).cos();
    let inc = e.i0 + e.idot * tk + e.cis * (2.0 * phi).sin() + e.cic * (2.0 * phi).cos();
    let node = e.omega0 + e.omega_dot * tk - OMEGA_E * (tk + e.toe);
    let (px, py) = (r * u.cos(), r * u.sin());
    let (y1, z1) = (py * inc.cos(), py * inc.sin());
    (
        [
            px * node.cos() - y1 * node.sin(),
            px * node.sin() + y1 * node.cos(),
            z1,
        ],
        ea.sin(),
    )
}

/// Delays of a satellite at receiver time `t`: (code delay s, carrier delay s, satellite clock s, az, el).
fn geometry(
    e: &Ephemeris,
    rx: &[f64; 3],
    lat: f64,
    lon: f64,
    h: f64,
    io: &Iono,
    t: f64,
) -> (f64, f64, f64, f64, f64) {
    let mut tau = 0.075;
    let mut p = [0.0; 3];
    let mut se = 0.0;
    for _ in 0..4 {
        let (q, s) = sim_position(e, t - tau);
        se = s;
        let a = OMEGA_E * tau;
        p = [
            q[0] * a.cos() + q[1] * a.sin(),
            -q[0] * a.sin() + q[1] * a.cos(),
            q[2],
        ];
        tau = ((p[0] - rx[0]).powi(2) + (p[1] - rx[1]).powi(2) + (p[2] - rx[2]).powi(2)).sqrt() / C;
    }
    let (az, el) = crate::nav::az_el(rx, &p);
    let iono = klobuchar(io, lat, lon, az, el, t.rem_euclid(86_400.0 * 7.0));
    let tropo = troposphere(lat, h, el) / C;
    let dtc = t - tau - e.toc;
    let dtsv = e.af0 + e.af1 * dtc + e.af2 * dtc * dtc + F_REL * e.e * e.sqrt_a * se - e.tgd;
    (tau + iono + tropo, tau - iono + tropo, dtsv, az, el)
}

/// The simulated sky (usable on its own by tests and tools).
pub struct GpsSim {
    pub cfg: SimConfig,
    rx: [f64; 3],
    pub iono: Iono,
    pub utc: Utc,
    chans: Vec<Chan>,
    n: u64,
    rng: Rng,
    noise_sigma: f32,
    rate: f64,
}

impl GpsSim {
    pub fn new(cfg: SimConfig) -> Self {
        let rx = lla_to_ecef(cfg.lat, cfg.lon, cfg.height);
        let mut rng = Rng(cfg.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let iono = Iono {
            alpha: [1.1176e-8, 7.4506e-9, -5.9605e-8, -5.9605e-8],
            beta: [90_112.0, 0.0, -196_608.0, -65_536.0],
        };
        let utc = Utc {
            a0: 1.9e-9,
            a1: 2.7e-15,
            tot: 405_504.0,
            wnt: (SIM_WEEK & 0xFF) as u8,
            dt_ls: 18,
            wn_lsf: 137,
            dn: 7,
            dt_lsf: 18,
        };
        // a 24 satellite constellation: six planes of four
        let node_off = rng.r(0.0, 1.0);
        let mut cands = Vec::new();
        for k in 0..24u8 {
            let plane = f64::from(k / 4);
            let slot = f64::from(k % 4);
            let e = Ephemeris {
                prn: k + 1 + if k >= 12 { 5 } else { 0 },
                week10: SIM_WEEK & 0x3FF,
                ura: 0,
                health: 0,
                iodc: u16::from(k) * 3 + 40,
                iode: k * 3 + 40,
                tgd: rng.r(-1.2e-8, 1.2e-8),
                toc: TOE,
                af0: rng.r(-3e-4, 3e-4),
                af1: rng.r(-5e-12, 5e-12),
                af2: 0.0,
                crs: rng.r(-60.0, 60.0),
                dn: rng.r(3e-9, 5.5e-9),
                m0: (slot * 0.5 + plane * 0.0833 + rng.r(-0.05, 0.05)) * GPS_PI * 2.0 - GPS_PI,
                cuc: rng.r(-3e-6, 3e-6),
                e: rng.r(0.002, 0.015),
                cus: rng.r(-3e-6, 8e-6),
                sqrt_a: 5153.6 + rng.r(-1.5, 1.5),
                toe: TOE,
                cic: rng.r(-1e-7, 1e-7),
                omega0: ((plane / 6.0 + node_off) * 2.0 * GPS_PI).rem_euclid(2.0 * GPS_PI) - GPS_PI,
                cis: rng.r(-1e-7, 1e-7),
                i0: (55.0 + rng.r(-1.5, 1.5)).to_radians(),
                crc: rng.r(150.0, 300.0),
                omega: rng.r(-GPS_PI, GPS_PI),
                omega_dot: rng.r(-8.5e-9, -7.5e-9),
                idot: rng.r(-4e-10, 4e-10),
                fit_interval: false,
            };
            let e = quantise(&e);
            let (_, _, _, az, el) =
                geometry(&e, &rx, cfg.lat, cfg.lon, cfg.height, &iono, cfg.start_tow);
            if el >= cfg.min_el {
                let cn0 = cfg.cn0_top - 6.0 * (1.0 - el.to_radians().sin());
                cands.push(SimSat {
                    eph: e,
                    cn0,
                    el,
                    az,
                });
            }
        }
        cands.sort_by(|a, b| b.el.total_cmp(&a.el));
        cands.truncate(cfg.max_sats);
        let rate = FS * (1.0 + cfg.sro_ppm * 1e-6);
        let noise_sigma = (cfg.noise_power / 4.0).sqrt() as f32;
        let chans = cands
            .into_iter()
            .map(|s| {
                let amp = (10f64.powf(s.cn0 / 10.0) * cfg.noise_power / FS).sqrt() as f32;
                let code = ca_code_f32(s.eph.prn).unwrap_or([1.0; CA_LEN]);
                Chan {
                    words: encode_ephemeris(&s.eph),
                    code3: (0..3 * CA_LEN).map(|i| code[i % CA_LEN] * amp).collect(),
                    sat: s,
                    phase: 0,
                    step: 0,
                    edge: u64::MAX,
                    bits: [1.0; 2],
                    cphase: 0,
                    cstep: 0,
                    sf_cache: (-1, [0; 300]),
                }
            })
            .collect();
        GpsSim {
            cfg,
            rx,
            iono,
            utc,
            chans,
            n: 0,
            rng,
            noise_sigma,
            rate,
        }
    }

    /// The satellites in the sky.
    pub fn sats(&self) -> Vec<SimSat> {
        self.chans.iter().map(|c| c.sat.clone()).collect()
    }

    /// The receiver position (ECEF).
    pub fn rx_ecef(&self) -> [f64; 3] {
        self.rx
    }

    fn time_of(&self, n: u64) -> f64 {
        self.cfg.start_tow + n as f64 / self.rate
    }

    /// Subframe `s` (counted from the start of the week) of channel `c` as 300 bits.
    fn subframe_bits(&self, c: &Chan, s: i64) -> [u8; 300] {
        let id = (s.rem_euclid(5) + 1) as u8;
        let page = (s.div_euclid(5).rem_euclid(25) + 1) as u8;
        let mut w = match id {
            1..=3 => c.words[usize::from(id - 1)],
            4 if page == 18 => encode_page18(&self.iono, &self.utc),
            _ => {
                // a dummy page (SV ID 0): alternating ones and zeros
                let mut w = [0xAA_AAAAu32; 10];
                put_bits(&mut w, 61, 2, 1);
                put_bits(&mut w, 63, 6, 0);
                w
            }
        };
        tlm_how(&mut w, id, ((s + 1).rem_euclid(100_800)) as u32);
        encode_subframe(&w)
    }

    /// The data bit (+1 / -1) of channel `k` at absolute chip `chip`.
    fn bit_value(&mut self, k: usize, chip: i64) -> f32 {
        let bit = chip.div_euclid(20_460);
        let s = bit.div_euclid(300);
        if self.chans[k].sf_cache.0 != s {
            let b = self.subframe_bits(&self.chans[k], s);
            self.chans[k].sf_cache = (s, b);
        }
        if self.chans[k].sf_cache.1[bit.rem_euclid(300) as usize] == 0 {
            1.0
        } else {
            -1.0
        }
    }

    /// Set every channel's state for samples `n0 .. n0 + len`.
    fn segment(&mut self, n0: u64, len: usize) {
        let (t0, t1) = (self.time_of(n0), self.time_of(n0 + len as u64));
        let cfg = self.cfg.clone();
        for k in 0..self.chans.len() {
            let e = self.chans[k].sat.eph.clone();
            let g0 = geometry(&e, &self.rx, cfg.lat, cfg.lon, cfg.height, &self.iono, t0);
            let g1 = geometry(&e, &self.rx, cfg.lat, cfg.lon, cfg.height, &self.iono, t1);
            let c0 = (t0 - g0.0 + g0.2) * CHIP_RATE;
            let c1 = (t1 - g1.0 + g1.2) * CHIP_RATE;
            let rel0 = t0 - cfg.start_tow;
            let rel1 = t1 - cfg.start_tow;
            let cyc0 = -L1_HZ * g0.1 + cfg.cfo_hz * rel0;
            let cyc1 = -L1_HZ * g1.1 + cfg.cfo_hz * rel1;
            let chip = c0.floor() as i64;
            let base = chip - chip.rem_euclid(CA_LEN as i64);
            let next_edge = (chip.div_euclid(20_460) + 1) * 20_460;
            let b0 = self.bit_value(k, chip);
            let b1 = self.bit_value(k, next_edge);
            let ch = &mut self.chans[k];
            ch.phase = ((c0 - base as f64) * 4_294_967_296.0) as u64;
            ch.step = ((c1 - c0) / len as f64 * 4_294_967_296.0) as u64;
            ch.edge = (next_edge - base) as u64;
            ch.bits = [b0, b1];
            ch.cphase = ((cyc0 - cyc0.floor()) * 4_294_967_296.0) as u64 as u32;
            ch.cstep = ((cyc1 - cyc0) / len as f64 * 4_294_967_296.0).round() as i64 as u32;
        }
    }

    /// Next samples.
    pub fn fill(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            let pos = (self.n % 2048) as usize;
            if pos == 0 {
                self.segment(self.n, 2048);
            }
            let len = (2048 - pos).min(out.len() - i);
            let g = &*GAUSS;
            let tab = &*CARRIER;
            for o in out[i..i + len].iter_mut() {
                let r = self.rng.next();
                let (a, b) = (g[(r >> 48) as usize], g[((r >> 32) & 0xFFFF) as usize]);
                let (c, d) = (g[((r >> 16) & 0xFFFF) as usize], g[(r & 0xFFFF) as usize]);
                // two table values each: closer to a Gaussian than one
                *o = Complex32::new((a + c) * self.noise_sigma, (b + d) * self.noise_sigma);
            }
            for ch in self.chans.iter_mut() {
                let (mut ph, mut cp) = (ch.phase, ch.cphase);
                let (step, cstep, edge, bits) = (ch.step, ch.cstep, ch.edge, ch.bits);
                let code = &ch.code3[..];
                for o in out[i..i + len].iter_mut() {
                    let idx = (ph >> 32) as usize;
                    let b = if (idx as u64) < edge {
                        bits[0]
                    } else {
                        bits[1]
                    };
                    let c = code.get(idx).copied().unwrap_or(0.0);
                    *o += tab[(cp >> 20) as usize] * (c * b);
                    cp = cp.wrapping_add(cstep);
                    ph += step;
                }
                ch.phase = ph;
                ch.cphase = cp;
            }
            i += len;
            self.n += len as u64;
        }
    }
}

/// The mode's test signal.
pub struct GpsGen {
    sim: GpsSim,
}

impl GpsGen {
    pub fn new() -> Self {
        GpsGen {
            sim: GpsSim::new(SimConfig::default()),
        }
    }

    pub fn with(cfg: SimConfig) -> Self {
        GpsGen {
            sim: GpsSim::new(cfg),
        }
    }

    pub fn sim(&self) -> &GpsSim {
        &self.sim
    }
}

impl Default for GpsGen {
    fn default() -> Self {
        Self::new()
    }
}

impl Generator for GpsGen {
    fn mode(&self) -> ModeId {
        crate::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        self.sim.fill(out);
    }
}
