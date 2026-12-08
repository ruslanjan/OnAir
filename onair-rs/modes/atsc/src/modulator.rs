// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ATSC test signal: a transport stream with ATSC PSIP (the tvcore test multiplex, its DVB tables replaced by
//! MGT, TVCT, EIT and STT), coded field by field, shaped into channel-centred 8-VSB with its pilot at 2 samples per
//! symbol, passed through a channel (echoes, carrier offset, white noise) and resampled to the output rate (with an
//! optional clock offset).

use crate::fec::{DATA_SEGS, FIELD_SYMS, FieldEncoder, SYMBOL_RATE, TS_BYTES, level_of};
use onair_core::{Complex32, Generator, ModeId};
use onair_mode_tvcore::ts::{NULL_PID, TS_PACKET, finish_section, pid_of, section_packets};
use onair_mode_tvcore::tsgen::{GenService, TsGen, TsGenConfig, event_title};
use std::collections::VecDeque;
use std::f64::consts::PI;

/// Root-raised-cosine roll-off of 8-VSB (11.5 %).
const BETA: f64 = 0.1152;
/// The rate of the 19.39 Mbit/s payload: 312 packets per field.
pub const MUX_RATE: f64 =
    TS_BYTES as f64 * 8.0 * DATA_SEGS as f64 * SYMBOL_RATE / FIELD_SYMS as f64;
/// Scale of the output samples (the RMS is about 0.4).
const OUT_SCALE: f32 = 0.1;
/// The pilot: a DC offset of 1.25 on the levels.
const PILOT: f32 = 1.25;
/// GPS - UTC leap seconds (2017 onwards).
const GPS_UTC: i64 = 18;
const GPS_EPOCH_UNIX: i64 = 315_964_800;
/// The PSIP base PID and the PID of EIT-0.
const PSIP_PID: u16 = 0x1FFB;
const EIT0_PID: u16 = 0x1D00;

/// Root-raised-cosine impulse response for the baud rate Rs / 2 (Nyquist frequency Rs / 4 = 2.69 MHz), H(0) = 1.
pub fn rrc_value(t: f64) -> f64 {
    let x = t * SYMBOL_RATE / 2.0;
    if x.abs() < 1e-9 {
        return 1.0 - BETA + 4.0 * BETA / PI;
    }
    let den4 = 4.0 * BETA * x;
    if (den4.abs() - 1.0).abs() < 1e-9 {
        let s = BETA / 2f64.sqrt();
        return ((1.0 + 2.0 / PI) * (PI / (4.0 * BETA)).sin()
            + (1.0 - 2.0 / PI) * (PI / (4.0 * BETA)).cos())
            * s;
    }
    let num = (PI * x * (1.0 - BETA)).sin() + 4.0 * BETA * x * (PI * x * (1.0 + BETA)).cos();
    num / (PI * x * (1.0 - den4 * den4))
}

// ---------------------------------------------------------------- transport stream with PSIP
/// A channel of the test multiplex's virtual channel table.
struct VChan {
    name: &'static str,
    major: u16,
    minor: u16,
    program: u16,
    source: u16,
    service_type: u8,
}

const CHANNELS: [VChan; 2] = [
    VChan {
        name: "ONAIR-1",
        major: 7,
        minor: 1,
        program: 1,
        source: 1,
        service_type: 2,
    },
    VChan {
        name: "ONAIR-2",
        major: 7,
        minor: 2,
        program: 2,
        source: 2,
        service_type: 3,
    },
];

/// The test multiplex with ATSC tables: the tvcore generator's audio, video and PAT / PMT; its SDT, NIT, EIT and
/// TDT become null packets, and MGT, TVCT, STT and EIT-0 take null packets' places.
pub struct AtscTs {
    tsgen: TsGen,
    start_utc: i64,
    tsid: u16,
    n: u64,
    queue: VecDeque<[u8; TS_PACKET]>,
    cc_psip: u8,
    cc_eit: u8,
}

impl Default for AtscTs {
    fn default() -> Self {
        Self::new()
    }
}

impl AtscTs {
    pub fn new() -> Self {
        let cfg = TsGenConfig {
            tsid: 0x0811,
            services: vec![
                GenService {
                    sid: 1,
                    name: "OnAir One".into(),
                    lcn: 0,
                    tone_hz: 400.0,
                    video: true,
                    teletext: false,
                    dvb_subtitles: false,
                },
                GenService {
                    sid: 2,
                    name: "OnAir Two".into(),
                    lcn: 0,
                    tone_hz: 250.0,
                    video: false,
                    teletext: false,
                    dvb_subtitles: false,
                },
            ],
            mux_rate: MUX_RATE,
            ..TsGenConfig::default()
        };
        let start_utc = cfg.start_utc;
        let tsid = cfg.tsid;
        AtscTs {
            tsgen: TsGen::new(cfg),
            start_utc,
            tsid,
            n: 0,
            queue: VecDeque::new(),
            cc_psip: 0,
            cc_eit: 0,
        }
    }

    /// Stream time (seconds) of the packets made so far.
    pub fn time(&self) -> f64 {
        self.n as f64 * TS_BYTES as f64 * 8.0 / MUX_RATE
    }

    pub fn next_packet(&mut self) -> [u8; TS_PACKET] {
        let per_100ms = (MUX_RATE / (TS_BYTES as f64 * 8.0) / 10.0) as u64;
        if self.n.is_multiple_of(per_100ms) {
            let tick = self.n / per_100ms;
            let mut v = Vec::new();
            section_packets(PSIP_PID, &self.mgt(), &mut self.cc_psip, &mut v);
            section_packets(PSIP_PID, &self.tvct(), &mut self.cc_psip, &mut v);
            if tick.is_multiple_of(5) {
                for c in &CHANNELS {
                    let s = self.eit(c);
                    section_packets(EIT0_PID, &s, &mut self.cc_eit, &mut v);
                }
            }
            if tick.is_multiple_of(10) {
                section_packets(PSIP_PID, &self.stt(), &mut self.cc_psip, &mut v);
            }
            if self.queue.len() < 64 {
                self.queue.extend(v);
            }
        }
        self.n += 1;
        let p = self.tsgen.next_packet();
        let pid = pid_of(&p);
        if matches!(pid, 0x10 | 0x11 | 0x12 | 0x14 | NULL_PID) {
            if let Some(q) = self.queue.pop_front() {
                return q;
            }
            return null_packet();
        }
        p
    }

    fn utc_now(&self) -> i64 {
        self.start_utc + self.time() as i64
    }

    fn mgt(&self) -> Vec<u8> {
        let mut s = vec![0xC7, 0xF0, 0, 0x00, 0x00, 0xC1, 0, 0, 0];
        let tables: [(u16, u16, u32); 2] = [(0x0000, PSIP_PID, 200), (0x0100, EIT0_PID, 400)];
        s.extend_from_slice(&(tables.len() as u16).to_be_bytes());
        for (typ, pid, bytes) in tables {
            s.extend_from_slice(&typ.to_be_bytes());
            s.extend_from_slice(&(0xE000 | pid).to_be_bytes());
            s.push(0xE0);
            s.extend_from_slice(&bytes.to_be_bytes());
            s.extend_from_slice(&[0xF0, 0x00]);
        }
        s.extend_from_slice(&[0xF0, 0x00]);
        finish_section(s)
    }

    fn tvct(&self) -> Vec<u8> {
        let mut s = vec![0xC8, 0xF0, 0];
        s.extend_from_slice(&self.tsid.to_be_bytes());
        s.extend_from_slice(&[0xC1, 0, 0, 0, CHANNELS.len() as u8]);
        for c in &CHANNELS {
            for k in 0..7 {
                let ch = c.name.as_bytes().get(k).copied().unwrap_or(0);
                s.extend_from_slice(&[0, ch]);
            }
            s.push(0xF0 | (c.major >> 6) as u8);
            s.push(((c.major << 2) as u8 & 0xFC) | (c.minor >> 8) as u8 & 3);
            s.push(c.minor as u8);
            s.push(0x04); // modulation: 8-VSB
            s.extend_from_slice(&0u32.to_be_bytes());
            s.extend_from_slice(&self.tsid.to_be_bytes());
            s.extend_from_slice(&c.program.to_be_bytes());
            s.push(0x0D); // ETM none, not access controlled, not hidden, reserved
            s.push(0xC0 | c.service_type);
            s.extend_from_slice(&c.source.to_be_bytes());
            s.extend_from_slice(&[0xFC, 0x00]);
        }
        s.extend_from_slice(&[0xFC, 0x00]);
        finish_section(s)
    }

    fn stt(&self) -> Vec<u8> {
        let gps = (self.utc_now() - GPS_EPOCH_UNIX + GPS_UTC) as u32;
        let mut s = vec![0xCD, 0xF0, 0, 0x00, 0x00, 0xC1, 0, 0, 0];
        s.extend_from_slice(&gps.to_be_bytes());
        s.push(GPS_UTC as u8);
        s.extend_from_slice(&[0x60, 0x00]);
        finish_section(s)
    }

    /// EIT-0 of a channel: the current and the next two hour-long programmes.
    fn eit(&self, c: &VChan) -> Vec<u8> {
        let mut s = vec![0xCB, 0xF0, 0];
        s.extend_from_slice(&c.source.to_be_bytes());
        s.extend_from_slice(&[0xC1, 0, 0, 0, 3]);
        let slot0 = (self.utc_now() - self.start_utc).div_euclid(3600);
        for k in 0..3 {
            let slot = slot0 + k;
            let start = self.start_utc + slot * 3600;
            let gps = (start - GPS_EPOCH_UNIX + GPS_UTC) as u32;
            s.extend_from_slice(&(0xC000 | (slot as u16 & 0x3FFF)).to_be_bytes());
            s.extend_from_slice(&gps.to_be_bytes());
            s.extend_from_slice(&[0xC0, (3600u32 >> 8) as u8, 3600u32 as u8]);
            let title = event_title(c.program, slot);
            let t = title.as_bytes();
            let t = &t[..t.len().min(200)];
            let mut mss = vec![1, b'e', b'n', b'g', 1, 0, 0, t.len() as u8];
            mss.extend_from_slice(t);
            s.push(mss.len() as u8);
            s.extend_from_slice(&mss);
            s.extend_from_slice(&[0xF0, 0x00]);
        }
        finish_section(s)
    }
}

fn null_packet() -> [u8; TS_PACKET] {
    let mut p = [0xFFu8; TS_PACKET];
    p[0] = 0x47;
    p[1] = 0x1F;
    p[2] = 0xFF;
    p[3] = 0x10;
    p
}

// ---------------------------------------------------------------- channel
/// A path of the multipath channel.
#[derive(Clone, Copy, Debug)]
pub struct Echo {
    /// Delay relative to the main path (negative: a pre-echo), microseconds.
    pub delay_us: f64,
    pub gain_db: f64,
    pub phase_deg: f64,
}

/// The channel the test signal passes through.
#[derive(Clone, Debug)]
pub struct Channel {
    /// Data power over noise in 5.38 MHz (Es/N0 of the 8 levels); 99 or more: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub echoes: Vec<Echo>,
    pub seed: u64,
}

impl Default for Channel {
    fn default() -> Self {
        Channel {
            snr_db: 99.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            echoes: Vec::new(),
            seed: 1,
        }
    }
}

/// Deterministic Gaussian noise (xorshift64* and Box-Muller).
pub struct Noise {
    s: u64,
    spare: Option<f64>,
}

impl Noise {
    pub fn new(seed: u64) -> Self {
        Noise {
            s: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            spare: None,
        }
    }
    pub fn uniform(&mut self) -> f64 {
        self.s ^= self.s >> 12;
        self.s ^= self.s << 25;
        self.s ^= self.s >> 27;
        ((self.s.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        loop {
            let u = 2.0 * self.uniform() - 1.0;
            let v = 2.0 * self.uniform() - 1.0;
            let s = u * u + v * v;
            if s > 0.0 && s < 1.0 {
                let f = (-2.0 * s.ln() / s).sqrt();
                self.spare = Some(v * f);
                return u * f;
            }
        }
    }
}

// ---------------------------------------------------------------- generator
/// Symbols on each side of the shaping pulse.
const SHAPE_HALF: usize = 40;
/// Output resampler: half length and phases.
const RS_J: usize = 32;
const RS_PH: usize = 256;

/// The 8-VSB test signal at any rate from 6.5 Msps to 2 x the symbol rate.
pub struct AtscGen {
    mode: ModeId,
    rate: f64,
    ch: Channel,
    ts: AtscTs,
    enc: FieldEncoder,
    fields: u64,
    /// The shaping pulse per output phase p, against the symbols k - H .. k + H.
    shape: [Vec<f32>; 2],
    /// Signed symbol levels (with the pilot and the (-j)^m rotation's sign) and the index of the first.
    syms: Vec<f32>,
    syms_base: u64,
    /// Next symbol whose two samples are to be made.
    next_k: u64,
    /// Samples at 2 per symbol after the channel, and the index of the first.
    hi: Vec<Complex32>,
    hi_base: i64,
    echo_hist: Vec<Complex32>,
    paths: Vec<(usize, Complex32)>,
    cfo_phase: f64,
    noise: Noise,
    noise_sigma: f64,
    sinc: Vec<f32>,
    out_pos: f64,
    log: Option<Vec<[u8; TS_PACKET]>>,
}

impl AtscGen {
    pub fn new(mode: ModeId, rate: f64, ch: Channel) -> Self {
        let fs2 = 2.0 * SYMBOL_RATE;
        let rate = if rate.is_finite() {
            rate.clamp(1e6, fs2)
        } else {
            SYMBOL_RATE
        };
        let mut pulse = vec![0f32; 4 * SHAPE_HALF + 2];
        for (i, v) in pulse.iter_mut().enumerate() {
            let n = i as f64 - 2.0 * SHAPE_HALF as f64;
            let w = (0.5 * PI * n / (2.0 * SHAPE_HALF as f64 + 2.0)).cos();
            *v = (rrc_value(n / fs2) * w * w) as f32;
        }
        let h = SHAPE_HALF as i64;
        let shape = [0usize, 1].map(|p| {
            (0..2 * h + 1)
                .map(|i| pulse[(2 * (h - i) + p as i64 + 2 * h) as usize])
                .collect::<Vec<f32>>()
        });
        let fc = (0.46 * rate / fs2).min(0.46);
        let mut sinc = vec![0f32; RS_PH * 2 * RS_J];
        for p in 0..RS_PH {
            let mu = p as f64 / RS_PH as f64;
            let mut sum = 0.0;
            let row = &mut sinc[p * 2 * RS_J..(p + 1) * 2 * RS_J];
            for (jj, r) in row.iter_mut().enumerate() {
                let x = jj as f64 - (RS_J as f64 - 1.0) - mu;
                let s = if x == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * x).sin() / (PI * x)
                };
                let w = 0.5 + 0.5 * (PI * x / (RS_J as f64 + 0.5)).cos();
                let v = s * w;
                *r = v as f32;
                sum += v;
            }
            for r in row.iter_mut() {
                *r /= sum as f32;
            }
        }
        let max_pre = ch.echoes.iter().map(|e| -e.delay_us).fold(0.0f64, f64::max);
        let pre_s = (max_pre * 1e-6 * fs2).round() as i64;
        let mut paths = vec![(pre_s.max(0) as usize, Complex32::new(1.0, 0.0))];
        for e in &ch.echoes {
            let d = pre_s + (e.delay_us * 1e-6 * fs2).round() as i64;
            let a = 10f64.powf(e.gain_db / 20.0) as f32;
            let ph = e.phase_deg.to_radians() as f32;
            if (0..4000).contains(&d) && a.is_finite() {
                paths.push((d as usize, Complex32::from_polar(a, ph)));
            }
        }
        AtscGen {
            mode,
            rate,
            noise: Noise::new(ch.seed),
            ch,
            ts: AtscTs::new(),
            enc: FieldEncoder::new(),
            fields: 0,
            shape,
            syms: Vec::new(),
            syms_base: 0,
            next_k: 0,
            hi: vec![Complex32::new(0.0, 0.0); RS_J],
            hi_base: -(RS_J as i64),
            echo_hist: vec![Complex32::new(0.0, 0.0); 4096],
            paths,
            cfo_phase: 0.0,
            noise_sigma: -1.0,
            sinc,
            out_pos: 0.0,
            log: None,
        }
    }

    /// Keep a copy of every transport packet sent (for tests).
    pub fn set_log(&mut self, on: bool) {
        self.log = if on { Some(Vec::new()) } else { None };
    }

    /// The packets sent since the last call (with `set_log`).
    pub fn take_log(&mut self) -> Vec<[u8; TS_PACKET]> {
        self.log.as_mut().map(std::mem::take).unwrap_or_default()
    }

    pub fn rate(&self) -> f64 {
        self.rate
    }

    /// One field: its symbols, shaped to 2 samples per symbol, through the channel, into `hi`.
    fn make_field(&mut self) {
        let mut ts = vec![0u8; DATA_SEGS * TS_BYTES];
        for p in 0..DATA_SEGS {
            let pk = self.ts.next_packet();
            if let Some(l) = self.log.as_mut() {
                l.push(pk);
            }
            ts[p * TS_BYTES..(p + 1) * TS_BYTES].copy_from_slice(&pk);
        }
        let mut sym = vec![0u8; FIELD_SYMS];
        self.enc.encode(&ts, self.fields & 1 == 1, &mut sym);
        self.fields += 1;
        // the symbols, signed by (-j)^m: real for even m, imaginary for odd m
        let keep = 2 * SHAPE_HALF + 2;
        let used = (self.next_k - self.syms_base) as usize;
        if used > keep {
            let drop = used - keep;
            self.syms.drain(..drop);
            self.syms_base += drop as u64;
        }
        let start = self.syms_base + self.syms.len() as u64;
        for (i, &s) in sym.iter().enumerate() {
            let m = start + i as u64;
            let sign = [1.0f32, -1.0, -1.0, 1.0][(m % 4) as usize];
            self.syms.push((level_of(s) + PILOT) * sign);
        }
        // shaping: X[2k + p] = sum_m c_m r[2 (k - m) + p], real part from even m, imaginary from odd m
        let end = self.syms_base + self.syms.len() as u64;
        let h = SHAPE_HALF as u64;
        let mut x = Vec::with_capacity(2 * FIELD_SYMS);
        let n = 2 * SHAPE_HALF + 1;
        while self.next_k + h < end {
            let k = self.next_k;
            if k < h + self.syms_base {
                // the very start: no symbols before the first
                self.next_k += 1;
                x.push(Complex32::new(0.0, 0.0));
                x.push(Complex32::new(0.0, 0.0));
                continue;
            }
            let c = &self.syms[(k - h - self.syms_base) as usize..][..n];
            for p in 0..2 {
                let w = &self.shape[p];
                let mut acc = [0f32; 2];
                for (i, (cv, wv)) in c.iter().zip(w.iter()).enumerate() {
                    acc[i & 1] += cv * wv;
                }
                // the symbols at even i have the parity of k - h
                let (even, odd) = if (k - h) & 1 == 0 {
                    (acc[0], acc[1])
                } else {
                    (acc[1], acc[0])
                };
                x.push(Complex32::new(even, odd));
            }
            self.next_k += 1;
        }
        self.channel(x);
    }

    fn channel(&mut self, x: Vec<Complex32>) {
        let fs2 = 2.0 * SYMBOL_RATE;
        let n = x.len();
        let mut y = if self.paths.len() == 1 && self.paths[0].0 == 0 {
            x
        } else {
            let hl = self.echo_hist.len();
            let mut ext = std::mem::take(&mut self.echo_hist);
            ext.extend_from_slice(&x);
            let mut y = vec![Complex32::new(0.0, 0.0); n];
            for (i, v) in y.iter_mut().enumerate() {
                let p = i + hl;
                for &(d, g) in &self.paths {
                    *v += ext[p - d] * g;
                }
            }
            self.echo_hist = ext[ext.len() - hl..].to_vec();
            y
        };
        if self.ch.cfo_hz != 0.0 {
            let dph = 2.0 * PI * self.ch.cfo_hz / fs2;
            for v in y.iter_mut() {
                *v *= Complex32::from_polar(1.0, self.cfo_phase as f32);
                self.cfo_phase = (self.cfo_phase + dph) % (2.0 * PI);
            }
        }
        if self.ch.snr_db < 90.0 {
            if self.noise_sigma < 0.0 {
                let pw = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n.max(1) as f64;
                let pdata = pw * 21.0 / (21.0 + (PILOT * PILOT) as f64);
                let n0 = pdata / 10f64.powf(self.ch.snr_db / 10.0) / (SYMBOL_RATE / 2.0);
                self.noise_sigma = (n0 * fs2 / 2.0).sqrt();
            }
            let s = self.noise_sigma;
            for v in y.iter_mut() {
                *v += Complex32::new(
                    (self.noise.gauss() * s) as f32,
                    (self.noise.gauss() * s) as f32,
                );
            }
        }
        self.hi.extend(y);
    }
}

impl Generator for AtscGen {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let fs2 = 2.0 * SYMBOL_RATE;
        let step = fs2 / self.rate / (1.0 + self.ch.sro_ppm * 1e-6);
        for o in out.iter_mut() {
            let i0 = self.out_pos.floor() as i64;
            while i0 + RS_J as i64 + 2 >= self.hi_base + self.hi.len() as i64 {
                self.make_field();
            }
            let mu = self.out_pos - i0 as f64;
            let ph = ((mu * RS_PH as f64) as usize).min(RS_PH - 1);
            let tap = &self.sinc[ph * 2 * RS_J..(ph + 1) * 2 * RS_J];
            let b0 = (i0 - RS_J as i64 + 1 - self.hi_base).max(0) as usize;
            let mut acc = Complex32::new(0.0, 0.0);
            for (t, v) in tap.iter().zip(&self.hi[b0..b0 + 2 * RS_J]) {
                acc += v * *t;
            }
            *o = acc * OUT_SCALE;
            self.out_pos += step;
            let keep_from = i0 - RS_J as i64 - 4;
            if keep_from - self.hi_base > 2 * FIELD_SYMS as i64 {
                let drop = (keep_from - self.hi_base) as usize;
                self.hi.drain(..drop);
                self.hi_base += drop as i64;
            }
        }
    }
}
