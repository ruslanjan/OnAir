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

mod atsc_gen;
