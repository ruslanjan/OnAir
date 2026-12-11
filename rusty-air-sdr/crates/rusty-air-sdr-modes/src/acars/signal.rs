// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ACARS test signal (after core/src/acars/acars_gen.cpp and acarsBuildFrame in acars_proto.cpp): a few
//! aircraft sending downlinks with different labels (OOOI, free text, position, weather request, link
//! test), each block as AM with 2400 bit/s MSK audio (1200 / 2400 Hz tones).

use rusty_air_sdr_acars::crc;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

pub const SYN: u8 = 0x16;
pub const SOH: u8 = 0x01;
pub const STX: u8 = 0x02;
pub const DEL: u8 = 0x7f;
/// ETX and ETB as sent (with their parity bit).
pub const ETX: u8 = 0x83;
pub const ETB: u8 = 0x97;
pub const BAUD: f64 = 2400.0;
const RATE: f64 = 48_000.0;

/// A character with its odd-parity bit.
pub fn with_parity(c: u8) -> u8 {
    let c = c & 0x7f;
    if c.count_ones() & 1 == 1 { c } else { c | 0x80 }
}

/// What one block carries.
#[derive(Debug, Clone)]
pub struct BlockSpec {
    pub mode: u8,
    /// Aircraft address, up to 7 characters (dots are put in front).
    pub reg: String,
    pub ack: u8,
    pub label: [u8; 2],
    pub block_id: u8,
    /// None: no text (an acknowledgement).
    pub text: Option<String>,
    pub last: bool,
}

/// The bytes of a block on the air: pre-key, bit sync, SYN SYN SOH, the block, the check sequence and DEL.
pub fn build_frame(s: &BlockSpec) -> Vec<u8> {
    let mut blk = vec![with_parity(s.mode)];
    let reg: String = s.reg.chars().take(7).collect();
    for c in std::iter::repeat_n('.', 7 - reg.len()).chain(reg.chars()) {
        blk.push(with_parity(c as u8));
    }
    blk.push(with_parity(s.ack));
    blk.push(with_parity(s.label[0]));
    blk.push(if s.label == *b"_d" {
        with_parity(DEL)
    } else {
        with_parity(s.label[1])
    });
    blk.push(with_parity(s.block_id));
    if let Some(t) = &s.text {
        blk.push(STX);
        blk.extend(t.bytes().take(220).map(with_parity));
    }
    blk.push(if s.last { ETX } else { ETB });
    let c = crc::crc(&blk, 0);
    let mut out = vec![0xff; 16];
    out.push(with_parity(b'+'));
    out.push(with_parity(b'*'));
    out.extend([SYN, SYN, SOH]);
    out.extend(&blk);
    out.push((c & 0xff) as u8);
    out.push((c >> 8) as u8);
    out.push(DEL);
    out
}

/// Bits of the bytes, least significant first.
pub fn frame_bits(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|&b| (0..8).map(move |i| (b >> i) & 1))
        .collect()
}

/// Small deterministic PRNG (xorshift64*).
#[derive(Debug, Clone)]
pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n.max(1)
    }
}

struct Aircraft {
    reg: &'static str,
    flight: &'static str,
    origin: &'static str,
    dest: &'static str,
    msg_no: u32,
    blk: u32,
}

/// The block that aircraft `a` sends as its `n`-th message.
fn message(a: &mut Aircraft, n: u64, minutes: u32) -> BlockSpec {
    let t = format!("{:02}{:02}", (minutes / 60) % 24, minutes % 60);
    let (label, payload): (&[u8; 2], String) = match n % 7 {
        0 => (b"QA", format!("{}{}", a.origin, t)),
        1 => (b"5Z", format!("REQ GATE INFO {}", a.dest)),
        2 => (
            b"H1",
            format!(
                "#M1B/PS POS N52{:03} E004{:03},FL350,{},{},17",
                100 + n % 800,
                200 + n % 700,
                t,
                a.dest
            ),
        ),
        3 => (b"80", format!("01 TIME {t} FUEL 7.4 WX REQ {}", a.dest)),
        4 => (b"10", format!("ARR01{:<7}{}{}", a.flight, a.dest, t)),
        5 => (b"SA", format!("0EV{t}00V")),
        _ => (b"QD", format!("{}{}", a.dest, t)),
    };
    a.msg_no = (a.msg_no + 1) % 100;
    let block_id = b'0' + (a.blk % 10) as u8;
    a.blk += 1;
    BlockSpec {
        mode: b'2',
        reg: a.reg.to_string(),
        ack: 0x15,
        label: *label,
        block_id,
        text: Some(format!("M{:02}A{}{}", a.msg_no, a.flight, payload)),
        last: true,
    }
}

/// Message `n` of aircraft `a` as it goes on the air: one block, or now and then (a weather request, label 5Z, one in three)
/// two blocks of one message (the first ends in ETB), as the C++ generator sends them.
fn message_blocks(a: &mut Aircraft, n: u64, minutes: u32) -> Vec<BlockSpec> {
    let one = message(a, n, minutes);
    if &one.label != b"5Z" || !(n / 7).is_multiple_of(3) {
        return vec![one];
    }
    let mut payload = format!("WX REQUEST {} {} ", a.dest, a.origin);
    while payload.len() < 300 {
        payload.push_str("METAR TAF SIGMET AIRMET NOTAM ");
    }
    let head = one
        .text
        .as_deref()
        .unwrap_or("")
        .get(..4)
        .unwrap_or("M00A")
        .to_string();
    let parts = [&payload[..200], &payload[200..260]];
    parts
        .iter()
        .enumerate()
        .map(|(p, part)| {
            let block_id = if p == 0 {
                one.block_id
            } else {
                b'0' + (a.blk % 10) as u8
            };
            if p > 0 {
                a.blk += 1;
            }
            BlockSpec {
                block_id,
                text: Some(format!(
                    "{}{}{}{}",
                    &head[..3],
                    (b'A' + p as u8) as char,
                    a.flight,
                    part
                )),
                last: p + 1 == parts.len(),
                ..one.clone()
            }
        })
        .collect()
}

/// Options of the generator (the tests use them).
#[derive(Debug, Clone)]
pub struct GenOptions {
    pub seed: u64,
    pub sro_ppm: f64,
    pub freq_hz: f64,
    /// Carrier amplitude; the peaks reach amp * (1 + depth).
    pub amp: f32,
    pub depth: f32,
    pub start_s: f64,
    /// Carrier after the DEL that ends a block (its fall of 3 ms included). Transmitters on the air may
    /// key off right after it.
    pub tail_s: f64,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            seed: 1,
            sro_ppm: 0.0,
            freq_hz: 0.0,
            amp: 0.3,
            depth: 0.6,
            start_s: 0.1,
            tail_s: 0.006,
        }
    }
}

struct Burst {
    bits: Vec<u8>,
    start: f64,
    lead: f64,
    total: f64,
    aud_phase: f64,
    car_phase: f64,
}

pub struct AcarsGen {
    opt: GenOptions,
    rng: Rng,
    fleet: Vec<Aircraft>,
    count: u64,
    burst: Option<Burst>,
    next_start: f64,
    n: u64,
    /// The next blocks of a multi-block message.
    queued: std::collections::VecDeque<BlockSpec>,
    /// Every block sent (tests).
    pub sent: Vec<(f64, BlockSpec)>,
}

impl AcarsGen {
    pub fn new(opt: GenOptions) -> Self {
        let ac = |reg, flight, origin, dest| Aircraft {
            reg,
            flight,
            origin,
            dest,
            msg_no: 0,
            blk: 0,
        };
        let fleet = vec![
            ac(".N123AB", "BA0123", "EGLL", "KJFK"),
            ac("A6-EDA", "EK0201", "OMDB", "EGLL"),
            ac("G-EUPA", "BA0107", "EGLL", "OMDB"),
            ac("D-AIPA", "LH0630", "EDDF", "OTHH"),
            ac("PH-BXA", "KL0427", "EHAM", "LFPG"),
        ];
        let next_start = opt.start_s;
        AcarsGen {
            rng: Rng::new(opt.seed),
            opt,
            fleet,
            count: 0,
            burst: None,
            next_start,
            n: 0,
            queued: Default::default(),
            sent: Vec::new(),
        }
    }

    fn start_next(&mut self) {
        let spec = match self.queued.pop_front() {
            Some(s) => s,
            None => {
                let i = self.rng.below(self.fleet.len() as u64) as usize;
                let minutes = 7 * 60 + 14 + (self.next_start / 60.0) as u32;
                let n = self.count;
                self.count += 1;
                self.queued
                    .extend(message_blocks(&mut self.fleet[i], n, minutes));
                self.queued.pop_front().expect("one block at least")
            }
        };
        let bits = frame_bits(&build_frame(&spec));
        self.sent.push((self.next_start, spec));
        let lead = 0.006;
        let total = lead + bits.len() as f64 / BAUD + self.opt.tail_s;
        let aud_phase = self.rng.uni() * std::f64::consts::TAU;
        let car_phase = self.rng.uni() * std::f64::consts::TAU;
        self.burst = Some(Burst {
            bits,
            start: self.next_start,
            lead,
            total,
            aud_phase,
            car_phase,
        });
    }
}

impl Generator for AcarsGen {
    fn mode(&self) -> ModeId {
        crate::acars::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let fs = RATE * (1.0 + self.opt.sro_ppm * 1e-6);
        for v in out.iter_mut() {
            let t = self.n as f64 / fs;
            self.n += 1;
            *v = Complex32::default();
            if self.burst.is_none() && t >= self.next_start {
                self.start_next();
            }
            let Some(b) = &mut self.burst else { continue };
            let k = t - b.start;
            if k >= b.total {
                self.next_start = b.start + b.total + 0.3 + 1.2 * self.rng.uni();
                self.burst = None;
                continue;
            }
            // 3 ms ramps of the carrier
            let ramp = 0.003;
            let mut amp = self.opt.amp as f64;
            if k < ramp {
                amp *= 0.5 - 0.5 * (std::f64::consts::PI * k / ramp).cos();
            } else if b.total - k < ramp {
                amp *= 0.5 - 0.5 * (std::f64::consts::PI * (b.total - k) / ramp).cos();
            }
            let mut m = 0.0;
            let x = (k - b.lead) * BAUD;
            if x >= 0.0 && x < b.bits.len() as f64 {
                let i = x as usize;
                let prev = if i == 0 { 1 } else { b.bits[i - 1] };
                // 2400 Hz when a bit equals the one before it, 1200 Hz when it changes
                let f = if b.bits[i] == prev { 2400.0 } else { 1200.0 };
                b.aud_phase =
                    (b.aud_phase + std::f64::consts::TAU * f / fs) % std::f64::consts::TAU;
                m = self.opt.depth as f64 * b.aud_phase.cos();
            }
            b.car_phase = (b.car_phase + std::f64::consts::TAU * self.opt.freq_hz / fs)
                % std::f64::consts::TAU;
            let e = amp * (1.0 + m);
            *v = Complex32::new(
                (e * b.car_phase.cos()) as f32,
                (e * b.car_phase.sin()) as f32,
            );
        }
    }
}
