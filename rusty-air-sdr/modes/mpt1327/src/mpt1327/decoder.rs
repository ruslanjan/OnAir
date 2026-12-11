// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MPT 1327 control channel decoder (a port of `core/src/mpt1327/mpt1327_rx.cpp`): FM discriminator audio at 24 kHz
//! in, codewords and messages out. 1200 bit/s FFSK is demodulated as minimum shift keying around 1500 Hz (a phase step
//! of a quarter turn per bit); bit timing comes from a sync search on every sample phase. SYNC or its complement locks
//! the stream, so either discriminator polarity works.

use super::proto::*;
use std::f64::consts::PI;

/// The decoder's audio rate: 20 samples per bit.
pub const FS: f64 = 24_000.0;
const SPB: usize = 20;
const TAPS: usize = 31;
const LOCK_HOLD: f64 = 3.0;
const AUTO_WAIT: f64 = 8.0;
const MAX_EVENTS: usize = 256;

/// How codewords are framed. Standard: only SYNC (or its complement) starts a codeword. Tolerant: the sync word is not
/// checked; a codeword is taken where the last 64 bits have good check bits, then on the 64-bit grid (networks whose sync
/// word differs). Auto: standard, and tolerant is added when no exact sync word was seen after 8 s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SyncMode {
    Standard,
    Tolerant,
    Auto,
}

#[derive(Clone, Debug)]
pub struct Event {
    /// Seconds of audio since reset.
    pub t: f64,
    pub msg: Message,
}

#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub good: u64,
    pub corrected: u64,
    pub bad: u64,
    pub ccsc: u64,
    pub messages: u64,
    pub sys: Option<i32>,
    pub tolerant: bool,
    pub locked: bool,
    pub t: f64,
}

#[derive(Clone, Copy, Default)]
struct C {
    re: f32,
    im: f32,
}

pub struct Decoder {
    pub st: Stats,
    events: Vec<Event>,
    osc: f64,
    osc_step: (f64, f64),
    osc_c: (f64, f64),
    taps: [f32; TAPS],
    zin: [C; TAPS],
    zpos: usize,
    zring: [C; SPB],
    zr: usize,
    dc: f64,
    sample: u64,
    hist: [u64; SPB],
    eye: [f32; SPB],
    collecting: bool,
    inverted: bool,
    bits_left: u32,
    next_bit: u64,
    acc: u64,
    last_good_t: f64,
    mode: SyncMode,
    std_syncs: u64,
    tol_active: bool,
    tol_vote: [u32; 2],
}

impl Default for Decoder {
    fn default() -> Self {
        Self::new()
    }
}

fn plausible(cw: u64) -> bool {
    (8..=56).contains(&cw.count_ones())
}

impl Decoder {
    pub fn new() -> Decoder {
        // Hamming windowed sinc low-pass, cutoff 900 Hz
        let mut h = [0f64; TAPS];
        for (i, v) in h.iter_mut().enumerate() {
            let x = i as f64 - (TAPS - 1) as f64 / 2.0;
            let s = if x == 0.0 {
                2.0 * 900.0 / FS
            } else {
                (2.0 * PI * 900.0 * x / FS).sin() / (PI * x)
            };
            *v = s * (0.54 - 0.46 * (2.0 * PI * i as f64 / (TAPS - 1) as f64).cos());
        }
        let sum: f64 = h.iter().sum();
        let mut taps = [0f32; TAPS];
        for (t, v) in taps.iter_mut().zip(h.iter()) {
            *t = (v / sum) as f32;
        }
        let w = 2.0 * PI * 1500.0 / FS;
        let mut d = Decoder {
            st: Stats::default(),
            events: Vec::new(),
            osc: 0.0,
            osc_step: (w.cos(), w.sin()),
            osc_c: (1.0, 0.0),
            taps,
            zin: [C::default(); TAPS],
            zpos: 0,
            zring: [C::default(); SPB],
            zr: 0,
            dc: 0.0,
            sample: 0,
            hist: [0; SPB],
            eye: [0.0; SPB],
            collecting: false,
            inverted: false,
            bits_left: 0,
            next_bit: 0,
            acc: 0,
            last_good_t: -1e9,
            mode: SyncMode::Auto,
            std_syncs: 0,
            tol_active: false,
            tol_vote: [0; 2],
        };
        d.reset();
        d
    }

    pub fn reset(&mut self) {
        let mode = self.mode;
        let taps = self.taps;
        let step = self.osc_step;
        *self = Decoder {
            st: Stats::default(),
            events: Vec::new(),
            osc: 0.0,
            osc_step: step,
            osc_c: (1.0, 0.0),
            taps,
            zin: [C::default(); TAPS],
            zpos: 0,
            zring: [C::default(); SPB],
            zr: 0,
            dc: 0.0,
            sample: 0,
            hist: [0; SPB],
            eye: [0.0; SPB],
            collecting: false,
            inverted: false,
            bits_left: 0,
            next_bit: 0,
            acc: 0,
            last_good_t: -1e9,
            mode,
            std_syncs: 0,
            tol_active: mode == SyncMode::Tolerant,
            tol_vote: [0; 2],
        };
    }

    pub fn set_mode(&mut self, m: SyncMode) {
        self.mode = m;
        self.tol_active = m == SyncMode::Tolerant;
    }

    pub fn mode(&self) -> SyncMode {
        self.mode
    }

    pub fn take_events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.events)
    }

    fn handle_codeword(&mut self, cw0: u64) {
        let mut cw = cw0;
        self.collecting = false;
        let t = self.sample as f64 / FS;
        // one wrong bit is repaired (Appendix 2); the tolerant framing never guesses
        if !self.tol_active && !valid(cw) && correct(&mut cw) {
            self.st.corrected += 1;
        }
        // the all-ones word is a codeword too: a constant carrier after a sync is not taken as a message (the C++ took it)
        let constant = cw == 0 || cw == u64::MAX;
        if valid(cw) && !constant && (!self.tol_active || plausible(cw)) {
            self.st.good += 1;
            self.last_good_t = t;
            if self.tol_active {
                // codewords follow each other on the 64-bit grid
                let lo = (cw & 0xFFFF) as u16;
                if cw >> 63 == 0 && (decode_ccsc(cw).is_some() || (lo ^ SYNC).count_ones() <= 4) {
                    self.st.ccsc += 1;
                    self.st.sys = Some(field(cw, 2, 15) as i32);
                }
                self.collecting = true;
                self.bits_left = 64;
                self.acc = 0;
            }
            if let Some(m) = decode_address(cw) {
                self.st.messages += 1;
                if self.events.len() < MAX_EVENTS {
                    self.events.push(Event { t, msg: m });
                }
            }
        } else {
            self.st.bad += 1;
        }
    }

    fn best_phase_delta(&self, ph: usize) -> i64 {
        let mut best = ph;
        for q in 0..SPB {
            if self.eye[q] > self.eye[best] * 1.0001 {
                best = q;
            }
        }
        let mut d = best as i64 - ph as i64;
        if d > (SPB / 2) as i64 {
            d -= SPB as i64;
        }
        if d <= -((SPB / 2) as i64) {
            d += SPB as i64;
        }
        d
    }

    /// `m`: soft value of the bit that ends at this sample (positive: the higher tone).
    fn on_bit(&mut self, m: f32) {
        let ph = (self.sample % SPB as u64) as usize;
        let bit = u64::from(m > 0.0);
        self.hist[ph] = (self.hist[ph] << 1) | bit;
        self.eye[ph] += (m.abs() - self.eye[ph]) / 32.0;
        if self.collecting {
            if self.sample == self.next_bit {
                self.acc = (self.acc << 1) | bit;
                self.next_bit += SPB as u64;
                self.bits_left = self.bits_left.saturating_sub(1);
                if self.bits_left == 0 {
                    let cw = if self.inverted { !self.acc } else { self.acc };
                    self.handle_codeword(cw);
                }
            }
            return;
        }
        let h = self.hist[ph];
        let lo = (h & 0xFFFF) as u16;
        let inv = lo == !SYNC;
        let exact = lo == SYNC || inv;
        if exact {
            self.std_syncs += 1;
        } else if self.mode == SyncMode::Auto
            && !self.tol_active
            && self.std_syncs == 0
            && self.sample as f64 / FS > AUTO_WAIT
        {
            self.tol_active = true;
        }
        self.st.tolerant = self.tol_active;
        if !exact {
            if !self.tol_active {
                return;
            }
            // silence and constant carriers are valid all-zero codewords: plausible() keeps them out
            if !(plausible(h) && valid(h)) {
                return;
            }
            let d2 = self.best_phase_delta(ph);
            // a codeword and its complement are both valid: the polarity is voted from bit 1 (address codewords dominate)
            self.tol_vote[if (h >> 63) & 1 != 0 { 0 } else { 1 }] += 1;
            self.inverted = self.tol_vote[1] > self.tol_vote[0];
            self.next_bit = (self.sample as i64 + d2).max(0) as u64 + SPB as u64;
            let cw = if self.inverted { !h } else { h };
            self.handle_codeword(cw);
            return;
        }
        let prev = if inv { !h } else { h };
        let now = self.sample as f64 / FS;
        let ccsc = if valid(prev) { decode_ccsc(prev) } else { None };
        if ccsc.is_none() && now - self.last_good_t >= LOCK_HOLD {
            // a bare sync (the start-up sequence) is taken once the 16 bits before it are the preamble of bit
            // reversals (at most two wrong), or once the channel is locked
            let pre = (((prev >> 16) & 0xFFFF) as u32) ^ 0xAAAA;
            if pre.count_ones() > 2 {
                return;
            }
        }
        if let Some(sys) = ccsc {
            self.st.ccsc += 1;
            self.st.good += 1;
            self.st.sys = Some(sys);
            self.last_good_t = now;
        }
        // all sample phases carry the same bit stream: take the next 64 bits at the phase with the widest eye
        let d = self.best_phase_delta(ph);
        self.inverted = inv;
        self.collecting = true;
        self.bits_left = 64;
        self.acc = 0;
        self.next_bit = (self.sample as i64 + d).max(0) as u64 + SPB as u64;
    }

    /// One discriminator sample at 24 kHz (any scale: only signs and relative levels are used).
    pub fn push(&mut self, a: f32) {
        let a = if a.is_finite() {
            a.clamp(-1e3, 1e3)
        } else {
            0.0
        };
        // DC (a carrier offset) removed with a 0.5 s time constant (the C++ used 2 s)
        self.dc += (f64::from(a) - self.dc) * (1.0 / (FS * 0.5));
        let x = (f64::from(a) - self.dc) as f32;
        let (c, s) = self.osc_c;
        self.zin[self.zpos] = C {
            re: x * c as f32,
            im: -x * s as f32,
        };
        // advance the oscillator by rotation, renormalised now and then
        let (sc, ss) = self.osc_step;
        self.osc_c = (c * sc - s * ss, c * ss + s * sc);
        self.osc += 1.0;
        if self.osc >= 1024.0 {
            self.osc = 0.0;
            let r = (self.osc_c.0 * self.osc_c.0 + self.osc_c.1 * self.osc_c.1).sqrt();
            if r > 0.0 {
                self.osc_c = (self.osc_c.0 / r, self.osc_c.1 / r);
            }
        }
        let mut z = C::default();
        for (k, &t) in self.taps.iter().enumerate() {
            let v = self.zin[(self.zpos + TAPS - k) % TAPS];
            z.re += v.re * t;
            z.im += v.im * t;
        }
        self.zpos = (self.zpos + 1) % TAPS;
        let old = self.zring[self.zr];
        self.zring[self.zr] = z;
        self.zr = (self.zr + 1) % SPB;
        // phase step over one bit: +90 degrees for the higher tone, -90 for the lower; imag of z * conj(old)
        let im = z.im * old.re - z.re * old.im;
        self.on_bit(im);
        self.sample += 1;
        self.st.t = self.sample as f64 / FS;
        self.st.locked = self.st.t - self.last_good_t < LOCK_HOLD;
    }
}
