// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One tracking channel: carrier (FLL then Costas PLL) and code (early-late
//! DLL) loops over one code period at a time, C/N0, bit synchronisation, frame
//! synchronisation and LNAV subframes, and the transmit time of the signal.

use crate::acq::{AcqHit, FS};
use crate::codes::{CA_LEN, ca_code_f32};
use crate::nav::{CHIP_RATE, L1_HZ, PREAMBLE, Subframe, decode_subframe};
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::LazyLock;

/// One code period in the fixed-point code phase (chips << 32).
const PERIOD: u64 = (CA_LEN as u64) << 32;
/// Milliseconds of FLL only after the start.
const FLL_MS: u64 = 120;
/// Milliseconds until the narrow loops.
const NARROW_MS: u64 = 600;
/// C/N0 is estimated over this many code periods.
const CN0_MS: u32 = 200;

/// exp(-j 2 pi k / 1024).
static CARRIER: LazyLock<Vec<Complex32>> = LazyLock::new(|| {
    (0..1024)
        .map(|k| {
            let a = -2.0 * PI * k as f64 / 1024.0;
            Complex32::new(a.cos() as f32, a.sin() as f32)
        })
        .collect()
});

/// Loop gains of a second-order loop of noise bandwidth `bn` (Hz):
/// (proportional, integral per second).
fn loop2(bn: f64) -> (f64, f64) {
    let w0 = bn / 0.53;
    (std::f64::consts::SQRT_2 * w0, w0 * w0)
}

/// Where a channel stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Stage {
    PullIn,
    Tracking,
    BitSync,
    FrameSync,
}

impl Stage {
    pub fn name(self) -> &'static str {
        match self {
            Stage::PullIn => "pull-in",
            Stage::Tracking => "tracking",
            Stage::BitSync => "bit sync",
            Stage::FrameSync => "frame sync",
        }
    }
}

pub struct Channel {
    pub prn: u8,
    /// code[1022], code[0..1023], code[0]: so the early and late chips never wrap.
    code: Vec<f32>,
    code_phase: u64,
    code_rate: f64,
    code_int: f64,
    carr_phase: u32,
    carr_freq: f64,
    carr_int: f64,
    acc: [Complex32; 3],
    acc_n: u32,
    /// Code periods completed.
    pub ms: u64,
    prev_p: Complex32,
    first: bool,
    /// Noise power per input sample, set by the receiver.
    pub noise_var: f64,
    pow_sum: f64,
    pow_len: f64,
    pow_n: u32,
    /// C/N0 estimate, dB-Hz (NaN before the first estimate).
    pub cn0: f64,
    low_count: u32,
    // bit sync
    prev_sign: bool,
    hist: [u16; 20],
    trans: u32,
    edge: Option<u8>,
    bit_sum: f32,
    bit_cnt: u8,
    bit_start: u64,
    // bits: (value, the code period index its first millisecond)
    bits: VecDeque<(u8, u64)>,
    /// Absolute index of `bits[0]`.
    bits_base: u64,
    frame: Option<(u64, bool)>,
    frame_fail: u32,
    /// (code period index of a subframe start, its time of week).
    pub anchor: Option<(u64, f64)>,
    /// Subframes decoded since the receiver last took them.
    pub subframes: Vec<Subframe>,
    /// Parity failures (whole subframes).
    pub bad_subframes: u32,
    pub good_subframes: u32,
    pub dead: bool,
}

impl Channel {
    /// Start a channel on a hit found in a block that began `elapsed` samples ago.
    pub fn new(hit: &AcqHit, elapsed: u64) -> Option<Self> {
        let c = ca_code_f32(hit.prn)?;
        let mut code = Vec::with_capacity(CA_LEN + 2);
        code.push(c[CA_LEN - 1]);
        code.extend_from_slice(&c);
        code.push(c[0]);
        let code_rate = CHIP_RATE * (1.0 + hit.doppler_hz / L1_HZ);
        let chips = ((elapsed as f64 - hit.code_start) * code_rate / FS).rem_euclid(CA_LEN as f64);
        Some(Channel {
            prn: hit.prn,
            code,
            code_phase: ((chips * 4_294_967_296.0) as u64).min(PERIOD - 1),
            code_rate,
            code_int: 0.0,
            carr_phase: 0,
            carr_freq: hit.doppler_hz,
            carr_int: hit.doppler_hz,
            acc: [Complex32::new(0.0, 0.0); 3],
            acc_n: 0,
            ms: 0,
            prev_p: Complex32::new(0.0, 0.0),
            first: true,
            noise_var: 0.0,
            pow_sum: 0.0,
            pow_len: 0.0,
            pow_n: 0,
            cn0: f64::NAN,
            low_count: 0,
            prev_sign: false,
            hist: [0; 20],
            trans: 0,
            edge: None,
            bit_sum: 0.0,
            bit_cnt: 0,
            bit_start: 0,
            bits: VecDeque::with_capacity(700),
            bits_base: 0,
            frame: None,
            frame_fail: 0,
            anchor: None,
            subframes: Vec::new(),
            bad_subframes: 0,
            good_subframes: 0,
            dead: false,
        })
    }

    pub fn stage(&self) -> Stage {
        if self.frame.is_some() {
            Stage::FrameSync
        } else if self.edge.is_some() {
            Stage::BitSync
        } else if self.ms >= FLL_MS {
            Stage::Tracking
        } else {
            Stage::PullIn
        }
    }

    /// Carrier offset from the tuned frequency, Hz.
    pub fn doppler(&self) -> f64 {
        self.carr_freq
    }

    /// The code phase now, chips (0..1023).
    pub fn chips(&self) -> f64 {
        self.code_phase as f64 / 4_294_967_296.0
    }

    /// The satellite's transmit time (its own clock, seconds of week) of the
    /// signal at the current sample, once the time of week is known.
    pub fn tx_time(&self) -> Option<f64> {
        let (ms0, tow) = self.anchor?;
        let periods = self.ms.checked_sub(ms0)? as f64;
        Some(tow + periods * 1e-3 + self.chips() / CHIP_RATE)
    }

    /// Track over these samples.
    pub fn process(&mut self, x: &[Complex32]) {
        if self.dead {
            return;
        }
        let table = &*CARRIER;
        let mut i = 0;
        while i < x.len() {
            let cstep =
                ((self.code_rate / FS) * 4_294_967_296.0).clamp(1.0, 4.0 * 4_294_967_296.0) as u64;
            let pstep = ((self.carr_freq / FS) * 4_294_967_296.0).round() as i64 as u32;
            let left = (PERIOD - self.code_phase).div_ceil(cstep) as usize;
            let n = left.min(x.len() - i);
            let (mut e, mut p, mut l) = (self.acc[0], self.acc[1], self.acc[2]);
            let mut ph = self.code_phase;
            let mut cp = self.carr_phase;
            for &s in &x[i..i + n] {
                let w = s * table[(cp >> 22) as usize];
                let h = (ph >> 31) as usize;
                let cl = self.code[(h + 1) >> 1];
                let cpv = self.code[(h >> 1) + 1];
                let ce = self.code[((h + 1) >> 1) + 1];
                e += w * ce;
                p += w * cpv;
                l += w * cl;
                ph += cstep;
                cp = cp.wrapping_add(pstep);
            }
            self.acc = [e, p, l];
            self.acc_n += n as u32;
            self.code_phase = ph;
            self.carr_phase = cp;
            i += n;
            if n == left {
                self.code_phase -= PERIOD;
                self.dump();
            }
        }
    }

    /// End of a code period: run the loops and the data.
    fn dump(&mut self) {
        let [e, p, l] = self.acc;
        let n = self.acc_n;
        self.acc = [Complex32::new(0.0, 0.0); 3];
        self.acc_n = 0;
        let k = self.ms;
        self.ms += 1;
        let finite =
            p.re.is_finite() && p.im.is_finite() && e.norm().is_finite() && l.norm().is_finite();
        if self.first || n < 100 || !finite {
            self.first = false;
            self.prev_p = if finite { p } else { Complex32::new(0.0, 0.0) };
            return;
        }
        let t = f64::from(n) / FS;
        let (pi, pq) = (f64::from(p.re), f64::from(p.im));
        // carrier
        let pll = if pi.abs() > 1e-30 {
            (pq / pi).atan()
        } else {
            0.0
        };
        let (qi, qq) = (f64::from(self.prev_p.re), f64::from(self.prev_p.im));
        let cross = qi * pq - qq * pi;
        let dot = qi * pi + qq * pq;
        let fll = if dot.abs() > 1e-30 {
            (cross / dot).atan() / (2.0 * PI * t)
        } else {
            0.0
        };
        let (k_fll, bn_pll, bn_dll) = if k < FLL_MS {
            (0.08, 0.0, 4.0)
        } else if k < NARROW_MS {
            (0.02, 20.0, 2.0)
        } else {
            (0.004, 15.0, 1.0)
        };
        self.carr_int += k_fll * fll;
        if bn_pll > 0.0 {
            let (kp, ki) = loop2(bn_pll);
            self.carr_int += ki * t * pll / (2.0 * PI);
            self.carr_freq = self.carr_int + kp * pll / (2.0 * PI);
        } else {
            self.carr_freq = self.carr_int;
        }
        // code
        let (ea, la) = (f64::from(e.norm()), f64::from(l.norm()));
        let dll = if ea + la > 0.0 {
            0.5 * (ea - la) / (ea + la)
        } else {
            0.0
        };
        let (kp, ki) = loop2(bn_dll);
        self.code_int += ki * t * dll;
        self.code_rate = CHIP_RATE * (1.0 + self.carr_freq / L1_HZ) + self.code_int + kp * dll;
        if !(self.carr_freq.is_finite() && self.code_rate.is_finite())
            || self.carr_freq.abs() > 50e3
        {
            self.dead = true;
            return;
        }
        self.prev_p = p;
        // C/N0
        self.pow_sum += pi * pi + pq * pq;
        self.pow_len += f64::from(n);
        self.pow_n += 1;
        if self.pow_n >= CN0_MS {
            let m = self.pow_n as f64;
            let len = self.pow_len / m;
            let sig = (self.pow_sum / m - len * self.noise_var) / (len * len);
            let n0 = self.noise_var / FS;
            let cn0 = if sig > 0.0 && n0 > 0.0 {
                10.0 * (sig / n0).log10()
            } else {
                10.0
            };
            self.cn0 = if self.cn0.is_finite() {
                0.6 * self.cn0 + 0.4 * cn0
            } else {
                cn0
            };
            self.pow_sum = 0.0;
            self.pow_len = 0.0;
            self.pow_n = 0;
            if self.cn0 < 27.0 {
                self.low_count += 1;
                if self.low_count >= 3 {
                    self.dead = true;
                }
            } else {
                self.low_count = 0;
            }
        }
        self.data(k, p.re);
    }

    /// Bit synchronisation and bits.
    fn data(&mut self, k: u64, i: f32) {
        if k < NARROW_MS {
            return;
        }
        let sign = i < 0.0;
        let Some(edge) = self.edge else {
            if k > NARROW_MS && sign != self.prev_sign {
                self.hist[(k % 20) as usize] += 1;
                self.trans += 1;
            }
            self.prev_sign = sign;
            let (bin, &max) = self
                .hist
                .iter()
                .enumerate()
                .max_by_key(|(_, v)| **v)
                .unwrap_or((0, &0));
            if self.trans >= 12 && f64::from(max) >= 0.75 * f64::from(self.trans) {
                self.edge = Some(bin as u8);
            } else if self.trans > 80 {
                self.hist = [0; 20];
                self.trans = 0;
            }
            return;
        };
        if (k % 20) as u8 == edge {
            self.bit_sum = 0.0;
            self.bit_cnt = 0;
            self.bit_start = k;
        }
        self.bit_sum += i;
        self.bit_cnt = self.bit_cnt.saturating_add(1);
        if self.bit_cnt == 20 {
            self.bit_cnt = 21;
            let b = u8::from(self.bit_sum < 0.0);
            self.push_bit(b, self.bit_start);
        }
    }

    fn push_bit(&mut self, b: u8, start: u64) {
        if self.bits.len() >= 650 {
            self.bits.pop_front();
            self.bits_base += 1;
        }
        self.bits.push_back((b, start));
        let total = self.bits_base + self.bits.len() as u64;
        match self.frame {
            None => {
                if self.bits.len() >= 62 {
                    let idx = total - 60;
                    self.try_sync(idx);
                }
            }
            Some((start_bit, inv)) => {
                if total >= start_bit + 300 {
                    match self.subframe_at(start_bit, inv) {
                        Some((sf, ms0)) => {
                            self.frame_fail = 0;
                            self.good_subframes += 1;
                            self.set_anchor(ms0, sf.start_tow());
                            self.subframes.push(sf);
                        }
                        None => {
                            self.bad_subframes += 1;
                            self.frame_fail += 1;
                        }
                    }
                    if self.frame_fail >= 2 {
                        self.frame = None;
                        self.frame_fail = 0;
                    } else {
                        self.frame = Some((start_bit + 300, inv));
                    }
                }
            }
        }
    }

    /// Received bits `[from, from + len)` (absolute indexes), inverted if asked.
    fn bits_at(&self, from: u64, len: usize, inv: bool) -> Option<Vec<u8>> {
        let s = from.checked_sub(self.bits_base)? as usize;
        if s + len > self.bits.len() {
            return None;
        }
        Some(
            self.bits
                .range(s..s + len)
                .map(|&(b, _)| b ^ u8::from(inv))
                .collect(),
        )
    }

    fn word(bits: &[u8]) -> u32 {
        bits.iter().fold(0u32, |v, &b| (v << 1) | u32::from(b))
    }

    /// Look for a preamble with a good TLM and HOW at bit `idx`.
    fn try_sync(&mut self, idx: u64) {
        let Some(head) = self.bits_at(idx, 8, false) else {
            return;
        };
        let w = Self::word(&head);
        let inv = if w == PREAMBLE {
            false
        } else if w == PREAMBLE ^ 0xFF {
            true
        } else {
            return;
        };
        let Some(b) = idx.checked_sub(2).and_then(|f| self.bits_at(f, 62, inv)) else {
            return;
        };
        let (d29, d30) = (b[0] == 1, b[1] == 1);
        let Some(tlm) = crate::nav::check_word(Self::word(&b[2..32]), d29, d30) else {
            return;
        };
        let Some(how) = crate::nav::check_word(Self::word(&b[32..62]), b[30] == 1, b[31] == 1)
        else {
            return;
        };
        let id = (how >> 2) & 7;
        let tow = how >> 7;
        if tlm >> 16 != PREAMBLE || !(1..=5).contains(&id) || tow >= 100_800 {
            return;
        }
        let ms0 = self.bits[(idx - self.bits_base) as usize].1;
        self.frame = Some((idx, inv));
        self.frame_fail = 0;
        self.set_anchor(
            ms0,
            (f64::from(tow) * 6.0 - 6.0).rem_euclid(crate::nav::WEEK_S),
        );
    }

    fn set_anchor(&mut self, ms0: u64, tow: f64) {
        self.anchor = Some((ms0, tow));
    }

    fn subframe_at(&self, start: u64, inv: bool) -> Option<(Subframe, u64)> {
        let b = self.bits_at(start.checked_sub(2)?, 302, inv)?;
        let sf = decode_subframe(&b[2..], b[0] == 1, b[1] == 1)?;
        let ms0 = self.bits[(start - self.bits_base) as usize].1;
        Some((sf, ms0))
    }
}
