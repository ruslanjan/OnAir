// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GW FSK: the 100 Bd, 200 Hz shift ship-to-shore data system of Globe Wireless on the HF marine bands (port of
//! `core/src/x40/x40_rivet_gw.cpp`). Ported from Rivet (GW.java):
//!   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//!   This program comes with ABSOLUTELY NO WARRANTY.
//! From Rivet (whose authors worked the format out from recordings): the mark / space sense (the low tone is 1), a packet
//! ends when the signal does; more than 144 bits is a free-channel marker (the pattern 0011100010100011, then 0xF2 three
//! times, the station code six times and 0xFF), 64 - 94 bits a packet (10, a 4-bit type, a count bit, a 7-bit subtype,
//! six bytes), 8 - 11 bits an ACK; the packet types, the character table, the two digit codings of MMSI numbers, the
//! position report assembled from its fragments and the shore station codes. Rivet's ship-name database is not here.
//! New: the burst detector, the tone-pair search inside each burst, matched tone filters, the bit timing found over the
//! whole burst, and both senses of the shift tried (the reading that forms a known packet wins).

use crate::common::*;
use crate::rivet::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("gw_fsk");

const SHIFT: f64 = 200.0;
const BAUD: f64 = 100.0;
const FRAME: usize = 256;
const MAX_POS: usize = 600;

pub struct Gw {
    dec: Decimator,
    rate: f64,
    bin_hz: f64,
    win: Vec<f32>,
    fr: Vec<C32>,
    prev: Vec<C32>,
    burst: Vec<C32>,
    in_burst: bool,
    on: u32,
    off: u32,
    at0: usize,
    packets: u32,
    markers: u32,
    bursts: u32,
    unknown: u32,
    pos_frag: u32,
    pos_on: bool,
    shore: bool,
    last_tones: f64,
    pos_rep: String,
    last_frag: String,
    last_station: String,
}

impl Gw {
    fn new() -> Self {
        Gw {
            dec: Decimator::default(),
            rate: WORK,
            bin_hz: 1.0,
            win: Vec::new(),
            fr: Vec::new(),
            prev: Vec::new(),
            burst: Vec::new(),
            in_burst: false,
            on: 0,
            off: 0,
            at0: 0,
            packets: 0,
            markers: 0,
            bursts: 0,
            unknown: 0,
            pos_frag: 0,
            pos_on: false,
            shore: false,
            last_tones: 0.0,
            pos_rep: String::new(),
            last_frag: String::new(),
            last_station: String::new(),
        }
    }

    /// Burst detection: the strongest 310 Hz wide stretch of a 32 ms spectrum against the noise floor of the band.
    fn frame(&mut self, out: &mut Sink) {
        let mut a: Vec<C32> = self.fr.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let p: Vec<f64> = (0..FRAME)
            .map(|i| a[(i + FRAME / 2) % FRAME].norm_sqr() as f64)
            .collect();
        let w = ((310.0 / self.bin_hz).round() as usize).max(3);
        let half = 0.42 * self.rate / self.bin_hz;
        let lo = (FRAME as f64 / 2.0 - half).max(0.0) as usize;
        let hi = ((FRAME as f64 / 2.0 + half) as usize).min(FRAME);
        let mut s: f64 = p[lo..lo + w].iter().sum();
        let mut best = s;
        let mut at = lo;
        for i in lo + w..hi {
            s += p[i] - p[i - w];
            if s > best {
                best = s;
                at = i - w + 1;
            }
        }
        // inside a burst its end is judged where the burst started (twice as wide: the stretch found at the start may
        // have held one tone only)
        if self.in_burst {
            let a0 = lo.max(self.at0.saturating_sub(w / 2));
            let z = hi.min(a0 + 2 * w);
            best = p[a0..z.max(a0)].iter().sum::<f64>() * w as f64
                / (z.saturating_sub(a0)).max(1) as f64;
        }
        let mut v = p[lo..hi].to_vec();
        let m = v.len() / 2;
        v.select_nth_unstable_by(m, |x, y| x.total_cmp(y));
        let nb = (v[m] / 0.69).max(1e-30); // median of exponential bins / mean
        let r = best / (nb * w as f64);
        let (on, off) = (r > 3.0, r < 1.6);
        if !self.in_burst {
            if on {
                self.on += 1;
                if self.on >= 2 {
                    self.in_burst = true;
                    self.off = 0;
                    self.burst = std::mem::take(&mut self.prev);
                    self.at0 = at;
                }
            } else {
                self.on = 0;
            }
        }
        if self.in_burst {
            self.burst.extend_from_slice(&self.fr);
            if off {
                self.off += 1;
                if self.off >= 3 {
                    self.end_burst(out);
                }
            } else {
                self.off = 0;
            }
            if self.burst.len() as f64 > 12.0 * self.rate {
                self.end_burst(out);
            }
        } else {
            self.prev.extend_from_slice(&self.fr);
            if self.prev.len() > 3 * FRAME {
                let k = self.prev.len() - 3 * FRAME;
                self.prev.drain(..k);
            }
            if r > 1.6 {
                out.energy();
            }
        }
    }

    fn end_burst(&mut self, out: &mut Sink) {
        self.in_burst = false;
        self.on = 0;
        self.off = 0;
        let b = std::mem::take(&mut self.burst);
        if (b.len() as f64) / self.rate < 0.07 {
            return;
        }
        self.analyse(&b, out);
    }

    /// One burst: the tone pair, the bits, the packet.
    fn analyse(&mut self, b: &[C32], out: &mut Sink) {
        let mut p = Psd::default();
        p.configure(self.rate, 1.0 / 64.0, 0.064);
        for &v in b {
            p.push(v);
        }
        let f = fit_comb(
            &p,
            &[-SHIFT / 2.0, SHIFT / 2.0],
            70.0,
            SHIFT,
            1,
            6.0,
            -3200.0,
            3200.0,
            2,
        );
        if !f.found {
            return;
        }
        self.bursts += 1;
        let t = self.rate / BAUD;
        let mut bank = ToneBank::default();
        bank.configure(self.rate, &[-SHIFT / 2.0, SHIFT / 2.0], t.round() as usize);
        let mut d = vec![0f32; b.len()];
        let mut e = vec![0f32; b.len()];
        let mut ph = 0f64;
        for i in 0..b.len() {
            let lo = C32::new(ph.cos() as f32, -ph.sin() as f32);
            ph += 2.0 * PI * f.df / self.rate;
            if ph > PI {
                ph -= 2.0 * PI;
            } else if ph < -PI {
                ph += 2.0 * PI;
            }
            bank.push(b[i] * lo);
            let (l, h) = (bank.e(0), bank.e(1));
            d[i] = (l - h) / (l + h + 1e-30);
            e[i] = l + h;
        }
        let mut es = e.clone();
        let k = es.len() * 9 / 10;
        es.select_nth_unstable_by(k, |x, y| x.total_cmp(y));
        let thr = 0.5 * es[k];
        // the bit phase and the sender's clock (up to 2 % off): the largest mean |d| where the tones are on
        let (mut best_ph, mut best_m, mut best_t) = (0usize, -1f64, t);
        for sc in -8..=8 {
            let tq = t * (1.0 + 0.0025 * sc as f64);
            for q in 0..tq.ceil() as usize {
                let (mut m, mut c) = (0f64, 0u32);
                let mut x = q as f64;
                while x < b.len() as f64 {
                    let i = x as usize;
                    if e[i] >= thr {
                        m += d[i].abs() as f64;
                        c += 1;
                    }
                    x += tq;
                }
                if c > 0 && m / c as f64 > best_m {
                    best_m = m / c as f64;
                    best_ph = q;
                    best_t = tq;
                }
            }
        }
        let mut bits = Vec::new();
        let mut started = false;
        let mut dsum = 0f64;
        let mut x = best_ph as f64;
        while x < b.len() as f64 {
            let i = x as usize;
            x += best_t;
            if e[i] < thr {
                if started {
                    break;
                }
                continue;
            }
            started = true;
            bits.push(if d[i] > 0.0 { b'1' } else { b'0' });
            dsum += d[i].abs() as f64;
        }
        if bits.len() < 8 || dsum / (bits.len() as f64) < 0.55 {
            self.unknown += 1;
            out.bad();
            return;
        }
        self.last_tones = f.df;
        let snr = (10.0 * f.snr3k.max(1e-6).log10()) as f32;
        let inv: Vec<u8> = bits
            .iter()
            .map(|&c| if c == b'1' { b'0' } else { b'1' })
            .collect();
        for off in 0..=1 {
            for s in [&bits, &inv] {
                if s.len() <= off + 7 {
                    continue;
                }
                if self.parse(&s[off..], snr, out) {
                    out.good(snr, f.df);
                    return;
                }
            }
        }
        self.unknown += 1;
        out.bad();
        // Rivet's "display bad packets"
        let txt = String::from_utf8_lossy(&bits[..bits.len().min(200)]).into_owned();
        out.row(
            "Unknown",
            format!("{} bits", bits.len()),
            if bits.len() > 200 { txt + "..." } else { txt },
            snr,
        );
    }
}
impl Decoder for Gw {
    fn configure(&mut self, fs: f64) -> bool {
        let Some(rate) = front(&mut self.dec, fs) else {
            return false;
        };
        self.rate = rate;
        self.bin_hz = rate / FRAME as f64;
        self.win = (0..FRAME)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / FRAME as f64).cos()) as f32)
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.fr.clear();
        self.prev.clear();
        self.burst.clear();
        self.in_burst = false;
        self.on = 0;
        self.off = 0;
        self.pos_frag = 0;
        self.pos_on = false;
        self.pos_rep.clear();
        self.last_frag.clear();
        self.shore = false;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(a) = self.dec.push(s) {
                self.fr.push(a);
                if self.fr.len() >= FRAME {
                    self.frame(out);
                    self.fr.clear();
                }
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        t.headline = if self.packets > 0 || self.markers > 0 {
            format!(
                "GW FSK: {} packets, {} channel markers",
                self.packets, self.markers
            )
        } else {
            "listening for GW FSK bursts".into()
        };
        if self.last_tones != 0.0 {
            t.fact(
                "tones (last burst)",
                format!(
                    "{:.0} / {:.0} Hz from the dial",
                    self.last_tones - SHIFT / 2.0,
                    self.last_tones + SHIFT / 2.0
                ),
            );
        }
        if !self.last_station.is_empty() {
            t.fact("last shore station", self.last_station.clone());
        }
        t.fact(
            "bursts",
            format!("{} analysed, {} not understood", self.bursts, self.unknown),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Decoder, RATE, Box::new(Gw::new())))
}

mod generator;
mod parse;
mod text;
pub use generator::*;
use text::*;

#[cfg(test)]
mod tests;
