// SPDX-License-Identifier: GPL-3.0-or-later
//! Bell 202 AFSK 1200 baud demodulator with several slicers per pair of tone
//! correlators (the "multi-slicer" idea of good software TNCs).
//!
//! Port of `AfskMulti` in `core/include/dect2/packet/packet_demod.h`: the
//! 48 kHz audio is correlated with the mark (1200 Hz) and space (2200 Hz)
//! tones over one to two bits (the caller's choice); each slicer compares the
//! two magnitudes with its own weight (0, -3, +3, -6, +6 dB: covers
//! pre-emphasised, de-emphasised and flat audio). Every slicer has its own
//! clock loop (a phase that is pulled to the level transitions) and HDLC
//! receiver from `rusty_air_sdr_ax25` (NRZI inside).
//!
//! A frame with wrong bits passes the 16-bit FCS once in 65536, and many
//! slicers make many such frames. So each slicer also counts the decisions of
//! a frame where the two tones were nearly as strong as each other: a slicer
//! that fares badly on a signal has many of them, and its frames are marked
//! as not sure.

use rusty_air_sdr_ax25::hdlc::{Event, Hdlc};
use std::f64::consts::PI;

/// Audio rate of the demodulator.
pub const AUDIO_RATE: f64 = 48_000.0;
/// Mark / space weights of the slicers.
pub const SLICER_GAINS: [f32; 5] = [1.0, 0.71, 1.41, 0.5, 2.0];
/// A decision is weak when the tones differ by less than this share of their sum.
const WEAK: f32 = 0.3;
/// A frame is sure when at most one decision in this many was weak (near the
/// limit of a good slicer one in 20 to one in 12 is, of a poor one one in 7 and more).
const SURE_ONE_IN: u32 = 10;

struct Chain {
    gain: f32,
    ph: f32,
    lev: bool,
    prev_lev: bool,
    snap_bits: u32,
    hdlc: Hdlc,
    /// Decisions since the last flag, and the weak ones among them.
    bits: u32,
    weak: u32,
}

impl Chain {
    fn new(gain: f32) -> Self {
        Chain {
            gain,
            ph: -0.5,
            lev: false,
            prev_lev: false,
            snap_bits: 0,
            hdlc: Hdlc::default(),
            bits: 0,
            weak: 0,
        }
    }
}

/// One pair of tone correlators and its slicers.
pub struct AfskMulti {
    len: usize,
    inertia: f32,
    inertia_locked: f32,
    mr: Vec<f32>,
    mi: Vec<f32>,
    sr: Vec<f32>,
    si: Vec<f32>,
    hist: Vec<f32>,
    hpos: usize,
    chains: Vec<Chain>,
    /// Audio samples processed.
    pub pos: u64,
}

impl AfskMulti {
    /// `len` correlator length in samples, `hann` window, `gains`: the mark /
    /// space weights of the slicers, clock-loop inertia while hunting and
    /// after a flag.
    pub fn new(len: usize, hann: bool, gains: &[f32], inertia: f32, inertia_locked: f32) -> Self {
        let len = len.max(8);
        let mut mr = vec![0.0; len];
        let mut mi = mr.clone();
        let mut sr = mr.clone();
        let mut si = mr.clone();
        for t in 0..len {
            // t = 0 is the oldest sample
            let k = (len - 1 - t) as f64;
            let w = if hann {
                0.5 - 0.5 * (2.0 * PI * (k + 0.5) / len as f64).cos()
            } else {
                1.0
            };
            mr[t] = (w * (2.0 * PI * 1200.0 * k / AUDIO_RATE).cos()) as f32;
            mi[t] = (w * (2.0 * PI * 1200.0 * k / AUDIO_RATE).sin()) as f32;
            sr[t] = (w * (2.0 * PI * 2200.0 * k / AUDIO_RATE).cos()) as f32;
            si[t] = (w * (2.0 * PI * 2200.0 * k / AUDIO_RATE).sin()) as f32;
        }
        let chains: Vec<Chain> = gains.iter().map(|&g| Chain::new(g)).collect();
        AfskMulti {
            len,
            inertia,
            inertia_locked,
            mr,
            mi,
            sr,
            si,
            hist: vec![0.0; 2 * len],
            hpos: 0,
            chains,
            pos: 0,
        }
    }

    /// True when any slicer has seen a flag recently (a packet is on the air).
    pub fn busy(&self) -> bool {
        self.chains.iter().any(|c| c.hdlc.flag_recent > 0)
    }

    /// One audio sample. `frame` gets every good frame (bytes without FCS)
    /// and whether it is sure: few of its decisions were weak.
    pub fn sample(&mut self, x: f32, mut frame: impl FnMut(&[u8], bool)) {
        let x = if x.is_finite() { x } else { 0.0 };
        // history twice, so the newest `len` samples are always contiguous
        self.hist[self.hpos] = x;
        self.hist[self.hpos + self.len] = x;
        self.hpos = (self.hpos + 1) % self.len;
        let p = &self.hist[self.hpos..self.hpos + self.len];
        let (mut a, mut b, mut c, mut d) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for (t, &v) in p.iter().enumerate() {
            a += v * self.mr[t];
            b += v * self.mi[t];
            c += v * self.sr[t];
            d += v * self.si[t];
        }
        let m = (a * a + b * b).sqrt();
        let s = (c * c + d * d).sqrt();
        let step = (1200.0 / AUDIO_RATE) as f32;
        for ch in &mut self.chains {
            ch.lev = m > ch.gain * s;
            if ch.lev != ch.prev_lev {
                if ch.snap_bits > 0 {
                    ch.ph = 0.0;
                    ch.snap_bits -= 1;
                } else {
                    ch.ph *= if ch.hdlc.flag_recent > 0 {
                        self.inertia_locked
                    } else {
                        self.inertia
                    };
                }
            }
            ch.prev_lev = ch.lev;
            ch.ph += step;
            if ch.ph >= 0.5 {
                ch.ph -= 1.0;
                let gs = ch.gain * s;
                ch.bits += 1;
                ch.weak += u32::from((m - gs).abs() < WEAK * (m + gs));
                if let Event::Good(n) = ch.hdlc.bit(ch.lev as i32, true) {
                    let sure = ch.weak * SURE_ONE_IN <= ch.bits;
                    frame(&ch.hdlc.buf[..n.min(ch.hdlc.buf.len())], sure);
                }
                if ch.hdlc.pat == 0x7E {
                    // a flag: what follows is another frame
                    ch.bits = 0;
                    ch.weak = 0;
                }
                if ch.hdlc.resync_clock {
                    ch.hdlc.resync_clock = false;
                    ch.ph = 0.0;
                    ch.snap_bits = 96;
                }
            }
        }
        self.pos += 1;
    }
}
