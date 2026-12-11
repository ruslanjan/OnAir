// SPDX-License-Identifier: GPL-3.0-or-later
//! The FM side of the APRS receiver: carrier-offset tracking and the detector
//! branches (channel filter, discriminator, tone correlators).
//!
//! Near the FM threshold the frame errors come from clicks: the noise turns the
//! phase once around while the signal is momentarily weak. Two things keep them
//! down. The discriminator output is weighted with the momentary signal power
//! (a sample of little power says little about the frequency), and the channel
//! filter is no wider than the signal needs. How wide that is depends on the
//! transmitter's deviation, so branches with different filters run side by
//! side, and the carrier offset is taken out first so that the narrow ones
//! stay centred.

use super::demod::{AUDIO_RATE, AfskMulti};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_dsp::{ComplexFir, DcBlocker};
use std::collections::VecDeque;
use std::f32::consts::PI;

const DEV_HZ: f32 = 3000.0;
const CLIP: f32 = 8000.0 / DEV_HZ;
/// Half-power point of the weight: a sample with this share of the mean power counts half.
const SOFT: f32 = 2.0;
/// The offset that is followed, Hz.
const AFC_MAX_HZ: f32 = 3500.0;
/// Samples by which the branches run behind the offset estimate (60 ms).
pub const AFC_DELAY: usize = 2880;

/// Tone correlator lengths, samples. The tones are 1000 Hz apart, so over
/// 48 samples (1 ms, a little more than a bit) they do not leak into each
/// other. The Hann window of two bits is about as selective, with other
/// side lobes: it decodes some frames that the first one loses.
const RECT_LEN: usize = 48;
const HANN_LEN: usize = 80;

/// The branches: -6 dB point and transition width of the channel filter (Hz),
/// slicers on the 48-sample correlator, and whether there is a Hann one too.
/// The narrow one is the best for 2 to 3.5 kHz of deviation, the others take
/// over above. Every slicer that fails on a damaged frame is one more chance
/// in 65536 of a wrong frame with a good FCS, so there are no more of them
/// than earn their place: ten, which give about as many bad-FCS frames as the
/// twelve of the receiver before (more of them gave under 0.1 dB).
pub const BRANCHES: [(f64, f64, usize, bool); 3] = [
    (3000.0, 7000.0, 3, true),
    (4500.0, 6000.0, 2, false),
    (6500.0, 3000.0, 3, true),
];

/// One detector branch.
pub struct Front {
    chan: ComplexFir,
    prev: Complex32,
    pw: f32,
    dc: DcBlocker<f32>,
    pub afsk: Vec<AfskMulti>,
    buf: Vec<Complex32>,
}

impl Front {
    /// A branch of [`BRANCHES`].
    pub fn new(cut_hz: f64, trans_hz: f64, slicers: usize, hann: bool) -> Self {
        let mut afsk = vec![AfskMulti::new(RECT_LEN, false, slicers, 0.70, 0.80)];
        if hann {
            afsk.push(AfskMulti::new(HANN_LEN, true, 1, 0.75, 0.85));
        }
        let taps = lowpass_taps((cut_hz / AUDIO_RATE) as f32, (trans_hz / AUDIO_RATE) as f32);
        Front {
            chan: ComplexFir::new(taps),
            prev: Complex32::default(),
            pw: 0.0,
            dc: DcBlocker::new(AUDIO_RATE as f32, 40.0),
            afsk,
            buf: Vec::new(),
        }
    }

    /// True when a slicer of this branch has seen a flag recently.
    pub fn busy(&self) -> bool {
        self.afsk.iter().any(|a| a.busy())
    }

    /// The best slicer quality of the branch (see [`AfskMulti::sample`]).
    pub fn quality(&self) -> f32 {
        self.afsk.iter().map(|a| a.quality()).fold(0.0, f32::max)
    }

    /// A block of channel samples; `frame` gets every frame with a good FCS
    /// and the quality of the slicer that made it.
    pub fn process(&mut self, x: &[Complex32], mut frame: impl FnMut(&[u8], f32)) {
        let mut buf = std::mem::take(&mut self.buf);
        buf.clear();
        buf.extend_from_slice(x);
        self.chan.process_in_place(&mut buf);
        let k = AUDIO_RATE as f32 / (2.0 * PI * DEV_HZ);
        for &y in &buf {
            let d = y * self.prev.conj();
            self.prev = y;
            let r = d.norm();
            self.pw += 0.002 * (r - self.pw);
            if !self.pw.is_finite() {
                self.pw = 0.0;
            }
            let w = r / (r + SOFT * self.pw).max(1e-20);
            let a = (d.im.atan2(d.re) * k).clamp(-CLIP, CLIP) * w;
            let a = self.dc.process_sample(if a.is_finite() { a } else { 0.0 });
            for dm in &mut self.afsk {
                dm.sample(a, &mut frame);
            }
        }
        self.buf = buf;
    }
}

/// Carrier-offset tracking. The spectrum of an FM signal is symmetric about
/// its carrier, so the phase of the lag-1 autocorrelation of a block is the
/// offset. The estimate is made on the signal as it arrives and applied to a
/// delayed copy, so the start of a transmission is already centred.
pub struct Afc {
    hz: f32,
    rot: Complex32,
    step: Complex32,
    rot_d: Complex32,
    acc: Complex32,
    prev: Complex32,
    run: u32,
    delay: VecDeque<Complex32>,
}

impl Afc {
    pub fn new() -> Self {
        let one = Complex32::new(1.0, 0.0);
        Afc {
            hz: 0.0,
            rot: one,
            step: one,
            rot_d: one,
            acc: Complex32::default(),
            prev: Complex32::default(),
            run: 0,
            delay: VecDeque::from(vec![Complex32::default(); AFC_DELAY]),
        }
    }

    /// The offset that is taken out, Hz.
    pub fn offset_hz(&self) -> f32 {
        self.hz
    }

    /// The sample for the estimator (corrected with the present estimate) and
    /// the delayed sample for the branches.
    #[inline]
    pub fn sample(&mut self, x: Complex32) -> (Complex32, Complex32) {
        self.rot *= self.step;
        self.rot_d *= self.step;
        self.delay.push_back(x);
        let old = self.delay.pop_front().unwrap_or_default();
        (x * self.rot, old * self.rot_d)
    }

    /// A filtered sample of the estimator path.
    #[inline]
    pub fn filtered(&mut self, y: Complex32) {
        self.acc += y * self.prev.conj();
        self.prev = y;
    }

    /// End of a 20 ms block; `carrier` when the block holds a signal.
    pub fn block_end(&mut self, carrier: bool) {
        let acc = std::mem::take(&mut self.acc);
        // the phasors drift from unit length
        for r in [&mut self.rot, &mut self.rot_d] {
            let n = r.norm();
            *r = if n.is_finite() && n > 0.5 {
                *r / n
            } else {
                Complex32::new(1.0, 0.0)
            };
        }
        if !carrier {
            self.run = 0;
            return;
        }
        let err = acc.im.atan2(acc.re) * AUDIO_RATE as f32 / (2.0 * PI);
        if !err.is_finite() {
            return;
        }
        // the mean of the blocks of this transmission so far, then a slow follower
        self.run += 1;
        let g = (1.0 / self.run as f32).max(0.1);
        self.hz = (self.hz + g * err).clamp(-AFC_MAX_HZ, AFC_MAX_HZ);
        let w = -2.0 * PI * self.hz / AUDIO_RATE as f32;
        self.step = Complex32::new(w.cos(), w.sin());
    }
}
