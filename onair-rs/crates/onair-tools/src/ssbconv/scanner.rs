// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The SSB scanner (port of `scanner.cpp`): Welch spectrum of the captured
//! span, narrow occupied bands, the sideband decision, a baseband channel
//! per candidate and the voice analyser. Tracks keep a station across
//! windows and follow its drift.

use super::dsp::{sideband_filter, stage1, stage2};
use super::{Cf, Detection, Side, VoiceAnalyzer};
use std::collections::VecDeque;

/// The suppressed carrier sits about this far outside the edge found at the
/// threshold of the smoothed spectrum.
pub(super) const CARRIER_TO_EDGE: f64 = 160.0;

/// The settings of the scanner.
#[derive(Debug, Clone)]
pub struct ScannerOptions {
    pub window_sec: f64,
    pub min_snr_db: f64,
    pub min_bw_hz: f64,
    pub max_bw_hz: f64,
    pub freq_tol_hz: f64,
    pub confirm_score: f32,
    pub confirm_windows: usize,
    pub drop_sec: f64,
    pub edge_guard_hz: f64,
    pub dc_guard_hz: f64,
    pub max_fft: usize,
    pub max_fft_blocks: usize,
    pub max_tracks: usize,
    pub use_convention: bool,
}

impl Default for ScannerOptions {
    fn default() -> Self {
        ScannerOptions {
            window_sec: 0.5,
            min_snr_db: 3.5,
            min_bw_hz: 1500.0,
            max_bw_hz: 3800.0,
            freq_tol_hz: 100.0,
            confirm_score: 0.50,
            confirm_windows: 6,
            drop_sec: 180.0,
            edge_guard_hz: 1000.0,
            dc_guard_hz: 150.0,
            max_fft: 1 << 18,
            max_fft_blocks: 12,
            max_tracks: 64,
            use_convention: true,
        }
    }
}

/// An occupied band of the last window (RF Hz).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Band {
    pub low_hz: f64,
    pub high_hz: f64,
    pub confirmed: bool,
    pub side: Side,
}

#[derive(Default)]
pub(super) struct Track {
    id: u32,
    dial: f64,
    low: f64,
    high: f64,
    side: Side,
    vote: f64,
    va: VoiceAnalyzer,
    last_seen: f64,
    since_t: f64,
    confirmed: bool,
    sc: VecDeque<f32>,
    low_run: u32,
    seen: u32,
}

#[derive(Clone, Copy)]
pub(super) struct Cand {
    pub(super) low: f64,
    pub(super) high: f64,
    pub(super) bw: f64,
    pub(super) snr: f64,
    pub(super) level: f64,
    pub(super) vote: f64,
    pub(super) dial_u: f64,
    pub(super) dial_l: f64,
}

/// The SSB scanner.
#[derive(Default)]
pub struct Scanner {
    pub(super) o: ScannerOptions,
    pub(super) win: Vec<Cf>,
    pub(super) fill: usize,
    pub(super) rate: f64,
    pub(super) centre: f64,
    pub(super) tracks: Vec<Track>,
    pub(super) next_id: u32,
    pub(super) bands: Vec<Band>,
    pub(super) noise_db: f64,
    pub(super) held: Vec<f64>,
}

impl Scanner {
    pub fn new(o: ScannerOptions) -> Self {
        Scanner {
            o,
            next_id: 1,
            noise_db: -100.0,
            ..Default::default()
        }
    }

    pub fn options(&self) -> &ScannerOptions {
        &self.o
    }

    pub fn set_options(&mut self, o: ScannerOptions) {
        self.o = o;
        self.fill = 0;
    }

    pub fn reset(&mut self) {
        self.tracks.clear();
        self.fill = 0;
        self.bands.clear();
    }

    pub fn last_bands(&self) -> &[Band] {
        &self.bands
    }

    pub fn noise_floor_db(&self) -> f64 {
        self.noise_db
    }

    pub fn track_count(&self) -> usize {
        self.tracks.len()
    }

    /// Samples of the capture. `t_end`: the clock (seconds) at the end of
    /// this block. Gives the detections of each window that completed.
    pub fn feed(&mut self, x: &[Cf], rate: f64, centre: f64, t_end: f64) -> Vec<Detection> {
        let mut out = Vec::new();
        if !(rate >= 16000.0) || rate > 100e6 || x.is_empty() || !centre.is_finite() {
            return out;
        }
        if rate != self.rate || centre != self.centre {
            self.rate = rate;
            self.centre = centre;
            self.fill = 0;
        }
        let win_n = (self.o.window_sec.clamp(0.05, 5.0) * rate).round() as usize;
        if self.win.len() != win_n {
            self.win = vec![Cf::new(0.0, 0.0); win_n];
            self.fill = 0;
        }
        let mut pos = 0;
        while pos < x.len() {
            let take = (x.len() - pos).min(win_n - self.fill);
            self.win[self.fill..self.fill + take].copy_from_slice(&x[pos..pos + take]);
            self.fill += take;
            pos += take;
            if self.fill == win_n {
                self.analyse(t_end - (x.len() - pos) as f64 / rate, &mut out);
                self.fill = 0;
            }
        }
        out
    }

    fn analyse(&mut self, tw: f64, out: &mut Vec<Detection>) {
        let (cands, noise_chan) = self.find_candidates();
        self.bands.clear();
        let tol = self.o.freq_tol_hz;
        let mut assign: Vec<Option<usize>> = vec![None; cands.len()];
        let mut used = vec![false; self.tracks.len()];
        for (ci, c) in cands.iter().enumerate() {
            let mut best = tol + 1.0;
            let mut bi = None;
            for (ti, t) in self.tracks.iter().enumerate() {
                if used[ti] {
                    continue;
                }
                let d = match t.side {
                    Side::Usb => (c.dial_u - t.dial).abs(),
                    Side::Lsb => (c.dial_l - t.dial).abs(),
                    Side::Unknown => (c.dial_u - t.dial).abs().min((c.dial_l - t.dial).abs()),
                };
                if d < best {
                    best = d;
                    bi = Some(ti);
                }
            }
            if bi.is_none() {
                // the band of a track already (its edges moved): the same station
                bi = self.tracks.iter().enumerate().position(|(ti, t)| {
                    !used[ti]
                        && t.high.min(c.high) - t.low.max(c.low) > 0.6 * (t.high - t.low).min(c.bw)
                });
            }
            if let Some(b) = bi {
                assign[ci] = Some(b);
                used[b] = true;
            }
        }
        // new tracks, strongest first; a piece of a covered band is not a station
        let mut order: Vec<usize> = (0..cands.len()).filter(|&i| assign[i].is_none()).collect();
        order.sort_by(|&a, &b| cands[b].snr.total_cmp(&cands[a].snr));
        for ci in order {
            if self.tracks.len() >= self.o.max_tracks {
                break;
            }
            let c = cands[ci];
            let piece = self
                .tracks
                .iter()
                .any(|t| (t.high + 150.0).min(c.high) - (t.low - 150.0).max(c.low) > 0.25 * c.bw);
            if piece {
                continue;
            }
            let id = self.next_id;
            self.next_id = self.next_id.wrapping_add(1).max(1);
            self.tracks.push(Track {
                id,
                last_seen: tw,
                since_t: tw,
                low: c.low,
                high: c.high,
                ..Default::default()
            });
            assign[ci] = Some(self.tracks.len() - 1);
        }
        let rate = self.rate;
        let d = ((rate / 48000.0).round() as usize).max(1);
        let rate1 = rate / d as f64;
        let q = ((rate1 / 8000.0).round() as usize).max(1);
        let rate2 = rate1 / q as f64;
        let mut extracted = 0;
        for (ci, c) in cands.iter().enumerate() {
            let Some(ti) = assign[ci] else { continue };
            let o = &self.o;
            let t = &mut self.tracks[ti];
            let first = t.seen == 0;
            if tw - t.last_seen > 10.0 && t.confirmed {
                t.since_t = tw - o.window_sec;
            }
            t.last_seen = tw;
            t.seen += 1;
            let fragment = !first
                && t.high > t.low
                && c.bw < 0.75 * (t.high - t.low)
                && c.low >= t.low - 200.0
                && c.high <= t.high + 200.0;
            if !fragment {
                t.vote = if first {
                    c.vote
                } else {
                    0.85 * t.vote + 0.15 * c.vote
                };
                let side = if t.vote >= 0.0 { Side::Usb } else { Side::Lsb };
                let dial_new = if side == Side::Usb {
                    c.dial_u
                } else {
                    c.dial_l
                };
                t.dial = if first || side != t.side || (dial_new - t.dial).abs() > o.freq_tol_hz {
                    dial_new
                } else {
                    0.6 * t.dial + 0.4 * dial_new
                };
                t.side = side;
                t.low = c.low;
                t.high = c.high;
            }
            if d > 1000 || extracted >= 16 {
                continue;
            }
            extracted += 1;
            let band_centre = 0.5 * (c.low + c.high);
            let x1 = stage1(&self.win, rate, band_centre, d);
            let mut x2 = stage2(&x1, rate1, (t.dial - self.centre) - band_centre, q);
            if x2.len() < 400 {
                continue;
            }
            if t.side == Side::Lsb {
                x2.iter_mut().for_each(|v| *v = v.conj());
            }
            let drop = (x2.len() / 4).min(40);
            let xf = sideband_filter(&x2[drop..], rate2);
            let wv = if xf.is_empty() {
                t.va.process(&x2[drop..], rate2, noise_chan, None)
            } else {
                t.va.process(&xf, rate2, noise_chan, Some(&x2[drop..]))
            };
            let vf = t.va.features();
            t.sc.push_back(vf.score);
            if t.sc.len() > 12 {
                t.sc.pop_front();
            }
            let good = t.sc.iter().filter(|&&v| v >= o.confirm_score).count();
            if !t.confirmed && good >= o.confirm_windows {
                t.confirmed = true;
            }
            if t.confirmed {
                t.low_run = if vf.score < 0.15 { t.low_run + 1 } else { 0 };
                if t.low_run >= 20 {
                    t.confirmed = false;
                    t.sc.clear();
                    t.low_run = 0;
                }
            }
            if t.confirmed {
                out.push(Detection {
                    track_id: t.id,
                    time: tw,
                    dial_hz: t.dial,
                    low_hz: self.centre + c.low,
                    high_hz: self.centre + c.high,
                    bw_hz: c.bw,
                    side: t.side,
                    side_conf: t.vote.abs().min(1.0) as f32,
                    confirmed: true,
                    voice_now: wv.active,
                    speech: vf.score,
                    snr_db: c.snr as f32,
                    level_db: c.level as f32,
                    pitch_hz: t.va.pitch_now(),
                    tilt_db: t.va.tilt_now(),
                    since_t: t.since_t,
                    audio: x2[drop..].iter().map(|v| v.re).collect(),
                    audio_rate: rate2,
                });
            }
        }
        for (ci, c) in cands.iter().enumerate() {
            if let Some(ti) = assign[ci] {
                let t = &self.tracks[ti];
                self.bands.push(Band {
                    low_hz: self.centre + c.low,
                    high_hz: self.centre + c.high,
                    confirmed: t.confirmed,
                    side: t.side,
                });
            }
        }
        let drop_sec = self.o.drop_sec;
        self.tracks
            .retain(|t| tw - t.last_seen <= if t.confirmed { drop_sec } else { 8.0 });
    }
}
