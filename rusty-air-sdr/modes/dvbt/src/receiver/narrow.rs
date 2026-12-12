// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Partial band: a radio slower than the channel (an RTL-SDR gives about 2.4 Msps, a DVB-T / T2 channel is 6 to 8
//! MHz wide) passes only part of it. The engine still resamples to the mode's rate, so the input has signal in the
//! middle and nothing at the edges. That is seen from the spectrum; the demodulators then read only what a slice of
//! the channel carries: the cyclic prefix (FFT size, guard interval), DVB-T TPS (every TPS carrier carries the same
//! bit, so a third of them is enough; BCH checked) and the DVB-T2 P1 (S2 on the carriers that are visible; S1 only
//! when the slice reaches a channel edge). The data carriers of a slice cannot be decoded: no pictures, no sound.
use super::*;

/// The longest DVB-T2 frame (seconds). A wider P1 spacing means a P1 was missed, so it is not shown as the frame.
const MAX_FRAME_S: f64 = 0.2505;
/// Seconds between passband measurements.
const PROBE_SECONDS: f64 = 0.1;
/// A bin this far (power ratio) below the strongest bins holds nothing: the radio's band ends there.
const EMPTY_RATIO: f64 = 1e-5;
/// Bins within this ratio (-15 dB) of the band's median level are in the band the radio passes.
const PASS_RATIO: f64 = 3.162_277_7e-2;
/// Fewest empty bins (part of all) for a partial band.
const EMPTY_PART: f64 = 0.12;
/// Occupied width of a DVB-T / T2 channel with normal carriers (8 MHz channel).
const CHANNEL_WIDTH: f64 = 7.61e6;

impl BandMeter {
    /// The band the input carries (Hz relative to the centre, low and high) when the spectrum is empty (more than
    /// 50 dB down) over a good part of the band: the radio runs slower than the mode and the input was resampled up.
    /// None when the whole band holds something, or too little has been seen.
    /// The third value is the width (Hz) within 6 dB of the band's median level: what the radio really passes.
    pub fn passband(&self, fs: f64) -> Option<(f64, f64, f64)> {
        if self.count < 16 {
            return None;
        }
        let n = SPEC_N;
        let p: Vec<f64> = (0..n)
            .map(|i| self.acc[(i + n / 2) % n] / self.count as f64)
            .collect();
        let mut sorted = p.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let top = sorted[n - n / 20];
        if !(top > 0.0) || !top.is_finite() {
            return None;
        }
        let empty = p.iter().filter(|&&v| v < top * EMPTY_RATIO).count();
        if (empty as f64) < EMPTY_PART * n as f64 {
            return None;
        }
        // the level of the band passed: the median of the bins that hold something (spurs and the DC spike stand
        // far above it and would set the level too high)
        let mut held: Vec<f64> = p
            .iter()
            .copied()
            .filter(|&v| v >= top * EMPTY_RATIO)
            .collect();
        let mid = held.len() / 2;
        let level = *held.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1;
        // the longest run of passed bins
        let (mut best, mut run_start) = ((0usize, 0usize), None);
        for i in 0..=n {
            let pass = i < n && p[i] >= level * PASS_RATIO;
            match (pass, run_start) {
                (true, None) => run_start = Some(i),
                (false, Some(a)) => {
                    if i - a > best.1 - best.0 {
                        best = (a, i);
                    }
                    run_start = None;
                }
                _ => {}
            }
        }
        if best.1 - best.0 < 8 {
            return None;
        }
        let bin = fs / n as f64;
        let flat = p[best.0..best.1]
            .iter()
            .filter(|&&v| v >= level * 0.25)
            .count();
        Some((
            (best.0 as f64 - (n / 2) as f64) * bin,
            (best.1 as f64 - (n / 2) as f64) * bin,
            flat as f64 * bin,
        ))
    }
}

impl DvbCore {
    /// The band the radio passes when it is narrower than the channel (Hz, low and high).
    pub fn narrow(&self) -> Option<(f64, f64)> {
        self.narrow
    }

    /// Measure the input's spectrum; switch the demodulators between whole channel and partial band when two
    /// measurements in a row agree.
    pub(super) fn watch_band(&mut self) {
        self.probe.push(&self.clean);
        self.probe_since += self.clean.len() as f64 / RATE;
        if self.probe_since < PROBE_SECONDS {
            return;
        }
        self.probe_since = 0.0;
        // a clean synthetic signal has nothing outside the channel either: partial only when the band passed is
        // narrower than the channel
        let full = 0.95 * CHANNEL_WIDTH * self.bw_mhz() / 8.0;
        let measured = self.probe.passband(RATE).filter(|&(a, b, _)| b - a < full);
        let pb = measured.map(|(a, b, _)| (a, b));
        if let Some((_, _, w)) = measured {
            self.narrow_seen = w;
        }
        let same_kind = pb.is_some() == self.narrow_vote.0.is_some();
        self.narrow_vote = (
            pb,
            if same_kind {
                self.narrow_vote.1.saturating_add(1)
            } else {
                1
            },
        );
        if self.narrow_vote.1 < 2 {
            return;
        }
        self.band_known = true;
        if pb.is_some() != self.narrow.is_some() {
            self.narrow = pb;
            self.t.set_narrow(pb.is_some());
            self.t2.set_narrow(pb);
            self.which = None;
            self.announced.clear();
        } else if pb.is_some() {
            self.narrow = pb;
            self.t2.set_narrow(pb);
        }
    }

    /// Partial band: take the radio's DC spike out (a running mean over about 10 ms, a notch a few tens of Hz
    /// wide). Against the few MHz a slow radio passes the spike is strong; it lowers the P1 correlation and biases
    /// the guard interval search.
    pub(super) fn block_dc(&mut self) {
        if self.narrow.is_none() {
            return;
        }
        let a = 1e-5f32;
        let mut m = self.dc;
        for v in self.clean.iter_mut() {
            m += (*v - m) * a;
            *v -= m;
        }
        self.dc = if m.re.is_finite() && m.im.is_finite() {
            m
        } else {
            Complex32::new(0.0, 0.0)
        };
    }

    /// The width (MHz, within 6 dB) of the band the radio passes on a partial band; 0 otherwise.
    pub fn seen_mhz(&self) -> f64 {
        if self.narrow.is_some() {
            self.narrow_seen / 1e6
        } else {
            0.0
        }
    }

    fn channel_mhz(&self) -> f64 {
        CHANNEL_WIDTH * self.bw_mhz() / 8.0 / 1e6
    }

    /// Where the channel centre is from the tuned frequency (Hz), once a standard is found.
    pub(super) fn channel_offset(&self) -> Option<f64> {
        if self.which == Some(true) || self.t2_found() {
            Some(self.t2.status().cfo_hz)
        } else if self.t.locked() {
            Some(self.t.status().cfo_hz)
        } else {
            None
        }
    }

    /// On a partial band a DVB-T signal is announced after three good TPS blocks, so that its cell id (half of it in
    /// each of two frames) is in the first decode.
    pub(super) fn ready_to_announce(&self) -> bool {
        self.narrow.is_none() || !self.t.locked() || self.t.status().tps_ok_frames >= 3
    }

    /// Partial-band DVB-T2 with P1 only: what P1 and the cyclic prefix say.
    pub(super) fn describe_p1(&self) -> String {
        let s = self.t2.status();
        let mut d = format!("DVB-T2 {}", s.fft_name);
        if let Some(g) = s.gi.or(s.gi_seen) {
            d += &format!(" GI {}", t2_guard_name(g));
        }
        if s.s1_seen {
            d += &format!(", {}", crate::t2::ofdm::s1_name(s.s1));
        }
        d
    }

    pub(super) fn narrow_fields(&self, mut dec: Decode) -> Decode {
        if self.narrow.is_none() {
            return dec;
        }
        dec = dec
            .field("partial_band", true)
            .field("seen_mhz", (self.seen_mhz() * 100.0).round() / 100.0);
        if let Some(o) = self.channel_offset() {
            dec = dec.field("channel_offset_hz", o.round() + 0.0);
        }
        if self.which == Some(true) {
            let s = self.t2.status();
            dec = dec
                .field("p1_count", s.p1_count)
                .field("cp_frames", s.cp_frames);
            if let Some(f) = s.p1_spacing_s.filter(|&f| f <= MAX_FRAME_S) {
                dec = dec.field("frame_ms", (f * 1e4).round() / 10.0);
            }
            dec = dec
                .field("l1_pre_decoded", self.t2.locked())
                .field("l1_post_decoded", s.post.is_some());
            if !s.s1_seen {
                dec = dec.field("s1", "outside the band seen");
            }
        } else {
            let s = self.t.status();
            dec = dec.field("tps_frames_ok", s.tps_ok_frames);
        }
        dec
    }

    /// The status line on a partial band.
    pub(super) fn narrow_status(&self, base: &str) -> String {
        let head = format!(
            "partial band: the radio passes {:.1} of {:.1} MHz, signalling only (no pictures or sound)",
            self.seen_mhz(),
            self.channel_mhz()
        );
        let off = self.channel_offset().map_or(String::new(), |o| {
            format!(
                " | channel centre {:+.3} MHz from the tuned frequency",
                o / 1e6
            )
        });
        if self.t2.locked() {
            let s = self.t2.status();
            let post = if s.post.is_some() {
                "L1-post decoded too"
            } else {
                "L1-post not"
            };
            return format!(
                "{} | L1-pre (CRC ok) in {} of {} frames, {post}{off} | {head}",
                self.describe(),
                s.l1_ok,
                s.l1_ok + s.l1_failed
            );
        }
        if self.t2_found() {
            let s = self.t2.status();
            let frame = s
                .p1_spacing_s
                .filter(|&f| f <= MAX_FRAME_S)
                .map_or(String::new(), |f| format!(", frame {:.1} ms", f * 1e3));
            return format!(
                "{} | {} matching P1s (gaps under 2 s){frame}, L1-pre not decoded ({} frames tried){off} | {head}",
                self.describe_p1(),
                s.p1_count,
                s.l1_failed
            );
        }
        if self.t.locked() {
            let s = self.t.status();
            return format!(
                "{} | TPS {} ok, {} failed{off} | {head}",
                self.describe(),
                s.tps_ok_frames,
                s.tps_bad_frames
            );
        }
        let _ = base;
        format!("searching for DVB-T2 / DVB-T | {head}")
    }
}
