// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog TV picture decoder (port of `atv_video_sync.cpp`,
//! `atv_video_colour.cpp`, `atv_video_picture.cpp`, simplified): detected
//! video in, pictures out.
//!
//!   sync slicer (levels from the signal) -> line phase-locked loop -> field
//!   sync (broad pulses) -> line numbers -> clamp and gain from the sync and
//!   the back porch -> chroma by product demodulation against a burst-locked
//!   oscillator (PAL with the delay-line average, NTSC) or by FM
//!   demodulation (SECAM) -> luminance as the rest -> RGB rows -> pictures.
//!
//! The input is any real video signal at `fs` whose level rises with the
//! brightness (sync lowest). The decoder also reads teletext, WSS and line 21
//! captions in the blanking lines.
use super::std::*;
use super::vbi;
use crate::util::{Iir1, SampleStore, design_complex, q8};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_tvcore::captions::CaptionDecoder;
use rusty_air_sdr_mode_tvcore::teletext::TeletextDecoder;
use std::f64::consts::PI;

/// Colour decoding wanted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColourMode {
    Auto,
    Pal,
    Ntsc,
    Secam,
    Mono,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Search,
    Track,
}

/// Centred running mean over a (fractional) length `t` samples, twice: nulls
/// at every multiple of `fs / t`, so with `t` one subcarrier period it removes
/// both the luminance (moved to the subcarrier) and the double-frequency image
/// of a product demodulator. No delay.
fn mean2(x: &[(f32, f32)], t: f64, out: &mut Vec<(f32, f32)>) {
    let mut a: Vec<(f32, f32)> = x.to_vec();
    let mut s: Vec<(f64, f64)> = Vec::with_capacity(x.len() + 1);
    let t = t.max(1.0);
    for _ in 0..2 {
        s.clear();
        s.push((0.0, 0.0));
        let (mut r, mut i) = (0f64, 0f64);
        for v in &a {
            r += v.0 as f64;
            i += v.1 as f64;
            s.push((r, i));
        }
        let n = a.len();
        // cumulative sum at a fractional index (clamped at the ends)
        let at = |p: f64| -> (f64, f64) {
            let p = p.clamp(0.0, n as f64);
            let k = (p.floor() as usize).min(n.saturating_sub(1));
            let f = p - k as f64;
            let (a0, a1) = (s[k], s[(k + 1).min(n)]);
            (a0.0 + (a1.0 - a0.0) * f, a0.1 + (a1.1 - a0.1) * f)
        };
        for (k, v) in a.iter_mut().enumerate() {
            let c = k as f64 + 0.5;
            let (lo, hi) = ((c - t / 2.0).max(0.0), (c + t / 2.0).min(n as f64));
            let (p, q) = (at(lo), at(hi));
            let w = (hi - lo).max(1e-9);
            *v = (((q.0 - p.0) / w) as f32, ((q.1 - p.1) / w) as f32);
        }
    }
    *out = a;
}

/// What the decoder has found, for the status and the tables.
#[derive(Clone, Debug, Default)]
pub struct VideoInfo {
    pub line_locked: bool,
    pub field_locked: bool,
    pub lines: u32,
    pub line_hz: f64,
    pub colour: String,
    pub colour_on: bool,
    pub burst_level: f32,
    pub snr_db: f32,
    pub sync_quality: f32,
    pub fields: u64,
    pub frames: u64,
    pub wss: Option<u8>,
    pub ttx_packets: u64,
    pub positive: bool,
}

/// What the decoder gives the receiver.
#[derive(Default, Debug)]
pub struct VideoEvents {
    /// Complete pictures (RGBA, width, height).
    pub frames: Vec<(Vec<u8>, usize, usize)>,
    pub wss: Option<u8>,
    pub caption_pairs: Vec<(u8, u8)>,
}

pub struct VideoDecoder {
    fs: f64,
    store: SampleStore,
    /// The video smoothed over about 0.35 us (trailing), for the sync slicer.
    slow: SampleStore,
    ring: Vec<f32>,
    ring_pos: usize,
    ring_sum: f64,
    mode: Mode,
    /// Absolute position of 0H of the next line to decode.
    pos: f64,
    period: f64,
    scan_from: i64,
    pub polarity: f32,
    allow_flip: bool,
    fails: u32,
    // levels (input units after the polarity)
    tip: f32,
    blank: f32,
    thr: f32,
    levels_ok: bool,
    fm: bool,
    // line numbering
    lines: u32,
    line_no: Option<u32>,
    prev_broad: bool,
    vmismatch: u32,
    lines_since_vsync: u32,
    misses: u32,
    no_field: u32,
    sync_ok_win: u32,
    sync_win: u32,
    sync_quality: f32,
    // format
    pub sys_hint: Sys,
    pub colour_mode: ColourMode,
    fmt: Format,
    trial: usize,
    trial_lines: u32,
    trial_fails: u32,
    ntsc443: bool,
    burst_lock: f32,
    secam_alt: f32,
    sec_prev_r: Option<(u32, bool)>,
    // colour (PAL / NTSC)
    floc: f64,
    /// Oscillator phase at sample `phi_at`.
    phi: f64,
    phi_at: i64,
    zb_prev: (f32, f32),
    burst_amp: f32,
    palness: f32,
    sw: f32,
    sw_vote: f32,
    colour_on: bool,
    pub saturation: f32,
    pub hue_deg: f32,
    // line arrays
    xs: Vec<f32>,
    prod: Vec<(f32, f32)>,
    xa: Vec<(f32, f32)>,
    band: Vec<Complex32>,
    band_fc: f64,
    zl: Vec<(f32, f32)>,
    yrow: Vec<f32>,
    urow: Vec<f32>,
    vrow: Vec<f32>,
    prev_u: Vec<f32>,
    prev_v: Vec<f32>,
    prev_line: u32,
    sec_other: Vec<f32>,
    sec_other_is_r: Option<bool>,
    // picture
    frame: Vec<u8>,
    rows_done: [u32; 2],
    // VBI
    pub ttx: TeletextDecoder,
    pub captions: CaptionDecoder,
    wss: Option<u8>,
    wss_miss: u32,
    // stats
    noise_acc: f64,
    noise_n: u32,
    pub snr_db: f32,
    fields: u64,
    frames: u64,
    pub t_sec: f64,
    events: VideoEvents,
}

impl VideoDecoder {
    fn picture_line(&mut self, f: &Format, l: u32, field: usize, row: usize) {
        let us = self.us();
        let w = f.pic_w;
        let a0 = f.blank_end_us;
        let a1 = f.blank_end_us + f.active_us;
        // the stretch of samples worked on: from the burst to the end of the picture
        let s0 = (self.pos + 4.5 * us).floor() as i64;
        let s1 = (self.pos + (a1 + 0.5) * us).ceil() as i64;
        let n = (s1 - s0).max(1) as usize;
        self.xs.clear();
        for k in 0..n {
            let v = self.store.get(s0 + k as i64);
            self.xs.push(self.norm(v));
        }
        self.yrow.resize(w, 0.0);
        self.urow.resize(w, 0.0);
        self.vrow.resize(w, 0.0);
        let lpos = self.pos;
        let px_pos = |x: usize| -> f64 {
            (lpos + (a0 + (x as f64 + 0.5) / w as f64 * (a1 - a0)) * us) - s0 as f64
        };
        let colour = f.colour;
        let mut luma: Vec<f32> = self.xs.clone();
        let mut have_chroma = false;
        match colour {
            Colour::Pal | Colour::Ntsc if self.floc > 0.0 => {
                // product demodulation against the local subcarrier
                let wl = 2.0 * PI * self.floc;
                let fc_hz = self.floc_hz();
                // the oscillator runs on from the line before
                let ph0 = (self.phi + wl * (s0 - self.phi_at) as f64).rem_euclid(2.0 * PI);
                self.phi = ph0;
                self.phi_at = s0;
                self.analytic(fc_hz);
                self.prod.clear();
                for (k, a) in self.xa.iter().enumerate() {
                    let p = ph0 + wl * k as f64;
                    let (s, c) = p.sin_cos();
                    let (s, c) = (s as f32, c as f32);
                    self.prod
                        .push((2.0 * (a.0 * c + a.1 * s), 2.0 * (a.1 * c - a.0 * s)));
                }
                let mut zl = std::mem::take(&mut self.zl);
                mean2(&self.prod, 1.0 / self.floc, &mut zl);
                let d = 0usize;
                let get = |k: f64| -> (f32, f32) {
                    let i = (k + d as f64).round().clamp(0.0, (zl.len() - 1) as f64) as usize;
                    zl[i]
                };
                // burst
                let bs = f.burst_start_us;
                let be = bs + f.burst_cycles as f64 / f.fsc_hz.max(1.0) * 1e6;
                let (mut br, mut bi, mut bn) = (0f32, 0f32, 0);
                let mut t = bs + 0.6;
                while t < be - 0.4 {
                    let z = get(self.pos + t * us - s0 as f64);
                    br += z.0;
                    bi += z.1;
                    bn += 1;
                    t += 0.1;
                }
                let zb = (br / bn.max(1) as f32, bi / bn.max(1) as f32);
                let mag = zb.0.hypot(zb.1);
                let burst_line = f.burst_on_line(l);
                if burst_line && mag > 1e-4 {
                    self.burst_amp += 0.05 * (mag - self.burst_amp);
                    // the two-line mean points at +90 degrees for PAL and NTSC
                    let za = (zb.0 + self.zb_prev.0, zb.1 + self.zb_prev.1);
                    let e = (za.1 as f64).atan2(za.0 as f64) - PI / 2.0;
                    let e = (e + PI).rem_euclid(2.0 * PI) - PI;
                    self.phi += 0.25 * e;
                    self.burst_lock += 0.02 * (e.cos() as f32 - self.burst_lock);
                    self.floc += 0.004 * e / (2.0 * PI * self.period);
                    self.palness += 0.02 * ((zb.0.abs() / mag) - self.palness);
                    // PAL switch: alternates; the burst says which
                    self.sw = -self.sw;
                    let said = if zb.0 >= 0.0 { 1.0 } else { -1.0 };
                    self.sw_vote += 0.1 * (if said == self.sw { 1.0 } else { -1.0 } - self.sw_vote);
                    if self.sw_vote < -0.3 {
                        self.sw = -self.sw;
                        self.sw_vote = 0.3;
                    }
                }
                self.zb_prev = zb;
                let nominal = f.burst_amp as f32;
                self.colour_on = self.burst_amp > 0.25 * nominal && self.burst_lock > 0.5;
                if self.colour_on {
                    let g = nominal / self.burst_amp.max(1e-6) * self.saturation;
                    let (hs, hc) = (
                        self.hue_deg.to_radians().sin(),
                        self.hue_deg.to_radians().cos(),
                    );
                    let sw = if colour == Colour::Pal { self.sw } else { 1.0 };
                    // luminance: the composite less the chroma put back on its carrier
                    for (k, y) in luma.iter_mut().enumerate() {
                        let z = get(k as f64);
                        let p = ph0 + wl * k as f64;
                        let (s, c) = p.sin_cos();
                        *y -= z.0 * c as f32 - z.1 * s as f32;
                    }
                    for x in 0..w {
                        let z = get(px_pos(x));
                        // rotate by the hue (NTSC tint)
                        let (zr, zi) = (z.0 * hc - z.1 * hs, z.0 * hs + z.1 * hc);
                        self.urow[x] = -zi * g;
                        self.vrow[x] = zr * g * sw;
                    }
                    have_chroma = true;
                    // what is left of the subcarrier (the upper sideband is cut
                    // by the channel): a notch at the subcarrier, +-1/4 period
                    let q = 0.25 / self.floc;
                    let lin = |l: &[f32], p: f64| -> f32 {
                        let i = p.floor().clamp(0.0, (l.len() - 2) as f64) as usize;
                        let t = (p - i as f64).clamp(0.0, 1.0) as f32;
                        l[i] + (l[i + 1] - l[i]) * t
                    };
                    let src = luma.clone();
                    for (k, y) in luma.iter_mut().enumerate() {
                        *y = 0.5 * (lin(&src, k as f64 - q) + lin(&src, k as f64 + q));
                    }
                }
                self.zl = zl;
            }
            Colour::Secam => {
                let fc = SECAM_BELL_HZ;
                let fc_hz = fc;
                let wl = 2.0 * PI * fc / self.fs;
                let ph0 = 2.0 * PI * (fc / self.fs * s0 as f64).fract();
                self.analytic(fc_hz);
                self.prod.clear();
                for (k, a) in self.xa.iter().enumerate() {
                    let p = ph0 + wl * k as f64;
                    let (s, c) = p.sin_cos();
                    let (s, c) = (s as f32, c as f32);
                    self.prod
                        .push((2.0 * (a.0 * c + a.1 * s), 2.0 * (a.1 * c - a.0 * s)));
                }
                let mut zl = std::mem::take(&mut self.zl);
                mean2(&self.prod, self.fs / fc, &mut zl);
                let d = 0usize;
                // instantaneous frequency
                let mut fr = vec![0f32; zl.len()];
                for k in 1..zl.len() {
                    let (a, b) = (zl[k], zl[k - 1]);
                    let re = a.0 * b.0 + a.1 * b.1;
                    let im = a.1 * b.0 - a.0 * b.1;
                    fr[k] = (fc + (im as f64).atan2(re as f64) * self.fs / (2.0 * PI)) as f32;
                }
                let at = |k: f64| {
                    fr[((k + d as f64).round().clamp(1.0, (fr.len() - 1) as f64)) as usize]
                };
                // the lead-in tells the line's component
                let (mut lf, mut ln) = (0f64, 0);
                let mut t = 6.5;
                while t < a0 - 0.8 {
                    lf += at(self.pos + t * us - s0 as f64) as f64;
                    ln += 1;
                    t += 0.1;
                }
                let lead = lf / ln.max(1) as f64;
                let mag: f32 =
                    zl.iter().map(|z| z.0.hypot(z.1)).sum::<f32>() / zl.len().max(1) as f32;
                self.burst_amp += 0.05 * (mag - self.burst_amp);
                self.colour_on = self.secam_alt > 0.6;
                let is_r = (lead - SECAM_F0R).abs() < (lead - SECAM_F0B).abs();
                // a SECAM signal: the lead-in on one of the two rest
                // frequencies, alternating line by line
                let near = (lead - if is_r { SECAM_F0R } else { SECAM_F0B }).abs() < 50e3;
                let alt = matches!(self.sec_prev_r, Some((pl, pr)) if pl + 1 == l && pr != is_r);
                self.secam_alt += 0.02 * (if near && alt { 1.0 } else { 0.0 } - self.secam_alt);
                self.sec_prev_r = Some((l, is_r));
                let (f0, dev) = if is_r {
                    (SECAM_F0R, SECAM_DEV_R)
                } else {
                    (SECAM_F0B, SECAM_DEV_B)
                };
                // D' along the line, LF de-emphasis
                let mut de = Iir1::shelf(3.0 * SECAM_LF1_HZ, SECAM_LF1_HZ, 1.0, self.fs);
                de.settle(0.0);
                let k0 = (self.pos + SECAM_LEAD_IN_US * us - s0 as f64).max(0.0) as usize;
                let mut dl = vec![0f32; fr.len()];
                for k in k0..fr.len() {
                    let idx = (k + d).min(fr.len() - 1);
                    dl[k] = de.run(((fr[idx] as f64 - f0) / dev) as f32);
                }
                let mut comp = vec![0f32; w];
                for (x, c) in comp.iter_mut().enumerate() {
                    let k = px_pos(x).round().clamp(0.0, (dl.len() - 1) as f64) as usize;
                    *c = dl[k];
                }
                if self.colour_on {
                    // luminance: the composite less the subcarrier
                    for (k, y) in luma.iter_mut().enumerate() {
                        let i = (k + d).min(zl.len() - 1);
                        let z = zl[i];
                        let p = ph0 + wl * k as f64;
                        let (s, c) = p.sin_cos();
                        *y -= z.0 * c as f32 - z.1 * s as f32;
                    }
                    let other = if self.sec_other_is_r == Some(!is_r) && self.prev_line + 1 == l {
                        Some(self.sec_other.clone())
                    } else {
                        None
                    };
                    let sat = self.saturation;
                    for x in 0..w {
                        let (dr, db) = if is_r {
                            (comp[x], other.as_ref().map_or(0.0, |o| o[x]))
                        } else {
                            (other.as_ref().map_or(0.0, |o| o[x]), comp[x])
                        };
                        self.vrow[x] = 0.877 * (dr / -1.902) * sat;
                        self.urow[x] = 0.493 * (db / 1.505) * sat;
                    }
                    have_chroma = true;
                }
                self.sec_other = comp;
                self.sec_other_is_r = Some(is_r);
                self.zl = zl;
            }
            _ => {
                self.colour_on = false;
            }
        }
        // PAL: the delay-line average with the line before
        if have_chroma && colour == Colour::Pal {
            if self.prev_line + 1 == l && self.prev_u.len() == w {
                for x in 0..w {
                    let (u, v) = (self.urow[x], self.vrow[x]);
                    self.urow[x] = 0.5 * (u + self.prev_u[x]);
                    self.vrow[x] = 0.5 * (v + self.prev_v[x]);
                    self.prev_u[x] = u;
                    self.prev_v[x] = v;
                }
            } else {
                self.prev_u = self.urow.clone();
                self.prev_v = self.vrow.clone();
            }
        }
        self.prev_line = l;
        // luminance at the pixels
        for x in 0..w {
            let p = px_pos(x);
            let i = p.floor().clamp(0.0, (luma.len() - 2) as f64) as usize;
            let t = (p - i as f64).clamp(0.0, 1.0) as f32;
            self.yrow[x] = luma[i] + (luma[i + 1] - luma[i]) * t;
        }
        let setup = f.setup as f32;
        let r = 2 * row + field;
        if r >= f.pic_h {
            return;
        }
        let out = &mut self.frame[r * w * 4..(r + 1) * w * 4];
        for x in 0..w {
            let y = (self.yrow[x] - setup) / (1.0 - setup);
            let (u, v) = if have_chroma {
                (self.urow[x], self.vrow[x])
            } else {
                (0.0, 0.0)
            };
            let (rr, gg, bb) = yuv_to_rgb(y, u, v);
            out[4 * x] = q8(rr);
            out[4 * x + 1] = q8(gg);
            out[4 * x + 2] = q8(bb);
            out[4 * x + 3] = 255;
        }
    }
}

mod acquire;
mod line;

#[cfg(test)]
pub mod tests;
