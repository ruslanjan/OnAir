// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog TV test signal (port of `atv_gen.cpp`, simplified): the test
//! picture as composite video with the timing and levels of the system
//! (BT.470-6), PAL / NTSC / SECAM colour, teletext, WSS or line 21 captions in
//! the blanking, amplitude modulated through a vestigial-sideband filter,
//! plus the FM (or AM) sound carrier, A2 or NICAM-728.
//!
//! The composite is computed sample by sample at the output rate as a
//! function of time (no internal 12 Msps stage as in the C++).

use super::card::{Pattern, RAMP_END, render_field, render_rows};
use super::sound::{A2Tx, NICAM_SPACING_I_MHZ, NICAM_SPACING_MHZ, NicamTx, programme_tone};
use super::std::*;
use super::vbi::{BitLine, cc_line, cc_run_in, ttx_test_page, wss_line};
use crate::util::{Iir1, Prng, design_complex};
use onair_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// Second sound system of the test signal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sound2 {
    None,
    A2Stereo,
    A2Dual,
    A2Mono,
    NicamStereo,
    NicamDual,
}

#[derive(Clone, Debug)]
pub struct AtvGenConfig {
    pub sys: Sys,
    pub colour: Colour,
    pub rate: f64,
    /// Peak (sync tip) carrier against the noise in 5 MHz; >= 100: no noise.
    pub cnr_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub pattern: Pattern,
    /// 0 tone with breaks, 1 continuous tone, 2 unmodulated, 3 no sound carrier.
    pub sound: u8,
    pub sound2: Sound2,
    pub teletext: bool,
    /// 625 lines: the WSS aspect bits on line 23.
    pub wss: Option<u8>,
    /// 525 lines: line 21 captions.
    pub captions: bool,
    pub level: f64,
    pub seed: u64,
}

impl Default for AtvGenConfig {
    fn default() -> Self {
        AtvGenConfig {
            sys: Sys::G,
            colour: Colour::Pal,
            rate: 10e6,
            cnr_db: 40.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            pattern: Pattern::Card,
            sound: 0,
            sound2: Sound2::None,
            teletext: false,
            wss: None,
            captions: false,
            level: 0.4,
            seed: 1,
        }
    }
}

/// Raised-cosine step 0 -> 1 centred on x = 0, `rise` the 10..90 % time.
fn edge(x: f64, rise: f64) -> f64 {
    let te = rise / 0.59;
    if x <= -0.5 * te {
        0.0
    } else if x >= 0.5 * te {
        1.0
    } else {
        0.5 * (1.0 + (PI * x / te).sin())
    }
}

fn pulse(x: f64, width: f64, rise: f64) -> f64 {
    edge(x, rise) * (1.0 - edge(x - width, rise))
}

/// The composite video of a format, as a function of time (black 0, white 1, sync negative).
pub struct Composite {
    pub fmt: Format,
    pattern: Pattern,
    rate: f64,
    field_key: [(u64, bool); 2],
    planes: [[Vec<f32>; 3]; 2],
    // VBI
    ttx: Vec<BitLine>,
    ttx_next: usize,
    ttx_line: Option<(u64, BitLine)>,
    wss: Option<BitLine>,
    cc_queue: std::collections::VecDeque<(u8, u8)>,
    cc_count: u32,
    cc_line: Option<(u64, BitLine)>,
    captions: bool,
    // SECAM
    sec_line: u64,
    sec_pre: Iir1,
    sec_ph: f64,
}

impl Composite {
    pub fn new(
        fmt: Format,
        pattern: Pattern,
        rate: f64,
        teletext: bool,
        wss: Option<u8>,
        captions: bool,
    ) -> Composite {
        let rows = fmt.field_rows;
        let w = fmt.pic_w;
        let planes = [
            render_field(pattern, w, rows, 0, 0),
            render_field(pattern, w, rows, 1, 0),
        ];
        let ttx = if teletext && fmt.lines == 625 {
            let mut v = ttx_test_page(
                100,
                0,
                &[
                    "   ONAIR TEST PAGE 100".to_owned(),
                    "".to_owned(),
                    "  Analogue teletext in the blanking".to_owned(),
                    "  lines, EN 300 706 system B.".to_owned(),
                ],
            );
            v.extend(ttx_test_page(101, 0, &["   SECOND PAGE 101".to_owned()]));
            v
        } else {
            Vec::new()
        };
        Composite {
            pattern,
            rate,
            field_key: [(0, true), (0, true)],
            planes,
            ttx,
            ttx_next: 0,
            ttx_line: None,
            wss: if fmt.lines == 625 {
                wss.map(wss_line)
            } else {
                None
            },
            cc_queue: Default::default(),
            cc_count: 0,
            cc_line: None,
            captions: captions && fmt.lines == 525,
            sec_line: u64::MAX,
            sec_pre: Iir1::shelf(SECAM_LF1_HZ, 3.0 * SECAM_LF1_HZ, 1.0, rate),
            sec_ph: 0.0,
            fmt,
        }
    }

    fn plane(&mut self, field: usize, frame: u64) -> &[Vec<f32>; 3] {
        if self.pattern == Pattern::Card && self.field_key[field] != (frame, true) {
            let rows = self.fmt.field_rows;
            let from = ((RAMP_END * 2.0 * rows as f64) as usize / 2).min(rows);
            render_rows(
                self.pattern,
                self.fmt.pic_w,
                rows,
                field,
                frame,
                from,
                &mut self.planes[field],
            );
            self.field_key[field] = (frame, true);
        }
        &self.planes[field]
    }

    fn cc_refill(&mut self) {
        self.cc_count += 1;
        let text = format!("ONAIR CAPTION {}", self.cc_count);
        let q = &mut self.cc_queue;
        for p in [
            (0x14, 0x20),
            (0x14, 0x20),
            (0x14, 0x2E),
            (0x14, 0x2E),
            (0x14, 0x70),
            (0x14, 0x70),
        ] {
            q.push_back(p);
        }
        let b = text.as_bytes();
        for c in b.chunks(2) {
            q.push_back((c[0], *c.get(1).unwrap_or(&0)));
        }
        q.push_back((0x14, 0x2F));
        q.push_back((0x14, 0x2F));
        for _ in 0..40 {
            q.push_back((0, 0));
        }
    }

    /// The level at time t (seconds from the start).
    pub fn value(&mut self, t: f64) -> f32 {
        let f = &self.fmt;
        let h_s = 1.0 / f.line_hz;
        let line_abs = (t / h_s).floor().max(0.0) as u64;
        let pos = (t - line_abs as f64 * h_s) * 1e6;
        let lines = f.lines as u64;
        let frame = line_abs / lines;
        let line = (line_abs % lines) as u32 + 1;
        let half_us = f.line_us / 2.0;
        let second_half = pos >= half_us;
        let h = 2 * (line as i64 - 1) + second_half as i64;
        let x = if second_half { pos - half_us } else { pos };
        let rise = f.sync_rise_us;
        let sync_level = f.sync_level;
        // sync of this half-line, and the end of a broad pulse of the previous one
        let sync_depth = match f.pulse_at(h) {
            1 => pulse(x, f.sync_us, rise),
            2 => pulse(x, f.eq_us, rise),
            3 => pulse(x, f.broad_us, rise),
            _ => 0.0,
        };
        let blank_level = 0.0f64;
        let mut v = blank_level;
        // picture
        let fl0 = f.first_line[0];
        let fl1 = f.first_line[1];
        let rows = f.field_rows as u32;
        let (field, row) = if line >= fl0 && line < fl0 + rows {
            (Some(0usize), line - fl0)
        } else if line >= fl1 && line < fl1 + rows {
            (Some(1usize), line - fl1)
        } else {
            (None, 0)
        };
        let a0 = f.blank_end_us;
        let a1 = f.blank_end_us + f.active_us;
        let gate = edge(pos - a0, 0.3) * (1.0 - edge(pos - a1, 0.3));
        let wss_line = self.wss.is_some() && line == 23;
        let colour = f.colour;
        let (fsc, setup, pic_w) = (f.fsc_hz, f.setup, f.pic_w);
        let burst_line = f.burst_on_line(line);
        let (bstart, bcyc, bamp, vsw) = (f.burst_start_us, f.burst_cycles, f.burst_amp, f.v_switch);
        let sw = if vsw && line_abs % 2 == 1 { -1.0 } else { 1.0 };
        let mut u = 0.0f64;
        let mut vv = 0.0f64;
        if let (Some(fd), false) = (field, wss_line)
            && gate > 0.0
        {
            let pl = self.plane(fd, frame);
            let xx = ((pos - a0) / (a1 - a0) * pic_w as f64 - 0.5).clamp(0.0, (pic_w - 1) as f64);
            let i0 = (xx as usize).min(pic_w - 2);
            let fr = (xx - i0 as f64) as f32;
            let r = row as usize * pic_w;
            let lerp = |p: &Vec<f32>| p[r + i0] + (p[r + i0 + 1] - p[r + i0]) * fr;
            let y = lerp(&pl[0]) as f64;
            u = lerp(&pl[1]) as f64 * gate;
            vv = lerp(&pl[2]) as f64 * gate;
            v += gate * (setup + (1.0 - setup) * y);
        }
        // VBI data
        if field.is_none() || wss_line {
            if wss_line {
                if let Some(w) = &self.wss {
                    v += w.level(pos) as f64;
                }
            } else if !self.ttx.is_empty()
                && ((7..=15).contains(&line) || (320..=328).contains(&line))
            {
                if self.ttx_line.as_ref().map(|(l, _)| *l) != Some(line_abs) {
                    let p = self.ttx[self.ttx_next % self.ttx.len()].clone();
                    self.ttx_next += 1;
                    self.ttx_line = Some((line_abs, p));
                }
                if let Some((_, p)) = &self.ttx_line {
                    v += p.level(pos) as f64;
                }
            }
        }
        if self.captions && line == 21 {
            if self.cc_line.as_ref().map(|(l, _)| *l) != Some(line_abs) {
                if self.cc_queue.is_empty() {
                    self.cc_refill();
                }
                let (a, b) = self.cc_queue.pop_front().unwrap_or((0, 0));
                self.cc_line = Some((line_abs, cc_line(a, b)));
            }
            if let Some((_, p)) = &self.cc_line {
                v += (p.level(pos) + cc_run_in(pos)) as f64;
            }
        }
        // colour
        match colour {
            Colour::Pal | Colour::Ntsc => {
                let ph = 2.0 * PI * (fsc * t).fract();
                let (s, c) = ph.sin_cos();
                let mut cu = u;
                let mut cv = vv * sw;
                if burst_line {
                    let bend = bstart + bcyc as f64 / fsc * 1e6;
                    let g = edge(pos - bstart, 0.3) * (1.0 - edge(pos - bend, 0.3));
                    if g > 0.0 {
                        if colour == Colour::Pal {
                            cu += -bamp / 2f64.sqrt() * g;
                            cv += bamp / 2f64.sqrt() * g * sw;
                        } else {
                            cu += -bamp * g;
                        }
                    }
                }
                v += cu * s + cv * c;
            }
            Colour::Secam => {
                if burst_line {
                    if self.sec_line != line_abs {
                        self.sec_line = line_abs;
                        self.sec_pre.settle(0.0);
                    }
                    let is_r = line_abs.is_multiple_of(2);
                    let g0 = edge(pos - SECAM_LEAD_IN_US, 0.4) * (1.0 - edge(pos - a1, 0.4));
                    let d = if is_r {
                        -1.902 * vv / 0.877
                    } else {
                        1.505 * u / 0.493
                    };
                    let d = self.sec_pre.run(d as f32) as f64;
                    let (f0, dev, lo, hi) = if is_r {
                        (SECAM_F0R, SECAM_DEV_R, SECAM_F0R - 506e3, SECAM_F0R + 350e3)
                    } else {
                        (SECAM_F0B, SECAM_DEV_B, SECAM_F0B - 350e3, SECAM_F0B + 506e3)
                    };
                    let fi = (f0 + dev * d).clamp(lo, hi);
                    self.sec_ph = (self.sec_ph + 2.0 * PI * fi / self.rate) % (2.0 * PI);
                    let ff = fi / SECAM_BELL_HZ - SECAM_BELL_HZ / fi;
                    let amp = 0.115 * ((1.0 + 256.0 * ff * ff) / (1.0 + 1.5876 * ff * ff)).sqrt();
                    v += g0 * amp * self.sec_ph.cos();
                }
            }
            Colour::Mono => {}
        }
        // sync on top of everything (blanked area only)
        let out = v * (1.0 - sync_depth) + sync_level * sync_depth;
        out as f32
    }
}

/// The analog TV test-signal generator.
pub struct AtvGen {
    id: ModeId,
    pub cfg: AtvGenConfig,
    pub comp: Composite,
    n: u64,
    dt: f64,
    vsb: Vec<Complex32>,
    hist: Vec<f32>,
    hpos: usize,
    car_ph: f64,
    car_w: f64,
    snd_ph: f64,
    snd_w: f64,
    snd_amp: f64,
    a2: Option<A2Tx>,
    nicam: Option<NicamTx>,
    sound_off: f64,
    nicam_off: f64,
    rng: Prng,
    sigma: f32,
}

impl AtvGen {
    pub fn new(id: ModeId, cfg: AtvGenConfig) -> Option<AtvGen> {
        let fmt = Format::new(cfg.sys, cfg.colour)?;
        if !(4e6..=64e6).contains(&cfg.rate) {
            return None;
        }
        let rate = cfg.rate;
        let vest = fmt.vestigial_mhz * 1e6 / rate;
        let ramp = 0.5e6 / rate;
        let edge = 0.3e6 / rate;
        let bw = (fmt.video_bw_mhz * 1e6 / rate).min(0.5 - edge);
        let lam = move |f: f64| ((vest + ramp - f) / ramp).clamp(0.0, 1.0);
        let cut = move |f: f64| ((bw + edge - f) / edge).clamp(0.0, 1.0);
        // upper sideband whole, the lower one to the vestige
        let mut vsb = design_complex(
            24,
            move |f| if f >= 0.0 { cut(f) } else { lam(-f) * cut(-f) },
            5.0,
        );
        vsb.reverse();
        let vis = fmt.vision_offset_hz() + cfg.cfo_hz;
        let sound_off = vis + fmt.sound_spacing_mhz * 1e6;
        let nicam_off = vis
            + if fmt.sys == Sys::I {
                NICAM_SPACING_I_MHZ
            } else {
                NICAM_SPACING_MHZ
            } * 1e6;
        let snd_amp = if cfg.sound == 3 {
            0.0
        } else {
            cfg.level * 10f64.powf(fmt.sound_rel_db / 20.0)
        };
        let a2 = match cfg.sound2 {
            Sound2::A2Stereo => Some(A2Tx::new(rate, 1, snd_amp * 0.45)),
            Sound2::A2Dual => Some(A2Tx::new(rate, 2, snd_amp * 0.45)),
            Sound2::A2Mono => Some(A2Tx::new(rate, 0, snd_amp * 0.45)),
            _ => None,
        };
        let nicam = match cfg.sound2 {
            Sound2::NicamStereo => Some(NicamTx::new(
                rate,
                fmt.sys == Sys::I,
                0,
                (cfg.level * 0.1) as f32,
            )),
            Sound2::NicamDual => Some(NicamTx::new(
                rate,
                fmt.sys == Sys::I,
                1,
                (cfg.level * 0.1) as f32,
            )),
            _ => None,
        };
        let sigma = if cfg.cnr_db >= 100.0 {
            0.0
        } else {
            (cfg.level / (2.0 * 10f64.powf(cfg.cnr_db / 10.0) * 5e6 / rate).sqrt()) as f32
        };
        let comp = Composite::new(
            fmt.clone(),
            cfg.pattern,
            rate,
            cfg.teletext,
            cfg.wss,
            cfg.captions,
        );
        Some(AtvGen {
            id,
            dt: 1.0 / (rate * (1.0 + cfg.sro_ppm * 1e-6)),
            n: 0,
            hist: vec![0.0; 2 * vsb.len()],
            hpos: 0,
            vsb,
            car_ph: 0.0,
            car_w: 2.0 * PI * vis / rate,
            snd_ph: 0.0,
            snd_w: 2.0 * PI * sound_off / rate,
            snd_amp,
            a2,
            nicam,
            sound_off,
            nicam_off,
            rng: Prng::new(cfg.seed),
            sigma,
            comp,
            cfg,
        })
    }

    pub fn format(&self) -> &Format {
        &self.comp.fmt
    }

    /// The VSB filter (taps in the order of the history, newest last).
    pub fn vsb_taps(&self) -> &[Complex32] {
        &self.vsb
    }

    /// Carrier amplitude of a composite level.
    fn envelope(&self, v: f32) -> f32 {
        let f = &self.comp.fmt;
        let v = v as f64;
        let e = if f.positive {
            let b = f.blank_pct / 100.0;
            b + (1.0 - b) * v
        } else {
            let w = f.white_pct / 100.0;
            1.0 - (1.0 - w) * (v - f.sync_level) / (1.0 - f.sync_level)
        };
        e.clamp(0.0, 1.2) as f32
    }
}

impl Generator for AtvGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let nt = self.vsb.len();
        let lvl = self.cfg.level as f32;
        let fmt_am = self.comp.fmt.am_sound;
        let dev = self.comp.fmt.sound_dev_khz * 1e3;
        let pre = self.comp.fmt.pre_emph_us;
        let gain1k = {
            let w = 2.0 * PI * 1000.0 * pre * 1e-6;
            (1.0 + w * w).sqrt()
        };
        for o in out.iter_mut() {
            let t = self.n as f64 * self.dt;
            let v = self.comp.value(t);
            let e = self.envelope(v);
            self.hist[self.hpos] = e;
            self.hist[self.hpos + nt] = e;
            self.hpos = (self.hpos + 1) % nt;
            let w = &self.hist[self.hpos..self.hpos + nt];
            let (mut re, mut im) = (0f32, 0f32);
            for (c, &x) in self.vsb.iter().zip(w) {
                re += c.re * x;
                im += c.im * x;
            }
            let (s, c) = self.car_ph.sin_cos();
            let mut z = Complex32::new(re, im) * Complex32::new(c as f32, s as f32) * lvl;
            self.car_ph = (self.car_ph + self.car_w) % (2.0 * PI);
            // sound
            if self.snd_amp > 0.0 {
                let m = match (&self.a2, self.cfg.sound) {
                    (_, 2) => 0.0,
                    (Some(a2), _) => a2.first_audio(t),
                    (None, s) => 0.5 * gain1k * programme_tone(t, s == 1),
                };
                let (amp, dphi) = if fmt_am {
                    (self.snd_amp * (1.0 + 0.8 * m / gain1k.max(1.0)), 0.0)
                } else {
                    (self.snd_amp, 2.0 * PI * dev * m / self.cfg.rate)
                };
                self.snd_ph = (self.snd_ph + self.snd_w + dphi) % (2.0 * PI);
                let (s, c) = self.snd_ph.sin_cos();
                z += Complex32::new((amp * c) as f32, (amp * s) as f32);
            }
            *o = z;
            self.n += 1;
        }
        if let Some(a2) = &mut self.a2 {
            a2.add(out, self.sound_off);
        }
        if let Some(nt) = &mut self.nicam {
            nt.add(out, self.nicam_off);
        }
        self.rng.add_noise(out, self.sigma);
    }
}

/// A generator of nothing (when a configuration is refused).
pub struct Silence(pub ModeId);

impl Generator for Silence {
    fn mode(&self) -> ModeId {
        self.0
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        out.iter_mut().for_each(|z| *z = Complex32::new(0.0, 0.0));
    }
}
