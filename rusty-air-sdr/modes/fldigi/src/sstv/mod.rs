// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! SSTV: Robot 36 / 72, Martin M1 / M2, Scottie S1 / S2 / DX, PD50 / 90 / 120 / 180, Wraase SC2-180 and the Robot B&W modes.
//! Port of core/src/hfdig/hfdig_sstv.cpp (decoder) and hfdig_sstv_gen.cpp (test picture and transmitter).

pub mod modes;
pub mod rx;

use crate::common::{AUDIO_RATE, AudioSource, UsbFront, UsbTx};
use modes::{Comp, Kind, Spec, rgb_to_yuv, table};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus,
};
use rx::{SstvDecoder, SstvImage};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("sstv");

/// The test picture: colour bars, a grey gradient and "RustyAirSDR" in blocks on dark blue (hfdig_sstv_gen.cpp).
pub fn test_picture(w: usize, h: usize) -> Vec<u8> {
    let mut rgb = vec![0u8; w * h * 3];
    const BARS: [[u8; 3]; 8] = [
        [255, 255, 255],
        [255, 255, 0],
        [0, 255, 255],
        [0, 255, 0],
        [255, 0, 255],
        [255, 0, 0],
        [0, 0, 255],
        [0, 0, 0],
    ];
    const GLYPH: [[&str; 6]; 5] = [
        [".###.", "#...#", "#...#", "#...#", "#...#", ".###."],
        ["#.##.", "##..#", "#...#", "#...#", "#...#", "#...#"],
        [".###.", "#...#", "#####", "#...#", "#...#", "#...#"],
        ["..#..", ".....", "..#..", "..#..", "..#..", "..#.."],
        ["#.##.", "##..#", "#....", "#....", "#....", "#...."],
    ];
    let cell = if h >= 400 { 16 } else { 8 };
    let y_grad = (h * 3 / 5) / 8 * 8;
    let y_text = (h * 4 / 5) / cell * cell;
    let cw = (w / 40).max(1);
    let x0 = w.saturating_sub(30 * cw) / 2;
    for y in 0..h {
        for x in 0..w {
            let p = &mut rgb[(y * w + x) * 3..(y * w + x) * 3 + 3];
            if y < y_grad {
                p.copy_from_slice(&BARS[x * 8 / w]);
            } else if y < y_text {
                let v = (x * 255 / (w - 1)) as u8;
                p.copy_from_slice(&[v, v, v]);
            } else {
                p.copy_from_slice(&[0, 0, 96]);
                let gy = (y - y_text) / cell;
                if x >= x0 {
                    let gx = (x - x0) / cw;
                    if gy < 6
                        && gx < 30
                        && gx % 6 < 5
                        && GLYPH[gx / 6][gy].as_bytes()[gx % 6] == b'#'
                    {
                        p.copy_from_slice(&[255, 255, 255]);
                    }
                }
            }
        }
    }
    rgb
}

const LEAD_MS: f64 = 400.0;
const TAIL_MS: f64 = 1500.0;

/// One picture as SSTV audio (with the VIS header unless asked otherwise), repeated with a pause.
pub struct SstvAudio {
    sp: &'static Spec,
    off_hz: f64,
    scale: f64,
    vis_ms: f64,
    img_ms: f64,
    cycle_ms: f64,
    ph: f64,
    pos: u64,
    rgb: Vec<u8>,
    y: Vec<f64>,
    ry: Vec<f64>,
    by: Vec<f64>,
}

impl SstvAudio {
    pub fn new(
        mode: usize,
        rgb: Option<Vec<u8>>,
        with_vis: bool,
        off_hz: f64,
        sro_ppm: f64,
    ) -> Self {
        let t = table();
        let sp = &t[mode.min(t.len() - 1)];
        let (w, h) = (sp.width, sp.height);
        let rgb = rgb
            .filter(|v| v.len() == w * h * 3)
            .unwrap_or_else(|| test_picture(w, h));
        let (mut y, mut ry, mut by) = (vec![0.0; w * h], vec![0.0; w * h], vec![0.0; w * h]);
        for i in 0..w * h {
            let v = rgb_to_yuv(
                rgb[i * 3] as f64,
                rgb[i * 3 + 1] as f64,
                rgb[i * 3 + 2] as f64,
            );
            y[i] = v.0;
            ry[i] = v.1;
            by[i] = v.2;
        }
        let vis_ms = if with_vis { 910.0 } else { 0.0 };
        let img_ms = sp.total_lines as f64 * sp.line_ms;
        SstvAudio {
            sp,
            off_hz,
            scale: (1.0 - sro_ppm * 1e-6) / 8.0,
            vis_ms,
            img_ms,
            cycle_ms: LEAD_MS + vis_ms + img_ms + TAIL_MS,
            ph: 0.0,
            pos: 0,
            rgb,
            y,
            ry,
            by,
        }
    }

    fn vis_freq(&self, t: f64) -> f64 {
        if t < 300.0 {
            return 1900.0;
        }
        if t < 310.0 {
            return 1200.0;
        }
        if t < 610.0 {
            return 1900.0;
        }
        let j = ((t - 610.0) / 30.0) as u32;
        let code = self.sp.vis;
        if j == 0 || j >= 9 {
            return 1200.0;
        }
        let bit = if j <= 7 {
            (code >> (j - 1)) & 1
        } else {
            code.count_ones() & 1
        };
        if bit != 0 { 1100.0 } else { 1300.0 }
    }

    fn value(&self, s: &modes::Scan, line: usize, px: usize) -> f64 {
        let w = self.sp.width;
        let at = |pl: &Vec<f64>, x: usize, y: usize| pl[(y * w + x).min(pl.len() - 1)];
        match self.sp.kind {
            Kind::Seq => {
                let c = match s.comp {
                    Comp::R => 0,
                    Comp::G => 1,
                    _ => 2,
                };
                self.rgb[(line * w + px) * 3 + c] as f64
            }
            Kind::Robot36 => {
                if s.comp == Comp::Y {
                    at(&self.y, px, line)
                } else {
                    let pl = if line & 1 != 0 { &self.by } else { &self.ry };
                    let y0 = line & !1;
                    0.25 * (at(pl, 2 * px, y0)
                        + at(pl, 2 * px + 1, y0)
                        + at(pl, 2 * px, y0 + 1)
                        + at(pl, 2 * px + 1, y0 + 1))
                }
            }
            Kind::RobotBw => at(&self.y, px, line),
            Kind::Robot72 => {
                if s.comp == Comp::Y {
                    at(&self.y, px, line)
                } else {
                    let pl = if s.comp == Comp::Ry {
                        &self.ry
                    } else {
                        &self.by
                    };
                    0.5 * (at(pl, 2 * px, line) + at(pl, 2 * px + 1, line))
                }
            }
            Kind::Pd => match s.comp {
                Comp::Y => at(&self.y, px, 2 * line),
                Comp::Y2 => at(&self.y, px, 2 * line + 1),
                _ => {
                    let pl = if s.comp == Comp::Ry {
                        &self.ry
                    } else {
                        &self.by
                    };
                    0.5 * (at(pl, px, 2 * line) + at(pl, px, 2 * line + 1))
                }
            },
        }
    }

    fn line_freq(&self, line: usize, t: f64) -> f64 {
        let sp = self.sp;
        if t >= sp.sync_off_ms && t < sp.sync_off_ms + sp.sync_ms {
            return 1200.0;
        }
        for s in &sp.scans {
            if t >= s.start_ms && t < s.start_ms + s.len_ms {
                let px = (((t - s.start_ms) / s.len_ms * s.px as f64) as usize).min(s.px - 1);
                return 1500.0 + 800.0 * self.value(s, line, px) / 255.0;
            }
        }
        for f in &sp.fixed {
            if t >= f.start_ms && t < f.start_ms + f.len_ms {
                return if f.hz < 0.0 {
                    if line & 1 != 0 { 2300.0 } else { 1500.0 }
                } else {
                    f.hz
                };
            }
        }
        1500.0
    }

    fn freq_at(&self, t: f64) -> f64 {
        let mut t = t - LEAD_MS;
        if t < 0.0 {
            return 0.0;
        }
        if t < self.vis_ms {
            return self.vis_freq(t);
        }
        t -= self.vis_ms;
        if t >= self.img_ms {
            return 0.0;
        }
        let line = ((t / self.sp.line_ms) as usize).min(self.sp.total_lines - 1);
        self.line_freq(line, t - line as f64 * self.sp.line_ms)
    }
}

impl AudioSource for SstvAudio {
    fn fill(&mut self, out: &mut [f32]) {
        for o in out {
            let mut t = self.pos as f64 * self.scale;
            self.pos += 1;
            if t >= self.cycle_ms {
                self.pos = 1;
                t = 0.0;
            }
            let f = self.freq_at(t);
            if f <= 0.0 {
                *o = 0.0;
                continue;
            }
            self.ph += 2.0 * PI * (f + self.off_hz) / AUDIO_RATE;
            if self.ph > 2.0 * PI {
                self.ph -= 2.0 * PI;
            }
            *o = (0.5 * self.ph.sin()) as f32;
        }
    }
}

pub struct SstvGen(UsbTx);

impl SstvGen {
    pub fn new(mode: usize, with_vis: bool, off_hz: f64, sro_ppm: f64) -> Self {
        SstvGen(UsbTx::new(Box::new(SstvAudio::new(
            mode, None, with_vis, off_hz, sro_ppm,
        ))))
    }
}

impl Default for SstvGen {
    /// Robot 36 with its VIS header.
    fn default() -> Self {
        Self::new(0, true, 0.0, 0.0)
    }
}

impl Generator for SstvGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

fn image_out(im: &SstvImage, n: u64) -> ImageOut {
    let mut rgba = Vec::with_capacity(im.width * im.height * 4);
    for p in im.rgb.chunks_exact(3) {
        rgba.extend_from_slice(&[p[0], p[1], p[2], 255]);
    }
    ImageOut {
        key: format!("sstv-{n}"),
        title: format!("SSTV {} ({} lines)", im.mode, im.lines),
        width: im.width as u32,
        height: im.height as u32,
        rgba,
        partial: !im.complete,
    }
}

pub struct SstvReceiver {
    front: UsbFront,
    audio: Vec<f32>,
    pub dec: SstvDecoder,
    pictures: u64,
    emit_at: u64,
    samples: u64,
    level: f32,
    last: Option<(&'static str, usize, f64, f64)>,
}

impl Default for SstvReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl SstvReceiver {
    pub fn new() -> Self {
        SstvReceiver {
            front: UsbFront::new(),
            audio: Vec::new(),
            dec: SstvDecoder::new(),
            pictures: 0,
            emit_at: 0,
            samples: 0,
            level: -200.0,
            last: None,
        }
    }
}

impl Receiver for SstvReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.audio.clear();
        self.front.process(iq, &mut self.audio);
        self.level = self.front.level_peek();
        for chunk in self.audio.chunks(1024) {
            let was = self.dec.active;
            self.dec.feed(chunk);
            self.samples += chunk.len() as u64;
            if !was && self.dec.active {
                self.emit_at = self.samples;
            }
            for im in std::mem::take(&mut self.dec.finished) {
                self.pictures += 1;
                out.images.push(image_out(&im, self.pictures));
                self.last = Some((im.mode, im.lines, im.slant_ppm, im.offset_hz));
                let mut d = Decode::new(
                    ID,
                    format!(
                        "{} picture, {} of {} lines{}",
                        im.mode,
                        im.lines,
                        im.height,
                        if im.complete { "" } else { " (cut off)" }
                    ),
                )
                .field("mode", im.mode)
                .field("width", im.width)
                .field("height", im.height)
                .field("lines", im.lines)
                .field("slant_ppm", format!("{:.0}", im.slant_ppm))
                .field("offset_hz", format!("{:.0}", im.offset_hz));
                if let Some(v) = im.vis {
                    d = d.field("vis", v);
                }
                out.decodes.push(d);
            }
            // the picture being received, about once a second
            if self.dec.active && self.samples >= self.emit_at && self.dec.take_dirty() {
                self.emit_at = self.samples + AUDIO_RATE as u64;
                out.images
                    .push(image_out(&self.dec.snapshot(false), self.pictures + 1));
            }
        }
    }
    fn status(&self) -> RxStatus {
        let text = match (self.dec.current_mode(), self.last) {
            (Some(m), _) => format!("receiving {m}, line {}", self.dec.rows()),
            (None, Some((m, l, s, o))) => {
                format!("idle; last: {m}, {l} lines, slant {s:.0} ppm, offset {o:.0} Hz")
            }
            (None, None) => "waiting for a VIS header or sync pulses".into(),
        };
        RxStatus {
            locked: self.dec.active,
            level_db: self.level,
            snr_db: None,
            text,
            decodes: self.pictures,
        }
    }
    fn reset(&mut self) {
        self.front.reset();
        self.dec.reset();
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "noise_filter",
            "Picture noise filter",
            self.dec.noise_filter,
        )]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "noise_filter" => {
                self.dec.noise_filter = value
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\" for {key}")))?;
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

#[cfg(test)]
mod tests;
