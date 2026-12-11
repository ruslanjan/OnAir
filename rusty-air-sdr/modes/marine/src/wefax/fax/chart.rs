// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Weather fax (radiofax) on USB audio: the decoder, the synthetic test chart and the test transmission. Port of
// core/src/marine/marine_fax.cpp.
//
// Facts used (fldigi src/wefax/wefax.cxx, which follows HAMFAX and ITU-T T.3 / WMO No. 386):
//  - image width = IOC x pi cut to an integer: 576 -> 1809, 288 -> 904
//  - start tone 300 Hz (IOC 576) or 675 Hz (IOC 288), stop tone 450 Hz (5 s), then 10 s of black
//  - black 1500 Hz, white 2300 Hz, carrier 1900 Hz, deviation +-400 Hz
//  - phasing line: white for the first and the last 2.5 % of the line, black in between, then one white line
//
// The decoder: an FM discriminator around 1900 Hz (narrow and wide low pass), running sums of the frequency so the
// mean over any fractional interval costs two look-ups; a tone detector (start / stop tones, 10 Hz bins 200..800
// Hz); a pulse detector that locks the line start and the line period on the phasing lines (least squares, the slant
// comes from it); the picture lines; without start tone and phasing the line period is found by correlating the
// signal with itself one line later and the picture is rolled to its frame.

use super::*;

// ---- test chart

pub(super) const FONT: &[(char, [u8; 7])] = &[
    ('A', [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11]),
    ('B', [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E]),
    ('C', [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E]),
    ('D', [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E]),
    ('E', [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F]),
    ('F', [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10]),
    ('G', [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F]),
    ('H', [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11]),
    ('I', [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E]),
    ('J', [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C]),
    ('K', [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11]),
    ('L', [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F]),
    ('M', [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11]),
    ('N', [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11]),
    ('O', [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E]),
    ('P', [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10]),
    ('Q', [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D]),
    ('R', [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11]),
    ('S', [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E]),
    ('T', [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04]),
    ('U', [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E]),
    ('V', [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04]),
    ('W', [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11]),
    ('X', [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11]),
    ('Y', [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04]),
    ('Z', [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F]),
    ('0', [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E]),
    ('1', [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E]),
    ('2', [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F]),
    ('3', [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E]),
    ('4', [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02]),
    ('5', [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E]),
    ('6', [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E]),
    ('7', [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08]),
    ('8', [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E]),
    ('9', [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C]),
    ('-', [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00]),
    (':', [0x00, 0x04, 0x00, 0x00, 0x00, 0x04, 0x00]),
    ('.', [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C]),
    ('/', [0x01, 0x01, 0x02, 0x04, 0x08, 0x10, 0x10]),
];

/// A grey picture.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Grey {
    pub width: usize,
    pub height: usize,
    pub pix: Vec<u8>,
}

impl Grey {
    pub(super) fn set(&mut self, x: i64, y: i64, v: u8) {
        if x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height {
            self.pix[y as usize * self.width + x as usize] = v;
        }
    }
    pub(super) fn fill(&mut self, x0: i64, y0: i64, x1: i64, y1: i64, v: u8) {
        for y in y0.max(0)..y1.min(self.height as i64) {
            for x in x0.max(0)..x1.min(self.width as i64) {
                self.pix[y as usize * self.width + x as usize] = v;
            }
        }
    }
    pub(super) fn frame(&mut self, x0: i64, y0: i64, x1: i64, y1: i64, t: i64, v: u8) {
        self.fill(x0, y0, x1, y0 + t, v);
        self.fill(x0, y1 - t, x1, y1, v);
        self.fill(x0, y0, x0 + t, y1, v);
        self.fill(x1 - t, y0, x1, y1, v);
    }
    pub(super) fn chr(&mut self, x0: i64, y0: i64, c: char, scale: i64, v: u8) {
        let Some((_, g)) = FONT.iter().find(|(k, _)| *k == c) else {
            return;
        };
        for (ry, bits) in g.iter().enumerate() {
            for rx in 0..5 {
                if (bits >> (4 - rx)) & 1 == 0 {
                    continue;
                }
                for dy in 0..scale {
                    for dx in 0..scale {
                        self.set(x0 + rx * scale + dx, y0 + ry as i64 * scale + dy, v);
                    }
                }
            }
        }
    }
    pub(super) fn text(&mut self, mut x: i64, y: i64, s: &str, scale: i64, v: u8) {
        for c in s.chars() {
            self.chr(x, y, c, scale, v);
            x += 6 * scale;
        }
    }
}

/// The synthetic weather chart of the test signal (grid, coast, isobars, title block, grey wedge); the same chart
/// for the same arguments.
#[allow(clippy::approx_constant)] // 6.28 as the C++ chart has it, so the charts are the same
pub fn test_chart(w: usize, h: usize, seed: u32) -> Grey {
    let mut im = Grey {
        width: w,
        height: h,
        pix: vec![255; w * h],
    };
    if w == 0 || h == 0 {
        return Grey::default();
    }
    let mut rs = seed.wrapping_mul(2654435761).wrapping_add(12345);
    let mut rnd = || {
        rs = rs.wrapping_mul(1664525).wrapping_add(1013904223);
        f64::from(rs >> 8) / 16777216.0
    };
    let ph1 = rnd() * 6.28;
    let ph2 = rnd() * 6.28;
    let (wf, hf) = (w as f64, h as f64);
    let (lx, ly, hx, hy) = (0.30 * wf, 0.38 * hf, 0.74 * wf, 0.72 * hf);
    let sig = 0.20 * wf;
    let pressure = |x: f64, y: f64| {
        let d1 = (x - lx).powi(2) + (y - ly).powi(2);
        let d2 = (x - hx).powi(2) + (y - hy).powi(2);
        1012.0 - 26.0 * (-d1 / (2.0 * sig * sig)).exp()
            + 18.0 * (-d2 / (2.0 * sig * sig)).exp()
            + 2.0 * (x * 0.004 + ph1).sin() * (y * 0.005 + ph2).cos()
    };
    let coast = |y: f64| {
        wf * (0.64
            + 0.08 * (y * 0.011 + ph1).sin()
            + 0.04 * (y * 0.029 + ph2).sin()
            + 0.02 * (y * 0.063).sin())
    };
    let levels = |y: usize, out: &mut Vec<i32>| {
        out.clear();
        for x in 0..w + 2 {
            out.push(((pressure(x as f64 - 1.0, y as f64) - 1012.0) / 4.0).floor() as i32);
        }
    };
    let (mut lev0, mut lev1) = (Vec::new(), Vec::new());
    levels(0, &mut lev1);
    let gx = (w / 10).max(8);
    let gy = gx;
    for y in 0..h {
        std::mem::swap(&mut lev0, &mut lev1);
        levels(y + 1, &mut lev1);
        let xc = coast(y as f64);
        for x in 0..w {
            let mut v = 255u8;
            if x as f64 > xc {
                v = 224;
            }
            if x % gx == 0 || y % gy == 0 {
                v = 170;
            }
            if (x as f64 - xc).abs() < 2.0 {
                v = 20;
            }
            let l = lev0[x + 1];
            if l != lev0[x] || l != lev0[x + 2] || l != lev1[x + 1] {
                v = 40;
            }
            im.pix[y * w + x] = v;
        }
    }
    let (wi, hi) = (w as i64, h as i64);
    im.chr(lx as i64 - 15, ly as i64 - 20, 'L', 6, 0);
    im.chr(hx as i64 - 15, hy as i64 - 20, 'H', 6, 0);
    im.fill(0, 0, wi, 8, 255);
    im.fill(0, 0, 8, hi, 255);
    im.fill(wi - 8, 0, wi, hi, 255);
    im.fill(0, hi - 8, wi, hi, 255);
    im.frame(8, 8, wi - 8, hi - 8, 3, 0);
    if w >= 420 && h >= 110 {
        im.fill(24, 24, 364, 100, 255);
        im.frame(24, 24, 364, 100, 3, 0);
        im.text(36, 34, "SURFACE ANALYSIS", 3, 0);
        im.text(36, 66, "TEST CHART 12Z 14 OCT", 2, 0);
    }
    if w >= 480 && h >= 200 {
        let (y0, y1) = (hi - 70, hi - 30);
        im.frame(22, y0 - 2, 22 + 8 * 50 + 4, y1 + 2, 2, 0);
        for k in 0..8 {
            im.fill(
                24 + k * 50,
                y0,
                24 + (k + 1) * 50,
                y1,
                (255.0 * k as f64 / 7.0).round() as u8,
            );
        }
    }
    im
}

// ---- test transmission

/// The test transmission as real audio: start tone, phasing, one white line, the chart, stop tone, black; then again.
pub struct FaxAudioSource {
    pub(super) fs: f64,
    pub(super) ioc: i32,
    pub(super) lines: usize,
    pub(super) w: usize,
    pub(super) chart: Grey,
    pub(super) sec_len: [f64; 6],
    pub(super) spl: f64,
    pub(super) sec: usize,
    pub(super) pos: f64,
    pub(super) phase: f64,
}

impl FaxAudioSource {
    /// Timing in seconds: start tone, phasing (whole lines), stop tone, black after it.
    pub fn new(
        rate: f64,
        ioc: i32,
        lpm: i32,
        lines: usize,
        seed: u32,
        timing: [f64; 4],
    ) -> FaxAudioSource {
        let ioc = if ioc == 288 { 288 } else { 576 };
        let lpm = if lpm > 0 { lpm } else { 120 };
        let w = image_width(ioc);
        let spl = rate * 60.0 / f64::from(lpm);
        let ph = ((timing[1] * f64::from(lpm) / 60.0).round() as usize).max(1);
        FaxAudioSource {
            fs: rate,
            ioc,
            lines,
            w,
            chart: test_chart(w, lines.max(1), seed),
            sec_len: [
                timing[0].max(0.0) * rate,
                ph as f64 * spl,
                spl,
                lines as f64 * spl,
                timing[2].max(0.0) * rate,
                timing[3].max(0.0) * rate,
            ],
            spl,
            sec: 0,
            pos: 0.0,
            phase: 0.0,
        }
    }

    pub fn chart(&self) -> &Grey {
        &self.chart
    }

    /// Samples of the whole transmission, once.
    pub fn total_len(&self) -> usize {
        self.sec_len.iter().sum::<f64>().ceil() as usize
    }

    pub(super) fn freq_now(&self) -> f64 {
        match self.sec {
            0 => {
                if self.ioc == 288 {
                    675.0
                } else {
                    300.0
                }
            }
            1 => {
                let lp = self.pos / self.spl;
                let fr = lp - lp.floor();
                if !(0.025..0.975).contains(&fr) {
                    WHITE_HZ
                } else {
                    BLACK_HZ
                }
            }
            2 => WHITE_HZ,
            3 => {
                let lp = self.pos / self.spl;
                let row = (lp as usize).min(self.lines.saturating_sub(1));
                let fr = lp - lp.floor();
                let col = ((fr * self.w as f64) as usize).min(self.w - 1);
                let v = self
                    .chart
                    .pix
                    .get(row * self.w + col)
                    .copied()
                    .unwrap_or(255);
                BLACK_HZ + (WHITE_HZ - BLACK_HZ) * f64::from(v) / 255.0
            }
            4 => 450.0,
            _ => BLACK_HZ,
        }
    }

    pub(super) fn step(&mut self) -> f64 {
        let w = 2.0 * PI / self.fs;
        let mut guard = 0;
        while self.pos >= self.sec_len[self.sec] && guard < 7 {
            self.pos -= self.sec_len[self.sec];
            self.sec = (self.sec + 1) % 6;
            guard += 1;
        }
        if guard >= 7 {
            self.pos = 0.0;
        }
        self.phase += w * self.freq_now();
        if self.phase > 2.0 * PI {
            self.phase -= 2.0 * PI;
        }
        self.pos += 1.0;
        self.phase
    }

    /// Fills `out` with audio, amplitude 0.5.
    pub fn generate(&mut self, out: &mut [f32]) {
        for o in out.iter_mut() {
            *o = (0.5 * self.step().sin()) as f32;
        }
    }

    /// The same as the upper sideband of a radio tuned to the dial: complex, the tones at +300 .. +2300 Hz.
    pub fn generate_iq(&mut self, out: &mut [rusty_air_sdr_core::Complex32], amp: f32) {
        for o in out.iter_mut() {
            let p = self.step();
            *o = rusty_air_sdr_core::Complex32::new(amp * p.cos() as f32, amp * p.sin() as f32);
        }
    }
}
