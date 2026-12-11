// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog TV systems: timing, levels and colour encodings (port of
//! `core/src/atv/atv_std.cpp`). Numbers from ITU-R BT.470-6 and BT.1700.
//! Times are microseconds from 0H (the 50 % point of the leading edge of the
//! line sync); levels are normalised: blanking 0, peak white 1.

/// The systems this port supports (A, E and L' of the C++ are not ported).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sys {
    /// B/G with an 8 MHz channel (G).
    G,
    /// B with a 7 MHz channel.
    B,
    I,
    DK,
    M,
    N,
    C,
    H,
    Kp,
    L,
}

pub const ALL_SYS: [Sys; 10] = [
    Sys::G,
    Sys::B,
    Sys::I,
    Sys::DK,
    Sys::M,
    Sys::N,
    Sys::C,
    Sys::H,
    Sys::Kp,
    Sys::L,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Colour {
    Mono,
    Pal,
    Ntsc,
    Secam,
}

/// One system with one colour encoding.
#[derive(Clone, Debug)]
pub struct Format {
    pub sys: Sys,
    pub colour: Colour,
    pub sys_name: &'static str,
    pub colour_name: &'static str,
    pub lines: u32,
    pub line_hz: f64,
    pub line_us: f64,
    pub half_lines: u32,
    pub chan_mhz: f64,
    pub vision_off_mhz: f64,
    pub sound_spacing_mhz: f64,
    pub video_bw_mhz: f64,
    pub vestigial_mhz: f64,
    /// Negative modulation: carrier at peak white in percent of the sync tip.
    pub white_pct: f64,
    pub positive: bool,
    pub blank_pct: f64,
    pub am_sound: bool,
    pub sound_dev_khz: f64,
    pub pre_emph_us: f64,
    pub sound_rel_db: f64,
    pub sync_us: f64,
    pub front_porch_us: f64,
    pub blank_end_us: f64,
    pub active_us: f64,
    pub sync_rise_us: f64,
    pub eq_us: f64,
    pub broad_us: f64,
    pub eq_pulses: u32,
    pub broad_pulses: u32,
    pub sync_level: f64,
    pub setup: f64,
    pub fsc_hz: f64,
    pub burst_start_us: f64,
    pub burst_cycles: u32,
    pub burst_amp: f64,
    pub v_switch: bool,
    pub pic_w: usize,
    pub pic_h: usize,
    pub first_line: [u32; 2],
    pub field_rows: usize,
    pub broad_start: [u32; 2],
}

/// SECAM subcarriers (BT.470-6 Table 2).
pub const SECAM_F0R: f64 = 4_406_250.0;
pub const SECAM_F0B: f64 = 4_250_000.0;
pub const SECAM_DEV_R: f64 = 280e3;
pub const SECAM_DEV_B: f64 = 230e3;
pub const SECAM_BELL_HZ: f64 = 4_286e3;
pub const SECAM_LF1_HZ: f64 = 85e3;
pub const SECAM_LEAD_IN_US: f64 = 5.6;

impl Format {
    /// The format of a system with a colour encoding; None when the pair does
    /// not exist (NTSC with positive modulation).
    pub fn new(sys: Sys, colour: Colour) -> Option<Format> {
        let positive = matches!(sys, Sys::C | Sys::L);
        if colour == Colour::Ntsc && positive {
            return None;
        }
        let mut f = Format {
            sys,
            colour,
            sys_name: "B/G",
            colour_name: "mono",
            lines: 625,
            line_hz: 15625.0,
            line_us: 64.0,
            half_lines: 1250,
            chan_mhz: 8.0,
            vision_off_mhz: 1.25,
            sound_spacing_mhz: 5.5,
            video_bw_mhz: 5.0,
            vestigial_mhz: 0.75,
            white_pct: 12.5,
            positive,
            blank_pct: 30.0,
            am_sound: false,
            sound_dev_khz: 50.0,
            pre_emph_us: 50.0,
            sound_rel_db: -13.0,
            sync_us: 4.7,
            front_porch_us: 1.5,
            blank_end_us: 10.5,
            active_us: 52.0,
            sync_rise_us: 0.2,
            eq_us: 2.35,
            broad_us: 27.3,
            eq_pulses: 5,
            broad_pulses: 5,
            sync_level: -3.0 / 7.0,
            setup: 0.0,
            fsc_hz: 0.0,
            burst_start_us: 5.6,
            burst_cycles: 0,
            burst_amp: 0.0,
            v_switch: false,
            pic_w: 768,
            pic_h: 576,
            first_line: [23, 336],
            field_rows: 288,
            broad_start: [0, 625],
        };
        match sys {
            Sys::G => {}
            Sys::B => f.chan_mhz = 7.0,
            Sys::I => {
                f.sys_name = "I";
                f.sound_spacing_mhz = 5.9996;
                f.video_bw_mhz = 5.5;
                f.vestigial_mhz = 1.25;
                f.white_pct = 20.0;
                f.sound_rel_db = -10.0;
            }
            Sys::DK => {
                f.sys_name = "D/K";
                f.sound_spacing_mhz = 6.5;
                f.video_bw_mhz = 6.0;
            }
            Sys::M | Sys::N => {
                f.sys_name = if sys == Sys::M { "M" } else { "N" };
                f.chan_mhz = 6.0;
                f.sound_spacing_mhz = 4.5;
                f.video_bw_mhz = 4.2;
                f.sound_dev_khz = 25.0;
                f.pre_emph_us = 75.0;
                f.sound_rel_db = -10.0;
            }
            Sys::C => {
                f.sys_name = "C";
                f.chan_mhz = 7.0;
            }
            Sys::H => {
                f.sys_name = "H";
                f.vestigial_mhz = 1.25;
            }
            Sys::Kp => {
                f.sys_name = "K'";
                f.sound_spacing_mhz = 6.5;
                f.video_bw_mhz = 6.0;
                f.vestigial_mhz = 1.25;
            }
            Sys::L => {
                f.sys_name = "L";
                f.sound_spacing_mhz = 6.5;
                f.video_bw_mhz = 6.0;
                f.vestigial_mhz = 1.25;
            }
        }
        if positive {
            f.white_pct = 100.0;
            f.blank_pct = 30.0;
            f.am_sound = true;
            f.pre_emph_us = 0.0;
            f.sound_dev_khz = 0.0;
            f.sound_rel_db = -10.0;
        }
        if sys == Sys::M {
            f.lines = 525;
            f.line_hz = 4.5e6 / 286.0;
            f.line_us = 1e6 / f.line_hz;
            f.half_lines = 1050;
            f.blank_end_us = 9.4;
            f.active_us = f.line_us - (f.front_porch_us + f.blank_end_us);
            f.sync_rise_us = 0.14;
            f.eq_us = 2.3;
            f.broad_us = 27.1;
            f.eq_pulses = 6;
            f.broad_pulses = 6;
            f.sync_level = -0.4;
            f.setup = 0.075;
            f.broad_start = [6, 531];
            f.pic_w = 640;
            f.pic_h = 480;
            f.field_rows = 240;
            f.first_line = [22, 285];
        }
        let line_hz = f.line_hz;
        match colour {
            Colour::Pal => {
                f.v_switch = true;
                f.burst_amp = 3.0 / 14.0;
                f.burst_cycles = 10;
                if sys == Sys::M {
                    f.fsc_hz = 909.0 / 4.0 * line_hz;
                    f.burst_start_us = 5.3;
                    f.burst_cycles = 9;
                    f.burst_amp = 0.2;
                    f.colour_name = "PAL-M";
                } else if sys == Sys::N {
                    f.fsc_hz = (917.0 / 4.0 + 1.0 / 625.0) * line_hz;
                    f.burst_cycles = 9;
                    f.colour_name = "PAL-N";
                } else {
                    f.fsc_hz = (1135.0 / 4.0 + 1.0 / 625.0) * line_hz;
                    f.colour_name = "PAL";
                }
            }
            Colour::Ntsc => {
                if sys == Sys::M {
                    f.fsc_hz = 455.0 / 2.0 * line_hz;
                    f.burst_start_us = 5.3;
                    f.burst_cycles = 9;
                    f.burst_amp = 0.2;
                    f.colour_name = "NTSC";
                } else if sys == Sys::N {
                    f.fsc_hz = (917.0 / 4.0 + 1.0 / 625.0) * line_hz;
                    f.burst_cycles = 9;
                    f.burst_amp = 3.0 / 14.0;
                    f.colour_name = "NTSC-N";
                } else {
                    f.fsc_hz = (1135.0 / 4.0 + 1.0 / 625.0) * line_hz;
                    f.burst_cycles = 10;
                    f.burst_amp = 3.0 / 14.0;
                    f.colour_name = "NTSC 4.43";
                }
            }
            Colour::Secam => {
                f.colour_name = "SECAM";
                if matches!(sys, Sys::M | Sys::N) {
                    f.video_bw_mhz = 5.0;
                }
            }
            Colour::Mono => {}
        }
        Some(f)
    }

    /// The colour encoding a system was broadcast with.
    pub fn default_colour(sys: Sys) -> Colour {
        match sys {
            Sys::M => Colour::Ntsc,
            Sys::L | Sys::Kp => Colour::Secam,
            Sys::C => Colour::Mono,
            _ => Colour::Pal,
        }
    }

    /// "PAL B/G 625/50", "NTSC M 525/59.94", ...
    pub fn name(&self) -> String {
        let rate = if self.lines == 525 { "59.94" } else { "50" };
        let raster = format!("{}/{}", self.lines, rate);
        match self.colour {
            Colour::Mono => format!("{} {} mono", self.sys_name, raster),
            _ if self.colour_name.starts_with("PAL-") || self.colour_name.starts_with("NTSC-") => {
                format!("{} {}", self.colour_name, raster)
            }
            _ => format!("{} {} {}", self.colour_name, self.sys_name, raster),
        }
    }

    /// The pulse that starts half-line `h`: 0 none, 1 line sync, 2 equalising, 3 broad.
    pub fn pulse_at(&self, h: i64) -> u8 {
        let n = self.half_lines as i64;
        let h = h.rem_euclid(n);
        for fl in 0..2 {
            let start = (self.broad_start[fl] as i64 - self.eq_pulses as i64).rem_euclid(n);
            let d = (h - start).rem_euclid(n);
            let len = 2 * self.eq_pulses as i64 + self.broad_pulses as i64;
            if d < len {
                return if d >= self.eq_pulses as i64
                    && d < (self.eq_pulses + self.broad_pulses) as i64
                {
                    3
                } else {
                    2
                };
            }
        }
        if h & 1 == 1 { 0 } else { 1 }
    }

    /// Does line `line` (1-based) carry a burst (SECAM: the lead-in)?
    pub fn burst_on_line(&self, line: u32) -> bool {
        match self.colour {
            Colour::Mono => false,
            Colour::Secam => {
                let a0 = self.first_line[0];
                let b0 = self.first_line[1];
                let n = self.field_rows as u32;
                (line >= a0 && line < a0 + n) || (line >= b0 && line < b0 + n)
            }
            _ if self.lines == 625 => {
                let i = self.sys == Sys::I;
                let (s1, e1, s2, e2) = if i {
                    (623, 6, 311, 319)
                } else {
                    (622, 5, 310, 318)
                };
                !(line >= s1 || line <= e1 || (line >= s2 && line <= e2))
            }
            _ => !(line >= 522 || line <= 7 || (260..=270).contains(&line)),
        }
    }

    /// Baseband position of the vision carrier for a channel centred at 0.
    pub fn vision_offset_hz(&self) -> f64 {
        -(self.chan_mhz / 2.0 - self.vision_off_mhz) * 1e6
    }

    pub fn field_hz(&self) -> f64 {
        2.0 * self.line_hz / self.lines as f64
    }
}

/// E'Y, E'U, E'V of R'G'B' (BT.470-6).
pub fn rgb_to_yuv(r: f32, g: f32, b: f32) -> (f32, f32, f32) {
    let y = 0.299 * r + 0.587 * g + 0.114 * b;
    (y, 0.493 * (b - y), 0.877 * (r - y))
}

pub fn yuv_to_rgb(y: f32, u: f32, v: f32) -> (f32, f32, f32) {
    let r = y + v / 0.877;
    let b = y + u / 0.493;
    let g = (y - 0.299 * r - 0.114 * b) / 0.587;
    (r, g, b)
}

/// EBU colour bars 100/0/75/0: white, yellow, cyan, green, magenta, red, blue, black.
pub const EBU_BARS: [[f32; 3]; 8] = [
    [1.0, 1.0, 1.0],
    [0.75, 0.75, 0.0],
    [0.0, 0.75, 0.75],
    [0.0, 0.75, 0.0],
    [0.75, 0.0, 0.75],
    [0.75, 0.0, 0.0],
    [0.0, 0.0, 0.75],
    [0.0, 0.0, 0.0],
];

/// The sound carrier spacings a receiver looks for, MHz.
pub const SPACINGS_MHZ: [f64; 4] = [5.5, 5.9996, 6.5, 4.5];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats() {
        let f = Format::new(Sys::G, Colour::Pal).unwrap();
        assert_eq!(f.name(), "PAL B/G 625/50");
        assert!((f.fsc_hz - 4_433_618.75).abs() < 0.01);
        assert_eq!(f.pulse_at(0), 3);
        assert_eq!(f.pulse_at(-1), 2);
        assert_eq!(f.pulse_at(20), 1);
        assert_eq!(f.pulse_at(21), 0);
        let m = Format::new(Sys::M, Colour::Ntsc).unwrap();
        assert_eq!(m.name(), "NTSC M 525/59.94");
        assert!((m.fsc_hz - 3_579_545.45).abs() < 0.01);
        assert!(Format::new(Sys::L, Colour::Ntsc).is_none());
        let (y, u, v) = rgb_to_yuv(0.75, 0.0, 0.75);
        let (r, g, b) = yuv_to_rgb(y, u, v);
        assert!((r - 0.75).abs() < 1e-5 && g.abs() < 1e-5 && (b - 0.75).abs() < 1e-5);
    }
}
