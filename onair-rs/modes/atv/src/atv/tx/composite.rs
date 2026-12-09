// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn plane(&mut self, field: usize, frame: u64) -> &[Vec<f32>; 3] {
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

    pub(super) fn cc_refill(&mut self) {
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
