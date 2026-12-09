// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl VideoDecoder {
    pub fn new(fs: f64) -> VideoDecoder {
        let fmt = Format::new(Sys::G, Colour::Mono).expect("format");
        let mut d = VideoDecoder {
            fs,
            store: SampleStore::default(),
            slow: SampleStore::default(),
            ring: vec![0.0; ((0.8e-6 * fs).round() as usize).clamp(1, 128)],
            ring_pos: 0,
            ring_sum: 0.0,
            mode: Mode::Search,
            pos: 0.0,
            period: fs / 15625.0,
            scan_from: 0,
            polarity: 1.0,
            allow_flip: true,
            fails: 0,
            tip: 0.0,
            blank: 0.0,
            thr: 0.0,
            levels_ok: false,
            fm: false,
            lines: 625,
            line_no: None,
            prev_broad: false,
            vmismatch: 0,
            lines_since_vsync: 0,
            misses: 0,
            no_field: 0,
            sync_ok_win: 0,
            sync_win: 0,
            sync_quality: 0.0,
            sys_hint: Sys::G,
            colour_mode: ColourMode::Auto,
            fmt,
            trial: 0,
            trial_lines: 0,
            trial_fails: 0,
            ntsc443: false,
            burst_lock: 0.0,
            secam_alt: 0.0,
            sec_prev_r: None,
            floc: 0.0,
            phi: 0.0,
            phi_at: 0,
            zb_prev: (0.0, 0.0),
            burst_amp: 0.0,
            palness: 0.0,
            sw: 1.0,
            sw_vote: 0.0,
            colour_on: false,
            saturation: 1.0,
            hue_deg: 0.0,
            xs: Vec::new(),
            prod: Vec::new(),
            xa: Vec::new(),
            band: Vec::new(),
            band_fc: 0.0,
            zl: Vec::new(),
            yrow: Vec::new(),
            urow: Vec::new(),
            vrow: Vec::new(),
            prev_u: Vec::new(),
            prev_v: Vec::new(),
            prev_line: 0,
            sec_other: Vec::new(),
            sec_other_is_r: None,
            frame: Vec::new(),
            rows_done: [0; 2],
            ttx: TeletextDecoder::new(0),
            captions: CaptionDecoder::new(),
            wss: None,
            wss_miss: 0,
            noise_acc: 0.0,
            noise_n: 0,
            snr_db: 0.0,
            fields: 0,
            frames: 0,
            t_sec: 0.0,
            events: VideoEvents::default(),
        };
        d.set_format(625);
        d
    }

    /// FM video (FPV): the black level follows each line (an AC coupled transmitter).
    pub fn set_fm(&mut self, on: bool) {
        self.fm = on;
    }

    /// Whether the decoder may turn the polarity round when it finds no sync.
    pub fn set_allow_flip(&mut self, on: bool) {
        self.allow_flip = on;
    }

    pub fn reset(&mut self) {
        let (fs, pol, hint, cm, sat, hue, fm, flip) = (
            self.fs,
            self.polarity,
            self.sys_hint,
            self.colour_mode,
            self.saturation,
            self.hue_deg,
            self.fm,
            self.allow_flip,
        );
        *self = VideoDecoder::new(fs);
        self.polarity = pol;
        self.sys_hint = hint;
        self.colour_mode = cm;
        self.saturation = sat;
        self.hue_deg = hue;
        self.fm = fm;
        self.allow_flip = flip;
    }

    pub(super) fn us(&self) -> f64 {
        self.fs / 1e6
    }

    /// The format in use (system from the hint and the line count, colour as found).
    pub fn format(&self) -> &Format {
        &self.fmt
    }

    /// The colour decodings tried in turn: (encoding, the other subcarrier:
    /// PAL-N on 625 lines, PAL-M on 525).
    pub(super) fn candidates(&self) -> Vec<(Colour, bool)> {
        let l525 = self.lines == 525;
        match self.colour_mode {
            ColourMode::Auto if l525 => vec![(Colour::Ntsc, false), (Colour::Pal, true)],
            ColourMode::Auto if Format::default_colour(self.sys_hint) == Colour::Secam => {
                vec![
                    (Colour::Secam, false),
                    (Colour::Pal, false),
                    (Colour::Pal, true),
                ]
            }
            ColourMode::Auto => vec![
                (Colour::Pal, false),
                (Colour::Secam, false),
                (Colour::Pal, true),
            ],
            ColourMode::Pal => vec![(Colour::Pal, l525)],
            ColourMode::Ntsc => vec![(Colour::Ntsc, false)],
            ColourMode::Secam => vec![(Colour::Secam, false)],
            ColourMode::Mono => vec![(Colour::Mono, false)],
        }
    }

    pub(super) fn set_format(&mut self, lines: u32) {
        self.lines = lines;
        let cands = self.candidates();
        let (mut colour, alt) = cands[self.trial % cands.len()];
        let sys = if lines == 525 {
            Sys::M
        } else if alt || self.sys_hint == Sys::M {
            Sys::N
        } else {
            self.sys_hint
        };
        if colour == Colour::Pal
            && !alt
            && lines == 625
            && self.ntsc443
            && self.colour_mode == ColourMode::Auto
        {
            colour = Colour::Ntsc;
        }
        let f = Format::new(sys, colour)
            .or_else(|| Format::new(sys, Colour::Mono))
            .expect("format");
        let changed =
            f.lines != self.fmt.lines || f.colour != self.fmt.colour || f.sys != self.fmt.sys;
        self.lines = f.lines;
        if f.fsc_hz > 0.0 && (f.fsc_hz - self.floc_hz()).abs() > 2e3 {
            self.floc = f.fsc_hz / self.fs;
        }
        if self.frame.len() != f.pic_w * f.pic_h * 4 {
            self.frame = vec![0u8; f.pic_w * f.pic_h * 4];
            for p in self.frame.chunks_exact_mut(4) {
                p[3] = 255;
            }
            self.rows_done = [0; 2];
        }
        if changed {
            self.burst_lock = 0.0;
            self.secam_alt = 0.0;
            self.burst_amp = 0.0;
        }
        self.fmt = f;
    }

    /// Sets the colour decoding again (after a change of the setting).
    pub fn colour_changed(&mut self) {
        self.trial = 0;
        self.trial_lines = 0;
        self.ntsc443 = false;
        let l = self.lines;
        self.set_format(l);
    }

    pub(super) fn floc_hz(&self) -> f64 {
        self.floc * self.fs
    }

    /// Feeds detected video.
    pub fn process(&mut self, v: &[f32]) {
        let pol = self.polarity;
        for &x in v {
            let x = if x.is_finite() {
                x.clamp(-1e3, 1e3)
            } else {
                0.0
            };
            let x = x * pol;
            self.store.push(x);
            self.ring_sum += (x - self.ring[self.ring_pos]) as f64;
            self.ring[self.ring_pos] = x;
            self.ring_pos = (self.ring_pos + 1) % self.ring.len();
            self.slow
                .push((self.ring_sum / self.ring.len() as f64) as f32);
        }
        self.t_sec += v.len() as f64 / self.fs;
        for _ in 0..4000 {
            match self.mode {
                Mode::Search => {
                    if !self.acquire() {
                        break;
                    }
                }
                Mode::Track => {
                    let need = self.pos + self.period + 40.0 * self.us() + 64.0;
                    if need >= self.store.end() as f64 {
                        break;
                    }
                    self.line();
                }
            }
        }
        // bounded memory
        let keep = if self.mode == Mode::Track {
            self.pos as i64 - 2 * self.period as i64
        } else {
            self.scan_from - 64
        };
        self.store.trim(keep);
        self.slow.trim(keep);
        if self.store.len() > 8 << 20 {
            self.store.keep_last(1 << 20);
            self.slow.keep_last(1 << 20);
            self.mode = Mode::Search;
            self.scan_from = self.store.base();
        }
    }

    pub fn take_events(&mut self) -> VideoEvents {
        std::mem::take(&mut self.events)
    }

    pub fn info(&self) -> VideoInfo {
        VideoInfo {
            line_locked: self.mode == Mode::Track,
            field_locked: self.line_no.is_some() && self.mode == Mode::Track,
            lines: if self.mode == Mode::Track {
                self.lines
            } else {
                0
            },
            line_hz: if self.mode == Mode::Track {
                self.fs / self.period
            } else {
                0.0
            },
            colour: self.fmt.name(),
            colour_on: self.colour_on,
            burst_level: if self.fmt.burst_amp > 0.0 {
                self.burst_amp / self.fmt.burst_amp as f32
            } else {
                0.0
            },
            snr_db: self.snr_db,
            sync_quality: self.sync_quality,
            fields: self.fields,
            frames: self.frames,
            wss: self.wss,
            ttx_packets: self.ttx.packets,
            positive: self.polarity > 0.0,
        }
    }

    // ---------------------------------------------------------------- acquisition

    pub(super) fn acquire(&mut self) -> bool {
        let p625 = self.fs / 15625.0;
        let win = (34.0 * p625) as i64;
        if self.scan_from < self.store.base() {
            self.scan_from = self.store.base();
        }
        if self.store.end() - self.scan_from < win + 16 {
            return false;
        }
        let a = self.scan_from;
        // levels from the distribution
        let sd0 = self.slow_delay() as i64;
        let mut s: Vec<f32> = (0..win)
            .step_by(7)
            .map(|i| self.slow.get(a + i + sd0))
            .collect();
        s.sort_by(|x, y| x.total_cmp(y));
        let lo = s[s.len() * 3 / 100];
        let hi = s[s.len() * 97 / 100];
        let thr = lo + 0.15 * (hi - lo);
        // falling edges and the time below
        let us = self.us();
        let mut edges = Vec::new();
        let mut i = a + 2;
        let sd = self.slow_delay() as i64;
        let sm = |k: i64| self.slow.get(k + sd);
        let mut prev = sm(a + 1);
        while i < a + win {
            let c = sm(i);
            if prev >= thr && c < thr {
                // duration below
                let mut j = i;
                while j < a + win + 16 && sm(j) < thr && j - i < (40.0 * us) as i64 {
                    j += 1;
                }
                let d = (j - i) as f64 / us;
                let fr = (prev - thr) / (prev - c).max(1e-9);
                if (3.5..6.5).contains(&d) {
                    edges.push((i - 1) as f64 + fr as f64);
                }
                i = j;
                prev = sm(i);
                continue;
            }
            prev = c;
            i += 1;
        }
        let mut best = (0usize, 0f64, 0usize);
        for (pi, &p) in [p625, self.fs / (4.5e6 / 286.0)].iter().enumerate() {
            for (k, &e0) in edges.iter().enumerate() {
                let n = edges
                    .iter()
                    .filter(|&&e| {
                        let m = (e - e0) / p;
                        (m - m.round()).abs() * p < 0.4 * us
                    })
                    .count();
                if n > best.0 {
                    best = (n, e0, pi);
                }
                let _ = k;
            }
        }
        if best.0 < 20 || hi - lo < 1e-6 {
            self.scan_from += win / 2;
            self.fails += 1;
            if self.allow_flip && self.fails.is_multiple_of(2) {
                self.flip();
            }
            return true;
        }
        let p = if best.2 == 0 {
            p625
        } else {
            self.fs / (4.5e6 / 286.0)
        };
        // refine the period with a straight line through the matching edges
        let e0 = best.1;
        let pts: Vec<(f64, f64)> = edges
            .iter()
            .filter_map(|&e| {
                let m = (e - e0) / p;
                ((m - m.round()).abs() * p < 0.4 * us).then_some((m.round(), e))
            })
            .collect();
        let n = pts.len() as f64;
        let (sx, sy) = pts
            .iter()
            .fold((0.0, 0.0), |acc, q| (acc.0 + q.0, acc.1 + q.1));
        let (mx, my) = (sx / n, sy / n);
        let (mut num, mut den) = (0.0, 0.0);
        for q in &pts {
            num += (q.0 - mx) * (q.1 - my);
            den += (q.0 - mx) * (q.0 - mx);
        }
        let period = if den > 0.0 {
            (num / den).clamp(p * 0.995, p * 1.005)
        } else {
            p
        };
        let first = pts.iter().map(|q| q.0).fold(f64::MAX, f64::min);
        self.period = period;
        self.pos = my + (first - mx) * period;
        self.tip = lo;
        self.blank = lo + 0.3 * (hi - lo);
        self.thr = 0.5 * (self.tip + self.blank);
        self.levels_ok = false;
        self.mode = Mode::Track;
        self.misses = 0;
        self.fails = 0;
        self.line_no = None;
        self.set_format(if best.2 == 0 { 625 } else { 525 });
        true
    }

    pub(super) fn flip(&mut self) {
        self.polarity = -self.polarity;
        self.store.negate();
        self.slow.negate();
        self.ring_sum = -self.ring_sum;
        for r in &mut self.ring {
            *r = -*r;
        }
    }

    /// Delay of the smoothed copy, samples.
    pub(super) fn slow_delay(&self) -> f64 {
        (self.ring.len() as f64 - 1.0) / 2.0
    }

    pub(super) fn mean(&self, from_us: f64, to_us: f64) -> f32 {
        let us = self.us();
        let a = (self.pos + from_us * us).round() as i64;
        let b = (self.pos + to_us * us).round() as i64;
        if b <= a {
            return self.store.get(a);
        }
        let mut s = 0.0;
        for k in a..b {
            s += self.store.get(k);
        }
        s / (b - a) as f32
    }
}
