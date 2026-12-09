// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AtvRx {
    pub fn new(id: ModeId, fs: f64) -> AtvRx {
        let sys = Sys::G;
        let fmt = Format::new(sys, Colour::Pal).expect("format");
        let mut r = AtvRx {
            id,
            fs,
            sys_set: None,
            sys,
            fmt: fmt.clone(),
            found: None,
            search: Search::default(),
            searching: true,
            lost_time: 0.0,
            nco: num_complex::Complex::new(1.0, 0.0),
            step: num_complex::Complex::new(1.0, 0.0),
            w: 0.0,
            w0: 0.0,
            acc: Complex32::new(0.0, 0.0),
            acc_n: 0,
            renorm: 0,
            lock_err: 1.0,
            nyq: Nyquist::new(fs, 0.75e6, 5e6, None),
            y: Vec::new(),
            v: Vec::new(),
            scratch: Vec::new(),
            video: VideoDecoder::new(fs),
            fm: FmChain::new(fs, 5.5e6),
            a2: A2Rx::new(fs, 5.5e6),
            nicam: NicamRx::new(fs, NICAM_SPACING_MHZ * 1e6, false),
            a1: Vec::new(),
            l: Vec::new(),
            r: Vec::new(),
            nl: Vec::new(),
            nr: Vec::new(),
            sound_pick: SoundPick::Auto,
            dual: 0,
            sound_now: "",
            frame_n: 0,
            every: 3,
            ttx_seen: BTreeMap::new(),
            caption: String::new(),
            wss: None,
            level_db: -120.0,
            table_t: 0.0,
            t: 0.0,
            decodes: 0,
        };
        r.apply_system(sys, None);
        r
    }

    /// Sets the system (the vision and sound chains follow).
    pub(super) fn apply_system(&mut self, sys: Sys, spacing: Option<f64>) {
        self.sys = sys;
        let colour = Format::default_colour(sys);
        self.fmt = Format::new(sys, colour)
            .or_else(|| Format::new(sys, Colour::Mono))
            .expect("format");
        let f = &self.fmt;
        let trap = (f.sound_spacing_mhz * 1e6 < self.fs / 2.0).then_some(f.sound_spacing_mhz * 1e6);
        self.nyq = Nyquist::new(self.fs, f.vestigial_mhz * 1e6, f.video_bw_mhz * 1e6, trap);
        self.video.sys_hint = sys;
        self.video.polarity = if f.positive { 1.0 } else { -1.0 };
        self.video
            .set_allow_flip(self.sys_set.is_none() && spacing == Some(6.5));
        let sp = f.sound_spacing_mhz * 1e6;
        self.fm.set_carrier(sp);
        self.fm
            .set_system(f.sound_dev_khz, f.pre_emph_us, f.am_sound);
        self.fm.reset();
        self.a2.set_carrier1(sp);
        self.a2.reset();
        let wide = sys == Sys::I;
        let ns = if wide {
            NICAM_SPACING_I_MHZ
        } else {
            NICAM_SPACING_MHZ
        } * 1e6;
        self.nicam.set_carrier(ns, wide);
        self.nicam.reset();
    }

    /// Changes the system without touching the picture chain (it found the
    /// polarity itself).
    pub(super) fn switch_sound_system(&mut self, sys: Sys) {
        self.sys = sys;
        let colour = Format::default_colour(sys);
        self.fmt = Format::new(sys, colour)
            .or_else(|| Format::new(sys, Colour::Mono))
            .expect("format");
        self.video.sys_hint = sys;
        let f = &self.fmt;
        self.fm
            .set_system(f.sound_dev_khz, f.pre_emph_us, f.am_sound);
        self.fm.reset();
        self.a2.reset();
        self.nicam.reset();
    }

    pub(super) fn start_search(&mut self) {
        self.searching = true;
        self.search = Search::default();
        self.found = None;
        self.lost_time = 0.0;
    }

    pub(super) fn found(&mut self, f: Found) {
        // the system: set, or from the sound spacing
        let sys = match (self.sys_set, f.spacing_mhz) {
            (Some(s), _) => s,
            (None, Some(sp)) if (sp - 4.5).abs() < 0.01 => Sys::M,
            (None, Some(sp)) if (sp - 6.0).abs() < 0.01 => Sys::I,
            (None, Some(sp)) if (sp - 6.5).abs() < 0.01 => Sys::DK,
            (None, _) => Sys::G,
        };
        self.apply_system(sys, f.spacing_mhz);
        self.w0 = 2.0 * PI * f.vision_hz / self.fs;
        self.w = self.w0;
        self.step = num_complex::Complex::from_polar(1.0, -self.w);
        self.found = Some(f);
        self.searching = false;
        self.lost_time = 0.0;
        self.lock_err = 1.0;
        self.nyq.reset();
        self.video.reset();
        self.video.polarity = if self.fmt.positive { 1.0 } else { -1.0 };
    }

    /// The vision carrier to 0 Hz with the carrier loop.
    pub(super) fn mix(&mut self, x: &[Complex32]) {
        self.y.clear();
        let blk = 256usize;
        for &z in x {
            let m = Complex32::new(self.nco.re as f32, self.nco.im as f32);
            let y = z * m;
            self.y.push(y);
            self.nco *= self.step;
            self.acc += y;
            self.acc_n += 1;
            if self.acc_n == blk {
                let a = self.acc;
                let e = if a.norm_sqr() > 0.0 {
                    a.im.atan2(a.re) as f64
                } else {
                    0.0
                };
                // phase step and frequency
                let kp = 0.2;
                let ki = 0.004;
                self.w += ki * e / blk as f64;
                let lim = 2.0 * PI * 30e3 / self.fs;
                self.w = self.w.clamp(self.w0 - lim, self.w0 + lim);
                self.nco *= num_complex::Complex::from_polar(1.0, -kp * e);
                self.step = num_complex::Complex::from_polar(1.0, -self.w);
                self.lock_err += 0.02 * ((e.abs() as f32) - self.lock_err);
                self.acc = Complex32::new(0.0, 0.0);
                self.acc_n = 0;
                self.renorm += 1;
                if self.renorm >= 16 {
                    self.nco /= self.nco.norm().max(1e-12);
                    self.renorm = 0;
                }
            }
        }
    }

    pub(super) fn sound(&mut self, out: &mut RxOutput) {
        self.a1.clear();
        let y = std::mem::take(&mut self.y);
        self.fm.process(&y, &mut self.a1);
        self.l.clear();
        self.r.clear();
        let fm_ok = self.fm.level_db > -90.0;
        let a2_on = !self.fmt.am_sound
            && self.sound_pick != SoundPick::Mono
            && self.sound_pick != SoundPick::Nicam;
        if a2_on {
            self.a2
                .process(&y, &self.a1, self.dual, &mut self.l, &mut self.r);
        }
        self.nl.clear();
        self.nr.clear();
        let nicam_on = self.sound_pick != SoundPick::Mono && self.sound_pick != SoundPick::A2;
        if nicam_on {
            self.nicam
                .process(&y, self.dual, &mut self.nl, &mut self.nr);
        }
        self.y = y;
        let (l, r, what): (&[f32], &[f32], &'static str) = if nicam_on && self.nicam.audio_valid() {
            (
                &self.nl,
                &self.nr,
                if self.nicam.st.mode == 0 {
                    "NICAM stereo"
                } else {
                    "NICAM"
                },
            )
        } else if a2_on && self.a2.carrier2 && self.a2.mode >= 0 && !self.l.is_empty() {
            (
                &self.l,
                &self.r,
                ["A2 mono", "A2 stereo", "A2 dual"][self.a2.mode.clamp(0, 2) as usize],
            )
        } else if fm_ok {
            (
                &self.a1,
                &self.a1,
                if self.fmt.am_sound {
                    "AM mono"
                } else {
                    "FM mono"
                },
            )
        } else {
            (&[], &[], "")
        };
        self.sound_now = what;
        let n = l.len().min(r.len());
        if n > 0 {
            let mut s = Vec::with_capacity(2 * n);
            for i in 0..n {
                s.push(l[i].clamp(-1.0, 1.0));
                s.push(r[i].clamp(-1.0, 1.0));
            }
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 2,
                samples: s,
            });
        }
    }

    pub(super) fn outputs(&mut self, out: &mut RxOutput) {
        let ev = self.video.take_events();
        let info = self.video.info();
        if self.sys_set.is_none() && info.field_locked {
            // 6.5 MHz sound: D/K (negative) or L (positive, AM sound)
            let sp = self.found.and_then(|f| f.spacing_mhz);
            if sp == Some(6.5) && info.positive != self.fmt.positive {
                let s = if info.positive { Sys::L } else { Sys::DK };
                self.switch_sound_system(s);
            }
        }
        for (rgba, w, h) in ev.frames {
            self.frame_n += 1;
            if !self.frame_n.is_multiple_of(self.every) {
                continue;
            }
            let aspect = match self.wss {
                Some(a) if matches!(a & 7, 1 | 2 | 4 | 7) => 16.0 / 9.0,
                _ => 4.0 / 3.0,
            };
            out.images
                .push(picture("video", &info.colour, w, h, &rgba, 960, aspect));
        }
        if let Some(a) = ev.wss {
            self.wss = Some(a);
            self.decodes += 1;
            out.decodes.push(
                Decode::new(
                    self.id,
                    format!("WSS: {}", super::super::vbi::wss_aspect_name(a)),
                )
                .field("aspect", super::super::vbi::wss_aspect_name(a))
                .field("bits", format!("{a:04b}")),
            );
        }
        // teletext pages
        for p in self.video.ttx.pages() {
            if let Some(pg) = self.video.ttx.page(p, None) {
                if !pg.complete {
                    continue;
                }
                let seen = self.ttx_seen.get(&p).copied();
                if seen != Some(pg.version) {
                    if self.ttx_seen.len() < 2000 {
                        self.ttx_seen.insert(p, pg.version);
                    }
                    let text = pg.text();
                    if seen.is_none() {
                        self.decodes += 1;
                        let title = text.lines().next().unwrap_or("").trim().to_owned();
                        out.decodes.push(
                            Decode::new(self.id, format!("Teletext P{p}: {title}"))
                                .field("page", p.to_string())
                                .field("subcode", pg.subcode),
                        );
                    }
                    out.text.push(TextOut {
                        channel: format!("teletext P{p}"),
                        text,
                    });
                }
            }
        }
        // captions
        if !ev.caption_pairs.is_empty() {
            let c = self.video.captions.at(self.video.t_sec);
            if c != self.caption {
                if !c.trim().is_empty() {
                    self.decodes += 1;
                    out.decodes.push(Decode::new(
                        self.id,
                        format!("Caption: {}", c.replace('\n', " / ")),
                    ));
                    out.text.push(TextOut {
                        channel: "captions".into(),
                        text: format!("{c}\n"),
                    });
                }
                self.caption = c;
            }
        }
        if self.t - self.table_t > 1.0 {
            self.table_t = self.t;
            let ns = &self.nicam.st;
            let mut rows = vec![
                vec!["System".into(), info.colour.clone()],
                vec![
                    "Line lock".into(),
                    format!(
                        "{} ({:.0} % of syncs)",
                        info.line_locked,
                        info.sync_quality * 100.0
                    ),
                ],
                vec!["Line rate".into(), format!("{:.2} Hz", info.line_hz)],
                vec!["Video SNR".into(), format!("{:.1} dB", info.snr_db)],
                vec![
                    "Colour".into(),
                    format!("{} (burst {:.2})", info.colour_on, info.burst_level),
                ],
                vec![
                    "Modulation".into(),
                    if info.positive {
                        "positive"
                    } else {
                        "negative"
                    }
                    .into(),
                ],
                vec!["Sound".into(), self.sound_now.into()],
                vec![
                    "Sound carrier".into(),
                    format!("{:.1} dBFS", self.fm.level_db),
                ],
                vec![
                    "NICAM".into(),
                    format!(
                        "lock {} mode {} frames {} parity errors {}",
                        ns.locked, ns.mode, ns.frames, ns.parity_bad
                    ),
                ],
                vec![
                    "A2".into(),
                    format!(
                        "carrier {} mode {} pilot {:.1} dB",
                        self.a2.carrier2, self.a2.mode, self.a2.pilot_db
                    ),
                ],
                vec!["Teletext packets".into(), info.ttx_packets.to_string()],
            ];
            if let Some(f) = self.found {
                rows.push(vec![
                    "Vision carrier".into(),
                    format!(
                        "{:+.1} kHz (expected {:+.1} kHz)",
                        (f.vision_hz + (self.w - self.w0) * self.fs / (2.0 * PI)) / 1e3,
                        self.fmt.vision_offset_hz() / 1e3
                    ),
                ]);
            }
            out.tables.push(TableOut {
                key: "atv".into(),
                title: "Analog TV".into(),
                columns: vec!["Item".into(), "Value".into()],
                rows,
            });
        }
    }

    pub(super) fn spacings(&self) -> Vec<f64> {
        match self.sys_set {
            Some(s) => vec![Format::new(s, Colour::Mono).map_or(5.5, |f| f.sound_spacing_mhz)],
            None => SPACINGS_MHZ.to_vec(),
        }
    }
}
