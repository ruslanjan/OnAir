// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl KbdReceiver {
    pub fn new(family: Family) -> Self {
        let cfg = KbdConfig::new(family);
        let hann = (0..4096)
            .map(|k| (0.5 - 0.5 * (2.0 * PI * k as f64 / 4096.0).cos()) as f32)
            .collect();
        KbdReceiver {
            cfg,
            cfg_new: true,
            front: UsbFront::new(),
            audio: Vec::new(),
            eng: make_engine(&cfg),
            centre: cfg.centre_hz,
            samples: 0,
            win: vec![0.0; 4096],
            pow: vec![0.0; 2048],
            win_n: 0,
            evals: 0,
            cand: 0.0,
            stable: 0,
            fft: FftC::new(4096),
            fb: vec![Complex32::default(); 4096],
            hann,
            recent: String::new(),
            text: String::new(),
            chars: 0,
            last_call: String::new(),
            hell_cols: VecDeque::new(),
            hell_total: 0,
            hell_dirty: false,
            hell_emit_at: 0,
            pics: 0,
            pic_emit_at: 0,
            decodes: 0,
            level: -200.0,
        }
    }

    pub fn config(&self) -> KbdConfig {
        self.cfg
    }

    pub(super) fn build(&mut self) {
        let mut c = self.cfg;
        let nv = c.family.variants().len();
        if nv > 0 && c.variant >= nv {
            c.variant = c.family.default_variant();
        }
        self.eng = make_engine(&c);
        self.centre = c.centre_hz;
        self.eng.set_centre(self.centre);
        self.win_n = 0;
        self.evals = 0;
        self.stable = 0;
        self.cand = 0.0;
        self.recent.clear();
        self.pow.iter_mut().for_each(|v| *v = 0.0);
        self.cfg_new = false;
    }

    /// The strongest stretch of the audio spectrum as wide as the signal: its middle.
    pub(super) fn search(&mut self) {
        let bw = self.eng.bandwidth().max(60.0);
        let bin = FS / 4096.0;
        let w = ((bw / bin) as usize).max(4);
        let lo = (250.0 / bin) as usize;
        let hi = (3450.0 / bin) as usize;
        if hi - lo <= w + 4 {
            return;
        }
        let mut run: f64 = self.pow[lo..lo + w].iter().map(|&v| v as f64).sum();
        let mut sums = Vec::with_capacity(hi - lo);
        let (mut best_i, mut best) = (lo, -1.0);
        let mut i = lo;
        while i + w <= hi {
            if i > lo {
                run += self.pow[i + w - 1] as f64 - self.pow[i - 1] as f64;
            }
            sums.push(run);
            if run > best {
                best = run;
                best_i = i;
            }
            i += 1;
        }
        let m = sums.len() / 2;
        sums.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        let med = sums[m];
        if best.partial_cmp(&(med * 1.15)) != Some(std::cmp::Ordering::Greater) {
            self.stable = 0;
            return;
        }
        let c = (best_i as f64 + w as f64 / 2.0) * bin;
        if (c - self.cand).abs() < (bw / 16.0).max(8.0) {
            self.stable += 1;
        } else {
            self.cand = c;
            self.stable = 1;
        }
        if self.stable >= 3 && (self.cand - self.centre).abs() > (bw / 12.0).max(10.0) {
            self.centre = self.cand;
            self.eng.set_centre(self.centre);
            self.stable = 0;
        }
    }

    /// The text of a real signal is letters, digits, spaces and a little punctuation.
    pub(super) fn plausible(&self) -> bool {
        if self.recent.len() < 12 {
            return false;
        }
        let good = self
            .recent
            .bytes()
            .filter(|&c| c.is_ascii_alphanumeric() || b" .,\n/-?':".contains(&c))
            .count();
        good * 10 >= self.recent.len() * 9
    }

    pub(super) fn feed_audio(&mut self, x: &[f32], out: &mut RxOutput) {
        if self.cfg_new {
            self.build();
        }
        let hell_fam = self.cfg.family == Family::Hell;
        self.samples += x.len() as u64;
        let mut i = 0;
        while i < x.len() {
            let m = (x.len() - i).min(4096 - self.win_n);
            self.win[self.win_n..self.win_n + m].copy_from_slice(&x[i..i + m]);
            self.win_n += m;
            i += m;
            if self.win_n == 4096 {
                self.win_n = 0;
                for k in 0..4096 {
                    self.fb[k] = Complex32::new(self.win[k] * self.hann[k], 0.0);
                }
                self.fft.forward(&mut self.fb);
                for k in 0..2048 {
                    let p = self.fb[k].norm_sqr();
                    let p = if p.is_finite() { p } else { 0.0 };
                    self.pow[k] += (p - self.pow[k]) * 0.15;
                }
                let st = self.eng.st_ref();
                let hold = st.busy || (st.locked && (hell_fam || self.plausible()));
                if self.cfg.auto_centre && !hold {
                    self.evals += 1;
                    if self.evals >= 2 {
                        self.evals = 0;
                        self.search();
                    }
                }
            }
        }
        self.eng.feed(x);
        let fam = self.cfg.family;
        let st = self.eng.st();
        // pictures
        if st.pic_dirty || st.pic_done {
            let done = st.pic_done;
            st.pic_dirty = false;
            st.pic_done = false;
            if let Some(p) = st.pic.as_ref() {
                if done {
                    self.pics += 1;
                }
                if done || self.samples >= self.pic_emit_at {
                    self.pic_emit_at = self.samples + FS as u64 / 2;
                    out.images.push(pic_image(p, self.pics + u64::from(!done)));
                    if done {
                        self.decodes += 1;
                        out.decodes.push(
                            Decode::new(
                                fam.id(),
                                format!(
                                    "picture {}x{} {}",
                                    p.width,
                                    p.height,
                                    if p.colour { "colour" } else { "grey" }
                                ),
                            )
                            .field("width", p.width)
                            .field("height", p.height),
                        );
                    }
                }
            }
        }
        let add = std::mem::take(&mut st.out);
        let cols = std::mem::take(&mut st.hell);
        if !add.is_empty() {
            let mut s = String::new();
            for &c in &add {
                if c == 8 {
                    self.text.pop();
                    continue;
                }
                let ch = c as char;
                self.text.push(ch);
                s.push(ch);
            }
            self.chars += add.len() as u64;
            self.recent.push_str(&s);
            keep_tail(&mut self.recent, 40);
            keep_tail(&mut self.text, 8000);
            let tail_start = self.text.len().saturating_sub(160);
            let mut ts = tail_start;
            while !self.text.is_char_boundary(ts) {
                ts += 1;
            }
            let call = find_callsign(&self.text[ts..]);
            if !call.is_empty() && call != self.last_call {
                self.last_call = call.clone();
                self.decodes += 1;
                out.decodes.push(
                    Decode::new(fam.id(), format!("callsign {call}")).field("callsign", call),
                );
            }
            if !s.is_empty() {
                out.text.push(TextOut {
                    channel: "rx".into(),
                    text: s,
                });
            }
        }
        if !cols.is_empty() {
            self.hell_cols.extend(cols.iter());
            self.hell_total += (cols.len() / HELL_ROWS) as u64;
            let cap = HELL_LINE_COLS * HELL_LINES * HELL_ROWS;
            while self.hell_cols.len() > cap {
                for _ in 0..HELL_LINE_COLS * HELL_ROWS {
                    self.hell_cols.pop_front();
                }
            }
            self.hell_dirty = true;
        }
        if self.hell_dirty && self.samples >= self.hell_emit_at {
            self.hell_dirty = false;
            self.hell_emit_at = self.samples + FS as u64 / 2;
            out.images.push(self.hell_image());
        }
    }

    /// The Hell columns as lines of 300 columns, 16 pixel rows per line (14 + 2 blank), oldest line on top.
    pub(super) fn hell_image(&self) -> ImageOut {
        let ncols = self.hell_cols.len() / HELL_ROWS;
        let first_line = ((self.hell_total - ncols as u64) / HELL_LINE_COLS as u64) as usize;
        let lines = (self.hell_total as usize).div_ceil(HELL_LINE_COLS).max(1) - first_line;
        let lines = lines.clamp(1, HELL_LINES + 1);
        let (w, h) = (HELL_LINE_COLS, lines * (HELL_ROWS + 2));
        let mut rgba = vec![255u8; w * h * 4];
        let start_col = self.hell_total - ncols as u64;
        for c in 0..ncols {
            let abs = start_col + c as u64;
            let line = (abs / HELL_LINE_COLS as u64) as usize;
            if line < first_line || line - first_line >= lines {
                continue;
            }
            let x = (abs % HELL_LINE_COLS as u64) as usize;
            for r in 0..HELL_ROWS {
                let v = 255 - self.hell_cols[c * HELL_ROWS + r];
                let y = (line - first_line) * (HELL_ROWS + 2) + 1 + r;
                let p = (y * w + x) * 4;
                rgba[p..p + 3].copy_from_slice(&[v, v, v]);
            }
        }
        ImageOut {
            key: "hell".into(),
            title: format!("Hellschreiber ({})", HELL_NAMES[self.cfg.variant.min(6)]),
            width: w as u32,
            height: h as u32,
            rgba,
            partial: true,
        }
    }

    pub fn text(&self) -> &str {
        &self.text
    }
}

pub(super) fn pic_image(p: &KbdPicture, n: u64) -> ImageOut {
    let mut rgba = Vec::with_capacity(p.width * p.height * 4);
    for px in p.rgb.chunks_exact(3) {
        rgba.extend_from_slice(&[px[0], px[1], px[2], 255]);
    }
    ImageOut {
        key: format!("mfsk-pic-{n}"),
        title: format!("MFSK picture {} ({}x{})", n, p.width, p.height),
        width: p.width as u32,
        height: p.height as u32,
        rgba,
        partial: !p.done,
    }
}

impl Receiver for KbdReceiver {
    fn mode(&self) -> ModeId {
        self.cfg.family.id()
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut audio = std::mem::take(&mut self.audio);
        audio.clear();
        self.front.process(iq, &mut audio);
        self.level = self.front.level_peek();
        // the engines work in pieces of at most 4096 samples
        for chunk in audio.chunks(4096) {
            self.feed_audio(chunk, out);
        }
        self.audio = audio;
    }
    fn status(&self) -> RxStatus {
        let st = self.eng.st_ref();
        RxStatus {
            locked: st.locked,
            level_db: self.level,
            snr_db: Some(st.snr_db),
            text: format!(
                "{} at {:.0} Hz{}, {} chars{}",
                self.cfg.family.name(),
                self.centre,
                if st.offset_hz != 0.0 {
                    format!(" ({:+.1} Hz)", st.offset_hz)
                } else {
                    String::new()
                },
                self.chars,
                if self.last_call.is_empty() {
                    String::new()
                } else {
                    format!(", last callsign {}", self.last_call)
                }
            ),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.front.reset();
        self.cfg_new = true;
    }
    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        match self.cfg.family {
            Family::Olivia | Family::Contestia => {
                v.push(Param::choice(
                    "tones",
                    "Tones",
                    &self.cfg.tones.to_string(),
                    &TONES_LIST,
                ));
                v.push(Param::choice(
                    "bandwidth",
                    "Bandwidth (Hz)",
                    &self.cfg.bandwidth.to_string(),
                    &BW_LIST,
                ));
            }
            f => v.push(Param::choice(
                "variant",
                "Mode",
                f.variants()[self.cfg.variant.min(f.variants().len() - 1)],
                f.variants(),
            )),
        }
        v.push(Param::float(
            "centre",
            "Centre (Hz)",
            self.cfg.centre_hz,
            300.0,
            3400.0,
        ));
        v.push(Param::bool(
            "auto_centre",
            "Find the signal",
            self.cfg.auto_centre,
        ));
        v
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Format(format!("\"{value}\" for {key}"));
        let fam = self.cfg.family;
        match key {
            "tones" if matches!(fam, Family::Olivia | Family::Contestia) => {
                if !TONES_LIST.contains(&value) {
                    return Err(bad());
                }
                self.cfg.tones = value.parse().map_err(|_| bad())?;
            }
            "bandwidth" if matches!(fam, Family::Olivia | Family::Contestia) => {
                if !BW_LIST.contains(&value) {
                    return Err(bad());
                }
                self.cfg.bandwidth = value.parse().map_err(|_| bad())?;
            }
            "variant" if !fam.variants().is_empty() => {
                self.cfg.variant = fam
                    .variants()
                    .iter()
                    .position(|v| *v == value)
                    .ok_or_else(bad)?;
            }
            "centre" => {
                let f: f64 = value.trim().parse().map_err(|_| bad())?;
                if !(300.0..=3400.0).contains(&f) {
                    return Err(bad());
                }
                self.cfg.centre_hz = f;
            }
            "auto_centre" => self.cfg.auto_centre = value.parse().map_err(|_| bad())?,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        self.cfg_new = true;
        Ok(())
    }
}
