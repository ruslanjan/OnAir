// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Parts adapted from museld, GPL-3.0-or-later, Copyright 2024-2026 Staffan Ulfberg
// (diamond interpolation filter, luma placement).

use super::*;

impl Sync {
    pub fn new(fs: f64) -> Sync {
        let t = fs / PIXEL_HZ;
        let l = W as f64 * t;
        Sync {
            t,
            l,
            buf: SampleStore::default(),
            out: Vec::new(),
            st: SyncStats {
                period_ratio: 1.0,
                ..Default::default()
            },
            track: false,
            search_start: 0.0,
            ph: 0.0,
            p: l,
            misses: 0,
            prev_sign: 0,
            prev_strong: false,
            bad_rate: 0.0,
            row: None,
            pend: None,
            active: false,
            rows_done: 0,
            fr: Vec::new(),
            keep_every: 1,
            seen: 0,
            keep: true,
        }
    }

    pub(super) fn get(&self, p: f64) -> f32 {
        self.buf.at(p)
    }

    /// Mean of columns 7..9 minus mean of columns 1..3 around a crossing at t.
    pub(super) fn detector(&self, t: f64) -> f32 {
        let mut s = 0.0;
        for o in 2..=4 {
            s += self.get(t + o as f64 * self.t) - self.get(t - o as f64 * self.t);
        }
        s / 3.0
    }

    pub(super) fn trim(&mut self, keep_from: f64) {
        let cut = ((keep_from.floor() as i64) - 4).min(self.buf.end() - 8);
        self.buf.trim(cut);
    }

    pub(super) fn refine(&self, t: f64) -> f64 {
        let tt = self.t;
        let hi = (self.get(t + 3.0 * tt) + self.get(t + 2.0 * tt) + self.get(t + 4.0 * tt)) / 3.0;
        let lo = (self.get(t - 3.0 * tt) + self.get(t - 2.0 * tt) + self.get(t - 4.0 * tt)) / 3.0;
        let mid = 0.5 * (hi + lo);
        let mut x = t;
        for _ in 0..3 {
            let v = self.get(x) - mid;
            let sl = (self.get(x + 0.5 * tt) - self.get(x - 0.5 * tt)) / tt as f32;
            if sl.abs() < 1e-3 || !sl.is_finite() {
                break;
            }
            x -= (v / sl) as f64;
            if !x.is_finite() || (x - t).abs() > 1.5 * tt {
                return t;
            }
        }
        x
    }

    /// Strongest edge within +-1.5 pixels of pred.
    pub(super) fn measure(&self, pred: f64) -> Option<(f64, f32)> {
        let tt = self.t;
        let (mut bt, mut bd) = (pred, 0f32);
        let mut x = pred - 1.5 * tt;
        while x <= pred + 1.5 * tt {
            let v = self.detector(x);
            if v.abs() > bd.abs() {
                bd = v;
                bt = x;
            }
            x += 0.25 * tt;
        }
        if bd.abs() < MIN_D || !bd.is_finite() {
            return None;
        }
        let a = self.detector(bt - 0.5 * tt).abs();
        let b = bd.abs();
        let c = self.detector(bt + 0.5 * tt).abs();
        let den = a - 2.0 * b + c;
        if den < -1e-3 {
            bt += 0.5 * tt * (0.5 * (a - c) / den).clamp(-1.0, 1.0) as f64;
        }
        Some((self.refine(bt), bd))
    }

    pub(super) fn acquire(&mut self) -> bool {
        let (l, tt) = (self.l, self.t);
        if self.search_start < self.buf.base() as f64 + 14.0 * tt {
            self.search_start = self.buf.base() as f64 + 14.0 * tt;
        }
        let need = self.search_start + (CHAIN + 1) as f64 * l + 12.0 * tt;
        if (self.buf.end() as f64) < need {
            return false;
        }
        let (mut best, mut bn, mut min_d) = (0f32, self.search_start, 0f32);
        let mut n = self.search_start;
        while n < self.search_start + l {
            let (mut sum, mut mn) = (0f32, f32::MAX);
            for k in 0..CHAIN {
                let v = self.detector(n + k as f64 * l);
                sum += if k & 1 == 1 { -v } else { v };
                mn = mn.min(v.abs());
            }
            let sc = sum.abs() / CHAIN as f32;
            if sc > best {
                best = sc;
                bn = n;
                min_d = mn;
            }
            n += 1.0;
        }
        if best < 0.6 * SYNC_AMP || min_d < MIN_D {
            self.search_start += l;
            self.trim(self.search_start);
            return true;
        }
        let t0 = self.refine(bn);
        self.track = true;
        self.ph = t0 - l;
        self.p = l;
        self.misses = 0;
        self.row = None;
        self.prev_sign = 0;
        self.prev_strong = false;
        self.bad_rate = 0.0;
        self.pend = None;
        self.active = false;
        self.st.locked = true;
        self.st.locks += 1;
        true
    }

    pub(super) fn finish_frame(&mut self) {
        let mut f = SyncFrame {
            levels: std::mem::take(&mut self.fr),
            gain: 1.0,
            picture: self.keep,
            ..Default::default()
        };
        let lv = &f.levels;
        let mean = |r: usize, c0: usize, c1: usize| -> f64 {
            lv[r * W + c0..=r * W + c1]
                .iter()
                .map(|&v| v as f64)
                .sum::<f64>()
                / (c1 - c0 + 1) as f64
        };
        let (m0, m1) = (mean(0, 19, 258), mean(1, 19, 258));
        let m2 = 0.5 * (mean(562, 127, 382) + mean(1124, 127, 382));
        let mx = [m1, m2, m0];
        let ty = [16.0, 128.0, 239.0];
        let (mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0);
        for i in 0..3 {
            sx += mx[i];
            sy += ty[i];
            sxx += mx[i] * mx[i];
            sxy += mx[i] * ty[i];
        }
        let den = 3.0 * sxx - sx * sx;
        let var = |r: usize, m: f64| -> f64 {
            lv[r * W + 19..=r * W + 258]
                .iter()
                .map(|&v| (v as f64 - m).powi(2))
                .sum::<f64>()
                / 240.0
        };
        let raw_noise = (0.5 * (var(0, m0) + var(1, m1))).sqrt();
        if m0 - m1 > 60.0 && den > 1.0 {
            f.gain = ((3.0 * sxy - sx * sy) / den) as f32;
            f.offset = ((sy - f.gain as f64 * sx) / 3.0) as f32;
            f.levels_ok = true;
            let (g, o) = (f.gain, f.offset);
            f.levels.iter_mut().for_each(|v| *v = g * *v + o);
        }
        f.noise = (raw_noise * f.gain as f64) as f32;
        let mean2 =
            |lv: &[f32], r: usize| lv[r * W + 312..=r * W + 477].iter().sum::<f32>() / 166.0;
        f.pulse_ok = mean2(&f.levels, 0) - mean2(&f.levels, 1) > 100.0;
        for fld in 0..2 {
            let row = |i: usize| {
                &f.levels[(CTRL_ROW0[fld] + i) * W + CTRL_COL0
                    ..(CTRL_ROW0[fld] + i) * W + CTRL_COL0 + 80]
            };
            let rows = [row(0), row(1), row(2), row(3), row(4)];
            f.ctrl[fld] = control_from_bits(&control_decode_bits(rows));
        }
        self.st.frames += 1;
        if self.out.len() < 4 {
            self.out.push(f);
        }
    }

    pub(super) fn store_line(&mut self, p0: f64, p1: f64, r: Option<usize>) {
        let Some(r) = r else { return };
        if r == 0 {
            self.active = true;
            self.rows_done = 0;
            self.seen += 1;
            self.keep = self.seen % self.keep_every.max(1) == 1 % self.keep_every.max(1);
            self.fr.clear();
            self.fr.resize(H * W, 128.0);
        }
        if !self.active || r != self.rows_done {
            self.active = false;
            return;
        }
        // rows of a skipped frame are only counted (the reference and control rows still fill)
        let needed = self.keep
            || r < 2
            || r == 562
            || r == 1124
            || (CTRL_ROW0[0]..CTRL_ROW0[0] + 5).contains(&r)
            || r >= CTRL_ROW0[1];
        if needed {
            let step = (p1 - p0) / W as f64;
            for j in 0..W {
                let v = self.get(p0 + (j as f64 - 5.0) * step);
                self.fr[r * W + j] = v;
            }
        }
        self.rows_done += 1;
        if r == H - 1 {
            self.finish_frame();
            self.active = false;
        }
    }

    pub(super) fn track_line(&mut self) -> bool {
        let pred = self.ph + self.p;
        if (self.buf.end() as f64) < pred + self.p + 12.0 * self.t {
            return false;
        }
        let m = self.measure(pred);
        let sign;
        match m {
            Some((t, d)) => {
                let e = t - pred;
                self.ph = pred + ALPHA * e;
                self.p = (self.p + BETA * e).clamp(self.l * 0.998, self.l * 1.002);
                self.misses = 0;
                sign = if d > 0.0 { 1 } else { -1 };
            }
            None => {
                self.ph = pred;
                self.misses += 1;
                sign = -self.prev_sign;
            }
        }
        let strong = m.is_some_and(|(_, d)| d.abs() > STRONG_D);
        let mut bad = m.is_none();
        // frame anchor: the only equal-polarity pair is rows 1 and 2
        if self.prev_sign != 0 && sign == self.prev_sign && strong && self.prev_strong {
            if let Some(r) = self.row
                && (r + 1) % H != 2
            {
                self.st.reanchors += 1;
                bad = true;
                self.active = false;
                if let Some(p) = self.pend.as_mut() {
                    p.1 = Some(1);
                }
            }
            self.row = Some(2);
        } else if let Some(r) = self.row {
            self.row = Some((r + 1) % H);
        }
        if let Some((pp, pr)) = self.pend {
            self.store_line(pp, self.ph, pr);
        }
        self.pend = Some((self.ph, self.row));
        self.prev_sign = sign;
        self.prev_strong = strong;
        self.st.lines += 1;
        if m.is_none() {
            self.st.missed += 1;
        }
        self.st.period_ratio = self.p / self.l;
        self.trim(self.ph - 8.0 * self.t);
        // a false lock (on noise, or on the wrong edge) misses or re-anchors often
        self.bad_rate += (if bad { 1.0 } else { 0.0 } - self.bad_rate) / 64.0;
        if self.misses > MAX_MISS || self.bad_rate > 0.3 {
            self.track = false;
            self.st.locked = false;
            self.search_start = self.ph;
            self.active = false;
            self.pend = None;
        }
        true
    }

    pub fn process(&mut self, x: &[f32]) {
        self.buf.push_slice(x);
        loop {
            let go = if self.track {
                self.track_line()
            } else {
                self.acquire()
            };
            if !go {
                break;
            }
        }
        // bounded: never hold more than a few frames of samples
        if self.buf.len() > 1 << 23 {
            self.buf.keep_last(1 << 22);
            if !self.track {
                self.search_start = self.buf.base() as f64;
            }
        }
    }

    pub fn take(&mut self) -> Vec<SyncFrame> {
        std::mem::take(&mut self.out)
    }
}

/// Levelled frame -> RGBA OUT_W x OUT_H.
pub fn decode_picture(levels: &[f32], ctrl: &[Control; 2]) -> Vec<u8> {
    if levels.len() < H * W {
        return Vec::new();
    }
    let mut rx = vec![0f32; H * W];
    emulate_rx(levels, &mut rx);
    let n = OUT_W * OUT_H;
    let (mut yp, mut pb, mut pr) = (vec![0f32; n], vec![0f32; n], vec![0f32; n]);
    let taps = diamond();
    let pw = 2 * LUMA_W;
    let mut pl = vec![128f32; FIELD_ROWS * pw];
    let mut ch = vec![0f32; FIELD_ROWS * CHROMA_W];
    for f in 0..2 {
        let fp_y = (ctrl[f].field_phase_y.unwrap_or(f as u8) & 1) as usize;
        let fp_c = (ctrl[f].frame_phase_c.unwrap_or(0) & 1) as usize;
        pl.iter_mut().for_each(|v| *v = 128.0);
        for r in 0..FIELD_ROWS {
            let par = (fp_y + r + 1) & 1;
            let s = &rx
                [(LUMA_ROW0[f] + r) * W + LUMA_COL0..(LUMA_ROW0[f] + r) * W + LUMA_COL0 + LUMA_W];
            for (c, &v) in s.iter().enumerate() {
                pl[r * pw + 2 * c + par] = v;
            }
        }
        let mut fl = pl.clone();
        for r in 0..FIELD_ROWS {
            let mut x = (fp_y + r) & 1;
            while x < pw {
                let mut s = 0.0;
                for t in &taps {
                    s += t.w
                        * pl[refl(r as isize + t.dy, FIELD_ROWS) * pw
                            + refl(x as isize + t.dx, pw)];
                }
                fl[r * pw + x] = s;
                x += 2;
            }
        }
        for r in 0..FIELD_ROWS {
            let o = &mut yp[(2 * r + f) * OUT_W..(2 * r + f + 1) * OUT_W];
            let row = &fl[r * pw..(r + 1) * pw];
            for (xx, v) in o.iter_mut().enumerate() {
                *v = (cubic(row, xx as f64 * 2.0 / 3.0) - 16.0) / 223.0;
            }
        }
        for r in 0..FIELD_ROWS {
            let s = &rx[(CHROMA_ROW0[f] + r) * W + CHROMA_COL0..];
            for j in 0..CHROMA_W {
                ch[r * CHROMA_W + j] = (s[j] - 128.0) / 222.0;
            }
        }
        let mut line = [0f32; CHROMA_W];
        for r in 0..FIELD_ROWS {
            let own_pr = (r + fp_c) & 1 == 0;
            for want_pr in [true, false] {
                if own_pr == want_pr {
                    line.copy_from_slice(&ch[r * CHROMA_W..(r + 1) * CHROMA_W]);
                } else {
                    let a = if r > 0 { r - 1 } else { r + 1 };
                    let b = if r + 1 < FIELD_ROWS { r + 1 } else { r - 1 };
                    for j in 0..CHROMA_W {
                        line[j] = 0.5 * (ch[a * CHROMA_W + j] + ch[b * CHROMA_W + j]);
                    }
                }
                let o = if want_pr { &mut pr } else { &mut pb };
                let o = &mut o[(2 * r + f) * OUT_W..(2 * r + f + 1) * OUT_W];
                for (xx, v) in o.iter_mut().enumerate() {
                    let p = ((xx as f64 + 0.5) * CHROMA_W as f64 / OUT_W as f64 - 0.5)
                        .clamp(0.0, CHROMA_W as f64 - 1.0);
                    let j = (p as usize).min(CHROMA_W - 2);
                    let t = (p - j as f64) as f32;
                    *v = line[j] + (line[j + 1] - line[j]) * t;
                }
            }
        }
    }
    let mut rgba = vec![0u8; n * 4];
    for i in 0..n {
        let y = yp[i];
        let r = y + 2.0 * (1.0 - 0.212) * pr[i];
        let b = y + 2.0 * (1.0 - 0.087) * pb[i];
        let g = (y - 0.212 * r - 0.087 * b) / 0.701;
        rgba[i * 4] = crate::util::q8(r);
        rgba[i * 4 + 1] = crate::util::q8(g);
        rgba[i * 4 + 2] = crate::util::q8(b);
        rgba[i * 4 + 3] = 255;
    }
    rgba
}
