// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The link analysis: the MPX, the audio, the spectrum, the measurements and the reports.

use super::*;

impl StlLink {
    pub(super) fn width_wanted(&self) -> f64 {
        if self.auto_width {
            self.auto_w
        } else {
            self.manual_width
        }
    }

    /// (Re)build the channel filter for the width in use: the filter restarts empty.
    pub(super) fn apply_width(&mut self) {
        let w = self.width_wanted();
        if w == self.width_now {
            return;
        }
        let d = ((self.fs / MPX_TARGET).floor() as usize).max(1);
        let cut = (0.5 * w).min(0.45 * self.fs / d as f64);
        if self.chan.configure(self.fs, d, cut) {
            self.width_now = w;
        }
    }

    pub(super) fn apply_deemph(&mut self) {
        let r = self.mpx_rate / 10.0;
        self.de_a = if self.deemph_us > 0.0 {
            1.0 - (-1.0 / (self.deemph_us * 1e-6 * r)).exp()
        } else {
            1.0
        };
    }

    pub(super) fn mpx_sample(&mut self, f: f32) {
        // peak deviation: the third largest excursion of each 5 ms (a click is not a peak)
        let dv = (f - self.run_mean).abs();
        self.run_mean += 2e-5 * (f - self.run_mean);
        let t3 = &mut self.top3;
        if dv > t3[0] {
            *t3 = [dv, t3[0], t3[1]];
        } else if dv > t3[1] {
            *t3 = [t3[0], dv, t3[1]];
        } else if dv > t3[2] {
            t3[2] = dv;
        }
        self.block_n += 1;
        if self.block_n >= (0.005 * self.mpx_rate) as usize {
            self.peak_hz = self.peak_hz.max(self.top3[2]);
            self.top3 = [0.0; 3];
            self.block_n = 0;
        }
        if self.mpx.len() < MPX_HOLD {
            self.mpx.push(f);
        }
        // the composite: the stereo difference from the doubled pilot phase
        let x = f as f64;
        let sub = self.pll.step(x);
        let s = if self.stereo_on { 2.0 * x * sub } else { 0.0 };
        if let Some(a) = self.aud.push(C32::new(x as f32, s as f32)) {
            self.audio_out(a.re as f64, a.im as f64);
        }
    }

    pub(super) fn audio_out(&mut self, m: f64, s: f64) {
        self.de_m += self.de_a * (m - self.de_m);
        self.de_s += self.de_a * (s - self.de_s);
        let fsc = self.dev_ref * if self.stereo_on { 0.9 } else { 1.0 };
        let m0 = self.de_m - self.cfo_resid();
        let l = ((m0 + self.de_s) / fsc) as f32;
        let r = ((m0 - self.de_s) / fsc) as f32;
        // to 48 kHz by linear interpolation (the input is 50 kHz, band-limited to 15 kHz)
        let step = (self.mpx_rate / 10.0) / AUDIO_RATE;
        while self.res_pos <= 1.0 {
            let t = self.res_pos as f32;
            let lo = self.res_prev.0 + (l - self.res_prev.0) * t;
            let ro = self.res_prev.1 + (r - self.res_prev.1) * t;
            self.sum_sq += 0.5 * ((lo * lo) as f64 + (ro * ro) as f64);
            self.sum_n += 1;
            self.peak_l = self.peak_l.max(lo.abs());
            self.peak_r = self.peak_r.max(ro.abs());
            if self.audio.len() + 2 <= MAX_AUDIO * 2 {
                self.audio.push(lo.clamp(-1.0, 1.0));
                self.audio.push(ro.clamp(-1.0, 1.0));
            }
            self.res_pos += step;
        }
        self.res_pos -= 1.0;
        self.res_prev = (l, r);
    }

    /// the carrier offset left after the shift (the discriminator's mean), removed from the sound
    pub(super) fn cfo_resid(&self) -> f64 {
        self.run_mean as f64
    }

    pub(super) fn segment(&mut self) {
        let mut a: Vec<C32> = self
            .blk
            .iter()
            .zip(&self.win)
            .map(|(v, w)| *v * *w)
            .collect();
        fftx(&mut a);
        for (p, v) in self.psd.iter_mut().zip(&a) {
            *p += v.norm_sqr() as f64;
        }
        self.n_seg += 1;
    }

    /// The signal against the floor beside it, from the spectrum of the capture.
    pub(super) fn spectrum(&mut self) {
        self.spectral_ok = false;
        self.has_region = false;
        self.ratio_db = 0.0;
        self.flat_db = 0.0;
        self.width_khz = 0.0;
        self.occ_khz = 0.0;
        if self.n_seg < 8 {
            return;
        }
        let bin = self.fs / FFT as f64;
        let h = FFT as i64 / 2;
        let mut p = vec![0f64; FFT];
        for k in 0..FFT {
            p[(k + FFT / 2) % FFT] = self.psd[k] / self.n_seg as f64;
        }
        let w_ref = self.auto_w.max(100_000.0);
        let mut edge: Vec<f64> = (0..FFT)
            .filter(|&i| {
                let a = ((i as i64 - h) as f64 * bin).abs();
                a > 0.75 * w_ref && a < 0.4 * self.fs
            })
            .map(|i| p[i])
            .collect();
        if edge.len() < 24 {
            return;
        }
        edge.sort_by(|a, b| a.total_cmp(b));
        let floor_p = edge[edge.len() / 2].max(1e-30);
        let sm: Vec<f64> = (0..FFT)
            .map(|i| {
                let (a, b) = (i.saturating_sub(4), (i + 4).min(FFT - 1));
                p[a..=b].iter().sum::<f64>() / (b - a + 1) as f64
            })
            .collect();
        let lim = (0.4 * self.fs / bin) as i64;
        let mut pk = h;
        for i in (h - lim).max(1)..=(h + lim).min(FFT as i64 - 2) {
            if sm[i as usize] > sm[pk as usize] {
                pk = i;
            }
        }
        self.spectral_ok = true;
        self.ratio_db = (10.0 * (sm[pk as usize].max(1e-30) / floor_p).log10()) as f32;
        if sm[pk as usize] < 2.0 * floor_p {
            return;
        }
        let (mut lo, mut hi) = (pk, pk);
        while lo > (h - lim).max(1) && sm[(lo - 1) as usize] > 2.0 * floor_p {
            lo -= 1;
        }
        while hi < (h + lim).min(FFT as i64 - 2) && sm[(hi + 1) as usize] > 2.0 * floor_p {
            hi += 1;
        }
        let cnt = hi - lo + 1;
        if cnt < 8 {
            return;
        }
        self.occ_khz = (cnt as f64 * bin / 1000.0) as f32;
        self.width_khz = self.occ_khz;
        let (mut sw, mut sf) = (0.0, 0.0);
        for i in lo..=hi {
            let e = (p[i as usize] - floor_p).max(0.0);
            sw += e;
            sf += e * (i - h) as f64 * bin;
        }
        self.centroid = if sw > 0.0 { sf / sw } else { 0.0 };
        let (c0, c1) = (lo + cnt / 10, hi - cnt / 10);
        let mut inn: Vec<f64> = p[c0 as usize..=c1 as usize].to_vec();
        let mean = inn.iter().sum::<f64>() / inn.len() as f64;
        inn.sort_by(|a, b| a.total_cmp(b));
        self.ratio_db = (10.0 * (mean.max(1e-30) / floor_p).log10()) as f32;
        self.flat_db = (10.0 * (inn[inn.len() / 10].max(1e-30) / mean.max(1e-30)).log10()) as f32;
        self.has_region = true;
    }

    /// The readings of the multiplex from the half second just gone.
    pub(super) fn measure(&mut self) {
        let n_total = self.mpx.len();
        self.carrier = false;
        if n_total < self.wl_n * 2 {
            return;
        }
        let mean = self.mpx.iter().map(|&v| v as f64).sum::<f64>() / n_total as f64;
        self.wl.clear();
        let mut o = 0;
        let mut seg = vec![0f32; self.wl_n];
        while o + self.wl_n <= n_total {
            for (d, s) in seg.iter_mut().zip(&self.mpx[o..o + self.wl_n]) {
                *d = (*s as f64 - mean) as f32;
            }
            self.wl.add(&seg);
            o += self.wl_n / 2;
        }
        let wl = &self.wl;
        let dens = |f0: f64, f1: f64| wl.band(f0, f1) / (f1 - f0);
        let amp = |f0: f64, f1: f64| (2.0 * wl.band(f0, f1)).sqrt();
        let bw = 3.0 * wl.bin_hz();
        let low = dens(30.0, 60_000.0);
        let high = dens(110_000.0, 140_000.0).max(1e-12);
        self.dev_khz = self.peak_hz / 1000.0;
        self.carrier = low > 10.0 * high && self.dev_khz > 2.0;
        self.cfo_hz = mean + self.shift;
        let audio = wl.band(30.0, 15_000.0);
        let gap = dens(15_500.0, 18_000.0).max(1e-12);
        self.snr_db = (10.0 * (audio / (gap * 15_000.0)).max(1e-3).log10()) as f32;
        self.pilot_khz = (amp(19_000.0 - bw, 19_000.0 + bw) / 1000.0) as f32;
        let side = 0.5
            * (amp(19_000.0 - 4.0 * bw, 19_000.0 - 2.0 * bw)
                + amp(19_000.0 + 2.0 * bw, 19_000.0 + 4.0 * bw));
        self.pilot_on =
            self.carrier && self.pilot_khz > 2.0 && self.pilot_khz > 3.0 * (side / 1000.0) as f32;
        self.rds_khz = (amp(54_600.0, 59_400.0) / 1000.0) as f32;
        self.rds_on = self.carrier
            && self.rds_khz > 0.3
            && self.rds_khz > 3.0 * (amp(60_000.0, 62_500.0) / 1000.0) as f32;
        let mut fl: Vec<f64> = Vec::new();
        let mut f = 100_000.0;
        while f + 2000.0 <= 140_000.0 {
            fl.push(wl.band(f, f + 2000.0));
            f += 2000.0;
        }
        fl.sort_by(|a, b| a.total_cmp(b));
        let floor_p = fl.get(fl.len() / 2).copied().unwrap_or(1e-9).max(1e-9);
        let db = |f0: f64, f1: f64| {
            10.0 * (wl.band(f0, f1).max(1e-12) / (floor_p * (f1 - f0) / 2000.0)).log10()
        };
        self.sca67_db = db(63_000.0, 71_000.0) as f32;
        self.sca92_db = db(87_000.0, 97_000.0) as f32;
        self.sca67 = self.carrier && self.sca67_db > 10.0 && amp(63_000.0, 71_000.0) > 300.0;
        self.sca92 = self.carrier && self.sca92_db > 10.0 && amp(87_000.0, 97_000.0) > 300.0;
    }

    /// Channel width and centre follow the link (Carson on the measured deviation and content, or the occupied width).
    pub(super) fn follow(&mut self) {
        if !self.carrier {
            self.dev_hold *= 0.9;
            return;
        }
        self.dev_hold = (self.dev_hold * 0.9).max(self.dev_khz as f64 * 1000.0);
        let fmax = if self.sca67 || self.sca92 {
            99_000.0
        } else {
            60_000.0
        };
        let mut need = 2.0 * (self.dev_hold.max(20_000.0) + fmax);
        if self.has_region {
            need = need.max(self.occ_khz as f64 * 1000.0);
        }
        need = (need * 1.35 + 10_000.0).clamp(MIN_WIDTH, 0.9 * self.fs);
        if need > self.auto_w * 1.05 {
            self.auto_w = need;
            self.shrink_n = 0;
        } else if need < self.auto_w * 0.8 {
            self.shrink_n += 1;
            if self.shrink_n >= if self.settled { 60 } else { 3 } {
                self.auto_w = need;
                self.shrink_n = 0;
                self.settled = true;
            }
        } else {
            self.shrink_n = 0;
        }
        if self.has_region && (self.centroid - self.shift).abs() > 4000.0 {
            self.shift = self.centroid;
        }
        let w = -2.0 * PI * self.shift / self.fs;
        self.rot = (w.cos(), w.sin());
    }

    pub(super) fn report(&mut self, out: &mut Sink) {
        self.spectrum();
        self.psd.fill(0.0);
        self.n_seg = 0;
        self.measure();
        self.mpx.clear();
        self.peak_hz = 0.0;
        self.level_db = if self.lvl_n > 0 {
            to_db((self.lvl_acc / self.lvl_n as f64) as f32)
        } else {
            -120.0
        };
        self.lvl_acc = 0.0;
        self.lvl_n = 0;
        if self.sum_n > 0 {
            let rms = (self.sum_sq / self.sum_n as f64).sqrt();
            self.rms_db = (20.0 * rms.max(1e-6).log10()) as f32;
            self.peak_db = 20.0 * self.peak_l.max(self.peak_r).max(1e-6).log10();
        } else {
            self.rms_db = -120.0;
            self.peak_db = -120.0;
        }
        self.sum_sq = 0.0;
        self.sum_n = 0;
        self.peak_l = 0.0;
        self.peak_r = 0.0;
        if self.auto_width {
            self.follow();
        }
        let stereo_allowed = match self.mode {
            2 => false,
            _ => self.pilot_on,
        };
        if stereo_allowed != self.stereo_on {
            self.stereo_on = stereo_allowed;
        }
        let now = if self.carrier {
            if self.pilot_on {
                Heard::Stereo
            } else {
                Heard::Mono
            }
        } else if self.has_region && self.ratio_db >= DIGITAL_RATIO_DB {
            if self.flat_db > -3.0 && self.width_khz >= 60.0 {
                Heard::Digital
            } else {
                Heard::Other
            }
        } else {
            Heard::None
        };
        if self.first {
            self.kind = now;
            self.first = false;
            if now != Heard::None {
                self.announce(out);
            }
        } else if now == self.kind {
            self.pend_n = 0;
        } else if now == self.pending {
            self.pend_n += 1;
            if self.pend_n >= 2 {
                self.kind = now;
                self.pend_n = 0;
                self.announce(out);
            }
        } else {
            self.pending = now;
            self.pend_n = 1;
        }
        self.have_meas = true;
        match self.kind {
            Heard::Stereo | Heard::Mono => out.good(self.snr_db, self.cfo_hz),
            Heard::Digital | Heard::Other => out.energy(),
            Heard::None => {}
        }
    }

    pub(super) fn announce(&self, out: &mut Sink) {
        let r = self.ratio_db;
        match self.kind {
            Heard::Stereo => out.row(
                "Link",
                "composite stereo",
                format!(
                    "pilot {:.1} kHz, peak deviation {:.1} kHz, offset {:+.1} kHz",
                    self.pilot_khz,
                    self.dev_khz,
                    self.cfo_hz / 1000.0
                ),
                r,
            ),
            Heard::Mono => out.row(
                "Link",
                "mono",
                format!(
                    "no pilot, peak deviation {:.1} kHz, offset {:+.1} kHz",
                    self.dev_khz,
                    self.cfo_hz / 1000.0
                ),
                r,
            ),
            Heard::Digital => out.row(
                "Link",
                "digital-unknown",
                format!(
                    "not FM, {:.0} dB over the floor, about {:.0} kHz wide; not decoded",
                    r, self.width_khz
                ),
                r,
            ),
            Heard::Other => out.row(
                "Link",
                "unknown",
                format!("not FM, {r:.0} dB over the floor"),
                r,
            ),
            Heard::None => out.row("Link", "lost", "no signal", r),
        }
    }
}
