// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DtmbCore {
    /// Samples lost on the way in: the next header is looked for over the frame before the expected one, under every
    /// super-frame number up to MAX_LOST frames on; the frames lost are erased in the decoder, which stays in step.
    pub(super) fn relock(&mut self, s2: i64) -> bool {
        let hi = self.hdr.info();
        let lh = hi.length as i64;
        let lf = lh + BODY as i64;
        let lo = if self.lost_run > 0 {
            s2 - lf - 16
        } else {
            s2 - lf + lh
        };
        let hi_pos = s2 + 8;
        if lo - 512 < self.base {
            return false;
        }
        if !self.ensure(s2 + self.relock_span()) {
            return false;
        }
        let n_pos = (hi_pos - lo + 1) as usize;
        let clen = lh as usize;
        let x: Vec<Complex32> = self.at(lo)[..n_pos + clen].to_vec();
        let pw = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / (n_pos + clen) as f64;
        let (mut q_lo, mut q_hi) = (0usize, n_pos - 1);
        if hi.cyclic() {
            let p = hi.core;
            let w = clen - p;
            let cw = |i: usize| C64::new(x[i].re as f64, x[i].im as f64);
            let mut acc = C64::new(0.0, 0.0);
            for t in 0..w {
                acc += cw(t) * cw(t + p).conj();
            }
            let (mut best_c, mut q0) = (-1f64, 0usize);
            for q in 0..n_pos {
                let c = acc.norm_sqr();
                if c > best_c {
                    best_c = c;
                    q0 = q;
                }
                if q + w + p < n_pos + clen {
                    acc += cw(q + w) * cw(q + w + p).conj() - cw(q) * cw(q + p).conj();
                }
            }
            q_lo = q0.saturating_sub(48);
            q_hi = (q0 + 48).min(n_pos - 1);
        }
        let nm = if self.rotates { MAX_LOST } else { 1 };
        let mut m_best = vec![0f64; nm];
        let mut m_pos = vec![0i64; nm];
        let mut best = 0f64;
        let mut chips = [0i8; 945];
        let mut seen = std::collections::HashSet::new();
        for m in 0..nm {
            let ph = self.phase_of(self.fnum + 1 + m as i64);
            if !seen.insert(ph) {
                continue;
            }
            pn_header(self.hdr, ph, &mut chips);
            for q in q_lo..=q_hi {
                let (mut sr, mut si) = (0f32, 0f32);
                for t in 0..clen {
                    sr += x[q + t].re * chips[t] as f32;
                    si += x[q + t].im * chips[t] as f32;
                }
                let c = sr as f64 * sr as f64 + si as f64 * si as f64;
                if c > m_best[m] {
                    m_best[m] = c;
                    m_pos[m] = lo + q as i64;
                }
            }
            best = best.max(m_best[m]);
        }
        if !(best > 30.0 * clen as f64 * pw) {
            return false;
        }
        let mut raw = Taps::default();
        let mut raw2 = Taps::default();
        let (mut best_m, mut new_s, mut new_frac, mut best_off) = (usize::MAX, 0i64, 0f64, 1e9f64);
        for m in 0..nm {
            if m_best[m] < 0.5 * best || m_best[m] == 0.0 {
                continue;
            }
            let k = (m_pos[m] - self.base) as usize;
            let ph = self.phase_of(self.fnum + 1 + m as i64);
            self.est.estimate(&self.buf[k..], ph, &mut raw);
            let mut clean = raw.clone();
            clean.clean(raw.tap_var, 12.0);
            if clean.peak_power <= PEAK_NOISE_RATIO * raw.tap_var {
                continue;
            }
            let s1 = m_pos[m] + clean.peak_index as i64;
            let k2 = s1 + lf - self.base;
            if k2 < 0 || (k2 as usize) + lh as usize + 8 > self.buf.len() {
                continue;
            }
            let ph2 = self.phase_of(self.fnum + 2 + m as i64);
            self.est.estimate(&self.buf[k2 as usize..], ph2, &mut raw2);
            let mut clean2 = raw2.clone();
            clean2.clean(raw2.tap_var, 12.0);
            if clean2.peak_power <= PEAK_NOISE_RATIO * raw2.tap_var {
                continue;
            }
            let (c, off) = shape_offset(&clean, &clean2, -clean.peak_index, 4);
            if c < 0.6 || off.abs() > 0.7 {
                continue;
            }
            if off.abs() < best_off - 0.3 {
                best_off = off.abs();
                best_m = m;
                new_s = s1;
                new_frac = clean.peak_frac as f64;
            }
        }
        if best_m == usize::MAX {
            return false;
        }
        if new_s == s2 && best_m == 0 {
            return false;
        }
        for _ in 0..=best_m {
            self.erase_frame();
        }
        self.events.push(TsEvent::Loss);
        self.log.push(format!(
            "samples lost: frame grid moved by {} symbols, {} frame(s) erased",
            new_s - s2 - best_m as i64 * lf,
            best_m + 1
        ));
        self.relocks += 1;
        self.s = new_s;
        self.fnum += 1 + best_m as i64;
        self.have_a = false;
        self.time_jump_run = 0;
        self.takeover_run = 0;
        self.since_wide = 1 << 20;
        self.regrid(new_s, new_frac);
        self.drop_before(self.s - 2048);
        true
    }

    // ------------------------------------------------------------------ system information
    pub(super) fn update_si(&mut self, try_ofdm: bool, try_single: bool) {
        let idx0 = if try_ofdm {
            let b = &mut self.body[0];
            b.tracker.update(&b.si, &b.sivar)
        } else {
            None
        };
        let idx1 = if try_single {
            let b = &mut self.body[1];
            b.tracker.update(&b.si, &b.sivar)
        } else {
            None
        };
        let mut k = None;
        if idx0.is_some() {
            k = Some(0);
        }
        if idx1.is_some()
            && (k.is_none() || self.body[1].tracker.score > self.body[0].tracker.score)
        {
            k = Some(1);
        }
        if let Some(k) = k {
            let idx = if k == 0 { idx0 } else { idx1 }.unwrap_or(3);
            let mode = if k == 0 { 3780 } else { 1 };
            let change = !self.si_ok
                || ((self.si_index != idx || self.carriers != mode)
                    && self.body[k].tracker.run >= 40);
            if change && let Some(p) = profile_from_si(idx) {
                self.si_ok = true;
                self.si_index = idx;
                self.profile = p;
                self.carriers = mode;
                self.si_lost = 0;
                self.chain = None;
                self.log.push(format!(
                    "system information: {}, rate {}, interleaver mode {} (index {}), {}",
                    mapping_name(p.map),
                    rate_name(p.rate),
                    if p.mode2 { 2 } else { 1 },
                    idx,
                    if mode == 1 {
                        "single carrier"
                    } else {
                        "multi-carrier"
                    }
                ));
            }
        }
        if self.si_ok {
            let b = &self.body[if self.carriers == 1 { 1 } else { 0 }];
            if b.tracker.score < 0.25 {
                self.si_lost += 1;
            } else {
                self.si_lost = 0;
            }
            if self.si_lost >= 400 {
                self.log.push("system information lost".into());
                self.si_ok = false;
                self.si_lost = 0;
                self.carriers = 3780;
                for b in self.body.iter_mut() {
                    b.tracker.reset();
                }
                self.chain = None;
            }
        }
    }

    // ------------------------------------------------------------------ displays
    pub(super) fn update_cells(&mut self) {
        let b = &self.body[if self.si_ok && self.carriers == 1 {
            1
        } else {
            0
        }];
        self.cells.clear();
        self.cells.extend(b.data.iter().step_by(2).copied());
    }

    pub(super) fn update_cir(&mut self) {
        let wide =
            self.have_wide && self.clean_w.peak_power > PEAK_NOISE_RATIO * self.raw_w.tap_var;
        let t = if wide { &self.clean_w } else { &self.clean_b };
        let l = t.v.len();
        let pk = t.peak_power.max(1e-20);
        self.cir.clear();
        self.cir.extend(t.v.iter().take(512).map(|v| {
            let p = v.norm_sqr();
            if p > 0.0 {
                (10.0 * (p / pk).log10()).max(-80.0)
            } else {
                -80.0
            }
        }));
        self.cir_first = -(t.pre as i32);
        let (mut lo, mut hi) = (l, None);
        for (i, v) in t.v.iter().enumerate() {
            if v.norm_sqr() > pk * 1e-3 {
                lo = lo.min(i);
                hi = Some(i);
            }
        }
        self.echo_span_us = match hi {
            Some(h) if h >= lo => (h - lo) as f32 / (self.sym_rate / 1e6) as f32,
            _ => 0.0,
        };
    }

    /// Decodes the codewords waiting in the channel decoder.
    pub fn flush(&mut self) {
        let produced = self.produced();
        let Some(c) = self.chain.as_mut() else { return };
        let mut good = false;
        for r in c.flush() {
            match r {
                Some(p) => {
                    self.events.push(TsEvent::Packets(p));
                    good = true;
                }
                None => self.events.push(TsEvent::Loss),
            }
        }
        if good {
            self.last_good_at = produced;
        }
        self.stats_keep = c.stats();
    }

    pub fn telemetry(&self) -> Telemetry {
        let ts_lock = self.chain.is_some()
            && self.produced() - self.last_good_at < (self.sym_rate * 0.7) as i64;
        Telemetry {
            state: if self.state == 0 {
                0
            } else if ts_lock {
                2
            } else {
                1
            },
            header: (self.state != 0).then_some(self.hdr),
            rotates: self.rotates,
            carriers: if self.si_ok { self.carriers } else { 0 },
            profile: self.si_ok.then_some(self.profile),
            si_index: if self.si_ok { self.si_index } else { 0 },
            si_score: if self.si_ok {
                self.body[if self.carriers == 1 { 1 } else { 0 }]
                    .tracker
                    .score
            } else {
                self.body[0].tracker.score.max(self.body[1].tracker.score)
            },
            cfo_hz: self.cfo_hz,
            snr_pn_db: if self.state == 0 {
                0.0
            } else {
                self.snr_pn as f32
            },
            mer_db: if self.si_ok { self.mer_avg as f32 } else { 0.0 },
            clock_ppm: self.front.spacing() * 1e6,
            echo_span_us: self.echo_span_us,
            peak_offset_us: self.peak_off_us,
            frames: self.frames,
            frame_loss_pct: (100.0 * self.loss_avg) as f32,
            net_mbps: if self.si_ok {
                (net_bitrate(self.hdr, &self.profile, self.sym_rate) / 1e6) as f32
            } else {
                0.0
            },
            stats: self.stats_keep,
            ts_lock,
            mirrored: self.mirror,
        }
    }
}
