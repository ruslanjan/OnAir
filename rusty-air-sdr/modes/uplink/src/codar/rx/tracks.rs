// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CODAR / HF ocean radar monitor (C++ `codar_rx.cpp`): receive only, broadcast radar sweeps.
//
// Detector: a Hann FFT of about 1 ms (N = rate / 1000 rounded up to a power of two, 512 .. 8192) every N/2 samples.
// Each bin is compared with a slow per-bin noise floor; the strongest narrow peaks of a frame are linked from frame
// to frame into tracks. A track that ends is fitted with a line: its slope is the sweep rate (and direction), its
// extent the sweep width and its centre the sweep centre. Tracks that are not linear, too narrow, too slow or wider
// than 500 kHz are not counted (carriers, ionosondes). Sweeps with the same centre and width are one station; the
// interval between their starts is the repetition.
// ID: the power inside a station's sweep width is followed over time; on / off runs go through the CW timing decoder
// and a word of 4 or more characters seen at least twice is reported, always labelled unverified.

use super::*;

impl CodarRx {
    // ---- one FFT frame
    pub(super) fn frame(&mut self, off: usize) {
        let n = self.n;
        for i in 0..n {
            self.spec[i] = self.q[off + i] * self.win[i];
        }
        self.fft
            .process_with_scratch(&mut self.spec, &mut self.scratch);
        for j in 0..n {
            // shifted: index j is (j - N/2) bins from the centre
            let v = self.spec[(j + n / 2) % n];
            let pw = v.re as f64 * v.re as f64 + v.im as f64 * v.im as f64;
            self.p[j] = if pw.is_finite() { pw } else { 0.0 };
        }
        let t = (self.k as f64 * self.hop as f64 + 0.5 * n as f64) / self.rate + self.t0s;
        let (jlo, jhi) = (self.jlo, self.jhi);
        if self.warm < 64 {
            for j in jlo..=jhi {
                self.floor_p[j] += self.p[j] / 64.0;
            }
            self.warm += 1;
            self.k += 1;
            return;
        }
        let mut hot = 0;
        for j in jlo..=jhi {
            self.e[j] = (self.p[j] / self.floor_p[j].max(1e-30)) as f32;
            if self.e[j] >= 6.3 {
                hot += 1;
            }
        }
        let burst = hot > (jhi - jlo) / 10;
        if burst {
            self.wide += 1;
        }
        self.waterfall(t);
        if !burst {
            let thr = 10f64.powf(THR_DB / 10.0) as f32;
            let mut pk: Vec<Pk> = Vec::with_capacity(MAX_PEAKS);
            let e = &self.e;
            for j in jlo + 2..=jhi - 2 {
                let v = e[j];
                if !(v >= thr) || v < e[j - 1] || v < e[j + 1] || v < e[j - 2] || v < e[j + 2] {
                    continue;
                }
                // the sidelobes of a stronger peak
                if pk.iter().any(|p| p.j.abs_diff(j) < 6) {
                    for p in pk.iter_mut() {
                        if p.j.abs_diff(j) < 6 && v > p.e {
                            *p = Pk { j, e: v, f: 0.0 };
                        }
                    }
                    continue;
                }
                if pk.len() < MAX_PEAKS {
                    pk.push(Pk { j, e: v, f: 0.0 });
                } else {
                    let w = (0..pk.len())
                        .min_by(|&a, &b| pk[a].e.total_cmp(&pk[b].e))
                        .unwrap_or(0);
                    if v > pk[w].e {
                        pk[w] = Pk { j, e: v, f: 0.0 };
                    }
                }
            }
            pk.sort_by(|a, b| b.e.total_cmp(&a.e));
            for x in pk.iter_mut() {
                let j = x.j;
                let a = (self.p[j - 1] + 1e-30).ln();
                let b = (self.p[j] + 1e-30).ln();
                let c = (self.p[j + 1] + 1e-30).ln();
                let den = a - 2.0 * b + c;
                let d = if den < -1e-9 {
                    (0.5 * (a - c) / den).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
                x.f = (j as f64 + d - (n / 2) as f64) * self.bin_hz;
            }
            self.link(&pk, t);
            // the floor follows the noise (a bin the chirp passes through counts at most 3 times the floor)
            let al = 1.0 / self.fr.max(50.0);
            for j in jlo..=jhi {
                let v = self.p[j].min(3.0 * self.floor_p[j]);
                self.floor_p[j] += al * (v - self.floor_p[j]);
            }
        }
        self.envelope(t);
        self.k += 1;
    }

    pub(super) fn pt(&self, pk: &Pk, t: f64) -> Pt {
        Pt {
            k: self.k,
            t,
            f: pk.f,
            snr: 10.0 * pk.e.max(1e-30).log10(),
            lvl: (10.0 * (self.p[pk.j] + 1e-30).log10() - 20.0 * (self.n as f64 / 2.0).log10())
                as f32,
        }
    }

    pub(super) fn link(&mut self, pk: &[Pk], t: f64) {
        let mut used = vec![false; pk.len()];
        // existing tracks take the nearest peak inside their tolerance
        for ti in 0..self.trks.len() {
            let tr = &self.trks[ti];
            let dk = (self.k - tr.last_k) as f64;
            let pred = tr.pts.last().map(|p| p.f).unwrap_or(0.0) + tr.slope * dk;
            let tol = self.bin_hz * (3.0 + if tr.pts.len() < 4 { 0.7 * dk } else { 0.0 })
                + 0.25 * (tr.slope * dk).abs();
            let mut best = None;
            let mut bd = tol;
            for (i, p) in pk.iter().enumerate() {
                if !used[i] {
                    let d = (p.f - pred).abs();
                    if d < bd {
                        bd = d;
                        best = Some(i);
                    }
                }
            }
            let Some(b) = best else { continue };
            used[b] = true;
            let pt = self.pt(&pk[b], t);
            let k = self.k;
            let tr = &mut self.trks[ti];
            tr.pts.push(pt);
            tr.last_k = k;
            let n = tr.pts.len();
            if n >= 4 {
                // slope over the last points, Hz per frame
                let m = n.min(10);
                let (mut sk, mut sf, mut skk, mut skf) = (0.0, 0.0, 0.0, 0.0);
                let k0 = tr.pts[n - m].k;
                for p in &tr.pts[n - m..] {
                    let x = (p.k - k0) as f64;
                    sk += x;
                    sf += p.f;
                    skk += x * x;
                    skf += x * p.f;
                }
                let den = m as f64 * skk - sk * sk;
                if den > 0.0 {
                    tr.slope = (m as f64 * skf - sk * sf) / den;
                }
            }
            // a very long track (a carrier that never ends) is cut: bounded memory
            if n > 20_000 {
                tr.pts.drain(..10_000);
            }
        }
        for (i, p) in pk.iter().enumerate() {
            if used[i] || self.trks.len() >= MAX_TRACKS {
                continue;
            }
            let pt = self.pt(p, t);
            self.trks.push(Trk {
                pts: vec![pt],
                last_k: self.k,
                slope: 0.0,
            });
        }
        // ended tracks
        let mut i = 0;
        while i < self.trks.len() {
            let tr = &self.trks[i];
            let idle = (self.k - tr.last_k) as f64 / self.fr;
            let conf = tr.pts.len() >= 4;
            if (conf && idle > STALE_SEC) || (!conf && self.k - tr.last_k > TENT_FRAMES) {
                let tr = self.trks.remove(i);
                if conf {
                    self.finish(&tr);
                }
            } else {
                i += 1;
            }
        }
    }

    // ---- a track ended: is it a sweep
    pub(super) fn finish(&mut self, tr: &Trk) {
        let n = tr.pts.len();
        let (ta, tb) = (tr.pts[0].t, tr.pts[n - 1].t);
        let dur = tb - ta;
        if n < 12 || dur < 0.03 {
            return;
        }
        let (mut st_, mut sf, mut stt, mut stf) = (0.0, 0.0, 0.0, 0.0);
        for x in &tr.pts {
            let u = x.t - ta;
            st_ += u;
            sf += x.f;
            stt += u * u;
            stf += u * x.f;
        }
        let nf = n as f64;
        let den = nf * stt - st_ * st_;
        if den <= 0.0 {
            return;
        }
        let r = (nf * stf - st_ * sf) / den;
        let a = (sf - r * st_) / nf;
        let ss: f64 = tr
            .pts
            .iter()
            .map(|x| {
                let d = x.f - (a + r * (x.t - ta));
                d * d
            })
            .sum();
        let rms = (ss / nf).sqrt();
        let bw = r.abs() * dur;
        let ok_rate = (MIN_RATE_HZ..=MAX_RATE_HZ).contains(&r.abs());
        if !ok_rate
            || !(4e3..=MAX_BW_HZ).contains(&bw)
            || rms > 2.5 * self.bin_hz + 0.03 * bw
            || nf < 0.1 * dur * self.fr
        {
            self.tracks_bad += 1;
            return;
        }
        let (f0, f1) = (a, a + r * dur);
        let centre = 0.5 * (f0 + f1);
        let snr = tr.pts.iter().map(|x| x.snr).sum::<f32>() / n as f32;
        let lvl = tr.pts.iter().map(|x| x.lvl).fold(-200f32, f32::max);
        self.sweeps_ok += 1;
        self.accept(ta, dur, centre, bw, r, snr, lvl, f0, f1);
    }

    pub(super) fn accept(
        &mut self,
        ta: f64,
        dur: f64,
        centre: f64,
        bw: f64,
        r: f64,
        snr: f32,
        lvl: f32,
        f0: f64,
        f1: f64,
    ) {
        let ch = self.centre_hz;
        let abs_hz = ch + centre;
        let rate_ = r.abs();
        let here = |s: &St| if ch > 0.0 { s.abs_hz - ch } else { s.off_hz };
        let mut hit = self.st.iter().position(|s| {
            let sbw = s.s.bw_khz * 1e3;
            (centre - here(s)).abs() <= (4e3f64).max(0.15 * sbw)
                && (bw - sbw).abs() <= (3e3f64).max(0.25 * sbw)
                && (s.s.dir > 0) == (r > 0.0)
        });
        let mut fragment = false;
        if hit.is_none() {
            // a piece of a sweep of a known radar (the ends faded): same rate, inside its width
            hit = self.st.iter().position(|s| {
                let sbw = s.s.bw_khz * 1e3;
                let m = (3e3f64).max(0.15 * sbw);
                let lo = here(s) - 0.5 * sbw - m;
                let hi = here(s) + 0.5 * sbw + m;
                centre - 0.5 * bw >= lo
                    && centre + 0.5 * bw <= hi
                    && (rate_ - s.s.rate_khz_s * 1e3).abs() <= 0.2 * s.s.rate_khz_s * 1e3
                    && (s.s.dir > 0) == (r > 0.0)
            });
            fragment = hit.is_some();
        }
        let hi = match hit {
            Some(i) => i,
            None => {
                if self.st.len() >= STATION_MAX {
                    return;
                }
                let id = self.next_station;
                self.next_station += 1;
                self.st.push(St {
                    s: Station {
                        id,
                        first_sec: ta,
                        dir: if r > 0.0 { 1 } else { -1 },
                        bw_khz: bw / 1e3,
                        rate_khz_s: rate_ / 1e3,
                        snr_max: -100.0,
                        level_db: -200.0,
                        ..Station::default()
                    },
                    abs_hz,
                    off_hz: centre,
                    last_event_sec: -1e9,
                    ..St::default()
                });
                self.st.len() - 1
            }
        };
        let sec = ta + dur;
        let s = &mut self.st[hi];
        s.s.last_sec = sec;
        s.s.snr_db = snr;
        s.s.snr_max = s.s.snr_max.max(snr);
        s.s.level_db = lvl;
        if snr > self.best_snr || sec - self.best_snr_at > 3.0 {
            self.best_snr = snr;
            self.best_snr_at = sec;
        }
        self.last_sweep_sec = sec;
        self.marks.push_back(SweepMark {
            sec: ta,
            dur,
            f0_khz: (f0 / 1e3) as f32,
            f1_khz: (f1 / 1e3) as f32,
            station: s.s.id,
        });
        if self.marks.len() > SWEEP_MARKS {
            self.marks.pop_front();
        }
        if fragment {
            return;
        }
        let w = if s.s.sweeps < 3 { 0.5 } else { 0.15 }; // the numbers settle
        s.s.sweeps += 1;
        s.off_hz += w * (centre - s.off_hz);
        s.abs_hz += w * (abs_hz - s.abs_hz);
        s.s.bw_khz += w * (bw / 1e3 - s.s.bw_khz);
        s.s.rate_khz_s += w * (rate_ / 1e3 - s.s.rate_khz_s);
        s.s.offset_khz = s.off_hz / 1e3;
        s.s.centre_mhz = if ch > 0.0 { s.abs_hz / 1e6 } else { 0.0 };
        s.s.band = if ch > 0.0 {
            let b = proto::band_of(s.s.centre_mhz);
            if b.is_empty() {
                "outside the radar bands".into()
            } else {
                b.into()
            }
        } else {
            String::new()
        };
        s.starts.push_back(ta);
        if s.starts.len() > 10 {
            s.starts.pop_front();
        }
        if s.starts.len() >= 4 {
            let d: Vec<f64> = s
                .starts
                .iter()
                .zip(s.starts.iter().skip(1))
                .map(|(a, b)| b - a)
                .filter(|x| *x > 0.05 && *x < 10.0)
                .collect();
            if d.len() >= 3 {
                let mut c = d.clone();
                c.sort_by(f64::total_cmp);
                let med = c[c.len() / 2];
                let close: Vec<f64> = d
                    .iter()
                    .copied()
                    .filter(|x| (x - med).abs() < 0.1 * med)
                    .collect();
                if close.len() >= 3 {
                    s.s.period_sec = close.iter().sum::<f64>() / close.len() as f64;
                }
            }
        }
        s.s.hint = proto::hint_for(s.s.centre_mhz, s.s.bw_khz, s.s.period_sec);
        s.hist_sum += snr as f64;
        s.hist_n += 1;
        if sec >= s.hist_next {
            s.s.snr_hist.push((s.hist_sum / s.hist_n as f64) as f32);
            if s.s.snr_hist.len() > SNR_HIST {
                s.s.snr_hist.remove(0);
            }
            s.hist_sum = 0.0;
            s.hist_n = 0;
            s.hist_next = sec + 1.0;
        }
        // (the C++ also reported the pieces of a sweep seen before the whole one: a known repetition is asked for here)
        if s.s.sweeps >= 2 && s.s.period_sec > 0.0 && sec - s.last_event_sec > 60.0 {
            s.last_event_sec = sec;
            let ev = Event {
                sec,
                station: s.s.id,
                band: s.s.band.clone(),
                centre_mhz: s.s.centre_mhz,
                snr_db: snr,
            };
            let st = s.s.clone();
            self.events.insert(0, ev);
            self.events.truncate(EVENT_MAX);
            self.heard(&st);
        }
        // a piece of this radar's sweep that was taken for a radar before the whole sweep was seen
        let s = &self.st[hi];
        let keep = s.s.id;
        // the margin: the C++ 3 kHz left the fitted end of a short piece just outside a 50 kHz sweep
        let m = (3e3f64).max(0.15 * s.s.bw_khz * 1e3);
        let lo = s.off_hz - 0.5 * s.s.bw_khz * 1e3 - m;
        let hi_ = s.off_hz + 0.5 * s.s.bw_khz * 1e3 + m;
        let (rate0, dir0) = (s.s.rate_khz_s, s.s.dir);
        let shift = if ch > 0.0 { s.abs_hz - s.off_hz } else { 0.0 };
        self.st.retain(|o| {
            if o.s.id == keep
                || o.s.sweeps > 3
                || o.s.dir != dir0
                || (o.s.rate_khz_s - rate0).abs() > 0.3 * rate0
            {
                return true;
            }
            let oc = if ch > 0.0 { o.abs_hz - shift } else { o.off_hz };
            !(oc - 0.5 * o.s.bw_khz * 1e3 >= lo && oc + 0.5 * o.s.bw_khz * 1e3 <= hi_)
        });
    }
}
