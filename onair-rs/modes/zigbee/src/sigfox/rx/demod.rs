// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Sigfox uplink receiver. Port of core/src/ism/ism_sigfox.cpp (the demodulator is the C++ app's own) and of
// core/src/sigfox/sigfox_rx.cpp (the mode). The dial (band centre) is at 0 Hz in the input; the input is low-passed and
// decimated to about 400 kHz, a ~100 Hz resolution spectrogram over +-98 kHz is watched for narrow carriers that stay up, and
// when one ends it is demodulated: carrier frequency from the squared signal, symbol timing, differential bits (both polarities
// tried), preamble, frame type, convolution code, CRC. The three repetitions of a message (ranks 1 - 3, on other frequencies)
// are merged into one message. The authentication code is shown as received, never checked.

use super::*;

impl SigfoxCore {
    pub fn feed(&mut self, x: &[Complex32]) {
        if !self.on {
            return;
        }
        let nt = self.taps.len();
        for chunk in x.chunks(4096) {
            for &v in chunk {
                let v = if v.re.is_finite() && v.im.is_finite() {
                    v
                } else {
                    Complex32::new(0.0, 0.0)
                };
                self.osc *= self.rot;
                self.pend
                    .push(v * Complex32::new(self.osc.re as f32, self.osc.im as f32));
            }
            let a = self.osc.norm();
            if a > 0.0 {
                self.osc /= a;
            } else {
                self.osc = C64::new(1.0, 0.0);
            }
            let mut pos = 0;
            while pos + nt <= self.pend.len() {
                let (mut re, mut im) = (0f32, 0f32);
                for (t, p) in self.taps.iter().zip(&self.pend[pos..pos + nt]) {
                    re += t * p.re;
                    im += t * p.im;
                }
                pos += self.d1;
                self.push1(Complex32::new(re, im));
            }
            self.pend.drain(..pos.min(self.pend.len()));
        }
    }

    pub(super) fn push1(&mut self, v: Complex32) {
        let r = self.ring.len() as u64;
        self.ring[(self.total1 % r) as usize] = v;
        self.total1 += 1;
        if self.total1.is_multiple_of(self.hop as u64) && self.total1 >= self.n as u64 {
            self.frame();
        }
    }

    pub(super) fn sec(&self, s: u64) -> f64 {
        s as f64 / self.fs1
    }

    pub(super) fn frame(&mut self) {
        let n = self.n;
        let base = self.total1 - n as u64;
        let r = self.ring.len();
        let b0 = (base % r as u64) as usize;
        for i in 0..n {
            self.fb[i] = self.ring[(b0 + i) % r] * self.win[i];
        }
        if let Some(f) = &self.fft {
            f.process_with_scratch(&mut self.fb, &mut self.scratch);
        }
        let h = &mut self.hist[self.hpos];
        for j in 0..self.nb {
            let k = self.k_lo + j as i64;
            let k = if k < 0 { k + n as i64 } else { k } as usize;
            let p = self.fb[k].norm_sqr();
            self.sum[j] += p - h[j];
            h[j] = p;
        }
        self.hpos = (self.hpos + 1) % AVG;
        self.nframes += 1;
        if self.nframes < AVG as u64 + 1 {
            return;
        }
        for j in 0..self.nb {
            self.e[j] = self.sum[j].max(0.0) / AVG as f32;
        }
        let mut srt = self.e.clone();
        let mid = self.nb / 2;
        srt.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let noise = srt[mid].max(1e-20);
        let thr = THR * noise;
        // waterfall
        for j in 0..self.nb {
            let c = self.col_of[j];
            self.wf_acc[c] = self.wf_acc[c].max(self.e[j] / noise);
        }
        self.wf_frames += 1;
        if self.wf_frames >= self.row_frames {
            self.wf_frames = 0;
            for c in 0..COLS {
                let db = 10.0 * (self.wf_acc[c].max(1e-3) as f64).log10();
                self.rows.push((db * 6.0).clamp(0.0, 255.0) as u8);
                self.wf_acc[c] = 0.0;
            }
            self.row_count += 1;
            if self.rows.len() > ROWS_MAX * COLS {
                self.rows.drain(..COLS);
            }
        }
        // narrow carriers
        let lookback = (n + (AVG + 2) * self.hop) as u64;
        for j in 1..self.nb.saturating_sub(1) {
            let e = &self.e;
            if !(e[j] > thr && e[j] >= e[j - 1] && e[j] >= e[j + 1]) {
                continue;
            }
            let a = (e[j - 1] as f64 + 1e-30).ln();
            let b = (e[j] as f64 + 1e-30).ln();
            let c = (e[j + 1] as f64 + 1e-30).ln();
            let den = a - 2.0 * b + c;
            let d = if den < -1e-9 {
                0.5 * (a - c) / den
            } else {
                0.0
            };
            let f = (self.k_lo as f64 + j as f64 + d.clamp(-1.0, 1.0)) * self.bin_hz;
            let ej = e[j];
            match self.tracks.iter_mut().find(|t| (t.f - f).abs() <= TRACK_HZ) {
                None => {
                    if self.tracks.len() < MAX_TRACKS {
                        self.tracks.push(Track {
                            f,
                            peak: ej,
                            last: self.total1,
                            start: self.total1.saturating_sub(lookback),
                            dead: false,
                        });
                    }
                }
                Some(t) => {
                    if ej >= 0.7 * t.peak {
                        t.f = 0.5 * t.f + 0.5 * f;
                    }
                    t.peak = (t.peak * 0.995).max(ej);
                    t.last = self.total1;
                }
            }
        }
        let mut t = 0;
        while t < self.tracks.len() {
            let tr = self.tracks[t].clone();
            let dur = self.sec(tr.last - tr.start);
            if dur > MAX_DUR {
                self.tracks[t].dead = true;
            }
            let gap = if dur >= SURE {
                (4.0 * self.hop as f64).max(GAP * self.fs1)
            } else {
                4.0 * self.hop as f64
            };
            if (self.total1 - tr.last) as f64 > gap {
                if !self.tracks[t].dead && dur >= MIN_DUR {
                    self.finish(&tr);
                }
                self.tracks.remove(t);
            } else {
                t += 1;
            }
        }
    }

    pub(super) fn finish(&mut self, tr: &Track) {
        self.carriers += 1;
        let pad = (0.06 * self.fs1) as u64;
        let mut s0 = tr.start.saturating_sub(pad);
        let s1 = self.total1.min(tr.last + pad);
        let r = self.ring.len() as u64;
        if self.total1 > r && s0 < self.total1 - r {
            s0 = self.total1 - r;
        }
        if s1 <= s0 + 1000 {
            return;
        }
        // the mix to the coarse frequency as a running sum, the same for both bit rates
        let len = (s1 - s0) as usize;
        let mut c = Vec::with_capacity(len + 1);
        let rot = C64::from_polar(1.0, -2.0 * PI * tr.f / self.fs1);
        let mut o = C64::new(1.0, 0.0);
        let mut acc = C64::new(0.0, 0.0);
        c.push(acc);
        for i in 0..len {
            o *= rot;
            if i & 1023 == 1023 {
                o /= o.norm();
            }
            let v = self.ring[((s0 + i as u64) % r) as usize];
            acc += C64::new(v.re as f64, v.im as f64) * o;
            c.push(acc);
        }
        for baud in [100u32, 600] {
            if let Some((mut m, f)) = self.demod(&c, tr.f, baud) {
                m.sec = self.sec(s0);
                self.report(m, f);
                return;
            }
        }
    }

    pub(super) fn demod(&mut self, c: &[C64], f0: f64, baud: u32) -> Option<(Message, f64)> {
        let l = c.len() - 1;
        let r1 = 20.0 * baud as f64;
        let step = self.fs1 / r1;
        let n_out = (l as f64 / step) as usize;
        if n_out < 20 * 40 {
            return None;
        }
        let at = |t: f64| {
            let i = (t as usize).min(l - 1);
            let fr = t - i as f64;
            c[i] + (c[i + 1] - c[i]) * fr
        };
        let mut y: Vec<C64> = (0..n_out)
            .map(|k| (at((k + 1) as f64 * step) - at(k as f64 * step)) / step)
            .collect();
        // fine frequency: the square of BPSK is a line at twice the carrier
        let mut nf = 4096;
        while nf < n_out * 4 {
            nf *= 2;
        }
        let fft = self.planner.plan_fft_forward(nf);
        let mut z = vec![Complex32::new(0.0, 0.0); nf];
        for k in 0..n_out {
            let q = y[k] * y[k] * (0.5 - 0.5 * (2.0 * PI * (k as f64 + 0.5) / n_out as f64).cos());
            z[k] = Complex32::new(q.re as f32, q.im as f32);
        }
        fft.process(&mut z);
        let df = r1 / nf as f64;
        let kmax = (0.12 * r1 * 2.0 / df) as i64;
        let mag: Vec<f32> = (-kmax..=kmax)
            .map(|d| z[((d + nf as i64) % nf as i64) as usize].norm_sqr())
            .collect();
        let mut kb = 0i64;
        for d in -kmax..=kmax {
            if mag[(d + kmax) as usize] > mag[(kb + kmax) as usize] {
                kb = d;
            }
        }
        let mut fr = 0.0;
        {
            let mut s = mag.clone();
            let mid = s.len() / 2;
            s.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
            if mag[(kb + kmax) as usize] > 25.0 * s[mid] && kb > -kmax && kb < kmax {
                let i = (kb + kmax) as usize;
                let a = (mag[i - 1] as f64 + 1e-30).ln();
                let b = (mag[i] as f64 + 1e-30).ln();
                let cc = (mag[i + 1] as f64 + 1e-30).ln();
                let den = a - 2.0 * b + cc;
                let d = if den < -1e-9 {
                    0.5 * (a - cc) / den
                } else {
                    0.0
                };
                fr = (kb as f64 + d.clamp(-1.0, 1.0)) * df / 2.0;
            }
        }
        let f_carrier = f0 + fr;
        for (k, v) in y.iter_mut().enumerate() {
            *v *= C64::from_polar(1.0, -2.0 * PI * fr * k as f64 / r1);
        }
        // symbol timing
        let sps = 20usize;
        let (mut bp, mut bm) = (0usize, -1.0);
        for p in 0..sps {
            let mut m = 0.0;
            let mut k = p;
            while k + sps <= n_out {
                let s: C64 = y[k..k + sps].iter().sum();
                m += s.norm_sqr();
                k += sps;
            }
            if m > bm {
                bm = m;
                bp = p;
            }
        }
        let mut sy = Vec::new();
        let mut k = bp;
        while k + sps <= n_out {
            let s: C64 = y[k..k + sps].iter().sum();
            sy.push(s / sps as f64);
            k += sps;
        }
        let ns = sy.len();
        if ns < 40 {
            return None;
        }
        let pw: Vec<f64> = sy.iter().map(|s| s.norm_sqr()).collect();
        let mut sp = pw.clone();
        let q = sp.len() * 6 / 10;
        sp.select_nth_unstable_by(q, |a, b| a.total_cmp(b));
        let gate = 0.3 * sp[q];
        let n0 = (0..ns - 1).find(|&i| pw[i] > gate && pw[i + 1] > gate)?;
        let n1 = (1..ns).rev().find(|&i| pw[i] > gate && pw[i - 1] > gate)?;
        if n1 <= n0 + PREAMBLE_BITS {
            return None;
        }
        // differential products, turned back by the local phase step (drift), from the squared products over 31 symbols
        let dp: Vec<C64> = (0..ns - 1).map(|i| sy[i + 1] * sy[i].conj()).collect();
        let mut c2 = vec![C64::new(0.0, 0.0); ns];
        for i in 0..ns - 1 {
            c2[i + 1] = c2[i] + dp[i] * dp[i] / (dp[i].norm() + 1e-30);
        }
        let b: Vec<u8> = (0..ns - 1)
            .map(|i| {
                let lo = i.saturating_sub(15);
                let hi = (i + 16).min(ns - 1);
                let turn = 0.5 * (c2[hi] - c2[lo]).arg();
                ((dp[i] * C64::from_polar(1.0, -turn)).re > 0.0) as u8
            })
            .collect();
        let mut found = None;
        'outer: for pol in 0..2u8 {
            let bb: Vec<u8> = b.iter().map(|v| v ^ pol).collect();
            for sh in -2i64..=5 {
                let st = n0 as i64 + sh;
                if st < 0 || st as usize + PREAMBLE_BITS > bb.len() {
                    continue;
                }
                let st = st as usize;
                let ok = (0..PREAMBLE_BITS)
                    .filter(|&j| bb[st + j] == (j % 2 == 0) as u8)
                    .count();
                if ok < 17 {
                    continue;
                }
                if let Some(u) = proto::parse_frame(&bb, st + PREAMBLE_BITS)
                    && st + PREAMBLE_BITS + proto::frame_bits_after_preamble(u.container) <= n1 + 4
                {
                    found = Some(u);
                    break 'outer;
                }
            }
        }
        let u = found?;
        let acc: f64 = pw[n0..=n1].iter().sum();
        let m = Message {
            sec: 0.0,
            id: u.id,
            seq: u.mc,
            payload: u.payload,
            auth: u.auth,
            crc: u.crc,
            frame_type: u.ft,
            li: u.li,
            downlink_request: u.downlink_request,
            single_bit: u.single_bit,
            bit_value: u.bit_value,
            control: u.control,
            container: u.container,
            rank_mask: 1 << (u.rank - 1),
            baud,
            reps: 1,
            freqs: Vec::new(),
            rep_secs: Vec::new(),
            level_db: (10.0 * (acc / (n1 - n0 + 1) as f64).max(1e-30).log10()) as f32,
        };
        Some((m, f_carrier))
    }

    pub(super) fn report(&mut self, mut m: Message, f_rel: f64) {
        let f_abs = if self.dial_hz > 0.0 {
            self.dial_hz + f_rel
        } else {
            f_rel
        };
        self.frames += 1;
        for i in 0..self.messages.len() {
            let q = &mut self.messages[i];
            if q.id != m.id || q.seq != m.seq || q.payload != m.payload {
                continue;
            }
            let near = q.rep_secs.iter().any(|t| (m.sec - t).abs() <= 20.0);
            let same = q
                .freqs
                .iter()
                .zip(&q.rep_secs)
                .any(|(f, t)| (f - f_abs).abs() < 2e3 && (m.sec - t).abs() < 0.5);
            if !near {
                continue;
            }
            if !same {
                q.reps += 1;
                q.freqs.push(f_abs);
                q.rep_secs.push(m.sec);
                q.sec = q.sec.min(m.sec);
            }
            q.rank_mask |= m.rank_mask;
            q.level_db = q.level_db.max(m.level_db);
            let q = self.messages.remove(i);
            self.messages.insert(0, q);
            return;
        }
        m.freqs = vec![f_abs];
        m.rep_secs = vec![m.sec];
        self.new_msgs.push((m.id, m.seq, m.payload.clone()));
        self.messages.insert(0, m);
        self.messages.truncate(MSG_MAX);
    }
}
