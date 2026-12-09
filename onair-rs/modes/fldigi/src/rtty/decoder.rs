// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl RttyDecoder {
    pub fn new() -> Self {
        let win = (0..NFFT)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / NFFT as f64).cos()) as f32)
            .collect();
        let mut d = RttyDecoder {
            baud_idx: 0,
            shift_idx: 0,
            reverse: false,
            unshift: false,
            baud: 45.45,
            shift: 170.0,
            pos: 0,
            last_char_at: 0,
            win,
            ring: vec![0.0; NFFT],
            ring_pos: 0,
            since_frame: 0,
            pw: vec![0.0; NFFT / 2],
            scratch: Vec::new(),
            fft: FftC::new(NFFT),
            fbuf: vec![Complex32::default(); NFFT],
            frames: 0,
            locked: false,
            lo_hz: 0.0,
            hi_hz: 0.0,
            weak_frames: 0,
            relink_frames: 0,
            relink_lo: 0.0,
            cand_lo: 0.0,
            cand_frames: 0,
            ratio: 0.0,
            len: 176,
            bit_samples: 176.0,
            bmi: Vec::new(),
            bmq: Vec::new(),
            bsi: Vec::new(),
            bsq: Vec::new(),
            smi: 0.0,
            smq: 0.0,
            ssi: 0.0,
            ssq: 0.0,
            bidx: 0,
            ph_m: (1.0, 0.0),
            ph_s: (1.0, 0.0),
            st_m: (1.0, 0.0),
            st_s: (1.0, 0.0),
            renorm: 0,
            max_m: 0.0,
            max_s: 0.0,
            mark: true,
            fsm: 0,
            cnt: 0.0,
            bit: 0,
            code: 0,
            soft: 0.0,
            figs: false,
            eye: 0.5,
            out: String::new(),
            chars: 0,
            framing_errors: 0,
            mark_hz: 0.0,
            space_hz: 0.0,
        };
        d.apply_config();
        d
    }

    /// Takes up the settings (`baud_idx`, `shift_idx`, `reverse`); the signal is searched again.
    pub fn apply_config(&mut self) {
        self.baud_idx = self.baud_idx.min(BAUDS.len() - 1);
        self.shift_idx = self.shift_idx.min(SHIFTS.len() - 1);
        self.baud = BAUDS[self.baud_idx];
        self.shift = SHIFTS[self.shift_idx];
        self.bit_samples = FS / self.baud;
        self.len = (self.bit_samples.round() as usize).max(2);
        self.bmi = vec![0.0; self.len];
        self.bmq = self.bmi.clone();
        self.bsi = self.bmi.clone();
        self.bsq = self.bmi.clone();
        self.unlock();
    }

    /// The signal is forgotten; the settings stay.
    pub fn reset(&mut self) {
        self.pos = 0;
        self.last_char_at = 0;
        self.ring.iter_mut().for_each(|v| *v = 0.0);
        self.pw.iter_mut().for_each(|v| *v = 0.0);
        self.ring_pos = 0;
        self.since_frame = 0;
        self.frames = 0;
        self.figs = false;
        self.eye = 0.5;
        self.cand_frames = 0;
        self.unlock();
    }

    pub(super) fn unlock(&mut self) {
        self.locked = false;
        self.lo_hz = 0.0;
        self.hi_hz = 0.0;
        self.weak_frames = 0;
        self.relink_frames = 0;
        self.ratio = 0.0;
        self.mark_hz = 0.0;
        self.space_hz = 0.0;
        self.clear_demod();
    }

    pub(super) fn clear_demod(&mut self) {
        for b in [&mut self.bmi, &mut self.bmq, &mut self.bsi, &mut self.bsq] {
            b.iter_mut().for_each(|v| *v = 0.0);
        }
        self.smi = 0.0;
        self.smq = 0.0;
        self.ssi = 0.0;
        self.ssq = 0.0;
        self.bidx = 0;
        self.max_m = 0.0;
        self.max_s = 0.0;
        self.mark = true;
        self.fsm = 0;
        self.code = 0;
        self.bit = 0;
    }

    pub(super) fn set_tones(&mut self) {
        let (mk, sp) = if self.reverse {
            (self.hi_hz, self.lo_hz)
        } else {
            (self.lo_hz, self.hi_hz)
        };
        let a = -2.0 * PI * mk / FS;
        let b = -2.0 * PI * sp / FS;
        self.st_m = (a.cos(), a.sin());
        self.st_s = (b.cos(), b.sin());
        self.mark_hz = mk;
        self.space_hz = sp;
    }

    pub(super) fn bin_peak(&self, k: usize) -> f64 {
        self.pw[k - 1].max(self.pw[k]).max(self.pw[k + 1]) as f64
    }

    pub(super) fn floor_level(&mut self) -> f64 {
        self.scratch.clear();
        self.scratch.extend_from_slice(&self.pw[BIN_LO..=BIN_HI]);
        let m = self.scratch.len() / 2;
        self.scratch
            .select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        (self.scratch[m] as f64).max(1e-12)
    }

    pub(super) fn centroid(&self, k: usize, fl: f64) -> f64 {
        let mut kk = k;
        for d in [k - 1, k, k + 1] {
            if self.pw[d] > self.pw[kk] {
                kk = d;
            }
        }
        let (mut sw, mut sk) = (0.0, 0.0);
        for j in kk.saturating_sub(2)..=(kk + 2).min(self.pw.len() - 1) {
            let w = (self.pw[j] as f64 - fl).max(0.0);
            sw += w;
            sk += w * j as f64;
        }
        (if sw > 0.0 { sk / sw } else { kk as f64 }) * BIN_HZ
    }

    pub(super) fn frame(&mut self) {
        for i in 0..NFFT {
            self.fbuf[i] = Complex32::new(self.ring[(self.ring_pos + i) % NFFT] * self.win[i], 0.0);
        }
        self.fft.forward(&mut self.fbuf);
        for k in 0..NFFT / 2 {
            let p = self.fbuf[k].norm_sqr();
            let p = if p.is_finite() { p } else { 0.0 };
            self.pw[k] = if self.frames == 0 {
                p
            } else {
                0.65 * self.pw[k] + 0.35 * p
            };
        }
        self.frames = self.frames.saturating_add(1);
        if self.frames < 3 {
            return;
        }
        let fl = self.floor_level();
        let ds = (self.shift / BIN_HZ).round() as usize;
        let (mut best, mut best_a, mut best_b) = (0.0, 0.0, 0.0);
        let mut best_k = None;
        let mut k = BIN_LO;
        while k + ds <= BIN_HI {
            let a = self.bin_peak(k);
            let b = self.bin_peak(k + ds);
            let mut sc = a.sqrt() + b.sqrt();
            sc *= sc;
            if (if self.reverse { b } else { a }) >= (if self.reverse { a } else { b }) {
                sc *= 1.2;
            }
            if sc > best {
                best = sc;
                best_k = Some(k);
                best_a = a;
                best_b = b;
            }
            k += 1;
        }
        let Some(bk) = best_k else { return };
        let top = best_a.max(best_b);
        let has_a = best_a > 0.15 * top;
        let has_b = best_b > 0.15 * top;
        let fa = self.centroid(bk, fl);
        let fb = self.centroid(bk + ds, fl);
        let lo = if has_a && has_b {
            0.5 * (fa + (fb - self.shift))
        } else if has_a {
            fa
        } else {
            fb - self.shift
        };
        let cand_ratio = best / fl;
        if !self.locked {
            if cand_ratio >= LOCK_RATIO_WEAK && (lo - self.cand_lo).abs() <= 6.0 {
                self.cand_frames += 1;
            } else if cand_ratio >= LOCK_RATIO_WEAK {
                self.cand_lo = lo;
                self.cand_frames = 1;
            } else {
                self.cand_frames = 0;
            }
            if cand_ratio >= LOCK_RATIO || self.cand_frames >= LOCK_FRAMES {
                self.cand_frames = 0;
                self.locked = true;
                self.lo_hz = lo;
                self.hi_hz = lo + self.shift;
                self.weak_frames = 0;
                self.relink_frames = 0;
                self.clear_demod();
                self.set_tones();
            }
            return;
        }
        let kl = (self.lo_hz / BIN_HZ).round() as i64;
        let kh = (self.hi_hz / BIN_HZ).round() as i64;
        if kl < BIN_LO as i64 - 1 || kh > BIN_HI as i64 + 1 {
            self.unlock();
            return;
        }
        let mut cur = self.bin_peak(kl as usize).sqrt() + self.bin_peak(kh as usize).sqrt();
        cur = cur * cur / fl;
        self.ratio = cur;
        if cur < UNLOCK_RATIO {
            self.weak_frames += 1;
            if self.weak_frames >= UNLOCK_FRAMES {
                self.unlock();
                return;
            }
        } else {
            self.weak_frames = 0;
        }
        if (lo - self.lo_hz).abs() <= 12.0 {
            self.relink_frames = 0;
            if has_a && has_b && cur >= UNLOCK_RATIO {
                self.lo_hz += 0.1 * (lo - self.lo_hz);
                self.hi_hz = self.lo_hz + self.shift;
                self.set_tones();
            }
        } else if cand_ratio > 2.0 * cur.max(1.0) && cand_ratio >= LOCK_RATIO {
            if self.relink_frames > 0 && (lo - self.relink_lo).abs() > 12.0 {
                self.relink_frames = 0;
            }
            self.relink_lo = lo;
            self.relink_frames += 1;
            if self.relink_frames >= RELINK_FRAMES {
                self.lo_hz = lo;
                self.hi_hz = lo + self.shift;
                self.weak_frames = 0;
                self.relink_frames = 0;
                self.clear_demod();
                self.set_tones();
            }
        } else {
            self.relink_frames = 0;
        }
    }

    pub(super) fn emit(&mut self, c: usize) {
        if c == FIGS {
            self.figs = true;
            return;
        }
        if c == LTRS {
            self.figs = false;
            return;
        }
        let ch = if self.figs { FIGURES[c] } else { LETTERS[c] };
        if c == 4 && self.unshift {
            self.figs = false;
        }
        if ch == 0 || ch == b'\r' {
            return;
        }
        self.out.push(ch as char);
        self.chars += 1;
    }

    pub(super) fn sample_bit(&mut self, x: f64) {
        let m = x > 0.0;
        self.soft += x.abs().min(1.0);
        if self.bit == 0 {
            if m {
                self.fsm = 0;
                return;
            }
        } else if self.bit <= 5 {
            if m {
                self.code |= 1 << (self.bit - 1);
            }
        } else {
            self.fsm = 0;
            let q = self.soft / 7.0;
            if q < 0.3 {
                return;
            }
            if !m {
                self.framing_errors += 1;
                return;
            }
            self.eye = 0.9 * self.eye + 0.1 * q.min(1.0) as f32;
            self.last_char_at = self.pos;
            self.emit(self.code);
            return;
        }
        self.bit += 1;
        self.cnt += self.bit_samples;
    }

    pub(super) fn demod(&mut self, v: f64) {
        self.ph_m = cmul(self.ph_m, self.st_m);
        self.ph_s = cmul(self.ph_s, self.st_s);
        self.renorm += 1;
        if self.renorm >= 512 {
            self.renorm = 0;
            let a = self.ph_m.0.hypot(self.ph_m.1).max(1e-12);
            self.ph_m = (self.ph_m.0 / a, self.ph_m.1 / a);
            let b = self.ph_s.0.hypot(self.ph_s.1).max(1e-12);
            self.ph_s = (self.ph_s.0 / b, self.ph_s.1 / b);
        }
        let (mi, mq, si, sq) = (
            v * self.ph_m.0,
            v * self.ph_m.1,
            v * self.ph_s.0,
            v * self.ph_s.1,
        );
        let i = self.bidx;
        self.smi += mi - self.bmi[i];
        self.bmi[i] = mi;
        self.smq += mq - self.bmq[i];
        self.bmq[i] = mq;
        self.ssi += si - self.bsi[i];
        self.bsi[i] = si;
        self.ssq += sq - self.bsq[i];
        self.bsq[i] = sq;
        self.bidx += 1;
        if self.bidx >= self.len {
            self.bidx = 0;
        }
        let len = self.len as f64;
        let em = self.smi.hypot(self.smq) / len;
        let es = self.ssi.hypot(self.ssq) / len;
        let dec = 1.0 - 1.0 / (0.6 * FS);
        self.max_m = em.max(self.max_m * dec + em * (1.0 - dec));
        self.max_s = es.max(self.max_s * dec + es * (1.0 - dec));
        let ref_m = self.max_m.max(0.3 * self.max_s).max(1e-9);
        let ref_s = self.max_s.max(0.3 * self.max_m).max(1e-9);
        let atc = ref_m.max(ref_s) > ATC_RATIO * ref_m.min(ref_s);
        let x = if atc {
            em / ref_m - es / ref_s
        } else {
            2.0 * (em - es) / (ref_m + ref_s)
        };
        let m = if x > HYST {
            true
        } else if x < -HYST {
            false
        } else {
            self.mark
        };
        if self.fsm == 0 {
            if self.mark && !m {
                self.fsm = 1;
                self.bit = 0;
                self.code = 0;
                self.soft = 0.0;
                self.cnt = 0.5 * self.bit_samples;
            }
        } else {
            self.cnt -= 1.0;
            if self.cnt <= 0.0 {
                self.sample_bit(x);
            }
        }
        self.mark = m;
    }

    pub fn feed(&mut self, x: &[f32]) {
        for &v in x {
            let v = if v.is_finite() {
                v.clamp(-1e6, 1e6)
            } else {
                0.0
            };
            self.ring[self.ring_pos] = v;
            self.ring_pos = (self.ring_pos + 1) % NFFT;
            self.since_frame += 1;
            if self.since_frame >= HOP {
                self.since_frame = 0;
                self.frame();
            }
            self.pos += 1;
            if self.locked {
                self.demod(v as f64);
                if !(self.smi.is_finite() && self.ssi.is_finite() && self.max_m.is_finite()) {
                    self.clear_demod();
                }
            }
        }
    }

    /// 0 searching, 1 locked to a pair, 2 receiving characters.
    pub fn state(&self) -> u8 {
        if !self.locked {
            0
        } else if self.last_char_at > 0 && self.pos - self.last_char_at < 3 * FS as u64 {
            2
        } else {
            1
        }
    }

    /// 0 .. 1: how clean the signal is.
    pub fn quality(&self) -> f32 {
        if !self.locked {
            return 0.0;
        }
        let snr = 10.0 * self.ratio.max(1.0).log10();
        let q = ((snr - 20.0) / 25.0).clamp(0.0, 1.0) as f32;
        q * (0.3 + 0.7 * self.eye)
    }

    pub fn snr_db(&self) -> f32 {
        (10.0 * self.ratio.max(1.0).log10()) as f32
    }
}

/// The RTTY receiver: upper sideband front end and [`RttyDecoder`].
pub struct RttyReceiver {
    pub(super) front: UsbFront,
    pub(super) audio: Vec<f32>,
    pub dec: RttyDecoder,
    pub(super) level: f32,
    pub(super) line: String,
    pub(super) decodes: u64,
}

impl Default for RttyReceiver {
    fn default() -> Self {
        Self::new()
    }
}
