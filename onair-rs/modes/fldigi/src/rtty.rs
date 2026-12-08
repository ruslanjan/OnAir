// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! RTTY: ITA2 (Baudot) FSK, 1 start, 5 data (LSB first), 1.5 stop bits; 45.45 / 50 / 75 / 100 baud, shifts 170 / 200 / 425 /
//! 450 / 850 / 85 Hz. Port of core/src/hfdig/hfdig_rtty.cpp: spectrum of the audio, pair search at the chosen shift, one bit of
//! integration at each tone, ATC decision, start edge, bit sampling, stop bit check. The decoder finds the pair of tones itself
//! (300 .. 3300 Hz).

use crate::common::{AUDIO_RATE, AudioSource, FftC, UsbFront, UsbTx, keep_tail};
use onair_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TextOut,
};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("rtty");
const FS: f64 = AUDIO_RATE;
const NFFT: usize = 2048;
const HOP: usize = 1024;
const BIN_HZ: f64 = FS / NFFT as f64;
const BIN_LO: usize = 77;
const BIN_HI: usize = 844;
const LOCK_RATIO: f64 = 251.0;
const LOCK_RATIO_WEAK: f64 = 40.0;
const UNLOCK_RATIO: f64 = 30.0;
const HYST: f64 = 0.05;
const ATC_RATIO: f64 = 3.0;
const LOCK_FRAMES: i32 = 5;
const UNLOCK_FRAMES: i32 = 12;
const RELINK_FRAMES: i32 = 4;

pub const BAUDS: [f64; 4] = [45.45, 50.0, 75.0, 100.0];
pub const SHIFTS: [f64; 6] = [170.0, 200.0, 425.0, 450.0, 850.0, 85.0];
const BAUD_NAMES: [&str; 4] = ["45.45", "50", "75", "100"];
const SHIFT_NAMES: [&str; 6] = ["170", "200", "425", "450", "850", "85"];

const LETTERS: [u8; 32] = [
    0, b'E', b'\n', b'A', b' ', b'S', b'I', b'U', b'\r', b'D', b'R', b'J', b'N', b'F', b'C', b'K',
    b'T', b'Z', b'L', b'W', b'H', b'Y', b'P', b'Q', b'O', b'B', b'G', 0, b'M', b'X', b'V', 0,
];
const FIGURES: [u8; 32] = [
    0, b'3', b'\n', b'-', b' ', b'\'', b'8', b'7', b'\r', b'$', b'4', 0, b',', b'!', b':', b'(',
    b'5', b'"', b')', b'2', b'#', b'6', b'0', b'1', b'9', b'?', b'&', 0, b'.', b'/', b';', 0,
];
const FIGS: usize = 27;
const LTRS: usize = 31;
/// What the test transmission sends in one loop.
pub const TEST_TEXT: &str = "RYRYRY CQ CQ DE ONAIR TEST 0123456789 1/2 -.:? THE QUICK BROWN FOX\n";

/// The RTTY decoder on 8 kHz audio.
pub struct RttyDecoder {
    pub baud_idx: usize,
    pub shift_idx: usize,
    pub reverse: bool,
    pub unshift: bool,
    baud: f64,
    shift: f64,
    pos: u64,
    last_char_at: u64,
    win: Vec<f32>,
    ring: Vec<f32>,
    ring_pos: usize,
    since_frame: usize,
    pw: Vec<f32>,
    scratch: Vec<f32>,
    fft: FftC,
    fbuf: Vec<Complex32>,
    frames: u32,
    pub locked: bool,
    lo_hz: f64,
    hi_hz: f64,
    weak_frames: i32,
    relink_frames: i32,
    relink_lo: f64,
    cand_lo: f64,
    cand_frames: i32,
    ratio: f64,
    len: usize,
    bit_samples: f64,
    bmi: Vec<f64>,
    bmq: Vec<f64>,
    bsi: Vec<f64>,
    bsq: Vec<f64>,
    smi: f64,
    smq: f64,
    ssi: f64,
    ssq: f64,
    bidx: usize,
    ph_m: (f64, f64),
    ph_s: (f64, f64),
    st_m: (f64, f64),
    st_s: (f64, f64),
    renorm: u32,
    max_m: f64,
    max_s: f64,
    mark: bool,
    fsm: u8,
    cnt: f64,
    bit: u32,
    code: usize,
    soft: f64,
    figs: bool,
    eye: f32,
    /// New text since the caller last took it.
    pub out: String,
    pub chars: u64,
    pub framing_errors: u64,
    pub mark_hz: f64,
    pub space_hz: f64,
}

impl Default for RttyDecoder {
    fn default() -> Self {
        Self::new()
    }
}

fn cmul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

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

    fn unlock(&mut self) {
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

    fn clear_demod(&mut self) {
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

    fn set_tones(&mut self) {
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

    fn bin_peak(&self, k: usize) -> f64 {
        self.pw[k - 1].max(self.pw[k]).max(self.pw[k + 1]) as f64
    }

    fn floor_level(&mut self) -> f64 {
        self.scratch.clear();
        self.scratch.extend_from_slice(&self.pw[BIN_LO..=BIN_HI]);
        let m = self.scratch.len() / 2;
        self.scratch
            .select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        (self.scratch[m] as f64).max(1e-12)
    }

    fn centroid(&self, k: usize, fl: f64) -> f64 {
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

    fn frame(&mut self) {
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

    fn emit(&mut self, c: usize) {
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

    fn sample_bit(&mut self, x: f64) {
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

    fn demod(&mut self, v: f64) {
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
    front: UsbFront,
    audio: Vec<f32>,
    pub dec: RttyDecoder,
    level: f32,
    line: String,
    decodes: u64,
}

impl Default for RttyReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl RttyReceiver {
    pub fn new() -> Self {
        RttyReceiver {
            front: UsbFront::new(),
            audio: Vec::new(),
            dec: RttyDecoder::new(),
            level: -200.0,
            line: String::new(),
            decodes: 0,
        }
    }
}

impl Receiver for RttyReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.audio.clear();
        self.front.process(iq, &mut self.audio);
        self.level = self.front.level_peek();
        self.dec.feed(&self.audio);
        if !self.dec.out.is_empty() {
            let t = std::mem::take(&mut self.dec.out);
            // one decode per line of text
            for c in t.chars() {
                if c == '\n' {
                    let l = self.line.trim().to_string();
                    if !l.is_empty() {
                        self.decodes += 1;
                        out.decodes.push(
                            Decode::new(ID, l)
                                .field("mark_hz", format!("{:.0}", self.dec.mark_hz))
                                .field("space_hz", format!("{:.0}", self.dec.space_hz))
                                .field("baud", BAUD_NAMES[self.dec.baud_idx])
                                .field("shift_hz", SHIFT_NAMES[self.dec.shift_idx]),
                        );
                    }
                    self.line.clear();
                } else {
                    self.line.push(c);
                    keep_tail(&mut self.line, 200);
                }
            }
            out.text.push(TextOut {
                channel: "rx".into(),
                text: t,
            });
        }
    }
    fn status(&self) -> RxStatus {
        let st = self.dec.state();
        RxStatus {
            locked: st > 0,
            level_db: self.level,
            snr_db: self.dec.locked.then(|| self.dec.snr_db()),
            text: match st {
                0 => "searching".into(),
                _ => format!(
                    "mark {:.0} Hz, space {:.0} Hz, {} bd, quality {:.0} %, {} chars, {} framing errors",
                    self.dec.mark_hz,
                    self.dec.space_hz,
                    BAUD_NAMES[self.dec.baud_idx],
                    self.dec.quality() * 100.0,
                    self.dec.chars,
                    self.dec.framing_errors
                ),
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.front.reset();
        self.dec.reset();
        self.line.clear();
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice("baud", "Baud", BAUD_NAMES[self.dec.baud_idx], &BAUD_NAMES),
            Param::choice(
                "shift",
                "Shift (Hz)",
                SHIFT_NAMES[self.dec.shift_idx],
                &SHIFT_NAMES,
            ),
            Param::bool(
                "reverse",
                "Reverse (mark is the upper tone)",
                self.dec.reverse,
            ),
            Param::bool("unshift", "Unshift on space", self.dec.unshift),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Format(format!("\"{value}\" for {key}"));
        match key {
            "baud" => {
                self.dec.baud_idx = BAUD_NAMES
                    .iter()
                    .position(|b| *b == value)
                    .ok_or_else(bad)?;
            }
            "shift" => {
                self.dec.shift_idx = SHIFT_NAMES
                    .iter()
                    .position(|b| *b == value)
                    .ok_or_else(bad)?;
            }
            "reverse" => self.dec.reverse = value.parse().map_err(|_| bad())?,
            "unshift" => {
                self.dec.unshift = value.parse().map_err(|_| bad())?;
                return Ok(());
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        self.dec.apply_config();
        Ok(())
    }
}

/// RTTY test audio: a looping transmission of the text, amplitude 0.5 (hfdig_rtty.cpp `RttyTestAudio`).
pub struct RttyAudio {
    segs: Vec<(bool, f64)>,
    idx: usize,
    rem: f64,
    step: f64,
    mark_w: f64,
    space_w: f64,
    phase: f64,
}

impl RttyAudio {
    pub fn new(baud_idx: usize, shift_idx: usize, reverse: bool, low_hz: f64, text: &str) -> Self {
        let step = BAUDS[baud_idx.min(3)] / FS;
        let lo = if low_hz > 0.0 { low_hz } else { 2125.0 };
        let hi = lo + SHIFTS[shift_idx.min(5)];
        let (m, s) = if reverse { (hi, lo) } else { (lo, hi) };
        let mut segs = vec![(true, 20.0)];
        let put = |segs: &mut Vec<(bool, f64)>, code: usize| {
            segs.push((false, 1.0));
            for b in 0..5 {
                segs.push(((code >> b) & 1 != 0, 1.0));
            }
            segs.push((true, 1.5));
        };
        put(&mut segs, LTRS);
        let mut figs = false;
        for ch in text.bytes() {
            if ch == b'\n' {
                put(&mut segs, 8);
                put(&mut segs, 2);
                continue;
            }
            let (code, need_figs) = match LETTERS.iter().position(|&c| c == ch && c != 0) {
                Some(k) => (k, false),
                None => match FIGURES.iter().position(|&c| c == ch && c != 0) {
                    Some(k) => (k, true),
                    None => continue,
                },
            };
            if code != 4 && need_figs != figs {
                put(&mut segs, if need_figs { FIGS } else { LTRS });
                figs = need_figs;
            }
            put(&mut segs, code);
        }
        segs.push((true, 20.0));
        let rem = segs[0].1;
        RttyAudio {
            segs,
            idx: 0,
            rem,
            step,
            mark_w: 2.0 * PI * m / FS,
            space_w: 2.0 * PI * s / FS,
            phase: 0.0,
        }
    }
}

impl AudioSource for RttyAudio {
    fn fill(&mut self, out: &mut [f32]) {
        for o in out {
            self.rem -= self.step;
            while self.rem <= 0.0 {
                self.idx = (self.idx + 1) % self.segs.len();
                self.rem += self.segs[self.idx].1;
            }
            self.phase += if self.segs[self.idx].0 {
                self.mark_w
            } else {
                self.space_w
            };
            if self.phase > 2.0 * PI {
                self.phase -= 2.0 * PI;
            }
            *o = (0.5 * self.phase.sin()) as f32;
        }
    }
}

/// The RTTY test signal: [`TEST_TEXT`] at 45.45 baud, 170 Hz shift, the lower tone at 2125 Hz, on the upper sideband.
pub struct RttyGen(UsbTx);

impl RttyGen {
    pub fn new(baud_idx: usize, shift_idx: usize, reverse: bool, low_hz: f64, text: &str) -> Self {
        RttyGen(UsbTx::new(Box::new(RttyAudio::new(
            baud_idx, shift_idx, reverse, low_hz, text,
        ))))
    }
}

impl Default for RttyGen {
    fn default() -> Self {
        Self::new(0, 0, false, 2125.0, TEST_TEXT)
    }
}

impl Generator for RttyGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::{Opt, abuse, run};

    fn count(text: &str) -> usize {
        text.matches("THE QUICK BROWN FOX").count()
    }

    #[test]
    fn clean_and_noise() {
        // one loop is about 9 s at 45.45 baud
        let mut g = RttyGen::default();
        let mut rx = RttyReceiver::new();
        let r = run(
            &mut g,
            &mut rx,
            &Opt {
                seconds: 20.0,
                ..Opt::default()
            },
        );
        assert!(r.text.contains(TEST_TEXT.trim_end()), "{:?}", r.text);
        let decs: Vec<_> = r.out.iter().flat_map(|o| o.decodes.iter()).collect();
        assert!(decs.iter().any(|d| d.summary == TEST_TEXT.trim_end()));
        // 0 dB in 3 kHz (a 170 Hz pair needs much less)
        let mut g = RttyGen::default();
        let mut rx = RttyReceiver::new();
        let r = run(
            &mut g,
            &mut rx,
            &Opt {
                seconds: 20.0,
                snr_db: Some(-3.0),
                ..Opt::default()
            },
        );
        assert!(count(&r.text) >= 1, "{:?}", r.text);
    }

    #[test]
    fn offsets_and_other_settings() {
        // tuning error 75 Hz, clock 200 ppm, 75 baud 850 Hz reversed
        let mut g = RttyGen::new(2, 4, true, 1000.0, TEST_TEXT);
        let mut rx = RttyReceiver::new();
        rx.set_param("baud", "75").unwrap();
        rx.set_param("shift", "850").unwrap();
        rx.set_param("reverse", "true").unwrap();
        let r = run(
            &mut g,
            &mut rx,
            &Opt {
                seconds: 17.0,
                cfo_hz: 75.0,
                ppm: 200.0,
                snr_db: Some(10.0),
                ..Opt::default()
            },
        );
        assert!(count(&r.text) >= 2, "{:?}", r.text);
    }

    #[test]
    fn block_sizes() {
        let mut texts = Vec::new();
        for b in [1, 37, 4096] {
            let mut g = RttyGen::default();
            let mut rx = RttyReceiver::new();
            let r = run(
                &mut g,
                &mut rx,
                &Opt {
                    seconds: 12.0,
                    block: b,
                    ..Opt::default()
                },
            );
            texts.push(r.text);
        }
        assert!(!texts[0].is_empty());
        assert_eq!(texts[0], texts[1]);
        assert_eq!(texts[0], texts[2]);
    }

    #[test]
    fn bad_input() {
        abuse(&mut RttyReceiver::new());
        // noise alone prints (almost) nothing
        let mut rx = RttyReceiver::new();
        struct Silence;
        impl Generator for Silence {
            fn mode(&self) -> ModeId {
                ID
            }
            fn generate(&mut self, out: &mut [Complex32]) {
                out.iter_mut().for_each(|v| *v = Complex32::default());
            }
        }
        let r = run(
            &mut Silence,
            &mut rx,
            &Opt {
                seconds: 20.0,
                snr_db: Some(0.0),
                ..Opt::default()
            },
        );
        assert!(r.text.len() < 10, "{:?}", r.text);
    }
}
