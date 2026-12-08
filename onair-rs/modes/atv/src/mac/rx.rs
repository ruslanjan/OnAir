// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MAC television receiver (port of `mac_rx.cpp`): D2-MAC/packet and
//! D-MAC/packet over FM.
//!
//! FM discriminator, the linear de-emphasis, a polyphase interpolator onto
//! the 20.25 MHz line grid locked by a timing loop on the duobinary
//! transitions. Acquisition: the line sync words (W1 / W2 alternate line by
//! line) averaged over 48 lines for every position of the line, for both
//! burst formats; frame sync from the 96-bit sequence of line 625. Per line:
//! clamp, the burst, the colour difference (349 samples, 3:1) and the
//! luminance (697 samples, 3:2) into a 576-line picture, line 624
//! references for the levels, line 625 for the SDF (aspect, scrambling,
//! channel id). Packets: energy dispersal removed, de-interleaved, Golay
//! header, the service identification (channel and network name, the sound
//! address, conditional access), companded 32 kHz sound. EuroCrypt is
//! detected, never descrambled.

use super::proto::*;
use crate::util::{Iir1, kaiser, picture, power_db, sanitize, sinc};
use onair_core::{AudioBlock, Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use onair_dsp::AudioResampler;
use std::collections::BTreeMap;
use std::f64::consts::PI;

const TAPS: usize = 16;
const PHASES: usize = 256;
const ACQ_LINES: usize = 48;
const TIMING_SLOPE: f64 = 1.2;
const PACKETS_PER_FRAME: usize = 82;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Search,
    Track,
}

#[derive(Clone, Debug, Default)]
pub struct MacInfo {
    pub tracking: bool,
    pub framed: bool,
    pub variant: Option<Variant>,
    pub channel_name: String,
    pub network_name: String,
    pub country: String,
    pub sat_channel: i32,
    pub sdf: Option<Sdf>,
    pub ca_system: String,
    pub sound_address: Option<u16>,
    pub sound_scrambled: bool,
    pub packets: u64,
    pub packets_corrected: u64,
    pub sound_packets: u64,
    pub sound_errors: u64,
    pub ecm_packets: u64,
    pub fsw_found: u64,
    pub frames: u64,
    pub snr_db: f32,
    pub sync_quality: f32,
    pub inverted: bool,
}

pub struct MacRx {
    id: ModeId,
    fs: f64,
    prev: Complex32,
    deem: Iir1,
    invert: bool,
    hz_scale: f32,
    buf: Vec<f32>,
    base: i64,
    ptab: Vec<f32>,
    mode: Mode,
    variant: Variant,
    o: f64,
    step: f64,
    step_nom: f64,
    scan_from: i64,
    line_no: Option<usize>,
    fsw_mismatch: u32,
    gain: f32,
    clamp_off: f32,
    eye_err: f64,
    eye_n: u32,
    lsw_ok_win: u32,
    lsw_win: u32,
    lsw_bad_run: u32,
    last_fsw_line: i64,
    line_counter: i64,
    black: f32,
    white: f32,
    calib: bool,
    luma: Vec<f32>,
    chroma: Vec<f32>,
    have_line: Vec<bool>,
    pk: [Vec<u8>; 2],
    pk_fill: [usize; 2],
    pk_count: [usize; 2],
    si: SiAssembler,
    sound_addr: Option<u16>,
    ecm_addr: Option<u16>,
    sound_from_si: bool,
    sound_cand: BTreeMap<u16, u32>,
    last_sound_ci: Option<u8>,
    j17: Iir1,
    aud: Vec<f32>,
    rs: AudioResampler,
    accm: bool,
    vconf_wide: Option<bool>,
    ca_byte: Option<u8>,
    pub info: MacInfo,
    frame_n: u64,
    level_db: f32,
    decodes: u64,
    pending: Vec<Decode>,
    images: Vec<onair_core::ImageOut>,
    scratch: Vec<Complex32>,
    tbl_t: f64,
    t: f64,
}

impl MacRx {
    pub fn new(id: ModeId, fs: f64) -> MacRx {
        let mut ptab = vec![0f32; PHASES * TAPS];
        let fc = (9.5e6f64).min(0.48 * fs) / fs;
        for p in 0..PHASES {
            let fr = p as f64 / PHASES as f64;
            let mut row = [0f64; TAPS];
            let mut s = 0.0;
            for (t, r) in row.iter_mut().enumerate() {
                let tau = (t as f64 - (TAPS as f64 / 2.0 - 1.0)) - fr;
                *r = 2.0 * fc * sinc(2.0 * fc * tau) * kaiser(tau / (TAPS as f64 / 2.0 + 0.5), 5.0);
                s += *r;
            }
            for t in 0..TAPS {
                ptab[p * TAPS + t] = (row[t] / s) as f32;
            }
        }
        let mut deem = de_emphasis(fs);
        deem.settle(0.0);
        MacRx {
            id,
            fs,
            prev: Complex32::new(1.0, 0.0),
            deem,
            invert: false,
            hz_scale: (fs / (2.0 * PI) / DEV_HZ_PER_V) as f32,
            buf: Vec::new(),
            base: 0,
            ptab,
            mode: Mode::Search,
            variant: Variant::D2,
            o: 0.0,
            step: fs / CLOCK_HZ,
            step_nom: fs / CLOCK_HZ,
            scan_from: 0,
            line_no: None,
            fsw_mismatch: 0,
            gain: 1.0,
            clamp_off: 0.0,
            eye_err: 0.0,
            eye_n: 0,
            lsw_ok_win: 0,
            lsw_win: 0,
            lsw_bad_run: 0,
            last_fsw_line: -100_000,
            line_counter: 0,
            black: 0.0,
            white: 1.0,
            calib: false,
            luma: vec![0.0; (LINES + 1) * LUMA_N],
            chroma: vec![0.5; (LINES + 1) * CHROMA_N],
            have_line: vec![false; LINES + 1],
            pk: [vec![0; PACKET_BITS], vec![0; PACKET_BITS]],
            pk_fill: [0; 2],
            pk_count: [0; 2],
            si: SiAssembler::default(),
            sound_addr: None,
            ecm_addr: None,
            sound_from_si: false,
            sound_cand: BTreeMap::new(),
            last_sound_ci: None,
            j17: {
                let (w1, w2) = (3000.0, 3000.0 * 75f64.sqrt());
                Iir1::shelf(w2 / (2.0 * PI), w1 / (2.0 * PI), 75f64.sqrt(), 32000.0)
            },
            aud: Vec::new(),
            rs: AudioResampler::with_passband(32000.0, 48000.0, 0.45),
            accm: false,
            vconf_wide: None,
            ca_byte: None,
            info: MacInfo::default(),
            frame_n: 0,
            level_db: -120.0,
            decodes: 0,
            pending: Vec::new(),
            images: Vec::new(),
            scratch: Vec::new(),
            tbl_t: 0.0,
            t: 0.0,
        }
    }

    fn total(&self) -> i64 {
        self.base + self.buf.len() as i64
    }

    fn at(&self, x: f64) -> f32 {
        if !x.is_finite() {
            return 0.5;
        }
        let fl = x.floor();
        let mut i0 = fl as i64;
        let mut ph = ((x - fl) * PHASES as f64 + 0.5) as usize;
        if ph >= PHASES {
            ph = 0;
            i0 += 1;
        }
        let s = i0 - TAPS as i64 / 2 + 1 - self.base;
        if s < 0 || s + TAPS as i64 > self.buf.len() as i64 {
            return 0.5;
        }
        let b = &self.buf[s as usize..s as usize + TAPS];
        let h = &self.ptab[ph * TAPS..(ph + 1) * TAPS];
        h.iter().zip(b).map(|(a, b)| a * b).sum()
    }

    fn raw(&self, x: f64) -> f32 {
        let i = x.round() as i64 - self.base;
        if i >= 0 && i < self.buf.len() as i64 {
            self.buf[i as usize]
        } else {
            0.5
        }
    }

    fn acquire(&mut self) -> bool {
        let line_len = LINE_SAMPLES as f64 * self.step;
        let need = ((ACQ_LINES + 2) as f64 * line_len) as i64 + 64;
        if self.scan_from < self.base + 64 {
            self.scan_from = self.base + 64;
        }
        if self.total() - self.scan_from < need {
            return false;
        }
        let a = self.scan_from as f64 + 16.0;
        let step = self.step;
        let mut th = 0f64;
        let mut thn = 0;
        for l in (0..ACQ_LINES).step_by(3) {
            for s in (0..LINE_SAMPLES).step_by(7) {
                th += (self.raw(a + (l * LINE_SAMPLES + s) as f64 * step) - 0.5).abs() as f64;
                thn += 1;
            }
        }
        let th = (th / thn.max(1) as f64) as f32;
        const PAD: i64 = 8;
        let mut q = vec![0f32; LINE_SAMPLES + 2 * PAD as usize];
        let mut acc = vec![vec![vec![0f64; LINE_SAMPLES]; 2]; 2];
        let vs = [Variant::D2, Variant::D];
        let offs: Vec<[i64; 6]> = vs
            .iter()
            .map(|v| std::array::from_fn(|b| v.bit_sample(b + 1)))
            .collect();
        let tm: [f32; 6] = std::array::from_fn(|b| if lsw_bit(true, b) == 1 { 1.0 } else { -1.0 });
        for l in 0..ACQ_LINES {
            let lb = a + l as f64 * line_len;
            for s in -PAD..LINE_SAMPLES as i64 + PAD {
                q[(s + PAD) as usize] = (self.raw(lb + s as f64 * step) - 0.5).abs() - th;
            }
            let sg = if l & 1 == 1 { -1.0 } else { 1.0 };
            let half = usize::from(l >= ACQ_LINES / 2);
            for v in 0..2 {
                let of = &offs[v];
                let ac = &mut acc[v][half];
                for (k, x) in ac.iter_mut().enumerate() {
                    let base = k as i64 + PAD;
                    let mut c = 0f32;
                    for b in 0..6 {
                        c += tm[b] * q[(base + of[b]) as usize];
                    }
                    *x += sg * c as f64;
                }
            }
        }
        let n = LINE_SAMPLES;
        let (mut best_ratio, mut best_k, mut best_v) = (0f64, 0usize, 0usize);
        for v in 0..2 {
            let (mut mx, mut mean, mut km) = (0f64, 0f64, 0);
            for k in 0..n {
                let mut vb = 0f64;
                for d in -3i64..=3 {
                    vb = vb.max(acc[v][1][((k as i64 + d).rem_euclid(n as i64)) as usize].abs());
                }
                let x = acc[v][0][k].abs() + vb;
                mean += x;
                if x > mx {
                    mx = x;
                    km = k;
                }
            }
            mean /= n as f64;
            let r = mx / (mean + 1e-9);
            if r > best_ratio {
                best_ratio = r;
                best_k = km;
                best_v = v;
            }
        }
        if best_ratio < 5.0 {
            self.scan_from += (ACQ_LINES as f64 * line_len) as i64;
            return true;
        }
        let peak = |v: &[f64], around: usize| -> f64 {
            let (mut km, mut mx) = (around, -1f64);
            for d in -4i64..=4 {
                let k = ((around as i64 + d).rem_euclid(n as i64)) as usize;
                if v[k].abs() > mx {
                    mx = v[k].abs();
                    km = k;
                }
            }
            let y0 = v[(km + n - 1) % n].abs();
            let y2 = v[(km + 1) % n].abs();
            let den = y0 - 2.0 * mx + y2;
            let mut k = km as f64
                + if den < 0.0 {
                    0.5 * (y0 - y2) / den
                } else {
                    0.0
                };
            if k - around as f64 > n as f64 / 2.0 {
                k -= n as f64;
            }
            if around as f64 - k > n as f64 / 2.0 {
                k += n as f64;
            }
            k
        };
        let ka = peak(&acc[best_v][0], best_k);
        let kb = peak(&acc[best_v][1], best_k);
        let drift = (kb - ka) / (ACQ_LINES / 2) as f64;
        if drift.abs() < 0.3 {
            self.step *= 1.0 + drift / n as f64;
            best_k = ((0.5 * (ka + kb) + 0.5 * drift).round() as i64).rem_euclid(n as i64) as usize;
        }
        let v = vs[best_v];
        let nb = v.burst_bits();
        let lm = ACQ_LINES / 2;
        let line_len2 = LINE_SAMPLES as f64 * self.step;
        let pos = |l: usize, fr: f64, i: usize| -> f64 {
            a + l as f64 * line_len2 - lm as f64 * (line_len2 - line_len)
                + (best_k as f64 + fr + v.bit_sample(i) as f64) * self.step
        };
        let (mut m1, mut n1) = (0f64, 0);
        for l in lm..lm + 8 {
            for i in 1..=nb {
                m1 += (self.at(pos(l, 0.0, i)) - 0.5).abs() as f64;
                n1 += 1;
            }
        }
        m1 /= n1.max(1) as f64;
        let (mut amp, mut an) = (0f64, 0);
        for l in lm..lm + 8 {
            for i in 1..=nb {
                let x = (self.at(pos(l, 0.0, i)) - 0.5).abs() as f64;
                if x > m1 {
                    amp += x;
                    an += 1;
                }
            }
        }
        let amp = (amp / an.max(1) as f64).max(0.05);
        let (mut best_d, mut best_frac) = (f64::MAX, 0.0);
        for fi in -4..=4 {
            let fr = fi as f64 * 0.125;
            let mut dsum = 0.0;
            for l in lm..lm + 8 {
                for i in 7..=nb {
                    let y = (self.at(pos(l, fr, i)) - 0.5).abs() as f64 / amp;
                    dsum += y.min((y - 1.0).abs());
                }
            }
            if dsum < best_d {
                best_d = dsum;
                best_frac = fr;
            }
        }
        self.variant = v;
        self.o = a + lm as f64 * line_len + (best_k as f64 + best_frac) * self.step;
        self.gain = (amp / DATA_AMP as f64) as f32;
        self.mode = Mode::Track;
        self.line_no = None;
        self.fsw_mismatch = 0;
        self.lsw_bad_run = 0;
        self.pk_fill = [0; 2];
        self.pk_count = [0; 2];
        true
    }

    fn val(&self, s: f64) -> f32 {
        (self.at(self.o + s * self.step) - 0.5 - self.clamp_off) / self.gain + 0.5
    }

    fn decode_line(&mut self) {
        let v = self.variant;
        let (mut cl, mut cq) = (0f32, 0f32);
        for s in 213..=223 {
            let x = self.at(self.o + s as f64 * self.step);
            cl += x;
            cq += x * x;
        }
        cl /= 11.0;
        cq = cq / 11.0 - cl * cl;
        cl -= 0.5;
        let is625 = self.line_no == Some(625);
        let nbn = v.burst_bits();
        let nb = nbn;
        let maxb = v.line625_bits() + 4;
        let mut a = vec![0i8; maxb];
        let mut bits = vec![0u8; maxb];
        let mut y = vec![0f32; maxb];
        let decide =
            |this: &Self, i0: usize, i1: usize, a: &mut [i8], bits: &mut [u8], y: &mut [f32]| {
                for i in i0..=i1 {
                    let x = (this.val(v.bit_sample(i) as f64) - 0.5) / DATA_AMP;
                    y[i] = x;
                    a[i] = if x.abs() > 0.5 {
                        if x > 0.0 { 1 } else { -1 }
                    } else {
                        0
                    };
                    bits[i] = (a[i] != 0) as u8;
                }
            };
        decide(self, 1, nbn, &mut a, &mut bits, &mut y);
        let (mut e1, mut e2) = (0, 0);
        for b in 0..6 {
            e1 += (bits[b + 1] != lsw_bit(true, b)) as u32;
            e2 += (bits[b + 1] != lsw_bit(false, b)) as u32;
        }
        let lsw_ok = e1.min(e2) <= 1;
        self.lsw_win += 1;
        self.lsw_ok_win += lsw_ok as u32;
        self.lsw_bad_run = if lsw_ok { 0 } else { self.lsw_bad_run + 1 };
        let fe: usize = (0..96).filter(|&i| bits[i + 7] != fsd_bit(i)).count();
        let fsw = fe <= 12 || fe >= 84;
        if fsw {
            self.info.fsw_found += 1;
            if self.line_no != Some(625) {
                self.fsw_mismatch += 1;
                if self.line_no.is_none() || self.fsw_mismatch >= 2 {
                    self.line_no = Some(625);
                    self.fsw_mismatch = 0;
                    self.have_line.iter_mut().for_each(|h| *h = false);
                }
            } else {
                self.fsw_mismatch = 0;
            }
            self.last_fsw_line = self.line_counter;
        }
        if !is625 && !fsw && cq < 0.004 * self.gain * self.gain {
            self.clamp_off = cl;
        }
        if self.line_no != Some(625) {
            let (mut e, mut ne) = (0f64, 0);
            let sp = v.bit_spacing() as f64;
            for i in 1..nb {
                if a[i] == a[i + 1] {
                    continue;
                }
                let am = if i > 1 { a[i - 1] as f32 } else { 0.0 };
                let ap = if i + 2 <= nb { a[i + 2] as f32 } else { 0.0 };
                let rf = 9.0 / 16.0 * (a[i] + a[i + 1]) as f32 - 1.0 / 16.0 * (am + ap);
                let m = (self.val(v.bit_sample(i) as f64 + 0.5 * sp) - 0.5) / DATA_AMP;
                e += ((m - rf) * if a[i + 1] > a[i] { 1.0 } else { -1.0 }) as f64;
                ne += 1;
            }
            if ne > 8 && lsw_ok {
                let tau = e / ne as f64 / TIMING_SLOPE * sp;
                self.o += -0.25 * tau * self.step;
                self.step *= 1.0 - 0.004 * tau / LINE_SAMPLES as f64;
                self.step = self
                    .step
                    .clamp(self.step_nom * 0.999, self.step_nom * 1.001);
            }
            let (mut amp_acc, mut an) = (0f32, 0);
            for i in 7..=nb {
                let x = y[i];
                if a[i] != 0 {
                    self.eye_err += ((x.abs() - 1.0) * (x.abs() - 1.0)) as f64;
                    amp_acc += x.abs();
                    an += 1;
                } else {
                    self.eye_err += (x * x) as f64;
                }
                self.eye_n += 1;
            }
            if an > 10 && lsw_ok {
                let g = amp_acc / an as f32;
                self.gain *= 1.0 + 0.02 * (g - 1.0);
            }
        }
        if let Some(ln) = self.line_no {
            if (1..=DATA_LINES).contains(&ln) {
                let pr = prbs_frame(v);
                let per = v.line625_bits();
                if ln == 1 {
                    self.pk_fill = [0; 2];
                    self.pk_count = [0; 2];
                }
                for s in 0..v.subframes() {
                    for i in 0..SUBFRAME_BITS {
                        let bit = 7 + s * SUBFRAME_BITS + i;
                        if self.pk_count[s] >= PACKETS_PER_FRAME {
                            break;
                        }
                        let f = self.pk_fill[s];
                        self.pk[s][f] = bits[bit] ^ pr[(ln - 1) * per + (bit - 7)];
                        self.pk_fill[s] += 1;
                        if self.pk_fill[s] == PACKET_BITS {
                            let p = std::mem::take(&mut self.pk[s]);
                            self.packet(&p);
                            self.pk[s] = p;
                            self.pk_fill[s] = 0;
                            self.pk_count[s] += 1;
                        }
                    }
                }
            }
            if (FIELD1_FIRST..=622).contains(&ln) {
                for j in 0..LUMA_N {
                    self.luma[ln * LUMA_N + j] = self.val((LUMA_FIRST + j) as f64);
                }
                for c in 0..CHROMA_N {
                    self.chroma[ln * CHROMA_N + c] = self.val((CHROMA_FIRST + c) as f64);
                }
                self.have_line[ln] = true;
            }
            if ln == 624 {
                self.line624();
            }
            if ln == 625 {
                decide(self, nbn + 1, v.line625_bits(), &mut a, &mut bits, &mut y);
                let (sdf, _good) = line625_decode(&bits[103..103 + 546]);
                if let Some(s) = sdf {
                    if self
                        .info
                        .sdf
                        .is_none_or(|o| o.mvscg != s.mvscg || o.chid != s.chid)
                    {
                        self.decodes += 1;
                        self.pending.push(
                            Decode::new(
                                self.id,
                                format!(
                                    "Line 625: channel id {:04X}, {}, {}",
                                    s.chid,
                                    if s.wide() { "16:9" } else { "4:3" },
                                    s.vsam_text()
                                ),
                            )
                            .field("chid", format!("{:04X}", s.chid))
                            .field("aspect", if s.wide() { "16:9" } else { "4:3" })
                            .field("scrambling", s.vsam_text()),
                        );
                    }
                    self.info.sdf = Some(s);
                }
                self.end_frame();
            }
        }
        self.line_counter += 1;
        if let Some(ln) = self.line_no {
            self.line_no = Some(if ln == 625 { 1 } else { ln + 1 });
        }
        if self.line_counter - self.last_fsw_line > 4 * LINES as i64 {
            self.line_no = None;
        }
        self.o += LINE_SAMPLES as f64 * self.step;
        if self.lsw_bad_run > 60 {
            self.mode = Mode::Search;
            self.scan_from = self.o as i64;
            self.line_no = None;
        }
    }

    fn line624(&mut self) {
        let mean = |this: &Self, s0: usize, s1: usize| -> f32 {
            let (mut s, mut n) = (0f32, 0);
            for x in (s0..=s1).step_by(2) {
                s += this.val(x as f64);
                n += 1;
            }
            s / n.max(1) as f32
        };
        let w = mean(self, REF_WHITE.0, REF_WHITE.1);
        let b = mean(self, REF_BLACK.0, REF_BLACK.1);
        if w - b < -0.3 && !self.invert {
            self.invert = true;
            self.info.inverted = true;
            return;
        }
        if w - b < 0.3 {
            return;
        }
        if !self.calib {
            self.black = b;
            self.white = w;
            self.calib = true;
        } else {
            self.black += 0.2 * (b - self.black);
            self.white += 0.2 * (w - self.white);
        }
    }

    fn end_frame(&mut self) {
        self.info.frames += 1;
        let have = (FIELD1_FIRST..=622).filter(|&l| self.have_line[l]).count();
        if have < 400 {
            return;
        }
        self.frame_n += 1;
        if !self.frame_n.is_multiple_of(3) {
            return;
        }
        let wide = self
            .info
            .sdf
            .map(|s| s.wide())
            .or(self.vconf_wide)
            .unwrap_or(false);
        let (w, h) = (768usize, 576usize);
        let mut rgba = vec![255u8; w * h * 4];
        let bl = if self.calib { self.black } else { 0.0 };
        let sc = if self.calib {
            1.0 / (self.white - self.black).max(0.3)
        } else {
            1.0
        };
        let neutral = vec![0.5f32; CHROMA_N];
        let row = |l: usize| &self.chroma[l * CHROMA_N..(l + 1) * CHROMA_N];
        let (su, sv) = (sc / U_SCALE, sc / V_SCALE);
        for r_out in 0..h {
            let fl = r_out & 1;
            let r = r_out >> 1;
            let first = if fl == 1 { FIELD2_FIRST } else { FIELD1_FIRST };
            let l = first + r;
            let ok_y = l <= 622 && self.have_line[l] && r > 0;
            let ok_a = r > 0 && l > first && self.have_line[l - 1];
            let ok_b0 = l >= first + 2 && self.have_line[l - 2];
            let ok_b1 = l <= 622 && self.have_line[l];
            let a_is_u = chroma_is_u(l - 1);
            let ca: &[f32] = if ok_a { row(l - 1) } else { &neutral };
            let cb0: &[f32] = if ok_b0 {
                row(l - 2)
            } else if ok_b1 {
                row(l)
            } else {
                &neutral
            };
            let cb1: &[f32] = if ok_b1 { row(l) } else { cb0 };
            let yr = &self.luma[l.min(LINES) * LUMA_N..(l.min(LINES) + 1) * LUMA_N];
            let px = &mut rgba[r_out * w * 4..(r_out + 1) * w * 4];
            for x in 0..w {
                let j = (x as f64 + 0.5) * LUMA_N as f64 / w as f64 - 0.5;
                let jj = j.clamp(0.0, LUMA_N as f64 - 1.001);
                let (j0, jf) = (jj as usize, (jj - jj.floor()) as f32);
                let c = ((j + 4.0) / 2.0).clamp(0.0, CHROMA_N as f64 - 1.001);
                let (c0, cf) = (c as usize, (c - c.floor()) as f32);
                let av = ca[c0] + (ca[c0 + 1] - ca[c0]) * cf - 0.5;
                let b0 = cb0[c0] + (cb0[c0 + 1] - cb0[c0]) * cf;
                let b1 = cb1[c0] + (cb1[c0 + 1] - cb1[c0]) * cf;
                let bv = 0.5 * (b0 + b1) - 0.5;
                let by = (if a_is_u { av } else { bv }) * su;
                let ry = (if a_is_u { bv } else { av }) * sv;
                let yy = if ok_y {
                    (yr[j0] + (yr[j0 + 1] - yr[j0]) * jf - bl) * sc
                } else {
                    0.0
                };
                let gy = -(0.299 * ry + 0.114 * by) / 0.587;
                let q = |v: f32| (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8;
                px[4 * x] = q(yy + ry);
                px[4 * x + 1] = q(yy + gy);
                px[4 * x + 2] = q(yy + by);
            }
        }
        let title = format!(
            "{} {}",
            self.variant.name(),
            if self.info.channel_name.is_empty() {
                ""
            } else {
                &self.info.channel_name
            }
        );
        self.images.push(picture(
            "video",
            title.trim(),
            w,
            h,
            &rgba,
            960,
            if wide { 16.0 / 9.0 } else { 4.0 / 3.0 },
        ));
    }

    fn packet(&mut self, bits: &[u8]) {
        let (p, e) = parse_packet(bits);
        self.info.packets += 1;
        if e > 0 {
            self.info.packets_corrected += 1;
        }
        if p.address == 1023 {
            return;
        }
        if p.address == 0 {
            if let Some((_tg, cmds)) = self.si.push(&p) {
                self.si_group(&cmds);
            }
            return;
        }
        if Some(p.address) == self.ecm_addr {
            self.info.ecm_packets += 1;
            return;
        }
        let pt = p.data[0];
        let bc = pt == PT_BC1 || pt == PT_BC2;
        if self.sound_addr.is_none() && bc {
            if self.sound_cand.len() < 64 || self.sound_cand.contains_key(&p.address) {
                let c = self.sound_cand.entry(p.address).or_insert(0);
                *c += 1;
                if *c >= 8 {
                    self.sound_addr = Some(p.address);
                }
            }
            return;
        }
        if Some(p.address) != self.sound_addr || !bc {
            return;
        }
        self.info.sound_packets += 1;
        if let Some(l) = self.last_sound_ci
            && p.ci != (l + 1) & 3
        {
            self.info.sound_errors += 1;
        }
        self.last_sound_ci = Some(p.ci);
        if self.info.sound_scrambled || (!self.sound_from_si && self.info.frames < 50) {
            return;
        }
        let mut x = [0i16; 64];
        self.info.sound_errors += sound_decode(&p.data[1..], false, &mut x) as u64;
        for v in x {
            let s = self.j17.run(v as f32 / 8192.0);
            if self.aud.len() < 48_000 {
                self.aud.push(s);
            }
        }
    }

    fn si_group(&mut self, cmds: &[SiCommand]) {
        for c in cmds {
            if c.ci == CI_NETWORK {
                for p in &c.params {
                    if p.pi == PI_NWO && p.field.len() >= 3 {
                        self.info.sat_channel =
                            (p.field[0] >> 4) as i32 * 10 + (p.field[0] & 15) as i32;
                        self.info.country = si_text(&p.field, 3);
                    } else if p.pi == PI_NWNAME {
                        self.info.network_name = si_text(&p.field, 0);
                    } else if p.pi == PI_LISTX
                        && p.field.len() >= 4
                        && p.field[0] == 1
                        && !self.sound_from_si
                    {
                        let acc = (p.field[2] as u16) << 8 | p.field[3] as u16;
                        if acc & 0x3FF != 0 {
                            self.sound_addr = Some(acc & 0x3FF);
                        }
                    }
                }
            } else if c.ci == CI_TV {
                self.walk(&c.params, false);
            }
        }
        if self.info.channel_name.is_empty() && !self.info.network_name.is_empty() {
            self.info.channel_name = self.info.network_name.clone();
        }
    }

    fn walk(&mut self, ps: &[SiParam], in_ca: bool) {
        let ca_here = in_ca || ps.iter().any(|p| p.pi == PI_ACCM);
        for p in ps {
            if p.pi == PI_PG {
                self.walk(&p.group, in_ca);
            } else if p.pi == PI_SREF && !p.field.is_empty() {
                let n = si_text(&p.field, 1);
                if !n.is_empty() && n != self.info.channel_name {
                    self.info.channel_name = n.clone();
                    self.decodes += 1;
                    let mut d = Decode::new(self.id, format!("Channel \"{n}\"")).field("name", &n);
                    if !self.info.network_name.is_empty() {
                        d = d.field("network", &self.info.network_name);
                    }
                    self.pending.push(d);
                }
            } else if p.pi == PI_VCONF && !p.field.is_empty() {
                self.vconf_wide = Some(((p.field[0] >> 3) & 7) == 6);
            } else if p.pi == PI_ACCM && p.field.len() >= 2 {
                let v = (p.field[0] as u16) << 8 | p.field[1] as u16;
                if (v >> 15) & 1 == 1 {
                    self.ecm_addr = Some(v & 0x3FF);
                }
                let ca = p.field.get(2).copied();
                if !self.accm {
                    self.decodes += 1;
                    self.pending.push(Decode::new(
                        self.id,
                        format!(
                            "Conditional access: {}",
                            ca.map_or("conditional access", ca_system_name)
                        ),
                    ));
                }
                self.accm = true;
                self.ca_byte = ca;
            } else if p.pi == PI_TVSOUND && p.field.len() >= 3 {
                let acc = (p.field[1] as u16) << 8 | p.field[2] as u16;
                if acc & 0x3FF != 0 {
                    self.sound_addr = Some(acc & 0x3FF);
                    self.sound_from_si = true;
                }
                self.info.sound_scrambled = ca_here;
            }
        }
    }

    fn run(&mut self) {
        for _ in 0..4000 {
            match self.mode {
                Mode::Search => {
                    if !self.acquire() {
                        return;
                    }
                }
                Mode::Track => {
                    let end = self.o
                        + ((self.variant.line625_bits() * 2 + 16) as f64) * self.step
                        + TAPS as f64;
                    if end >= self.total() as f64 {
                        return;
                    }
                    self.decode_line();
                    self.trim(self.o as i64 - 2 * LINE_SAMPLES as i64);
                }
            }
        }
    }

    fn trim(&mut self, keep_from: i64) {
        let drop = keep_from - self.base - 2 * TAPS as i64;
        if drop > 1 << 20 {
            let d = (drop as usize).min(self.buf.len());
            self.buf.drain(..d);
            self.base += d as i64;
        }
    }

    fn update_info(&mut self) {
        self.info.tracking = self.mode == Mode::Track;
        self.info.framed = self.info.tracking
            && self.line_no.is_some()
            && self.line_counter - self.last_fsw_line < 2 * LINES as i64;
        self.info.variant = self.info.tracking.then_some(self.variant);
        if self.lsw_win > 200 {
            self.info.sync_quality = self.lsw_ok_win as f32 / self.lsw_win as f32;
            self.lsw_win = 0;
            self.lsw_ok_win = 0;
        }
        if self.eye_n > 20_000 {
            let s = (self.eye_err / self.eye_n as f64).sqrt();
            self.info.snr_db = (20.0 * (1.0 / s.max(1e-4)).log10()) as f32;
            self.eye_err = 0.0;
            self.eye_n = 0;
        }
        self.info.sound_address = self.sound_addr;
        let scr = self.info.sdf.is_some_and(|s| s.scrambled()) || self.accm;
        self.info.ca_system = if self.accm {
            self.ca_byte
                .map_or("conditional access", ca_system_name)
                .to_owned()
        } else if scr {
            "conditional access".to_owned()
        } else {
            String::new()
        };
    }
}

impl Receiver for MacRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut scratch = std::mem::take(&mut self.scratch);
        let x: &[Complex32] = if sanitize(iq, &mut scratch) {
            &scratch
        } else {
            iq
        };
        let lv = power_db(x);
        self.level_db += 0.1 * (lv - self.level_db);
        self.t += x.len() as f64 / self.fs;
        for &z in x {
            let d = z * self.prev.conj();
            self.prev = z;
            let mut f = if d.norm_sqr() > 0.0 {
                d.im.atan2(d.re) * self.hz_scale
            } else {
                0.0
            };
            if self.invert {
                f = -f;
            }
            self.buf.push(self.deem.run(f) + 0.5);
        }
        self.scratch = scratch;
        self.run();
        // bounded: when nothing is found the buffer is dropped from the front
        if self.mode == Mode::Search && self.buf.len() > 4 << 20 {
            let d = self.buf.len() - (2 << 20);
            self.buf.drain(..d);
            self.base += d as i64;
        }
        self.update_info();
        out.decodes.append(&mut self.pending);
        out.images.append(&mut self.images);
        if !self.aud.is_empty() {
            let mut o = Vec::new();
            self.rs.process(&self.aud, &mut o);
            self.aud.clear();
            if !o.is_empty() {
                out.audio = Some(AudioBlock {
                    rate: 48_000,
                    channels: 1,
                    samples: o.iter().map(|v| v.clamp(-1.0, 1.0)).collect(),
                });
            }
        }
        if self.t - self.tbl_t > 1.0 {
            self.tbl_t = self.t;
            let i = &self.info;
            let mut rows = vec![
                vec![
                    "System".into(),
                    i.variant
                        .map_or("-".into(), |v| format!("{}/packet", v.name())),
                ],
                vec!["Frame sync".into(), i.framed.to_string()],
                vec!["Data eye SNR".into(), format!("{:.1} dB", i.snr_db)],
                vec!["Channel".into(), i.channel_name.clone()],
                vec!["Network".into(), i.network_name.clone()],
                vec!["Country".into(), i.country.clone()],
                vec![
                    "Packets".into(),
                    format!("{} ({} corrected)", i.packets, i.packets_corrected),
                ],
                vec![
                    "Sound".into(),
                    match i.sound_address {
                        None => "-".into(),
                        Some(a) if i.sound_scrambled => {
                            format!("address {a}, scrambled (not played)")
                        }
                        Some(a) => format!(
                            "address {a}, companded 14/10, 32 kHz ({} errors)",
                            i.sound_errors
                        ),
                    },
                ],
                vec!["Conditional access".into(), i.ca_system.clone()],
            ];
            if let Some(s) = i.sdf {
                rows.push(vec![
                    "Aspect".into(),
                    if s.wide() { "16:9" } else { "4:3" }.into(),
                ]);
                rows.push(vec!["Scrambling".into(), s.vsam_text()]);
            }
            out.tables.push(TableOut {
                key: "mac".into(),
                title: "MAC".into(),
                columns: vec!["Item".into(), "Value".into()],
                rows,
            });
        }
    }

    fn status(&self) -> RxStatus {
        let i = &self.info;
        let text = if !i.tracking {
            "searching for the line sync".to_owned()
        } else {
            let mut t = format!("{}/packet", self.variant.name());
            if !i.channel_name.is_empty() {
                t.push_str(&format!(", \"{}\"", i.channel_name));
            }
            if !i.ca_system.is_empty() {
                t.push_str(&format!(", {}", i.ca_system));
            }
            t
        };
        RxStatus {
            locked: i.framed,
            level_db: self.level_db,
            snr_db: i.tracking.then_some(i.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        *self = MacRx::new(self.id, self.fs);
    }
}
