// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HF packet radio, 300 Bd (port of the packet part of `core/src/w1a/w1a_dsp.cpp`): AX.25 frames in AFSK, tones 1600 / 1800 Hz
//! (200 Hz shift), NRZI, bit stuffing, CRC-16, on the upper sideband.
//!
//! The C++ uses the APRS HF AFSK receiver of the app; this crate has its own: the audio is mixed down by the centre of the two
//! tones and low-passed, an FM discriminator gives the tone, a slow tracker of the two tone levels takes off the tuning error
//! (reported as the tone offset), an integrate-and-dump with a bit clock loop gives the bits, and the AX.25 HDLC receiver and
//! frame parser of `rust/rusty_air_sdr_ax25` give the frames. A frame is output only with a good FCS.

use super::{Fir, RATE};
use crate::util::Rng;
use rusty_air_sdr_ax25::frame::{Addr, fcs, parse_frame, type_name};
use rusty_air_sdr_ax25::hdlc::{Event, Hdlc};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus};
use std::f64::consts::PI;

pub const BAUD: f64 = 300.0;
pub const MARK_HZ: f64 = 1600.0;
pub const SPACE_HZ: f64 = 1800.0;
const CENTRE: f64 = 0.5 * (MARK_HZ + SPACE_HZ);
const SPB: f64 = RATE / BAUD;

fn call(a: &Addr) -> String {
    let c = String::from_utf8_lossy(&a.call[..(a.call_len as usize).min(8)]).to_string();
    if a.ssid != 0 {
        format!("{c}-{}", a.ssid)
    } else {
        c
    }
}

pub struct PacketReceiver {
    mode: ModeId,
    lo: f64,
    lpf_i: Fir,
    lpf_q: Fir,
    prev: Complex32,
    post: Fir,
    hi: f32,
    lo_lvl: f32,
    level_init: bool,
    offset_hz: f32,
    frame_offset_hz: f32,
    phase: f64,
    acc: f32,
    prev_sign: bool,
    hdlc: Hdlc,
    good: u64,
    /// The lock: frames with a good FCS, held for seconds of input.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    bad: u64,
    calls: Vec<String>,
    last: String,
    sig_pw: f64,
    tot_pw: f64,
    blk: u32,
    snr: f32,
    level_db: f32,
}

impl PacketReceiver {
    pub fn new(mode: ModeId) -> Self {
        PacketReceiver {
            mode,
            lo: 0.0,
            lpf_i: Fir::new(450.0, 81, RATE),
            lpf_q: Fir::new(450.0, 81, RATE),
            prev: Complex32::default(),
            post: Fir::new(300.0, 21, RATE),
            hi: 0.0,
            lo_lvl: 0.0,
            level_init: false,
            offset_hz: 0.0,
            frame_offset_hz: 0.0,
            phase: 0.0,
            acc: 0.0,
            prev_sign: false,
            hdlc: Hdlc::default(),
            good: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(30.0),
            bad: 0,
            calls: Vec::new(),
            last: String::new(),
            sig_pw: 0.0,
            tot_pw: 0.0,
            blk: 0,
            snr: 0.0,
            level_db: -200.0,
        }
    }

    /// The tuning error of the tones (Hz) at the last good frame.
    pub fn tone_offset_hz(&self) -> f32 {
        self.frame_offset_hz
    }

    fn bit(&mut self, level: i32, out: &mut RxOutput) {
        match self.hdlc.bit(level, true) {
            Event::Good(n) => {
                let d = self.hdlc.buf[..n].to_vec();
                let Some(f) = parse_frame(&d) else {
                    self.bad += 1;
                    return;
                };
                self.good += 1;
                self.frame_offset_hz = self.offset_hz;
                let from = call(&f.from);
                let to = call(&f.to);
                let path: Vec<String> = f.path[..(f.npath as usize).min(f.path.len())]
                    .iter()
                    .map(|a| format!("{}{}", call(a), if a.h { "*" } else { "" }))
                    .collect();
                let info: String = d[f.info_off.min(d.len())..]
                    .iter()
                    .map(|&c| {
                        if (0x20..0x7F).contains(&c) {
                            c as char
                        } else {
                            '.'
                        }
                    })
                    .collect();
                let kind = type_name(f.control as u8);
                let head = if path.is_empty() {
                    format!("{from}>{to}")
                } else {
                    format!("{from}>{to},{}", path.join(","))
                };
                self.last = format!("{from}>{to}");
                if !self.calls.contains(&from) && self.calls.len() < 1000 {
                    self.calls.push(from.clone());
                }
                let mut dd = Decode::new(self.mode, format!("{head}:{info}  [{kind}]"))
                    .field("from", &from)
                    .field("to", &to)
                    .field("path", path.join(","))
                    .field("type", kind)
                    .field("info", &info)
                    .field("tone_offset_hz", format!("{:.0}", self.offset_hz));
                if f.pid >= 0 {
                    dd = dd.field("pid", format!("{:02X}", f.pid));
                }
                out.decodes.push(dd);
            }
            Event::Bad(_) => self.bad += 1,
            Event::None => {}
        }
    }
}

impl Receiver for PacketReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.lock_hold.count(self.good, iq.len() as f64 / RATE);
        let w = 2.0 * PI * CENTRE / RATE;
        let k = (RATE / (2.0 * PI)) as f32;
        for x in iq {
            let v = if x.re.is_finite() {
                x.re.clamp(-1e6, 1e6)
            } else {
                0.0
            };
            // mixer to the centre of the two tones and a 450 Hz low-pass (the image at -3400 Hz goes)
            let (s, c) = self.lo.sin_cos();
            self.lo += w;
            if self.lo > PI {
                self.lo -= 2.0 * PI;
            }
            let z = Complex32::new(
                self.lpf_i.process(v * c as f32),
                self.lpf_q.process(-v * s as f32),
            );
            let mut f = (z * self.prev.conj()).arg() * k;
            self.prev = z;
            if !f.is_finite() {
                f = 0.0;
            }
            let f = self.post.process(f.clamp(-600.0, 600.0));
            // signal and noise power for the SNR (in-band 200 Hz around the tones against the whole audio)
            self.sig_pw += z.norm_sqr() as f64;
            self.tot_pw += (v * v) as f64;
            self.blk += 1;
            if self.blk >= 1200 {
                let sp = 2.0 * self.sig_pw / self.blk as f64;
                let tp = self.tot_pw / self.blk as f64;
                if tp > 1e-12 {
                    let s = 10.0 * (sp / (tp - sp).max(tp * 1e-3)).log10() as f32
                        + 10.0 * (3000f32 / 900.0).log10();
                    self.snr = if self.snr == 0.0 {
                        s
                    } else {
                        0.8 * self.snr + 0.2 * s
                    };
                    self.level_db = 10.0 * (tp as f32).log10();
                }
                self.sig_pw = 0.0;
                self.tot_pw = 0.0;
                self.blk = 0;
            }
            // the two tone levels: mark is -100 Hz from the centre, space +100 Hz (plus the tuning error)
            if !self.level_init {
                self.hi = 100.0;
                self.lo_lvl = -100.0;
                self.level_init = true;
            }
            if f > 0.5 * (self.hi + self.lo_lvl) {
                self.hi += 0.004 * (f - self.hi);
            } else {
                self.lo_lvl += 0.004 * (f - self.lo_lvl);
            }
            let span = self.hi - self.lo_lvl;
            if !(60.0..=400.0).contains(&span) || !span.is_finite() {
                let mid = (0.5 * (self.hi + self.lo_lvl)).clamp(-250.0, 250.0);
                let mid = if mid.is_finite() { mid } else { 0.0 };
                self.hi = mid + 100.0;
                self.lo_lvl = mid - 100.0;
            }
            let mid = 0.5 * (self.hi + self.lo_lvl);
            self.offset_hz = mid;
            let d = f - mid;
            // bit clock: integrate and dump, nudged at the tone changes
            let sign = d > 0.0;
            if sign != self.prev_sign {
                // a tone change is a bit boundary: the phase should be 0 there
                let e = if self.phase < 0.5 {
                    self.phase
                } else {
                    self.phase - 1.0
                };
                self.phase -= 0.15 * e;
            }
            self.prev_sign = sign;
            self.acc += d;
            self.phase += 1.0 / SPB;
            if self.phase >= 1.0 {
                self.phase -= 1.0;
                // mark (1600 Hz, below the centre) is level 1
                let level = (self.acc < 0.0) as i32;
                self.acc = 0.0;
                self.bit(level, out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.good > 0 {
            format!(
                "HF packet: {} frame{}, last {}",
                self.good,
                if self.good == 1 { "" } else { "s" },
                self.last
            )
        } else {
            "HF packet: searching".to_string()
        };
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: self.level_db,
            snr_db: Some(self.snr),
            text,
            decodes: self.good,
        }
    }

    fn reset(&mut self) {
        let m = self.mode;
        *self = PacketReceiver::new(m);
    }
}

/// An AX.25 UI frame (without FCS): destination, source, control 0x03, PID 0xF0, the text.
pub fn build_ui(to: &str, to_ssid: u8, from: &str, from_ssid: u8, info: &[u8]) -> Vec<u8> {
    let mut f = Vec::new();
    let mut addr = |c: &str, ssid: u8, last: bool, cmd: bool| {
        let b = c.as_bytes();
        for i in 0..6 {
            f.push(b.get(i).copied().unwrap_or(b' ') << 1);
        }
        f.push(0x60 | (ssid & 15) << 1 | last as u8 | if cmd { 0x80 } else { 0 });
    };
    addr(to, to_ssid, false, true);
    addr(from, from_ssid, true, false);
    f.push(0x03);
    f.push(0xF0);
    f.extend_from_slice(info);
    f
}

/// HDLC bits (LSB first, stuffing) of a frame with its FCS, with flags before and after.
pub fn hdlc_bits(frame: &[u8], lead_flags: usize, tail_flags: usize) -> Vec<u8> {
    let mut b = Vec::new();
    let flag = |b: &mut Vec<u8>| b.extend((0..8).map(|i| (0x7Eu8 >> i) & 1));
    for _ in 0..lead_flags.max(1) {
        flag(&mut b);
    }
    let c = fcs(frame);
    let mut ones = 0;
    for &v in frame.iter().chain(&[(c & 0xFF) as u8, (c >> 8) as u8]) {
        for i in 0..8 {
            let bit = v >> i & 1;
            b.push(bit);
            if bit == 1 {
                ones += 1;
                if ones == 5 {
                    b.push(0);
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    }
    for _ in 0..tail_flags.max(1) {
        flag(&mut b);
    }
    b
}

/// NRZI: a 0 changes the line level, a 1 keeps it.
pub fn nrzi(bits: &[u8]) -> Vec<u8> {
    let mut l = 0u8;
    bits.iter()
        .map(|&b| {
            if b == 0 {
                l ^= 1;
            }
            l
        })
        .collect()
}

#[derive(Clone, Debug)]
pub struct PacketOptions {
    pub frames: usize,
    pub lead_sec: f64,
    pub tail_sec: f64,
    pub mark_hz: f64,
    pub space_hz: f64,
}

impl Default for PacketOptions {
    fn default() -> Self {
        PacketOptions {
            frames: 4,
            lead_sec: 0.4,
            tail_sec: 0.6,
            mark_hz: MARK_HZ,
            space_hz: SPACE_HZ,
        }
    }
}

/// The text of the i-th test frame (1-based).
pub fn test_info(i: usize, n: usize) -> String {
    format!("HF packet test frame {i} of {n} (simulated)")
}

/// A burst of test frames as USB audio at +f Hz (complex, amplitude 0.5), with silence around it.
pub fn gen_packet(o: &PacketOptions) -> Vec<Complex32> {
    let mut bits = Vec::new();
    for i in 0..o.frames {
        let from = if i % 2 == 1 { "OZ1ABC" } else { "N0CALL" };
        let f = build_ui(
            "CQ",
            0,
            from,
            (i % 3) as u8,
            test_info(i + 1, o.frames).as_bytes(),
        );
        let lead = if i == 0 {
            (o.lead_sec * BAUD / 8.0).ceil() as usize + 2
        } else {
            3
        };
        bits.extend(hdlc_bits(&f, lead, if i + 1 == o.frames { 6 } else { 1 }));
    }
    let lv = nrzi(&bits);
    let mut out = Vec::with_capacity(lv.len() * 40 + (o.tail_sec * RATE) as usize);
    let mut ph = 0.0f64;
    for l in lv {
        let w = 2.0 * PI * if l != 0 { o.mark_hz } else { o.space_hz } / RATE;
        for _ in 0..40 {
            out.push(Complex32::new(0.5 * ph.cos() as f32, 0.5 * ph.sin() as f32));
            ph += w;
            if ph > PI {
                ph -= 2.0 * PI;
            }
        }
    }
    out.extend(std::iter::repeat_n(
        Complex32::default(),
        (o.tail_sec * RATE) as usize,
    ));
    out
}

/// Random audio-like junk for the tests.
pub fn junk(n: usize, seed: u64) -> Vec<Complex32> {
    let mut r = Rng::new(seed);
    (0..n)
        .map(|_| Complex32::new(r.gauss() as f32, r.gauss() as f32))
        .collect()
}
