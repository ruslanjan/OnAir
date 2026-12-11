// SPDX-License-Identifier: GPL-3.0-or-later
//! APRS receiver: NFM channel at 48 kHz, AFSK 1200 baud, AX.25, APRS.
//!
//! Port of the 1200 baud path of `core/src/packet/packet_rx.cpp` and the FM
//! front end of `packet_demod.cpp`: channel filter, FM discriminator (clicks
//! clipped), DC blocker (removes a carrier offset), two tone-correlator pairs
//! (rectangular and Hann window) with six slicers each, so pre-emphasised,
//! de-emphasised and flat audio all decode; a frame that several slicers
//! decode is kept once. The FCS is checked by the HDLC layer of `rusty_air_sdr_ax25`
//! before anything is parsed; the frame and APRS layers are `rusty_air_sdr_ax25` too.
//! Carrier, noise floor and SNR come from 20 ms power blocks.

use super::demod::{AUDIO_RATE, AfskMulti};
use rusty_air_sdr_ax25::aprs::{self, Info, TYPE_NAMES};
use rusty_air_sdr_ax25::arena::{Arena, Span};
use rusty_air_sdr_ax25::frame::{AddrRef, Frame, parse_frame, put_path, put_tnc2, type_name};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_dsp::{ComplexFir, DcBlocker, FmDemod};
use std::collections::VecDeque;

const DEV_HZ: f32 = 3000.0;
const CLIP: f32 = 8000.0 / DEV_HZ;
const BLOCK: usize = 960; // 20 ms
const NOISE_BLOCKS: usize = 250; // 5 s
const DUP_WINDOW: u64 = (0.25 * AUDIO_RATE) as u64;
const LOCK_SAMPLES: u64 = (10.0 * AUDIO_RATE) as u64;

/// The APRS receiver.
pub struct AprsReceiver {
    chan: ComplexFir,
    fm: FmDemod,
    dc: DcBlocker<f32>,
    afsk: Vec<AfskMulti>,
    filt: Vec<Complex32>,
    found: Vec<Vec<u8>>,
    recent: VecDeque<(u64, u64)>, // (hash, sample)
    n: u64,
    // level, carrier
    blk_sum: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    nf: f64,
    nf_known: bool,
    carrier: bool,
    last_carrier: Option<u64>,
    snr_ema: Option<f32>,
    level_db: f32,
    decodes: u64,
    last_good: Option<u64>,
    bad_frames: u64,
}

impl AprsReceiver {
    pub fn new() -> Self {
        // the channel: 3 kHz deviation + 2.2 kHz tone (Carson +-5.2 kHz) and up to +-1 kHz of carrier offset
        let taps = lowpass_taps((6500.0 / AUDIO_RATE) as f32, (3000.0 / AUDIO_RATE) as f32);
        AprsReceiver {
            chan: ComplexFir::new(taps),
            fm: FmDemod::new(AUDIO_RATE as f32, DEV_HZ),
            dc: DcBlocker::new(AUDIO_RATE as f32, 40.0),
            afsk: vec![
                AfskMulti::new(40, false, 0.70, 0.80),
                AfskMulti::new(40, true, 0.75, 0.85),
            ],
            filt: Vec::new(),
            found: Vec::new(),
            recent: VecDeque::new(),
            n: 0,
            blk_sum: 0.0,
            blk_n: 0,
            blocks: VecDeque::with_capacity(NOISE_BLOCKS + 1),
            nf: 0.0,
            nf_known: false,
            carrier: false,
            last_carrier: None,
            snr_ema: None,
            level_db: -120.0,
            decodes: 0,
            last_good: None,
            bad_frames: 0,
        }
    }

    fn block_end(&mut self) {
        let mean = self.blk_sum / BLOCK as f64;
        self.blk_sum = 0.0;
        self.blk_n = 0;
        let db = (10.0 * (mean + 1e-20).log10()) as f32;
        self.level_db = if self.level_db <= -120.0 {
            db
        } else {
            self.level_db + 0.2 * (db - self.level_db)
        };
        self.blocks.push_back(mean);
        if self.blocks.len() > NOISE_BLOCKS {
            self.blocks.pop_front();
        }
        if self.blocks.len() >= 3 {
            let mut s: Vec<f64> = self.blocks.iter().copied().collect();
            s.sort_by(f64::total_cmp);
            self.nf = (s[s.len() / 10] * 1.05).max(1e-12);
            self.nf_known = true;
        }
        self.carrier = self.nf_known && mean > 2.0 * self.nf;
        if self.carrier {
            self.last_carrier = Some(self.n);
            let snr = (10.0 * ((mean - self.nf) / self.nf).log10()) as f32;
            if snr.is_finite() {
                self.snr_ema = Some(match self.snr_ema {
                    Some(e) => 0.9 * e + 0.1 * snr,
                    None => snr,
                });
            }
        }
    }

    fn hash(d: &[u8]) -> u64 {
        d.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, &b| {
            (h ^ b as u64).wrapping_mul(0x0100_0000_01b3)
        })
    }

    fn on_frame(&mut self, bytes: &[u8], out: &mut RxOutput) {
        let h = Self::hash(bytes);
        while self
            .recent
            .front()
            .is_some_and(|&(_, t)| self.n.saturating_sub(t) > DUP_WINDOW)
        {
            self.recent.pop_front();
        }
        if self.recent.iter().any(|&(x, _)| x == h) {
            return;
        }
        self.recent.push_back((h, self.n));
        match describe(bytes) {
            Some(d) => {
                out.decodes.push(d);
                self.decodes += 1;
                self.last_good = Some(self.n);
            }
            None => self.bad_frames += 1,
        }
    }
}

impl Default for AprsReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn addr_ref(a: &rusty_air_sdr_ax25::frame::Addr) -> AddrRef<'_> {
    AddrRef {
        call: &a.call[..(a.call_len as usize).min(a.call.len())],
        ssid: a.ssid,
        h: a.h,
    }
}

fn span_str(buf: &[u8], s: Span) -> String {
    let (o, n) = (s.off as usize, s.len as usize);
    buf.get(o..o + n).map(printable).unwrap_or_default()
}

/// Text with control characters shown as '.'.
fn printable(b: &[u8]) -> String {
    String::from_utf8_lossy(b)
        .chars()
        .map(|c| if c.is_control() { '.' } else { c })
        .collect()
}

/// The table line and fields of a frame (bytes without FCS). None when it is
/// not a well-formed AX.25 frame.
pub(crate) fn describe(bytes: &[u8]) -> Option<Decode> {
    let f: Frame = parse_frame(bytes)?;
    let info = bytes.get(f.info_off..).unwrap_or(&[]);
    let from = addr_ref(&f.from);
    let to = addr_ref(&f.to);
    let path: Vec<AddrRef> = f.path[..(f.npath as usize).min(f.path.len())]
        .iter()
        .map(addr_ref)
        .collect();
    let mut buf = vec![0u8; 4096];
    let (tnc2, path_s) = {
        let mut a = Arena::new(&mut buf);
        put_tnc2(&mut a, &from, &to, &path, info);
        let t = a.since(0);
        let m = a.mark();
        put_path(&mut a, &path);
        let p = a.since(m);
        (t, p)
    };
    let tnc2 = span_str(&buf, tnc2);
    let path_s = span_str(&buf, path_s);
    let from_s = {
        let mut b = [0u8; 16];
        let mut a = Arena::new(&mut b);
        rusty_air_sdr_ax25::frame::put_addr(&mut a, &from);
        let s = a.since(0);
        span_str(&b, s)
    };
    let to_s = {
        let mut b = [0u8; 16];
        let mut a = Arena::new(&mut b);
        rusty_air_sdr_ax25::frame::put_addr(&mut a, &to);
        let s = a.since(0);
        span_str(&b, s)
    };
    let mut d = Decode::new(crate::aprs::ID, tnc2)
        .field("from", &from_s)
        .field("to", &to_s)
        .field("path", &path_s)
        .field("frame", type_name(f.control as u8));
    let is_ui = (f.control & 0xEF) == 0x03;
    if !is_ui || f.pid != 0xF0 {
        if f.pid >= 0 {
            d = d.field("pid", format!("0x{:02X}", f.pid));
        }
        return Some(d);
    }
    let mut abuf = vec![0u8; 4096];
    let mut o = Info::default();
    let ok = {
        let mut a = Arena::new(&mut abuf);
        aprs::parse(to.call, info, &mut o, &mut a)
    };
    if ok {
        if let Some(t) = TYPE_NAMES.get(o.kind as usize).filter(|t| !t.is_empty()) {
            d = d.field("type", t);
        }
        let sum = span_str(&abuf, o.summary);
        if !sum.is_empty() {
            d = d.field("aprs", sum);
        }
        for (k, s) in [
            ("name", o.name),
            ("text", o.text),
            ("comment", o.comment),
            ("msg_no", o.msg_no),
        ] {
            let v = span_str(&abuf, s);
            if !v.is_empty() {
                d = d.field(k, v);
            }
        }
        if o.has_pos {
            d = d.at(o.lat, o.lon);
            if d.position.is_some() {
                d = d
                    .field("lat", format!("{:.5}", o.lat))
                    .field("lon", format!("{:.5}", o.lon));
            }
        }
        if o.has_course {
            d = d.field("course_deg", o.course_deg);
        }
        if o.has_speed {
            d = d.field("speed_kn", format!("{:.0}", o.speed_knots));
        }
        if o.has_alt {
            d = d.field("alt_m", format!("{:.0}", o.alt_m));
        }
        if o.sym_code != 0 {
            d = d.field(
                "symbol",
                format!("{}{}", o.sym_table as char, o.sym_code as char),
            );
        }
    }
    Some(d)
}

impl Receiver for AprsReceiver {
    fn mode(&self) -> ModeId {
        crate::aprs::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut filt = std::mem::take(&mut self.filt);
        filt.clear();
        filt.extend(iq.iter().map(|&v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e4 && v.im.abs() < 1e4 {
                v
            } else {
                Complex32::default()
            }
        }));
        self.chan.process_in_place(&mut filt);
        let mut found = std::mem::take(&mut self.found);
        for &y in &filt {
            self.blk_sum += y.norm_sqr() as f64;
            self.blk_n += 1;
            if self.blk_n == BLOCK {
                self.block_end();
            }
            let a = self.fm.process_sample(y).clamp(-CLIP, CLIP);
            let a = self.dc.process_sample(a);
            for dm in &mut self.afsk {
                dm.sample(a, |f| found.push(f.to_vec()));
            }
            self.n += 1;
            for f in found.drain(..) {
                self.on_frame(&f, out);
            }
        }
        self.found = found;
        self.filt = filt;
    }

    fn status(&self) -> RxStatus {
        let good = self
            .last_good
            .is_some_and(|t| self.n.saturating_sub(t) < LOCK_SAMPLES);
        let carrier = self.carrier || self.afsk.iter().any(|a| a.busy());
        RxStatus {
            // a carrier or HDLC flags in noise are not a lock: a frame with a good FCS is
            locked: good,
            level_db: self.level_db,
            snr_db: if self.last_carrier.is_some() {
                self.snr_ema
            } else {
                None
            },
            text: format!(
                "{}, {} frames, {} not AX.25, noise {}",
                if carrier { "carrier" } else { "no carrier" },
                self.decodes,
                self.bad_frames,
                if self.nf_known {
                    format!("{:.0} dB", 10.0 * self.nf.log10())
                } else {
                    "-".into()
                }
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        *self = AprsReceiver::new();
    }
}
