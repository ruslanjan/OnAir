// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! D-STAR receiver (port of `core/src/dstar/dstar_rx.cpp`): channel filter (+-4.5 kHz), FM discriminator, a one-bit moving average,
//! the header found by its bit sync and frame sync (or a call already going on by two data syncs 420 ms apart), level and offset
//! fitted on the sync, zero-crossing bit timing, the header decoded with its FEC and CRC (a damaged header repaired from the callsigns
//! heard on the channel, never invented), the voice frames (to the user's `ambe` codec plug-in through onair_core::codec when one
//! is installed), the slow data (text message, GPS / D-PRS
//! text, the header resent, squelch code) and the end pattern. One decode per call.

use super::*;
use crate::common::{FmFront, Level, Ring, ls_fit, pearson};
use onair_core::codec::{CallVoice, append_audio};
use onair_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus};
use onair_dstar::fec;
use onair_dstar::gps::{self, Fix, Outcome};

pub const ID: ModeId = ModeId("d_star");
pub const FS: f64 = 48_000.0;
const SPS: i64 = 10;
const HDR_SYNC_LEN: usize = 39;
const SUPER_SAMPLES: i64 = (SUPERFRAME * FRAME_BITS) as i64 * SPS;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Search,
    Hdr,
    Frames,
}

#[derive(Clone, Copy, Default)]
struct Cand {
    n: i64,
    r: f32,
}

#[derive(Default, Clone)]
struct Call {
    header: Option<Header>,
    header_from_slow: bool,
    header_repaired: bool,
    late: bool,
    text: String,
    text_mask: u32,
    gps: String,
    fix: Option<Fix>,
    dprs_call: String,
    dprs_comment: String,
    squelch: Option<u8>,
    voice_frames: u32,
    sync_ok: u32,
    sync_miss: u32,
    end_seen: bool,
    ber_pct: f32,
    other: Vec<String>,
}

pub struct DstarRx {
    front: FmFront,
    f: Vec<f32>,
    box_: [f32; SPS as usize],
    box_pos: usize,
    box_sum: f32,
    y: Ring,
    level: Level,
    hdr_t: [i8; HDR_SYNC_LEN],
    data_t: [i8; 24],
    hc: Option<Cand>,
    dc_: Option<Cand>,
    syncs: Vec<(i64, i32)>,
    mode: Mode,
    p: f64,
    dc: f64,
    g: f64,
    pol: i32,
    dprev: i32,
    hsoft: [f32; HEADER_BITS],
    nb: usize,
    fb: [u8; FRAME_BITS],
    fz: [f32; FRAME_BITS],
    fi: usize,
    sync_miss_run: u32,
    weak_run: u32,
    call_pwr: f64,
    pwr_avg: f32,
    last_any: f64,
    snr_avg: f64,
    // the call
    tx_on: bool,
    call: Call,
    hdr_err: u64,
    hdr_bits: u64,
    sync_err: u64,
    sync_bits: u64,
    half1: Option<[u8; 3]>,
    text: [u8; 20],
    text_votes: [Vec<[u8; 5]>; 4],
    gps_buf: Vec<u8>,
    hdr_buf: Vec<u8>,
    pub(super) heard: Vec<String>,
    pending: Vec<Decode>,
    decodes: u64,
    voice_total: u64,
    deviation: f32,
    inverted: bool,
    /// The call's voice decoder (codec plug-in `ambe`) and the voice of weak frames, held back until a good frame shows
    /// that the call goes on (as the C++ dstar_rx.cpp).
    voice: CallVoice,
    vpend: Vec<[u8; 72]>,
}

/// The audio rate of the D-STAR voice (the codec's own rate).
pub const AUDIO_RATE: u32 = 8000;

impl Default for DstarRx {
    fn default() -> Self {
        DstarRx::new()
    }
}

impl DstarRx {
    pub fn new() -> DstarRx {
        let mut hdr_t = [0i8; HDR_SYNC_LEN];
        for i in 0..24 {
            hdr_t[i] = if i % 2 == 0 { 1 } else { -1 };
        }
        for i in 0..15 {
            hdr_t[24 + i] = if FRAME_SYNC[i] != 0 { 1 } else { -1 };
        }
        let mut data_t = [0i8; 24];
        for i in 0..24 {
            data_t[i] = if DATA_SYNC[i] != 0 { 1 } else { -1 };
        }
        DstarRx {
            front: FmFront::new(FS, 4_500.0, 2_000.0),
            f: Vec::new(),
            box_: [0.0; SPS as usize],
            box_pos: 0,
            box_sum: 0.0,
            y: Ring::new(14),
            level: Level::default(),
            hdr_t,
            data_t,
            hc: None,
            dc_: None,
            syncs: Vec::new(),
            mode: Mode::Search,
            p: 0.0,
            dc: 0.0,
            g: 1.0,
            pol: 1,
            dprev: -1,
            hsoft: [0.0; HEADER_BITS],
            nb: 0,
            fb: [0; FRAME_BITS],
            fz: [0.0; FRAME_BITS],
            fi: 0,
            sync_miss_run: 0,
            weak_run: 0,
            call_pwr: 0.0,
            pwr_avg: 0.0,
            last_any: -10.0,
            snr_avg: 0.0,
            tx_on: false,
            call: Call::default(),
            hdr_err: 0,
            hdr_bits: 0,
            sync_err: 0,
            sync_bits: 0,
            half1: None,
            text: [b' '; 20],
            text_votes: Default::default(),
            gps_buf: Vec::new(),
            hdr_buf: Vec::new(),
            heard: Vec::new(),
            pending: Vec::new(),
            decodes: 0,
            voice_total: 0,
            deviation: 0.0,
            inverted: false,
            voice: CallVoice::new("ambe", AUDIO_RATE),
            vpend: Vec::new(),
        }
    }

    /// One AMBE frame (the first 72 bits of a voice frame, as sent) to the codec plug-in.
    fn voice_frame(&mut self, vb: &[u8; 72]) {
        let mut fr = [0u8; 96];
        onair_dstar::header::ambe_frame(vb, &mut fr);
        self.voice.frame(&onair_core::codec::pack_code_words(&fr));
    }

    /// AMBE frames given to the codec plug-in.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.voice.frames()
    }

    fn sig_sec(&self) -> f64 {
        self.y.n as f64 / FS
    }

    fn on_sample(&mut self) {
        let n = self.y.n - 1;
        if self.mode != Mode::Search {
            while self.p + 6.0 <= n as f64 && self.mode != Mode::Search {
                self.read_bit();
            }
            return;
        }
        // the bit sync and the frame sync: a header follows
        if n >= HDR_SYNC_LEN as i64 * SPS {
            let mut v = [0f32; HDR_SYNC_LEN];
            for i in 0..HDR_SYNC_LEN {
                v[i] = self.y.at(n - (HDR_SYNC_LEN - 1 - i) as i64 * SPS);
            }
            let r = pearson(&v, &self.hdr_t);
            if r.abs() >= 0.8 {
                match &mut self.hc {
                    Some(c) if n - c.n <= 4 * SPS => {
                        if r.abs() > c.r.abs() {
                            *c = Cand { n, r };
                        }
                    }
                    _ => self.hc = Some(Cand { n, r }),
                }
            }
            if let Some(c) = self.hc
                && n - c.n > 4 * SPS
            {
                self.hc = None;
                if self.start_header(c.n) {
                    return;
                }
            }
        }
        // the data sync: two of them 420 ms apart are a call already going on
        if n >= 24 * SPS {
            let mut v = [0f32; 24];
            for i in 0..24 {
                v[i] = self.y.at(n - (23 - i) as i64 * SPS);
            }
            let r = pearson(&v, &self.data_t);
            if r.abs() >= 0.85 {
                match &mut self.dc_ {
                    Some(c) if n - c.n <= 4 * SPS => {
                        if r.abs() > c.r.abs() {
                            *c = Cand { n, r };
                        }
                    }
                    _ => self.dc_ = Some(Cand { n, r }),
                }
            }
            if let Some(c) = self.dc_
                && n - c.n > 4 * SPS
            {
                self.dc_ = None;
                let cp = if c.r > 0.0 { 1 } else { -1 };
                let late = self
                    .syncs
                    .iter()
                    .any(|&(sn, sp)| sp == cp && (c.n - sn - SUPER_SAMPLES).abs() <= 4);
                self.syncs.retain(|&(sn, _)| c.n - sn <= SUPER_SAMPLES + 50);
                self.syncs.push((c.n, cp));
                if self.syncs.len() > 32 {
                    self.syncs.remove(0);
                }
                if late {
                    self.start_late(c.n);
                }
            }
        }
        // a call whose carrier stopped without the end pattern is closed by the weak-frame check; nothing to do here
    }

    /// Level and offset from the sync bits; false when they do not look like a D-STAR signal.
    fn levels(&mut self, n_last: i64, hdr: bool) -> bool {
        let t: &[i8] = if hdr { &self.hdr_t } else { &self.data_t };
        let len = t.len();
        let mut v = [0f32; HDR_SYNC_LEN];
        let mut s = [0f32; HDR_SYNC_LEN];
        for i in 0..len {
            v[i] = self.y.at(n_last - (len - 1 - i) as i64 * SPS);
            s[i] = f32::from(t[i]);
        }
        let (gg, dd) = ls_fit(&s[..len], &v[..len]);
        if !(300.0..=2500.0).contains(&gg.abs()) {
            return false; // 1.2 kHz peak deviation; about 0.7 of it on alternating bits
        }
        // the bits themselves must be the pattern
        let err = (0..len)
            .filter(|&i| ((f64::from(v[i]) - dd) * gg > 0.0) != (t[i] > 0))
            .count();
        if err > 2 {
            return false;
        }
        self.pol = if gg > 0.0 { 1 } else { -1 };
        self.g = gg.abs();
        self.dc = dd;
        self.deviation = self.g as f32;
        self.inverted = self.pol < 0;
        true
    }

    fn start_header(&mut self, cn: i64) -> bool {
        if !self.levels(cn, true) {
            return false;
        }
        self.p = (cn + SPS) as f64;
        self.dprev = -1; // the frame sync ends on a 0
        self.nb = 0;
        self.mode = Mode::Hdr;
        self.last_any = self.sig_sec();
        true
    }

    fn start_late(&mut self, cn: i64) {
        if !self.levels(cn, false) {
            return;
        }
        self.p = (cn + SPS) as f64;
        self.dprev = -1;
        if self.tx_on {
            self.end_tx(false);
        }
        self.begin_tx();
        self.call.late = true;
        self.call.sync_ok = 2;
        self.fi = 1;
        self.nb = 0;
        self.sync_miss_run = 0;
        self.weak_run = 0;
        self.mode = Mode::Frames;
        self.last_any = self.sig_sec();
    }

    fn read_bit(&mut self) {
        let y = self.y.at_f(self.p);
        let z = ((f64::from(y) - self.dc) * f64::from(self.pol) / self.g) as f32;
        let d = if z >= 0.0 { 1 } else { -1 };
        if d != self.dprev {
            // zero-crossing timing: halfway between two different bits the signal should be at the offset
            let mid = ((f64::from(self.y.at_f(self.p - SPS as f64 / 2.0)) - self.dc)
                * f64::from(self.pol)
                / self.g) as f32;
            let e = (mid * d as f32).clamp(-1.0, 1.0);
            self.p -= 0.6 * f64::from(e);
        }
        self.dprev = d;
        self.dc += 0.003 * ((f64::from(y) - self.dc) - f64::from(self.pol) * self.g * f64::from(d));
        self.g += 0.003 * ((f64::from(y) - self.dc).abs() - self.g);
        self.g = self.g.max(50.0);
        if !self.dc.is_finite() || !self.g.is_finite() {
            self.dc = 0.0;
            self.g = 1000.0;
            self.end_tx(false);
            return;
        }
        self.p += SPS as f64;
        if self.mode == Mode::Hdr {
            self.hsoft[self.nb] = z.clamp(-2.0, 2.0);
            self.nb += 1;
            if self.nb == HEADER_BITS {
                self.on_header();
            }
            return;
        }
        self.fb[self.nb] = u8::from(d > 0);
        self.fz[self.nb] = z;
        self.nb += 1;
        if self.nb == FRAME_BITS {
            self.nb = 0;
            self.on_frame();
        }
    }

    fn on_header(&mut self) {
        let mut h = [0u8; HEADER_BYTES];
        let err = fec::header_decode(&self.hsoft, &mut h);
        let mut hd = header_unpack(&h);
        let mut repaired = false;
        if hd.is_none() {
            // the CRC failed: a callsign heard on this channel that makes it pass is the repair (never invented)
            if let Some(r) = self.repair(&h) {
                hd = Some(r);
                repaired = true;
            }
        }
        if self.tx_on {
            self.end_tx(false);
        }
        self.begin_tx();
        self.hdr_err = err.max(0) as u64;
        self.hdr_bits = HEADER_BITS as u64;
        if let Some(hd) = hd {
            self.apply_header(hd, false);
            self.call.header_repaired = repaired;
        }
        self.fi = 0;
        self.nb = 0;
        self.sync_miss_run = 0;
        self.weak_run = 0;
        self.mode = Mode::Frames;
        self.update_ber();
    }

    fn on_frame(&mut self) {
        let end_err = (0..48).filter(|&i| self.fb[i] != END_PATTERN[i]).count();
        if end_err <= 4 {
            self.end_tx(true);
            return;
        }
        let m = self.fz.iter().map(|v| f64::from(v.abs())).sum::<f64>() / FRAME_BITS as f64;
        let v = self
            .fz
            .iter()
            .map(|x| (f64::from(x.abs()) - m).powi(2))
            .sum::<f64>()
            / FRAME_BITS as f64;
        let snr = 10.0 * (m * m / v.max(1e-9)).log10();
        self.snr_avg += 0.1 * (snr - self.snr_avg);
        // the carrier gone: the discriminator gives noise, or the power falls to a quarter of the call's
        let pw = f64::from(self.pwr_avg);
        let weak = snr < 4.0
            || !(0.4..=1.8).contains(&m)
            || (self.call_pwr > 0.0 && pw < 0.25 * self.call_pwr);
        if !weak {
            self.call_pwr = if self.call_pwr > 0.0 {
                self.call_pwr + 0.05 * (pw - self.call_pwr)
            } else {
                pw
            };
        }
        if weak {
            self.weak_run += 1;
            if self.weak_run >= 3 {
                // three in a row end the call, and the two before are taken back
                let back = self.call.voice_frames.min(2);
                self.call.voice_frames -= back;
                self.voice_total -= u64::from(back);
                self.end_tx(false);
                return;
            }
            self.half1 = None;
        } else {
            self.weak_run = 0;
        }
        self.call.voice_frames += 1;
        self.voice_total += 1;
        let mut vb = [0u8; 72];
        vb.copy_from_slice(&self.fb[..72]);
        if weak {
            self.vpend.push(vb);
        } else {
            for p in std::mem::take(&mut self.vpend) {
                self.voice_frame(&p);
            }
            self.voice_frame(&vb);
        }
        self.last_any = self.sig_sec();
        let idx = self.fi % SUPERFRAME;
        self.fi += 1;
        if idx == 0 {
            let e = (0..24).filter(|&i| self.fb[72 + i] != DATA_SYNC[i]).count();
            self.sync_err += e.min(12) as u64;
            self.sync_bits += 24;
            self.update_ber();
            self.half1 = None;
            if e <= 6 {
                self.call.sync_ok += 1;
                self.sync_miss_run = 0;
            } else {
                self.call.sync_miss += 1;
                self.sync_miss_run += 1;
                if self.sync_miss_run >= 2 {
                    self.end_tx(false);
                }
            }
            return;
        }
        if weak {
            return;
        }
        let mut b = [0u8; 3];
        fec::bits_to_bytes(&self.fb[72..], &mut b);
        for k in 0..3 {
            b[k] ^= SLOW_SCRAMBLE[k];
        }
        if (idx - 1) & 1 == 0 {
            self.half1 = Some(b);
            return;
        }
        let Some(h1) = self.half1.take() else { return };
        self.slow_block(&[h1[0], h1[1], h1[2], b[0], b[1], b[2]]);
    }

    fn update_ber(&mut self) {
        let bits = self.hdr_bits + self.sync_bits;
        self.call.ber_pct = if bits > 0 {
            (100.0 * (self.hdr_err + self.sync_err) as f64 / bits as f64) as f32
        } else {
            0.0
        };
    }

    fn slow_block(&mut self, b: &[u8; 6]) {
        let typ = b[0] >> 4;
        match typ {
            0x4 => {
                let i = (b[0] & 0x0F) as usize;
                if i > 3 {
                    return;
                }
                // the slow data has no error coding, but the message is sent round and round: each character by a vote over the copies
                let v = &mut self.text_votes[i];
                if v.len() >= 9 {
                    v.remove(0);
                }
                let mut blk = [0u8; 5];
                blk.copy_from_slice(&b[1..6]);
                v.push(blk);
                for k in 0..5 {
                    let mut best = (0usize, b[1 + k]);
                    for c in v.iter() {
                        let n = v.iter().filter(|x| x[k] == c[k]).count();
                        if n > best.0 {
                            best = (n, c[k]);
                        }
                    }
                    self.text[5 * i + k] = best.1;
                }
                self.call.text_mask |= 1 << i;
                let mut s = String::new();
                for k in 0..4 {
                    for &c in &self.text[5 * k..5 * k + 5] {
                        s.push(
                            if self.call.text_mask & (1 << k) != 0 && (32..127).contains(&c) {
                                c as char
                            } else {
                                ' '
                            },
                        );
                    }
                }
                self.call.text = s.trim_end().to_owned();
            }
            0x3 => {
                let len = (b[0] & 0x0F).min(5) as usize;
                for &c in &b[1..1 + len] {
                    if c == b'$' && !self.gps_buf.is_empty() && self.gps_buf != b"$" {
                        // a new sentence: the last one lost its end in a missing block
                        let l = std::mem::take(&mut self.gps_buf);
                        self.gps_line(&l);
                    }
                    if c == b'\r' || c == b'\n' {
                        if !self.gps_buf.is_empty() {
                            let l = std::mem::take(&mut self.gps_buf);
                            self.gps_line(&l);
                        }
                    } else if self.gps_buf.len() < 200 {
                        self.gps_buf.push(c);
                    } else {
                        self.gps_buf.clear();
                    }
                }
            }
            0x5 => {
                let len = (b[0] & 0x0F).min(5) as usize;
                self.hdr_buf.extend_from_slice(&b[1..1 + len]);
                if self.hdr_buf.len() > 2 * HEADER_BYTES {
                    let cut = self.hdr_buf.len() - HEADER_BYTES;
                    self.hdr_buf.drain(..cut);
                }
                if self.hdr_buf.len() >= HEADER_BYTES {
                    let mut h = [0u8; HEADER_BYTES];
                    h.copy_from_slice(&self.hdr_buf[self.hdr_buf.len() - HEADER_BYTES..]);
                    if let Some(hd) = header_unpack(&h) {
                        self.hdr_buf.clear();
                        if self.call.header.is_none() {
                            self.apply_header(hd, true);
                        }
                    }
                }
            }
            0xC => self.call.squelch = Some(b[1]),
            _ => {
                if b[0] != 0x66 && self.call.other.len() < 8 {
                    let hex: Vec<String> = b.iter().map(|x| format!("{x:02X}")).collect();
                    let h = hex.join(" ");
                    if !self.call.other.contains(&h) {
                        self.call.other.push(h);
                    }
                }
            }
        }
    }

    fn gps_line(&mut self, line: &[u8]) {
        let mut f = Fix::default();
        let mut call = vec![0u8; line.len()];
        let mut comment = vec![0u8; line.len()];
        let ok = if line.starts_with(b"$$") {
            let (o, t) = gps::parse_dprs(line, &mut f, &mut call, &mut comment);
            if o == Outcome::Parsed {
                self.call.dprs_call = String::from_utf8_lossy(&call[..t.call_len]).into_owned();
                self.call.dprs_comment =
                    String::from_utf8_lossy(&comment[..t.comment_len]).into_owned();
            }
            o == Outcome::Parsed
        } else {
            gps::parse_nmea(line, &mut f) == Outcome::Parsed
        };
        self.call.gps = line
            .iter()
            .filter(|c| (32..127).contains(*c))
            .map(|&c| c as char)
            .collect();
        if !ok {
            return;
        }
        // GGA and RMC of one fix come together: merge them
        match &mut self.call.fix {
            Some(q) if (q.lat - f.lat).abs() < 1e-5 && (q.lon - f.lon).abs() < 1e-5 => {
                if f.alt_valid {
                    q.alt_m = f.alt_m;
                    q.alt_valid = true;
                }
                if f.vel_valid {
                    q.speed_kmh = f.speed_kmh;
                    q.course = f.course;
                    q.vel_valid = true;
                }
                q.aprs |= f.aprs;
            }
            _ => self.call.fix = Some(f),
        }
    }

    fn begin_tx(&mut self) {
        self.tx_on = true;
        self.call = Call::default();
        self.hdr_err = 0;
        self.hdr_bits = 0;
        self.sync_err = 0;
        self.sync_bits = 0;
        self.call_pwr = 0.0;
        self.half1 = None;
        self.text = [b' '; 20];
        self.text_votes = Default::default();
        self.gps_buf.clear();
        self.hdr_buf.clear();
    }

    fn apply_header(&mut self, h: Header, from_slow: bool) {
        for f in [&h.rpt2, &h.rpt1, &h.ur, &h.my] {
            let p = format!("{f:8}");
            if !p.trim().is_empty() && !self.heard.contains(&p) {
                self.heard.push(p);
                if self.heard.len() > 64 {
                    self.heard.remove(0);
                }
            }
        }
        self.call.header = Some(h);
        self.call.header_from_slow = from_slow;
    }

    /// A header whose CRC failed, with callsign fields replaced by heard ones within two characters: the unique best that passes.
    pub(super) fn repair(&self, raw: &[u8; HEADER_BYTES]) -> Option<Header> {
        if self.heard.is_empty() {
            return None;
        }
        const FIELDS: [usize; 4] = [3, 11, 19, 27];
        let mut opts: Vec<Vec<(Vec<u8>, usize)>> = Vec::new();
        for &pos in &FIELDS {
            let f = &raw[pos..pos + 8];
            let mut o = vec![(f.to_vec(), 0)];
            let mut near: Vec<(Vec<u8>, usize)> = self
                .heard
                .iter()
                .map(|h| {
                    let d = h.bytes().zip(f).filter(|(a, b)| a != *b).count();
                    (h.as_bytes().to_vec(), d)
                })
                .filter(|(_, d)| (1..=2).contains(d))
                .collect();
            near.sort_by_key(|x| x.1);
            near.truncate(3);
            o.extend(near);
            opts.push(o);
        }
        let mut best: Option<(usize, Header)> = None;
        let mut ties = 0;
        let mut idx = [0usize; 4];
        loop {
            let mut buf = *raw;
            let mut total = 0;
            for k in 0..4 {
                let (t, s) = &opts[k][idx[k]];
                buf[FIELDS[k]..FIELDS[k] + 8].copy_from_slice(t);
                total += s;
            }
            if (1..=6).contains(&total)
                && let Some(h) = header_unpack(&buf)
            {
                match &best {
                    Some((b, _)) if total > *b => {}
                    Some((b, _)) if total == *b => ties += 1,
                    _ => {
                        best = Some((total, h));
                        ties = 0;
                    }
                }
            }
            let mut k = 0;
            while k < 4 {
                idx[k] += 1;
                if idx[k] < opts[k].len() {
                    break;
                }
                idx[k] = 0;
                k += 1;
            }
            if k == 4 {
                break;
            }
        }
        if ties > 0 { None } else { best.map(|b| b.1) }
    }

    fn end_tx(&mut self, end_seen: bool) {
        self.voice.end_call();
        self.vpend.clear();
        self.mode = Mode::Search;
        self.hc = None;
        self.dc_ = None;
        self.syncs.clear();
        if !self.tx_on {
            return;
        }
        self.tx_on = false;
        let mut c = std::mem::take(&mut self.call);
        c.end_seen = end_seen;
        if c.header.is_none() && c.sync_ok == 0 {
            return; // nothing that checked: not a call
        }
        let mut sum = match &c.header {
            Some(h) => {
                let mut s = h.my.clone();
                if !h.sfx.trim().is_empty() {
                    s += &format!("/{}", h.sfx);
                }
                s += &format!(" -> {}", h.ur);
                if !h.rpt1.trim().is_empty() || !h.rpt2.trim().is_empty() {
                    s += &format!(" via {} / {}", h.rpt1, h.rpt2);
                }
                s
            }
            None if c.late => "? (late entry, no header)".to_owned(),
            None => "? (header not decoded)".to_owned(),
        };
        if !c.text.is_empty() {
            sum += &format!(": {}", c.text);
        }
        let mut d = Decode::new(ID, sum)
            .field("voice_frames", c.voice_frames)
            .field(
                "duration_s",
                format!("{:.2}", f64::from(c.voice_frames) * 0.02),
            )
            .field("ber_pct", format!("{:.2}", c.ber_pct))
            .field(
                "end",
                if c.end_seen {
                    "end pattern"
                } else {
                    "signal lost"
                },
            );
        if let Some(h) = &c.header {
            d = d
                .field("my", &h.my)
                .field("suffix", &h.sfx)
                .field("ur", &h.ur)
                .field("rpt1", &h.rpt1)
                .field("rpt2", &h.rpt2)
                .field("flags", flag_text(&h.flag));
            if c.header_from_slow {
                d = d.field("header", "from the slow data");
            }
            if c.header_repaired {
                d = d.field("header", "repaired from heard callsigns");
            }
        }
        if c.late {
            d = d.field("late_entry", "true");
        }
        if !c.text.is_empty() {
            d = d.field("text", &c.text);
        }
        if let Some(s) = c.squelch {
            d = d.field("squelch_code", s);
        }
        if !c.gps.is_empty() {
            d = d.field("gps", &c.gps);
        }
        for o in &c.other {
            d = d.field("slow_data", o);
        }
        if let Some(f) = c.fix {
            if !c.dprs_call.is_empty() {
                d = d
                    .field("dprs_call", &c.dprs_call)
                    .field("dprs_comment", &c.dprs_comment);
            }
            if f.alt_valid {
                d = d.field("altitude_m", format!("{:.1}", f.alt_m));
            }
            if f.vel_valid {
                d = d
                    .field("speed_kmh", format!("{:.1}", f.speed_kmh))
                    .field("course", f.course);
            }
            d = d.at(f.lat, f.lon);
        }
        self.pending.push(d);
        self.decodes += 1;
    }
}

impl Receiver for DstarRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.level.update(iq);
        let mut f = std::mem::take(&mut self.f);
        self.front.process(iq, &mut f);
        for (i, &x) in f.iter().enumerate() {
            self.pwr_avg += (self.front.pwr_inst(i) - self.pwr_avg) * (1.0 / 480.0);
            if !self.pwr_avg.is_finite() {
                self.pwr_avg = 0.0;
            }
            self.box_sum += x - self.box_[self.box_pos];
            self.box_[self.box_pos] = x;
            self.box_pos = (self.box_pos + 1) % SPS as usize;
            if self.y.n & 4095 == 0 {
                self.box_sum = self.box_.iter().sum(); // no drift of the running sum
            }
            self.y.push(self.box_sum / SPS as f32);
            self.on_sample();
        }
        self.f = f;
        out.decodes.append(&mut self.pending);
        if let Some(a) = self.voice.take_audio() {
            append_audio(&mut out.audio, a);
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.tx_on {
            let who = self
                .call
                .header
                .as_ref()
                .map_or("?".to_owned(), |h| format!("{} -> {}", h.my, h.ur));
            format!(
                "D-STAR: {who}{}, {} voice frames, deviation {:.0} Hz, offset {:.0} Hz{}",
                if self.call.text.is_empty() {
                    String::new()
                } else {
                    format!(" \"{}\"", self.call.text)
                },
                self.call.voice_frames,
                self.deviation,
                self.dc,
                if self.inverted { ", inverted" } else { "" }
            )
        } else if self.sig_sec() - self.last_any < 2.0 {
            "D-STAR: between calls".into()
        } else {
            "D-STAR: searching".into()
        };
        RxStatus {
            locked: self.tx_on,
            level_db: self.level.db,
            snr_db: if self.tx_on {
                Some(self.snr_avg as f32)
            } else {
                None
            },
            text: match self.voice.status() {
                Some(m) => format!("{text}; {} voice frames, {m}", self.voice_total),
                None => format!(
                    "{text}; {} voice frames, {} decoded",
                    self.voice_total,
                    self.voice.frames()
                ),
            },
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        *self = DstarRx::new();
    }
}
