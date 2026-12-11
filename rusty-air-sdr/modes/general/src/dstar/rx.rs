// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! D-STAR receiver (port of `core/src/dstar/dstar_rx.cpp`): channel filter (+-4.5 kHz), FM discriminator, a one-bit moving average,
//! the header found by its bit sync and frame sync (or a call already going on by two data syncs 420 ms apart), level and offset
//! fitted on the sync, zero-crossing bit timing, the header decoded with its FEC and CRC (a damaged header repaired from the callsigns
//! heard on the channel, never invented), the voice frames (to the user's `ambe` codec plug-in through rusty_air_sdr_core::codec when one
//! is installed), the slow data (text message, GPS / D-PRS
//! text, the header resent, squelch code) and the end pattern. One decode per call.

use super::*;
use crate::common::{FmFront, Level, Ring, ls_fit, pearson};
use rusty_air_sdr_core::codec::{CallVoice, append_audio};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus};
use rusty_air_sdr_dstar::fec;
use rusty_air_sdr_dstar::gps::{self, Fix, Outcome};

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

mod frames;

mod slow;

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
        rusty_air_sdr_dstar::header::ambe_frame(vb, &mut fr);
        self.voice.frame(&rusty_air_sdr_core::codec::pack_code_words(&fr));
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
