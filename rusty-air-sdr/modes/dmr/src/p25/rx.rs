// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! P25 phase 1 receiver (after core/src/p25/p25_rx.cpp): FM front end, frame sync search, level calibration from the sync,
//! the NID (NAC and data unit), the status symbols taken out, then per data unit: the header (Golay 18 + RS 36,20), the link
//! control of LDU1 and the encryption sync of LDU2 (Hamming 10 + RS 24), the terminator with link control (Golay 24 + RS),
//! TSBKs and the PDU header (trellis 1/2 + CRC). The nine IMBE frames of each LDU go to the user's `imbe` codec plug-in
//! (rusty_air_sdr_core::codec) when one is installed; encrypted calls are never decoded.

use super::signal::SYNC;
use crate::common::{
    Cal, FmFront, RATE48, Ring, SPS, SyncHit, SyncSearch, cstr, fit_sync, hard_level,
};
use rusty_air_sdr_core::codec::{CallVoice, append_audio};
use rusty_air_sdr_core::{Complex32, Decode, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_p25::golay::{golay18_decode, golay24_decode, hamming10_decode};
use rusty_air_sdr_p25::msg::{
    Crypto, HDU, LC_GROUP, LC_UNIT, LDU1, LDU2, PDU, TDU, TDULC, TSBK, Tsbk, alg_name,
    channel_text, es_parse, hdu_parse, lc_parse, opcode_name, tsbk_parse,
};
use rusty_air_sdr_p25::{nid, rs, trellis};

const MAX_SYNC_ERR: usize = 3;

#[derive(Clone, Copy)]
struct Pend {
    ready: u64,
    start: f64,
    cal: Cal,
    /// None: the NID is read next; Some: the frame of this data unit and NAC.
    unit: Option<(i32, i32, usize)>,
}

#[derive(Clone, Default)]
struct Call {
    nac: i32,
    src: i32,
    dst: i32,
    group: bool,
    emergency: bool,
    alg: i32,
    key: i32,
    start: u64,
    last: u64,
    frames: u64,
    announced: bool,
    /// NID bits and bit errors of the call's data units.
    bits: u64,
    errs: u64,
}

#[derive(Clone, Default)]
struct Site {
    wacn: i64,
    sys: i64,
    rfss: i64,
    site: i64,
    ch: i64,
}

pub struct P25Receiver {
    front: FmFront,
    ring: Ring,
    search: SyncSearch,
    pend: Vec<Pend>,
    hits: Vec<SyncHit>,
    fbuf: Vec<f32>,
    last_frame: f64,
    call: Option<Call>,
    hdr: Option<Crypto>,
    nac: Option<i32>,
    site: Site,
    adjacent: Vec<(i64, i64, i64, i64)>,
    idens: [Option<(f64, f64)>; 16],
    /// Voice slots per carrier of each identifier (2 for a phase 2 TDMA channel, from IDEN_UP_TDMA).
    iden_slots: [u8; 16],
    recent_tsbk: Vec<(u64, u64)>,
    level_db: f32,
    snr_db: Option<f32>,
    last_good: u64,
    decodes: u64,
    frames_ok: u64,
    frames_bad: u64,
    dirty: bool,
    next_table: u64,
    last_unit: &'static str,
    out: Vec<Decode>,
    stats: quality::Stats,
    next_quality: u64,
    /// The call's voice decoder (codec plug-in `imbe`).
    voice: CallVoice,
}

/// The audio rate of the P25 voice (the codec's own rate).
pub const AUDIO_RATE: u32 = 8000;

/// The first clean dibit (after sync and NID) of the nine IMBE frames of an LDU (as `vcOff` in the C++ p25_rx.cpp).
const VOICE_OFF: [usize; 9] = [0, 72, 164, 256, 348, 440, 532, 624, 712];

impl Default for P25Receiver {
    fn default() -> Self {
        Self::new()
    }
}

/// Raw dibit index of clean (status symbols removed) dibit `c`.
fn raw_of(c: usize) -> usize {
    c + c / 35
}

/// Clean dibits needed by each data unit after the NID (56 dibits of sync and NID before).
fn clean_len(duid: i32) -> usize {
    match duid {
        HDU => 56 + 324,
        LDU1 | LDU2 => 56 + 784,
        TDULC => 56 + 144,
        TSBK => 56 + 294,
        PDU => 56 + 98,
        _ => 56,
    }
}

mod unit;

mod calls;

mod grant;

mod quality;

impl P25Receiver {
    pub fn new() -> P25Receiver {
        P25Receiver {
            front: FmFront::new(lowpass_taps(3200.0 / RATE48 as f32, 1600.0 / RATE48 as f32)),
            ring: Ring::new(15),
            search: SyncSearch::new(&[SYNC.to_vec()], 0.70),
            pend: Vec::new(),
            hits: Vec::new(),
            fbuf: Vec::new(),
            last_frame: -1e9,
            call: None,
            hdr: None,
            nac: None,
            site: Site::default(),
            adjacent: Vec::new(),
            idens: [None; 16],
            iden_slots: [1; 16],
            recent_tsbk: Vec::new(),
            level_db: -120.0,
            snr_db: None,
            last_good: 0,
            decodes: 0,
            frames_ok: 0,
            frames_bad: 0,
            dirty: false,
            next_table: 0,
            last_unit: "",
            out: Vec::new(),
            stats: quality::Stats::default(),
            next_quality: 0,
            voice: CallVoice::new("imbe", AUDIO_RATE),
        }
    }

    /// The nine IMBE frames of an LDU in the plug-in layout: the dibits de-interleaved into mbelib's code words c0..c7
    /// (`fr[8][23]`), packed row by row, MSB first (23 bytes).
    fn imbe_frames(&self, p: &Pend) -> [Vec<u8>; 9] {
        std::array::from_fn(|k| {
            let mut d = [0u8; 72];
            for (i, v) in d.iter_mut().enumerate() {
                *v = self.dibit(p, 56 + VOICE_OFF[k] + i);
            }
            let mut fr = [0u8; 184];
            rusty_air_sdr_p25::imbe::deinterleave(&d, &mut fr);
            rusty_air_sdr_core::codec::pack_code_words(&fr)
        })
    }

    /// Gives the frames of an LDU to the codec when the call is clear (algorithm 0x80); an encrypted call is never decoded.
    fn ldu_voice(&mut self, frames: &[Vec<u8>; 9]) {
        if self.call.as_ref().is_none_or(|c| c.alg != 0x80) {
            return;
        }
        for f in frames {
            if !self.voice.frame(f) {
                return;
            }
        }
    }

    fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        self.out.push(d);
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut fbuf = std::mem::take(&mut self.fbuf);
        self.front.process(iq, &mut fbuf);
        let mut hits = std::mem::take(&mut self.hits);
        for &y in &fbuf {
            self.ring.push(y);
            hits.clear();
            self.search.step(&self.ring, true, &mut hits);
            for h in &hits {
                self.on_hit(h);
            }
            if !self.pend.is_empty() {
                let n = self.ring.n;
                while let Some(i) = self.pend.iter().position(|p| p.ready < n) {
                    let p = self.pend.swap_remove(i);
                    self.handle(p);
                }
            }
            if self.ring.n.is_multiple_of(4800)
                && let Some(c) = &self.call
                && self.ring.n.saturating_sub(c.last) > 24_000
            {
                self.end_call(false);
            }
        }
        self.hits = hits;
        self.fbuf = fbuf;
        if let Some(l) = self.front.take_level_db() {
            self.level_db = l;
        }
        if self.ring.n >= self.next_table {
            self.next_table = self.ring.n + 24_000;
            if self.dirty {
                self.dirty = false;
                out.tables.push(self.table());
            }
        }
        if self.ring.n >= self.next_quality {
            self.next_quality = self.ring.n + 24_000;
            out.tables.push(self.quality_table());
        }
        out.decodes.append(&mut self.out);
        if let Some(a) = self.voice.take_audio() {
            append_audio(&mut out.audio, a);
        }
    }

    fn on_hit(&mut self, h: &SyncHit) {
        // a negative correlation is the sync of an inverted signal (I and Q swapped): its levels are taken turned over
        let sign = if h.positive { 1.0 } else { -1.0 };
        let (mut cal, bad) = fit_sync(&self.ring, h.pos, &SYNC, sign);
        if bad > MAX_SYNC_ERR || cal.a.abs() < 100.0 {
            return;
        }
        if !h.positive {
            cal.a = -cal.a;
        }
        let start = h.pos - (23 * SPS) as f64;
        if (start - self.last_frame).abs() < 30.0
            || self.pend.iter().any(|p| (p.start - start).abs() < 30.0)
        {
            return;
        }
        let mut e2 = 0.0;
        for (j, &p) in SYNC.iter().enumerate() {
            let v = cal.level(self.ring.interp(h.pos - (SPS * (23 - j)) as f64));
            e2 += (v - f32::from(p)) * (v - f32::from(p));
        }
        let snr = 10.0 * (9.0 / (e2 / 24.0).max(1e-4)).log10();
        self.snr_db = Some(self.snr_db.map_or(snr, |s| s + 0.1 * (snr - s)));
        self.stats.signal(&cal, self.front.offset());
        let ready = start + (raw_of(56) * SPS) as f64 + 4.0;
        self.pend.push(Pend {
            ready: ready.max(0.0) as u64,
            start,
            cal,
            unit: None,
        });
    }
}
