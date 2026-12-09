// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! P25 phase 1 receiver (after core/src/p25/p25_rx.cpp): FM front end, frame sync search, level calibration from the sync,
//! the NID (NAC and data unit), the status symbols taken out, then per data unit: the header (Golay 18 + RS 36,20), the link
//! control of LDU1 and the encryption sync of LDU2 (Hamming 10 + RS 24), the terminator with link control (Golay 24 + RS),
//! TSBKs and the PDU header (trellis 1/2 + CRC). The nine IMBE frames of each LDU go to the user's `imbe` codec plug-in
//! (onair_core::codec) when one is installed; encrypted calls are never decoded.

use super::signal::SYNC;
use crate::common::{
    Cal, FmFront, RATE48, Ring, SPS, SyncHit, SyncSearch, cstr, fit_sync, hard_level,
};
use onair_core::codec::{CallVoice, append_audio};
use onair_core::{Complex32, Decode, RxOutput, RxStatus, TableOut};
use onair_dsp::fir::lowpass_taps;
use onair_p25::golay::{golay18_decode, golay24_decode, hamming10_decode};
use onair_p25::msg::{
    Crypto, HDU, LC_GROUP, LC_UNIT, LDU1, LDU2, PDU, TDU, TDULC, TSBK, Tsbk, alg_name,
    channel_text, es_parse, hdu_parse, lc_parse, opcode_name, tsbk_parse,
};
use onair_p25::{nid, rs, trellis};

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
            onair_p25::imbe::deinterleave(&d, &mut fr);
            onair_core::codec::pack_code_words(&fr)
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
        let ready = start + (raw_of(56) * SPS) as f64 + 4.0;
        self.pend.push(Pend {
            ready: ready.max(0.0) as u64,
            start,
            cal,
            unit: None,
        });
    }

    fn level(&self, p: &Pend, c: usize) -> f32 {
        p.cal
            .level(self.ring.interp(p.start + (raw_of(c) * SPS) as f64))
    }

    fn dibit(&self, p: &Pend, c: usize) -> u8 {
        match hard_level(self.level(p, c)) {
            1 => 0,
            3 => 1,
            -1 => 2,
            _ => 3,
        }
    }

    fn bits(&self, p: &Pend, from: usize, n_dibits: usize, out: &mut [u8]) {
        for i in 0..n_dibits {
            let d = self.dibit(p, from + i);
            out[2 * i] = d >> 1;
            out[2 * i + 1] = d & 1;
        }
    }

    fn handle(&mut self, p: Pend) {
        match p.unit {
            None => {
                let mut nb = [0u8; 64];
                self.bits(&p, 24, 32, &mut nb);
                let n = nid::decode(&nb);
                if !n.ok || ![HDU, TDU, LDU1, LDU2, TSBK, PDU, TDULC].contains(&n.duid) {
                    self.frames_bad += 1;
                    return;
                }
                self.last_frame = p.start;
                let len = clean_len(n.duid);
                let ready = p.start + (raw_of(len) * SPS) as f64 + 4.0;
                self.pend.push(Pend {
                    ready: ready.max(0.0) as u64,
                    unit: Some((n.duid, n.nac, len)),
                    ..p
                });
            }
            Some((duid, nac, _)) => self.unit(&p, duid, nac),
        }
    }

    fn good(&mut self, nac: i32, unit: &'static str) {
        self.frames_ok += 1;
        self.last_good = self.ring.n;
        self.last_unit = unit;
        if self.nac != Some(nac) {
            self.nac = Some(nac);
            self.dirty = true;
        }
    }

    /// 24 hexbits from six pieces of 20 dibits (Hamming 10,6 each) after RS (24, k).
    fn ldu_hex(&self, p: &Pend, k: usize, out: &mut [u8]) -> bool {
        const HEX_OFF: [usize; 6] = [144, 236, 328, 420, 512, 604];
        let mut b = [0u8; 240];
        for (i, &o) in HEX_OFF.iter().enumerate() {
            self.bits(p, 56 + o, 20, &mut b[40 * i..40 * (i + 1)]);
        }
        let mut s = [0u8; 24];
        for (w, sv) in s.iter_mut().enumerate() {
            let mut cw = 0u16;
            for j in 0..10 {
                cw = (cw << 1) | u16::from(b[10 * w + j]);
            }
            *sv = hamming10_decode(cw).0 as u8;
        }
        let (ok, _) = rs::decode(&mut s, 24, k);
        out[..k].copy_from_slice(&s[..k]);
        ok
    }

    fn unit(&mut self, p: &Pend, duid: i32, nac: i32) {
        let now = self.ring.n;
        match duid {
            HDU => {
                let mut b = [0u8; 648];
                self.bits(p, 56, 324, &mut b);
                let mut h = [0u8; 36];
                for (w, hv) in h.iter_mut().enumerate() {
                    let mut cw = 0u32;
                    for j in 0..18 {
                        cw = (cw << 1) | u32::from(b[18 * w + j]);
                    }
                    let (v, _) = golay18_decode(cw);
                    *hv = v.max(0) as u8;
                }
                let (ok, _) = rs::decode(&mut h, 36, 20);
                if !ok {
                    self.frames_bad += 1;
                    return;
                }
                self.good(nac, "HDU");
                let mut c = Crypto::default();
                let mut h20 = [0u8; 20];
                h20.copy_from_slice(&h[..20]);
                hdu_parse(&h20, &mut c);
                self.hdr = Some(c);
                if self.call.as_ref().is_some_and(|c| c.announced) {
                    self.end_call(false);
                }
                self.call = Some(Call {
                    nac,
                    src: -1,
                    dst: c.tg,
                    group: true,
                    alg: c.alg_id,
                    key: c.key_id,
                    start: now,
                    last: now,
                    ..Call::default()
                });
            }
            LDU1 | LDU2 => {
                let one = duid == LDU1;
                let frames = self.imbe_frames(p);
                let mut hex = [0u8; 16];
                let ok = self.ldu_hex(p, if one { 12 } else { 16 }, &mut hex);
                if !ok {
                    self.frames_bad += 1;
                }
                if self.call.is_none() {
                    self.call = Some(Call {
                        nac,
                        src: -1,
                        dst: -1,
                        alg: 0x80,
                        start: now,
                        last: now,
                        ..Call::default()
                    });
                }
                if let Some(c) = &mut self.call {
                    c.frames += 9;
                    c.last = now;
                }
                if !ok {
                    self.ldu_voice(&frames);
                    return;
                }
                self.good(nac, if one { "LDU1" } else { "LDU2" });
                if one {
                    let mut h12 = [0u8; 12];
                    h12.copy_from_slice(&hex[..12]);
                    let l = lc_parse(&h12);
                    if (l.lco == LC_GROUP || l.lco == LC_UNIT) && l.mfid <= 1 {
                        let group = l.lco == LC_GROUP;
                        let dst = if group { l.tg } else { l.dst };
                        let changed = self
                            .call
                            .as_ref()
                            .is_some_and(|c| c.announced && (c.src != l.src || c.dst != dst));
                        if changed {
                            self.end_call(false);
                            self.call = Some(Call {
                                nac,
                                src: -1,
                                dst: -1,
                                alg: 0x80,
                                start: now,
                                last: now,
                                frames: 9,
                                ..Call::default()
                            });
                        }
                        if let Some(c) = &mut self.call {
                            c.src = l.src;
                            c.dst = dst;
                            c.group = group;
                            c.emergency = l.svc_opts & 0x80 != 0;
                            if l.svc_opts & 0x40 != 0 && c.alg == 0x80 {
                                c.alg = -1; // encrypted, algorithm not known yet
                            }
                            if !c.announced {
                                c.announced = true;
                                let c = c.clone();
                                let d = self.call_decode(&c, Self::call_text(&c).to_string());
                                self.emit(d);
                                self.dirty = true;
                            }
                        }
                    }
                } else {
                    let mut c = Crypto::default();
                    es_parse(&hex, &mut c);
                    if let Some(call) = &mut self.call {
                        call.alg = c.alg_id;
                        call.key = c.key_id;
                    }
                }
                self.ldu_voice(&frames);
            }
            TDULC => {
                let mut b = [0u8; 288];
                self.bits(p, 56, 144, &mut b);
                let mut s = [0u8; 24];
                for w in 0..12 {
                    let mut cw = 0u32;
                    for j in 0..24 {
                        cw = (cw << 1) | u32::from(b[24 * w + j]);
                    }
                    let (mut d, _) = golay24_decode(cw);
                    if d < 0 {
                        d = (cw >> 12) as i32;
                    }
                    s[2 * w] = (d >> 6) as u8 & 63;
                    s[2 * w + 1] = d as u8 & 63;
                }
                let (ok, _) = rs::decode(&mut s, 24, 12);
                if ok {
                    self.good(nac, "TDULC");
                } else {
                    self.frames_bad += 1;
                }
                self.end_call(true);
            }
            TDU => {
                self.good(nac, "TDU");
                self.end_call(true);
            }
            TSBK => {
                for blk in 0..3 {
                    let mut lv = [0f32; 98];
                    for (i, v) in lv.iter_mut().enumerate() {
                        *v = self.level(p, 56 + 98 * blk + i);
                    }
                    let mut b = [0u8; 96];
                    let (_, end0) = trellis::decode(&lv, &mut b);
                    let (t, crc) = tsbk_parse(&b);
                    if !end0 || !crc {
                        self.frames_bad += 1;
                        break;
                    }
                    self.good(nac, "TSBK");
                    self.tsbk(&t, nac);
                    if t.last {
                        break;
                    }
                }
            }
            PDU => {
                let mut lv = [0f32; 98];
                for (i, v) in lv.iter_mut().enumerate() {
                    *v = self.level(p, 56 + i);
                }
                let mut b = [0u8; 96];
                let (_, end0) = trellis::decode(&lv, &mut b);
                let mut crc = 0u16;
                for &x in &b[80..96] {
                    crc = (crc << 1) | u16::from(x);
                }
                if !end0 || crc != trellis::crc_ccitt(&b[..80]) {
                    self.frames_bad += 1;
                    return;
                }
                self.good(nac, "PDU");
                let get = |from: usize, n: usize| {
                    b[from..from + n]
                        .iter()
                        .fold(0u32, |a, &x| (a << 1) | u32::from(x))
                };
                let out = b[2] != 0;
                let fmt = get(3, 5);
                let sap = get(10, 6);
                let llid = get(24, 24);
                let blocks = get(49, 7);
                let d = Decode::new(
                    super::ID,
                    format!(
                        "data packet {} LLID {llid}, SAP {sap}, {blocks} blocks",
                        if out { "to" } else { "from" }
                    ),
                )
                .field("nac", format!("{nac:03X}"))
                .field("llid", llid)
                .field("sap", sap)
                .field("format", format!("0x{fmt:02X}"))
                .field("blocks", blocks)
                .field("direction", if out { "outbound" } else { "inbound" });
                self.emit(d);
            }
            _ => {}
        }
    }

    fn call_text(c: &Call) -> String {
        let dst = if c.group {
            format!("TG {}", c.dst)
        } else {
            c.dst.to_string()
        };
        let mut s = format!(
            "{} call {} -> {dst}",
            if c.group { "group" } else { "unit to unit" },
            c.src
        );
        if c.emergency {
            s.push_str(", emergency");
        }
        if c.alg != 0x80 {
            s.push_str(", encrypted");
        }
        s
    }

    fn call_decode(&self, c: &Call, summary: String) -> Decode {
        let mut d = Decode::new(super::ID, summary)
            .field("nac", format!("{:03X}", c.nac))
            .field("kind", if c.group { "group" } else { "unit to unit" })
            .field("source", c.src)
            .field("destination", c.dst)
            .field("emergency", if c.emergency { "yes" } else { "no" })
            .field("encrypted", if c.alg != 0x80 { "yes" } else { "no" });
        if c.alg >= 0 && c.alg != 0x80 {
            d = d
                .field(
                    "algorithm",
                    format!("{} (0x{:02X})", cstr(alg_name(c.alg)), c.alg),
                )
                .field("key_id", format!("0x{:04X}", c.key));
        }
        d
    }

    fn end_call(&mut self, terminated: bool) {
        self.voice.end_call();
        let Some(c) = self.call.take() else { return };
        self.hdr = None;
        if !c.announced && c.frames == 0 {
            return;
        }
        let dur = (c.last.max(c.start) - c.start) as f64 / RATE48 + 0.18;
        let what = if c.announced {
            Self::call_text(&c)
        } else {
            "voice (link control not received)".into()
        };
        let alg = if c.alg != 0x80 && c.alg >= 0 {
            format!(", {}", cstr(alg_name(c.alg)))
        } else {
            String::new()
        };
        let d = self
            .call_decode(
                &c,
                format!(
                    "end of {what}{alg}, {dur:.1} s, {} voice frames{}",
                    c.frames,
                    if terminated { "" } else { " (no terminator)" }
                ),
            )
            .field("voice_frames", c.frames)
            .field("duration_s", format!("{dur:.2}"))
            .field("terminated", terminated);
        self.emit(d);
        self.dirty = true;
    }

    fn freq_of(&self, ch: i64) -> Option<f64> {
        let (base, spacing) = self.idens[((ch >> 12) & 15) as usize]?;
        Some(base + (ch & 0xFFF) as f64 * spacing)
    }

    fn chan(&self, ch: i64) -> String {
        let mut b = [0u8; 16];
        let n = channel_text(ch as i32, &mut b);
        let t = String::from_utf8_lossy(&b[..n]).into_owned();
        match self.freq_of(ch) {
            Some(f) => format!("{t} ({:.5} MHz)", f / 1e6),
            None => t,
        }
    }

    fn tsbk(&mut self, t: &Tsbk, nac: i32) {
        let now = self.ring.n;
        let key = (u64::from(t.opcode as u8) << 56) ^ t.args ^ (u64::from(t.mfid as u8) << 48);
        self.recent_tsbk.retain(|&(_, at)| now - at < 10 * 48_000);
        if self.recent_tsbk.iter().any(|&(k, _)| k == key) {
            return;
        }
        self.recent_tsbk.push((key, now));
        if self.recent_tsbk.len() > 256 {
            self.recent_tsbk.remove(0);
        }
        let a = t.args;
        let name = cstr(opcode_name(t.opcode));
        let base = |s: String| {
            Decode::new(super::ID, s)
                .field("nac", format!("{nac:03X}"))
                .field("opcode", format!("0x{:02X}", t.opcode))
                .field("mfid", t.mfid)
        };
        if t.mfid != 0 && t.mfid != 1 {
            let d = base(format!(
                "TSBK manufacturer 0x{:02X} opcode 0x{:02X}: {:016X}",
                t.mfid, t.opcode, a
            ));
            self.emit(d);
            return;
        }
        let d = match t.opcode {
            0x00 => {
                let (ch, tg, src) = ((a >> 40) & 0xFFFF, (a >> 24) & 0xFFFF, a & 0xFF_FFFF);
                let opts = a >> 56;
                base(format!(
                    "{name} {src} -> TG {tg} on channel {}{}",
                    self.chan(ch as i64),
                    if opts & 0x40 != 0 { ", encrypted" } else { "" }
                ))
                .field("source", src)
                .field("talkgroup", tg)
                .field("channel", self.chan(ch as i64))
            }
            0x04 => {
                let (ch, dst, src) = ((a >> 48) & 0xFFFF, (a >> 24) & 0xFF_FFFF, a & 0xFF_FFFF);
                base(format!(
                    "{name} {src} -> {dst} on channel {}",
                    self.chan(ch as i64)
                ))
                .field("source", src)
                .field("destination", dst)
            }
            0x02 => {
                let (c1, g1, c2, g2) = (
                    (a >> 48) & 0xFFFF,
                    (a >> 32) & 0xFFFF,
                    (a >> 16) & 0xFFFF,
                    a & 0xFFFF,
                );
                base(format!(
                    "{name} TG {g1} on {}, TG {g2} on {}",
                    self.chan(c1 as i64),
                    self.chan(c2 as i64)
                ))
            }
            0x34 | 0x3D | 0x33 => {
                let id = ((a >> 60) & 15) as usize;
                let base_hz = (a & 0xFFFF_FFFF) as f64 * 5.0;
                let spacing = ((a >> 32) & 0x3FF) as f64 * 125.0;
                let off = if t.opcode == 0x3D {
                    let toff = (a >> 42) & 0x1FF;
                    (if (toff >> 8) & 1 != 0 { 1.0 } else { -1.0 })
                        * (toff & 0xFF) as f64
                        * 250_000.0
                } else {
                    let toff = (a >> 42) & 0x3FFF;
                    (if (toff >> 13) & 1 != 0 { 1.0 } else { -1.0 })
                        * (toff & 0x1FFF) as f64
                        * spacing
                };
                self.idens[id] = Some((base_hz, spacing));
                self.dirty = true;
                base(format!(
                    "{name} {id}: base {:.5} MHz, spacing {:.2} kHz, transmit offset {:+.3} MHz",
                    base_hz / 1e6,
                    spacing / 1e3,
                    off / 1e6
                ))
                .field("identifier", id)
            }
            0x3B => {
                let (wacn, sys, ch) = ((a >> 36) & 0xF_FFFF, (a >> 24) & 0xFFF, (a >> 8) & 0xFFFF);
                self.site.wacn = wacn as i64;
                self.site.sys = sys as i64;
                self.site.ch = ch as i64;
                self.dirty = true;
                base(format!(
                    "{name} WACN {wacn:05X} system {sys:03X}, control channel {}",
                    self.chan(ch as i64)
                ))
                .field("wacn", format!("{wacn:05X}"))
                .field("system", format!("{sys:03X}"))
            }
            0x3A => {
                let (sys, rf, st, ch) = (
                    (a >> 40) & 0xFFF,
                    (a >> 32) & 0xFF,
                    (a >> 24) & 0xFF,
                    (a >> 8) & 0xFFFF,
                );
                self.site.sys = sys as i64;
                self.site.rfss = rf as i64;
                self.site.site = st as i64;
                self.site.ch = ch as i64;
                self.dirty = true;
                base(format!(
                    "{name} system {sys:03X}, RFSS {rf}, site {st}, channel {}",
                    self.chan(ch as i64)
                ))
                .field("rfss", rf)
                .field("site", st)
            }
            0x3C => {
                let (sys, rf, st, ch) = (
                    (a >> 40) & 0xFFF,
                    (a >> 32) & 0xFF,
                    (a >> 24) & 0xFF,
                    (a >> 8) & 0xFFFF,
                );
                let e = (sys as i64, rf as i64, st as i64, ch as i64);
                if !self.adjacent.contains(&e) {
                    self.adjacent.push(e);
                    self.adjacent.truncate(64);
                    self.dirty = true;
                }
                base(format!(
                    "{name} system {sys:03X}, RFSS {rf}, site {st} on channel {}",
                    self.chan(ch as i64)
                ))
                .field("rfss", rf)
                .field("site", st)
            }
            _ => base(format!("TSBK opcode 0x{:02X}: {:016X}", t.opcode, a)),
        };
        self.emit(d);
    }

    fn table(&self) -> TableOut {
        let s = &self.site;
        let mut rows = vec![vec![
            "this site".to_string(),
            self.nac.map_or("?".into(), |n| format!("{n:03X}")),
            if s.wacn > 0 {
                format!("{:05X}", s.wacn)
            } else {
                "?".into()
            },
            if s.sys > 0 {
                format!("{:03X}", s.sys)
            } else {
                "?".into()
            },
            s.rfss.to_string(),
            s.site.to_string(),
            if s.ch > 0 {
                self.chan(s.ch)
            } else {
                "?".into()
            },
        ]];
        for &(sys, rf, st, ch) in &self.adjacent {
            rows.push(vec![
                "adjacent".into(),
                String::new(),
                String::new(),
                format!("{sys:03X}"),
                rf.to_string(),
                st.to_string(),
                self.chan(ch),
            ]);
        }
        TableOut {
            key: "p25_sites".into(),
            title: "P25 sites".into(),
            columns: [
                "Site",
                "NAC",
                "WACN",
                "System",
                "RFSS",
                "Site id",
                "Control channel",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        }
    }

    pub fn status(&self) -> RxStatus {
        let locked = self.last_good > 0 && self.ring.n.saturating_sub(self.last_good) < 48_000;
        let text = if locked {
            let mut t = format!(
                "NAC {}",
                self.nac.map_or("?".into(), |n| format!("{n:03X}"))
            );
            match &self.call {
                Some(c) if c.announced => t.push_str(&format!(" | {}", Self::call_text(c))),
                _ => t.push_str(&format!(" | {}", self.last_unit)),
            }
            if let Some(m) = self.voice.status() {
                t.push_str(&format!(" | {m}"));
            }
            t
        } else {
            "searching".into()
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: if locked { self.snr_db } else { None },
            text,
            decodes: self.decodes,
        }
    }

    /// IMBE frames given to the codec plug-in.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.voice.frames()
    }

    pub fn counts(&self) -> (u64, u64) {
        (self.frames_ok, self.frames_bad)
    }
}
