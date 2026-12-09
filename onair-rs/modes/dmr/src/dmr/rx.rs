// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DMR receiver (after core/src/dmr/dmr_rx.cpp and dmr_link.cpp): FM front end with a root raised cosine matched filter, the
//! frame sync search on the filtered discriminator output (five voice patterns, their negatives are the data patterns), the
//! level calibration from each sync, time slot tracking of the voice superframe (bursts B to F carry no sync), the CACH
//! (TDMA channel, short LC) and the burst layer: slot type, EMB, BPTC, link control, CSBK, data headers and blocks, the
//! embedded LC with the talker alias, message text and LRRP positions. Voice goes to the user's `ambe2` codec plug-in
//! (onair_core::codec) when one is installed; encrypted calls are never decoded.

use super::lrrp;
use super::signal::{DT_CSBK, DT_DATA_HEADER, DT_IDLE, DT_PI, DT_TLC, DT_VLC, MASK_DATA_HEADER};
use crate::common::{
    Cal, FmFront, RATE48, Ring, SPS, SyncHit, SyncSearch, buf_text, cstr, dmr_burst_frames,
    fit_sync, hard_level, id_text, rrc_taps,
};
use onair_core::codec::{CallVoice, append_audio};
use onair_core::{Complex32, Decode, RxOutput, RxStatus, TableOut};
use onair_dmr::burst::{
    burst_emb, burst_slot_type, data_type_name, match_sync, sync_direct_slot, sync_symbols,
};
use onair_dmr::codes::crc32_msg;
use onair_dmr::data::{
    DPF_CONFIRMED, DPF_RESPONSE, DPF_SHORT_DEFINED, DPF_SHORT_RAW, DPF_UDT, DPF_UNCONFIRMED,
    DT_RATE1, DT_RATE12, DT_RATE34, DataHeader, data_block_parse, dpf_name, parse_data_header,
    sap_name,
};
use onair_dmr::lc::{
    FLCO_GPS_INFO, FLCO_GROUP_VOICE, FLCO_TA_BLOCK3, FLCO_TA_HEADER, FLCO_UNIT_VOICE, FullLc, be24,
    crc_block_check, csbk_name, csbk_parse, lc_burst_decode, parse_full_lc,
};
use onair_dmr::product::{
    bptc196_decode, cach_decode, emb_lc_decode, rate1_decode, short_lc_decode, symbol_to_dibit,
    trellis34_decode,
};
use onair_dmr::text::{Buf, TalkerAlias, dd_name, text_from_bytes};
use std::collections::VecDeque;

/// Voice sync pattern per template and its data pattern (-1: none).
const PAT_VOICE: [i32; 5] = [0, 2, 4, 5, 7];
const PAT_DATA: [i32; 5] = [1, 3, -1, 6, 8];
const SLOT: f64 = 1440.0;
const SUPER_STEP: f64 = 2880.0;
const MAX_SYNC_ERR: usize = 4;
const MASK_PI: u16 = 0x6969;

#[derive(Clone, Copy, Debug)]
enum Kind {
    /// A burst found by its sync pattern (index into SYNC_WORDS).
    Sync(i32),
    /// The next voice burst of a superframe on a slot (0 or 1), position 1..5 (B..F), 6 = the next A.
    Voice(usize, u8, u8),
}

#[derive(Clone, Copy, Debug)]
struct Pend {
    ready: u64,
    start: f64,
    cal: Cal,
    kind: Kind,
}

#[derive(Clone, Debug, Default)]
struct Call {
    kind: i32, // 0 group, 1 unit to unit, 2 all call
    src: u32,
    dst: u32,
    ids: bool,
    svc: u8,
    start: u64,
    last_voice: u64,
    voice_bursts: u64,
    /// Bursts B..E whose embedded signalling passed its check with the expected LCSS (1, 3, 3, 2).
    emb_ok: u64,
    alias: String,
    alias_reported: bool,
    late: bool,
    /// A privacy indicator header came in this call (encrypted).
    pi: bool,
}

#[derive(Default)]
struct Msg {
    hdr: DataHeader,
    dt: i32,
    bytes: Vec<u8>,
    got: i32,
    crc_ok: bool,
}

#[derive(Default)]
struct SlotState {
    call: Option<Call>,
    frag: [[u8; 32]; 4],
    frag_have: u8,
    ta: TalkerAlias,
    msg: Option<Msg>,
    last_term: Option<(u64, u64)>,
    last_csbk: Option<(u64, u64)>,
    last_burst: String,
}

/// A row of the call table.
#[derive(Clone, Debug)]
struct CallRow {
    slot: usize,
    what: String,
    src: String,
    dst: String,
    alias: String,
    enc: bool,
    start: f64,
    dur: f64,
    frames: u64,
}

pub struct DmrReceiver {
    front: FmFront,
    ring: Ring,
    search: SyncSearch,
    pats: [[i8; 24]; 5],
    pend: Vec<Pend>,
    hits: Vec<SyncHit>,
    fbuf: Vec<f32>,
    recent: VecDeque<f64>,
    slots: [SlotState; 2],
    last_bs: Option<(f64, usize)>,
    slc: [[u8; 17]; 4],
    slc_have: u8,
    slc_text: String,
    cc: Option<i32>,
    family: Option<i32>,
    level_db: f32,
    snr_db: Option<f32>,
    last_good: u64,
    decodes: u64,
    bursts_ok: u64,
    bursts_bad: u64,
    fec_fixed: u64,
    rows: VecDeque<CallRow>,
    dirty: bool,
    next_table: u64,
    out: Vec<Decode>,
    /// The voice decoder of each slot (codec plug-in `ambe2`).
    voice: [CallVoice; 2],
    /// The slot that is played (one at a time, the first heard) and the voice burst count of each slot.
    audio_slot: Option<usize>,
    voice_tick: u64,
    last_tick: [u64; 2],
}

/// The audio rate of the DMR voice (the codec's own rate).
pub const AUDIO_RATE: u32 = 8000;

impl Default for DmrReceiver {
    fn default() -> Self {
        Self::new()
    }
}

/// The name of a Motorola Capacity Plus (FID 0x10) or Connect Plus (FID 0x06) CSBK (port of `vendorCsbkName` in
/// core/src/dmr/dmr_vendor.cpp); None for other feature sets.
pub(crate) fn vendor_csbk_name(fid: i32, op: i32) -> Option<&'static str> {
    match (fid, op) {
        (0x10, 0x3A) => Some("Capacity Plus: control"),
        (0x10, 0x3B) => Some("Capacity Plus: adjacent sites"),
        (0x10, 0x3E) => Some("Capacity Plus: channel status"),
        (0x10, _) => Some("Capacity Plus"),
        (0x06, 0x01) => Some("Connect Plus: adjacent sites"),
        (0x06, 0x03) => Some("Connect Plus: voice grant"),
        (0x06, 0x06) => Some("Connect Plus: data grant"),
        (0x06, 0x0C) => Some("Connect Plus: slot termination"),
        (0x06, _) => Some("Connect Plus"),
        _ => None,
    }
}

fn data_short(dt: i32) -> &'static str {
    cstr(data_type_name(dt))
}

impl DmrReceiver {
    pub fn new() -> DmrReceiver {
        let mut pats = [[0i8; 24]; 5];
        for (p, &v) in PAT_VOICE.iter().enumerate() {
            sync_symbols(v, &mut pats[p]);
        }
        let list: Vec<Vec<i8>> = pats.iter().map(|p| p.to_vec()).collect();
        DmrReceiver {
            front: FmFront::new(rrc_taps(SPS, 6, 0.2)),
            ring: Ring::new(15),
            search: SyncSearch::new(&list, 0.70),
            pats,
            pend: Vec::new(),
            hits: Vec::new(),
            fbuf: Vec::new(),
            recent: VecDeque::new(),
            slots: Default::default(),
            last_bs: None,
            slc: [[0; 17]; 4],
            slc_have: 0,
            slc_text: String::new(),
            cc: None,
            family: None,
            level_db: -120.0,
            snr_db: None,
            last_good: 0,
            decodes: 0,
            bursts_ok: 0,
            bursts_bad: 0,
            fec_fixed: 0,
            rows: VecDeque::new(),
            dirty: false,
            next_table: 0,
            out: Vec::new(),
            voice: [
                CallVoice::new("ambe2", AUDIO_RATE),
                CallVoice::new("ambe2", AUDIO_RATE),
            ],
            audio_slot: None,
            voice_tick: 0,
            last_tick: [0; 2],
        }
    }

    /// Decodes the three AMBE+2 frames of a voice burst on `slot` through the codec plug-in. One slot is played at a
    /// time: the first one heard, until it has had no voice for 8 bursts of either slot (as the C++ app). An encrypted
    /// call is never decoded.
    fn voice_audio(&mut self, slot: usize, burst: &[u8; 264]) {
        let enc = self.slots[slot]
            .call
            .as_ref()
            .is_some_and(|c| c.svc & 0x40 != 0 || c.pi);
        if enc {
            return;
        }
        self.voice_tick += 1;
        if let Some(a) = self.audio_slot
            && a != slot
            && self.voice_tick - self.last_tick[a] > 8
        {
            self.audio_slot = None;
        }
        self.last_tick[slot] = self.voice_tick;
        if *self.audio_slot.get_or_insert(slot) != slot {
            return;
        }
        for f in dmr_burst_frames(burst) {
            if !self.voice[slot].frame(&f) {
                return;
            }
        }
    }

    fn now(&self) -> f64 {
        self.ring.n as f64 / RATE48
    }

    fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        self.out.push(d);
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut fbuf = std::mem::take(&mut self.fbuf);
        self.front.process(iq, &mut fbuf);
        for &y in &fbuf {
            self.ring.push(y);
            self.hits.clear();
            let mut hits = std::mem::take(&mut self.hits);
            self.search.step(&self.ring, true, &mut hits);
            for h in &hits {
                self.on_hit(h);
            }
            self.hits = hits;
            if !self.pend.is_empty() {
                self.run_pending();
            }
            if self.ring.n.is_multiple_of(4800) {
                self.check_timeouts();
            }
        }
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
        for v in &mut self.voice {
            if let Some(a) = v.take_audio() {
                append_audio(&mut out.audio, a);
            }
        }
    }

    fn on_hit(&mut self, h: &SyncHit) {
        let sync = if h.positive {
            PAT_VOICE[h.pat]
        } else {
            PAT_DATA[h.pat]
        };
        if sync < 0 {
            return;
        }
        let sign = if h.positive { 1.0 } else { -1.0 };
        let (cal, bad) = fit_sync(&self.ring, h.pos, &self.pats[h.pat], sign);
        if bad > MAX_SYNC_ERR || cal.a.abs() < 100.0 {
            return;
        }
        let start = h.pos - (77 * SPS) as f64;
        if self.recent.iter().any(|&r| (r - start).abs() < 30.0) {
            return;
        }
        if let Some(p) = self
            .pend
            .iter_mut()
            .find(|p| (p.start - start).abs() < 30.0)
        {
            if let Kind::Voice(..) = p.kind {
                // the sync search found the burst a superframe read was waiting for: the sync wins
                p.kind = Kind::Sync(sync);
                p.start = start;
                p.cal = cal;
            }
            return;
        }
        // SNR from the fit residual of the sync
        let mut e2 = 0.0;
        for (j, &p) in self.pats[h.pat].iter().enumerate() {
            let v = cal.level(self.ring.interp(h.pos - (SPS * (23 - j)) as f64));
            let d = v - f32::from(p) * sign;
            e2 += d * d;
        }
        let snr = 10.0 * (9.0 / (e2 / 24.0).max(1e-4)).log10();
        self.snr_db = Some(match self.snr_db {
            Some(s) => s + 0.1 * (snr - s),
            None => snr,
        });
        self.pend.push(Pend {
            ready: (h.pos + (54 * SPS) as f64 + 4.0).max(0.0) as u64,
            start,
            cal,
            kind: Kind::Sync(sync),
        });
    }

    fn run_pending(&mut self) {
        let n = self.ring.n;
        while let Some(i) = self.pend.iter().position(|p| p.ready < n) {
            let p = self.pend.swap_remove(i);
            self.handle(p);
        }
    }

    /// The levels of symbols -12 .. 131 of a burst that starts at `start`.
    fn levels(&self, start: f64, cal: Cal) -> [f32; 144] {
        let mut z = [0f32; 144];
        for (k, v) in z.iter_mut().enumerate() {
            *v = cal.level(self.ring.interp(start + ((k as f64) - 12.0) * SPS as f64));
        }
        z
    }

    fn bits_of(z: &[f32], out: &mut [u8]) {
        for (k, &v) in z.iter().enumerate() {
            let d = symbol_to_dibit(hard_level(v));
            if 2 * k + 1 < out.len() {
                out[2 * k] = (d >> 1) as u8;
                out[2 * k + 1] = (d & 1) as u8;
            }
        }
    }

    fn remember(&mut self, start: f64) {
        self.recent.push_back(start);
        while self.recent.len() > 8 {
            self.recent.pop_front();
        }
    }

    fn handle(&mut self, p: Pend) {
        let mut p = p;
        if let Kind::Voice(..) = p.kind {
            if self.recent.iter().any(|&r| (r - p.start).abs() < 30.0) {
                return;
            }
            // timing: the offset (whole samples) with the cleanest eye over the payload symbols
            let mut best = (f32::MAX, 0.0);
            for d in -3..=3 {
                let s = p.start + f64::from(d);
                let mut e = 0.0;
                for k in (0..54).chain(78..132) {
                    let v = p.cal.level(self.ring.interp(s + (k * SPS) as f64));
                    let q = v - hard_level(v) as f32;
                    e += q * q;
                }
                if e < best.0 {
                    best = (e, f64::from(d));
                }
            }
            p.start += best.1;
        }
        let z = self.levels(p.start, p.cal);
        let mut bits = [0u8; 264];
        Self::bits_of(&z[12..], &mut bits);
        let mut cbits = [0u8; 24];
        Self::bits_of(&z[..12], &mut cbits);
        match p.kind {
            Kind::Sync(sync) => {
                self.remember(p.start);
                self.sync_burst(sync, p, &z, &bits, &cbits);
            }
            Kind::Voice(s, vpos, misses) => self.expected_voice(s, vpos, misses, p, &bits),
        }
    }

    /// The slot of a base station burst: the CACH in front of it, or the alternation from the last one.
    fn bs_slot(&mut self, start: f64, cbits: &[u8; 24]) -> usize {
        let (c, p17) = cach_decode(cbits);
        let slot = match c {
            Some(c) => {
                self.short_lc(c.lcss, p17);
                c.tc as usize
            }
            None => match self.last_bs {
                Some((pos, s)) => {
                    let k = ((start - pos) / SLOT).round() as i64;
                    (s + (k.rem_euclid(2)) as usize) % 2
                }
                None => 0,
            },
        };
        self.last_bs = Some((start, slot));
        slot
    }

    fn short_lc(&mut self, lcss: i32, p17: u32) {
        let mut piece = [0u8; 17];
        for (i, o) in piece.iter_mut().enumerate() {
            *o = ((p17 >> i) & 1) as u8;
        }
        let idx = match lcss {
            1 => {
                self.slc_have = 0;
                0
            }
            3 => {
                if self.slc_have & 2 != 0 {
                    2
                } else {
                    1
                }
            }
            2 => 3,
            _ => return,
        };
        if idx > 0 && self.slc_have & (1 << (idx - 1)) == 0 {
            self.slc_have = 0;
            return;
        }
        self.slc[idx] = piece;
        self.slc_have |= 1 << idx;
        if idx == 3 && self.slc_have == 15 {
            let mut lc = 0u32;
            if short_lc_decode(&self.slc, &mut lc) >= 0 {
                let slco = lc >> 24;
                let act = |a: u32| match a {
                    0 => "idle",
                    2 => "group CSBK",
                    3 => "individual CSBK",
                    8 => "group voice",
                    9 => "individual voice",
                    10 => "individual data",
                    11 => "group data",
                    12 => "emergency group voice",
                    13 => "emergency individual voice",
                    _ => "reserved",
                };
                let t = match slco {
                    0 => "short LC: null".to_string(),
                    1 => format!(
                        "short LC: TS1 {}, TS2 {}",
                        act((lc >> 20) & 15),
                        act((lc >> 16) & 15)
                    ),
                    2 => format!("short LC: TSCC system parameters {:06X}", lc & 0xFF_FFFF),
                    3 => format!(
                        "short LC: Connect Plus / Capacity Plus {:06X}",
                        lc & 0xFF_FFFF
                    ),
                    _ => format!("short LC: SLCO {slco}"),
                };
                if t != self.slc_text {
                    self.slc_text = t;
                    self.dirty = true;
                }
            }
            self.slc_have = 0;
        }
    }

    fn note_cc(&mut self, cc: i32, family: i32) {
        self.cc = Some(cc);
        self.family = Some(family);
        self.last_good = self.ring.n;
    }

    fn sync_burst(
        &mut self,
        sync: i32,
        p: Pend,
        z: &[f32; 144],
        bits: &[u8; 264],
        cbits: &[u8; 24],
    ) {
        let family = match sync {
            0 | 1 => 0,
            2..=4 => 1,
            _ => 2,
        };
        let slot = match family {
            0 => self.bs_slot(p.start, cbits),
            2 => (sync_direct_slot(sync) - 1).clamp(0, 1) as usize,
            _ => 0,
        };
        let voice = PAT_VOICE.contains(&sync);
        if voice {
            self.bursts_ok += 1;
            self.note_voice(slot, 0, None, p.start);
            self.voice_audio(slot, bits);
            self.family = Some(family);
            self.last_good = self.ring.n;
            if let Some(c) = self.cc {
                self.note_cc(c, family);
            }
            self.schedule(slot, 1, 0, p.start + SUPER_STEP, p.cal);
            return;
        }
        let Some((cc, dt, _)) = burst_slot_type(bits) else {
            self.bursts_bad += 1;
            return;
        };
        self.note_cc(cc, family);
        self.data_burst(slot, cc, dt, z, bits);
    }

    fn schedule(&mut self, slot: usize, vpos: u8, misses: u8, start: f64, cal: Cal) {
        self.pend.push(Pend {
            ready: (start + (132 * SPS) as f64 + 4.0).max(0.0) as u64,
            start,
            cal,
            kind: Kind::Voice(slot, vpos, misses),
        });
    }

    fn expected_voice(&mut self, slot: usize, vpos: u8, misses: u8, p: Pend, bits: &[u8; 264]) {
        let mut centre = [0u8; 48];
        centre.copy_from_slice(&bits[108..156]);
        let (m, d) = match_sync(&centre, 8);
        if vpos == 6 {
            // the next burst A, its sync missed by the search: taken with a looser match
            if m >= 0 && PAT_VOICE.contains(&m) && d <= 8 {
                self.remember(p.start);
                self.bursts_ok += 1;
                self.note_voice(slot, 0, None, p.start);
                self.voice_audio(slot, bits);
                self.schedule(slot, 1, 0, p.start + SUPER_STEP, p.cal);
            }
            return;
        }
        if m >= 0 && d <= MAX_SYNC_ERR as i32 {
            return; // a burst with a sync: the search has it
        }
        let mut emb32 = [0u8; 32];
        match burst_emb(bits, &mut emb32) {
            Some((cc, _pi, lcss, _)) if self.cc.is_none_or(|c| c == cc) => {
                self.remember(p.start);
                self.bursts_ok += 1;
                self.last_good = self.ring.n;
                self.note_voice(slot, vpos, Some((lcss, emb32)), p.start);
                self.voice_audio(slot, bits);
                self.schedule(slot, vpos + 1, 0, p.start + SUPER_STEP, p.cal);
            }
            _ => {
                self.bursts_bad += 1;
                if misses < 1 && self.slots[slot].call.is_some() {
                    self.schedule(slot, vpos + 1, misses + 1, p.start + SUPER_STEP, p.cal);
                }
            }
        }
    }

    fn slot_name(slot: usize) -> String {
        format!("Slot {}", slot + 1)
    }

    fn call_text(c: &Call) -> String {
        let kind = match c.kind {
            1 => "unit to unit call",
            2 => "all call",
            _ => "group call",
        };
        let dst = if c.kind == 1 {
            id_text(c.dst)
        } else {
            format!("TG {}", id_text(c.dst))
        };
        let mut s = format!("{kind} {} -> {dst}", c.src);
        if c.svc & 0x80 != 0 {
            s.push_str(", emergency");
        }
        if c.svc & 0x40 != 0 {
            s.push_str(", encrypted");
        }
        s
    }

    fn call_decode(&self, slot: usize, c: &Call, summary: String) -> Decode {
        let mut d = Decode::new(super::ID, summary)
            .field("slot", slot + 1)
            .field("cc", self.cc.map_or("?".into(), |c| c.to_string()))
            .field(
                "kind",
                match c.kind {
                    1 => "unit to unit",
                    2 => "all call",
                    _ => "group",
                },
            )
            .field("source", c.src)
            .field("destination", id_text(c.dst))
            .field("encrypted", if c.svc & 0x40 != 0 { "yes" } else { "no" })
            .field("emergency", if c.svc & 0x80 != 0 { "yes" } else { "no" });
        if !c.alias.is_empty() {
            d = d.field("alias", &c.alias);
        }
        d
    }

    fn start_call(&mut self, slot: usize, lc: &FullLc, late: bool) {
        let kind = if lc.flco == FLCO_UNIT_VOICE {
            1
        } else if lc.dst >= 0xFF_FFF0 {
            2
        } else {
            0
        };
        let now = self.ring.n;
        let st = &mut self.slots[slot];
        if let Some(c) = &mut st.call {
            if c.ids && c.src == lc.src && c.dst == lc.dst {
                return;
            }
            if !c.ids {
                c.ids = true;
                c.src = lc.src;
                c.dst = lc.dst;
                c.kind = kind;
                c.svc = lc.svc;
                c.late = late;
                let c = c.clone();
                let t = format!(
                    "{}: {}{}",
                    Self::slot_name(slot),
                    Self::call_text(&c),
                    if late { " (late entry)" } else { "" }
                );
                let d = self.call_decode(slot, &c, t);
                self.emit(d);
                return;
            }
            self.end_call(slot, false);
        }
        let c = Call {
            kind,
            src: lc.src,
            dst: lc.dst,
            ids: true,
            svc: lc.svc,
            start: now,
            last_voice: now,
            late,
            ..Call::default()
        };
        self.slots[slot].ta = TalkerAlias::default();
        let t = format!(
            "{}: {}{}",
            Self::slot_name(slot),
            Self::call_text(&c),
            if late { " (late entry)" } else { "" }
        );
        let d = self.call_decode(slot, &c, t);
        self.emit(d);
        self.slots[slot].call = Some(c);
        self.dirty = true;
    }

    fn end_call(&mut self, slot: usize, terminated: bool) {
        self.voice[slot].end_call();
        if self.audio_slot == Some(slot) {
            self.audio_slot = None;
        }
        let Some(c) = self.slots[slot].call.take() else {
            return;
        };
        // a call whose IDs never came is only believed with a whole superframe of good embedded signalling (random
        // 4FSK, e.g. another system, can match one voice sync and an EMB now and then)
        if !c.ids && c.emb_ok < 4 {
            return;
        }
        let dur = (c.last_voice.max(c.start) - c.start) as f64 / RATE48 + 0.03;
        let frames = c.voice_bursts * 3;
        let row = CallRow {
            slot,
            what: match c.kind {
                1 => "unit to unit".into(),
                2 => "all call".into(),
                _ => "group".into(),
            },
            src: if c.ids { c.src.to_string() } else { "?".into() },
            dst: if c.ids { id_text(c.dst) } else { "?".into() },
            alias: c.alias.clone(),
            enc: c.svc & 0x40 != 0,
            start: c.start as f64 / RATE48,
            dur,
            frames,
        };
        self.rows.push_front(row);
        self.rows.truncate(50);
        self.dirty = true;
        let what = if c.ids {
            Self::call_text(&c)
        } else {
            "voice call (IDs not received)".to_string()
        };
        let t = format!(
            "{}: end of {what}, {dur:.1} s, {frames} voice frames{}",
            Self::slot_name(slot),
            if terminated { "" } else { " (no terminator)" }
        );
        let d = self
            .call_decode(slot, &c, t)
            .field("duration_s", format!("{dur:.2}"))
            .field("voice_frames", frames)
            .field("terminated", terminated);
        self.emit(d);
    }

    fn check_timeouts(&mut self) {
        for s in 0..2 {
            if let Some(c) = &self.slots[s].call
                && self.ring.n.saturating_sub(c.last_voice) > 30_000
            {
                self.end_call(s, false);
            }
        }
    }

    fn note_voice(&mut self, slot: usize, vpos: u8, emb: Option<(i32, [u8; 32])>, _start: f64) {
        let now = self.ring.n;
        {
            let st = &mut self.slots[slot];
            if st.call.is_none() {
                st.call = Some(Call {
                    start: now,
                    ..Call::default()
                });
                st.ta = TalkerAlias::default();
            }
            if let Some(c) = &mut st.call {
                c.voice_bursts += 1;
                c.last_voice = now;
            }
            st.last_burst = format!("Voice {}", (b'A' + vpos.min(5)) as char);
        }
        let Some((lcss, e)) = emb else { return };
        if !(1..=4).contains(&vpos) {
            return;
        }
        let idx = (vpos - 1) as usize;
        let want = [1, 3, 3, 2][idx];
        let st = &mut self.slots[slot];
        if lcss != want {
            st.frag_have = 0;
            return;
        }
        if let Some(c) = &mut st.call {
            c.emb_ok += 1;
        }
        if idx == 0 {
            st.frag_have = 0;
        }
        st.frag[idx] = e;
        st.frag_have |= 1 << idx;
        if idx == 3 && st.frag_have == 15 {
            st.frag_have = 0;
            let mut lc = [0u8; 9];
            if emb_lc_decode(&st.frag, &mut lc) >= 0 {
                let f = parse_full_lc(&lc);
                self.embedded_lc(slot, &f);
            }
        }
    }

    fn embedded_lc(&mut self, slot: usize, f: &FullLc) {
        if f.fid != 0 && f.fid != 0x10 {
            return;
        }
        match f.flco {
            FLCO_GROUP_VOICE | FLCO_UNIT_VOICE => self.start_call(slot, f, true),
            FLCO_TA_HEADER..=FLCO_TA_BLOCK3 => {
                let st = &mut self.slots[slot];
                st.ta.add(f);
                if st.ta.complete() {
                    let mut b = [0u8; 128];
                    let mut buf = Buf::new(&mut b);
                    st.ta.text(&mut buf);
                    let n = buf.n;
                    let text = buf_text(&b[..n]);
                    let Some(c) = &mut self.slots[slot].call else {
                        return;
                    };
                    if c.alias_reported && c.alias == text {
                        return;
                    }
                    c.alias = text.clone();
                    c.alias_reported = true;
                    let c = c.clone();
                    let src = if c.ids { c.src.to_string() } else { "?".into() };
                    let d = self.call_decode(
                        slot,
                        &c,
                        format!("{}: talker alias {src}: {text}", Self::slot_name(slot)),
                    );
                    self.emit(d);
                }
            }
            FLCO_GPS_INFO => {
                // GPS info LC (TS 102 361-2): position error 3 bits, longitude 25 bits, latitude 24 bits, two's complement
                let r = &f.raw;
                let v = (u64::from(r[2]) << 48)
                    | (u64::from(r[3]) << 40)
                    | (u64::from(r[4]) << 32)
                    | (u64::from(r[5]) << 24)
                    | (u64::from(r[6]) << 16)
                    | (u64::from(r[7]) << 8)
                    | u64::from(r[8]);
                let lon_raw = ((v >> 24) & 0x1FF_FFFF) as i32;
                let lat_raw = (v & 0xFF_FFFF) as i32;
                let lon = f64::from((lon_raw << 7) >> 7) * 360.0 / 33_554_432.0;
                let lat = f64::from((lat_raw << 8) >> 8) * 180.0 / 16_777_216.0;
                let src = self.slots[slot]
                    .call
                    .as_ref()
                    .map_or("?".to_string(), |c| c.src.to_string());
                let d = Decode::new(
                    super::ID,
                    format!("{}: GPS {src}: {lat:.5}, {lon:.5}", Self::slot_name(slot)),
                )
                .field("slot", slot + 1)
                .field("source", src)
                .field("latitude", format!("{lat:.5}"))
                .field("longitude", format!("{lon:.5}"))
                .at(lat, lon);
                self.emit(d);
            }
            _ => {}
        }
    }

    fn data_burst(&mut self, slot: usize, cc: i32, dt: i32, z: &[f32; 144], bits: &[u8; 264]) {
        let mut pay = [0u8; 196];
        pay[..98].copy_from_slice(&bits[..98]);
        pay[98..].copy_from_slice(&bits[166..]);
        self.slots[slot].last_burst = data_short(dt).to_string();
        let bptc = |pay: &[u8; 196]| -> Option<([u8; 96], i32)> {
            let mut info = [0u8; 96];
            let r = bptc196_decode(pay, &mut info);
            if r < 0 { None } else { Some((info, r)) }
        };
        match dt {
            DT_VLC | DT_TLC => {
                let Some((info, fixed)) = bptc(&pay) else {
                    return self.bad();
                };
                let mut lc = [0u8; 9];
                if lc_burst_decode(&info, dt == DT_TLC, &mut lc) < 0 {
                    return self.bad();
                }
                self.good(fixed);
                let f = parse_full_lc(&lc);
                if f.flco != FLCO_GROUP_VOICE && f.flco != FLCO_UNIT_VOICE {
                    return;
                }
                if dt == DT_VLC {
                    self.start_call(slot, &f, false);
                } else {
                    let key = (u64::from(f.src) << 24) | u64::from(f.dst);
                    let now = self.ring.n;
                    let st = &self.slots[slot];
                    if st.call.is_none() {
                        if let Some((k, t)) = st.last_term
                            && k == key
                            && now - t < 8 * 48_000
                        {
                            self.slots[slot].last_term = Some((key, now));
                            return; // hang time: the base station repeats the terminator
                        }
                        self.start_call(slot, &f, true);
                    } else if st
                        .call
                        .as_ref()
                        .is_some_and(|c| !c.ids || c.src != f.src || c.dst != f.dst)
                    {
                        self.start_call(slot, &f, true);
                    }
                    self.end_call(slot, true);
                    self.slots[slot].last_term = Some((key, now));
                }
            }
            DT_CSBK => {
                let Some((info, fixed)) = bptc(&pay) else {
                    return self.bad();
                };
                let Some(c) = csbk_parse(&info) else {
                    return self.bad();
                };
                self.good(fixed);
                self.end_by_data(slot);
                if c.opcode == 0x3D && c.fid == 0 {
                    return; // preamble: the data follows
                }
                let dst = be24(&c.data[2..]);
                let src = be24(&c.data[5..]);
                let key = (u64::from(c.opcode as u8) << 56)
                    | (u64::from(c.fid as u8) << 48)
                    | (u64::from(dst) << 24)
                    | u64::from(src);
                let now = self.ring.n;
                if let Some((k, t)) = self.slots[slot].last_csbk
                    && k == key
                    && now - t < 3 * 48_000
                {
                    return;
                }
                self.slots[slot].last_csbk = Some((key, now));
                let name = vendor_csbk_name(c.fid, c.opcode)
                    .unwrap_or_else(|| cstr(csbk_name(c.opcode, c.fid)));
                let d = Decode::new(
                    super::ID,
                    format!(
                        "{}: CSBK {name} {src} -> {}",
                        Self::slot_name(slot),
                        id_text(dst)
                    ),
                )
                .field("slot", slot + 1)
                .field("cc", cc)
                .field("opcode", format!("0x{:02X}", c.opcode))
                .field("fid", c.fid)
                .field("source", src)
                .field("destination", id_text(dst))
                .field(
                    "data",
                    c.data
                        .iter()
                        .map(|b| format!("{b:02X}"))
                        .collect::<String>(),
                );
                self.emit(d);
            }
            DT_PI => {
                let Some((info, fixed)) = bptc(&pay) else {
                    return self.bad();
                };
                let mut d10 = [0u8; 10];
                if !crc_block_check(&info, MASK_PI, &mut d10) {
                    return self.bad();
                }
                self.good(fixed);
                if let Some(c) = &mut self.slots[slot].call {
                    c.pi = true;
                }
                let raw: String = d10.iter().map(|b| format!("{b:02X}")).collect();
                let d = Decode::new(
                    super::ID,
                    format!("{}: privacy indicator header {raw}", Self::slot_name(slot)),
                )
                .field("slot", slot + 1)
                .field("encrypted", "yes")
                .field("algorithm", d10[0] & 7)
                .field("key_id", d10[2])
                .field("raw", raw);
                self.emit(d);
            }
            DT_IDLE => {
                if let Some((_, fixed)) = bptc(&pay) {
                    self.good(fixed);
                }
                self.end_by_data(slot);
            }
            DT_DATA_HEADER => {
                let Some((info, fixed)) = bptc(&pay) else {
                    return self.bad();
                };
                let mut d10 = [0u8; 10];
                if !crc_block_check(&info, MASK_DATA_HEADER, &mut d10) {
                    return self.bad();
                }
                let (ok, h) = parse_data_header(&d10);
                if !ok {
                    return self.bad();
                }
                self.good(fixed);
                self.end_by_data(slot);
                let blocks = h.blocks > 0
                    && [
                        DPF_UNCONFIRMED,
                        DPF_CONFIRMED,
                        DPF_SHORT_DEFINED,
                        DPF_SHORT_RAW,
                        DPF_RESPONSE,
                        DPF_UDT,
                    ]
                    .contains(&h.dpf);
                if blocks {
                    self.slots[slot].msg = Some(Msg {
                        hdr: h,
                        dt: 0,
                        bytes: Vec::new(),
                        got: 0,
                        crc_ok: true,
                    });
                } else if h.dpf == DPF_SHORT_RAW || h.dpf == DPF_RESPONSE {
                    let text = if h.dpf == DPF_RESPONSE {
                        format!("response, status 0x{:02X}", h.status)
                    } else {
                        format!("status {}", h.status)
                    };
                    let d = Decode::new(
                        super::ID,
                        format!(
                            "{}: {} {} -> {}: {text}",
                            Self::slot_name(slot),
                            cstr(dpf_name(h.dpf)),
                            h.src,
                            id_text(h.dst)
                        ),
                    )
                    .field("slot", slot + 1)
                    .field("source", h.src)
                    .field("destination", id_text(h.dst))
                    .field("format", cstr(dpf_name(h.dpf)));
                    self.emit(d);
                }
            }
            DT_RATE12 | DT_RATE34 | DT_RATE1 => {
                let mut oct = [0u8; 24];
                if dt == DT_RATE12 {
                    let Some((info, fixed)) = bptc(&pay) else {
                        return self.bad();
                    };
                    self.good(fixed);
                    for (i, &b) in info.iter().enumerate() {
                        oct[i / 8] |= b << (7 - i % 8);
                    }
                } else if dt == DT_RATE34 {
                    let mut sym = [0f32; 98];
                    for i in 0..49 {
                        sym[i] = z[12 + i];
                        sym[49 + i] = z[12 + 83 + i];
                    }
                    let mut d18 = [0u8; 18];
                    let e = trellis34_decode(&sym, &mut d18);
                    if e < 0 {
                        return self.bad();
                    }
                    self.good(e);
                    oct[..18].copy_from_slice(&d18);
                } else {
                    rate1_decode(&pay, &mut oct);
                    self.good(0);
                }
                let st = &mut self.slots[slot];
                let Some(m) = &mut st.msg else { return };
                if m.dt == 0 {
                    m.dt = dt;
                }
                if m.dt != dt {
                    st.msg = None;
                    return;
                }
                let confirmed = m.hdr.dpf == DPF_CONFIRMED;
                let Some(b) = data_block_parse(dt, &oct, confirmed) else {
                    st.msg = None;
                    return;
                };
                if !b.crc_ok {
                    m.crc_ok = false;
                }
                let (from, len) = if confirmed {
                    (2, b.len - 2)
                } else {
                    (0, b.len)
                };
                m.bytes
                    .extend_from_slice(&b.bytes[from..from + len.min(24 - from)]);
                m.got += 1;
                if m.got >= m.hdr.blocks || m.bytes.len() > 4096 {
                    let m = st.msg.take();
                    if let Some(m) = m {
                        self.finish_message(slot, m);
                    }
                }
            }
            _ => {
                if bptc(&pay).is_some() {
                    self.good(0);
                }
            }
        }
    }

    fn good(&mut self, fixed: i32) {
        self.bursts_ok += 1;
        if fixed > 0 {
            self.fec_fixed += 1;
        }
        self.last_good = self.ring.n;
    }

    fn bad(&mut self) {
        self.bursts_bad += 1;
    }

    fn end_by_data(&mut self, slot: usize) {
        if self.slots[slot].call.is_some() {
            self.end_call(slot, false);
        }
    }

    fn finish_message(&mut self, slot: usize, m: Msg) {
        let total = m.bytes.len();
        if total < 4 {
            return;
        }
        let body = total - 4;
        let rx = u32::from_le_bytes([
            m.bytes[body],
            m.bytes[body + 1],
            m.bytes[body + 2],
            m.bytes[body + 3],
        ]);
        let crc_ok = m.crc_ok && crc32_msg(&m.bytes[..body]) == rx;
        let h = m.hdr;
        let pad = if h.dpf == DPF_SHORT_DEFINED || h.dpf == DPF_SHORT_RAW {
            (h.pad / 8) as usize
        } else {
            h.pad as usize
        };
        let data = &m.bytes[..body - pad.min(body)];
        if !crc_ok {
            // a message whose CRC fails is not shown
            self.bursts_bad += 1;
            return;
        }
        let dst = if h.group {
            format!("TG {}", id_text(h.dst))
        } else {
            id_text(h.dst)
        };
        let base = |what: &str| {
            Decode::new(super::ID, what.to_string())
                .field("slot", slot + 1)
                .field("source", h.src)
                .field("destination", id_text(h.dst))
                .field("group", h.group)
        };
        if let Some(loc) = lrrp::parse(data) {
            let d = match loc.fix {
                Some((lat, lon)) => {
                    let mut d = base(&format!(
                        "{}: position {} -> {dst}: {lat:.5}, {lon:.5}",
                        Self::slot_name(slot),
                        h.src
                    ))
                    .field("format", "LRRP")
                    .field("latitude", format!("{lat:.5}"))
                    .field("longitude", format!("{lon:.5}"))
                    .at(lat, lon);
                    if let Some(r) = loc.radius_m {
                        d = d.field("radius_m", format!("{r:.1}"));
                    }
                    if let Some(s) = loc.speed_ms {
                        d = d.field("speed_kmh", format!("{:.1}", s * 3.6));
                    }
                    if let Some(hd) = loc.heading_deg {
                        d = d.field("heading_deg", hd);
                    }
                    d
                }
                None => base(&format!(
                    "{}: position {} -> {dst}: no fix",
                    Self::slot_name(slot),
                    h.src
                ))
                .field("format", "LRRP"),
            };
            self.emit(d);
            return;
        }
        let (format, text) = match h.dpf {
            DPF_SHORT_DEFINED => {
                let mut b = [0u8; 2048];
                let mut buf = Buf::new(&mut b);
                text_from_bytes(data, h.dd, false, &mut buf);
                let n = buf.n;
                (
                    format!("short data, {}", cstr(dd_name(h.dd))),
                    buf_text(&b[..n]),
                )
            }
            _ => {
                let printable =
                    !data.is_empty() && data.iter().all(|&c| (0x20..=0x7E).contains(&c));
                let t = if printable {
                    String::from_utf8_lossy(data).into_owned()
                } else {
                    let hex: String = data.iter().take(32).map(|b| format!("{b:02X}")).collect();
                    format!(
                        "{} bytes, hex {hex}{}",
                        data.len(),
                        if data.len() > 32 { "..." } else { "" }
                    )
                };
                (
                    format!("{}, {}", cstr(dpf_name(h.dpf)), cstr(sap_name(h.sap))),
                    t,
                )
            }
        };
        let d = base(&format!(
            "{}: message {} -> {dst}: {text}",
            Self::slot_name(slot),
            h.src
        ))
        .field("format", format)
        .field("text", &text);
        self.emit(d);
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "dmr_calls".into(),
            title: "DMR calls".into(),
            columns: [
                "Slot",
                "Call",
                "From",
                "To",
                "Alias",
                "Encrypted",
                "Start (s)",
                "Duration (s)",
                "Voice frames",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .rows
                .iter()
                .map(|r| {
                    vec![
                        (r.slot + 1).to_string(),
                        r.what.clone(),
                        r.src.clone(),
                        r.dst.clone(),
                        r.alias.clone(),
                        if r.enc { "yes" } else { "no" }.into(),
                        format!("{:.1}", r.start),
                        format!("{:.1}", r.dur),
                        r.frames.to_string(),
                    ]
                })
                .collect(),
        }
    }

    pub fn status(&self) -> RxStatus {
        let locked = self.ring.n.saturating_sub(self.last_good) < 24_000 && self.last_good > 0;
        let mut text = String::new();
        if locked {
            let fam = match self.family {
                Some(0) => "base station",
                Some(1) => "mobile",
                Some(_) => "direct mode",
                None => "?",
            };
            text = format!(
                "{fam}, CC {}",
                self.cc.map_or("?".into(), |c| c.to_string())
            );
            for s in 0..2 {
                let st = &self.slots[s];
                let what = match &st.call {
                    Some(c) if c.ids => Self::call_text(c),
                    Some(_) => "voice".into(),
                    None => st.last_burst.clone(),
                };
                text.push_str(&format!(" | TS{}: {what}", s + 1));
            }
            if !self.slc_text.is_empty() {
                text.push_str(&format!(" | {}", self.slc_text));
            }
            if let Some(m) = self.voice.iter().find_map(CallVoice::status) {
                text.push_str(&format!(" | {m}"));
            }
        } else {
            text.push_str("searching");
        }
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: if locked { self.snr_db } else { None },
            text,
            decodes: self.decodes,
        }
    }

    /// Bursts decoded and failed (for the tests and the status).
    pub fn counts(&self) -> (u64, u64, u64) {
        (self.bursts_ok, self.bursts_bad, self.fec_fixed)
    }

    /// AMBE+2 frames given to the codec plug-in.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.voice.iter().map(CallVoice::frames).sum()
    }

    /// Seconds of signal seen.
    pub fn seconds(&self) -> f64 {
        self.now()
    }
}
