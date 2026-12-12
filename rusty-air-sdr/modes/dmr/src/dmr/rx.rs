// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DMR receiver (after core/src/dmr/dmr_rx.cpp and dmr_link.cpp): FM front end with a root raised cosine matched filter, the
//! frame sync search on the filtered discriminator output (five voice patterns, their negatives are the data patterns), the
//! level calibration from each sync, time slot tracking of the voice superframe (bursts B to F carry no sync), the CACH
//! (TDMA channel, short LC) and the burst layer: slot type, EMB, BPTC, link control, CSBK, data headers and blocks, the
//! embedded LC with the talker alias, message text and LRRP positions. Voice goes to the user's `ambe2` codec plug-in
//! (rusty_air_sdr_core::codec) when one is installed; encrypted calls are never decoded.

use super::lrrp;
use super::signal::{DT_CSBK, DT_DATA_HEADER, DT_IDLE, DT_PI, DT_TLC, DT_VLC, MASK_DATA_HEADER};
use crate::common::{
    Cal, FmFront, RATE48, Ring, SPS, SyncHit, SyncSearch, buf_text, cstr, dmr_burst_frames,
    fit_sync, hard_level, id_text, rrc_taps,
};
use rusty_air_sdr_core::codec::{CallVoice, append_audio};
use rusty_air_sdr_core::{Complex32, Decode, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dmr::burst::{
    burst_emb, data_type_name, match_sync, sync_direct_slot, sync_symbols,
};
use rusty_air_sdr_dmr::codes::{crc32_msg, golay2008_decode_soft, qr1676_decode_soft};
use rusty_air_sdr_dmr::data::{
    DPF_CONFIRMED, DPF_RESPONSE, DPF_SHORT_DEFINED, DPF_SHORT_RAW, DPF_UDT, DPF_UNCONFIRMED,
    DT_RATE1, DT_RATE12, DT_RATE34, DataHeader, data_block_parse, dpf_name, parse_data_header,
    sap_name,
};
use rusty_air_sdr_dmr::lc::{
    FLCO_GPS_INFO, FLCO_GROUP_VOICE, FLCO_TA_BLOCK3, FLCO_TA_HEADER, FLCO_UNIT_VOICE, FullLc, be24,
    crc_block_check, csbk_name, csbk_parse, lc_burst_decode, parse_full_lc,
};
use rusty_air_sdr_dmr::product::{
    bptc196_decode, bptc196_decode_soft, cach_decode, emb_lc_decode, emb_lc_decode_soft, rate1_decode, short_lc_decode, symbol_to_dibit,
    trellis34_decode,
};
use rusty_air_sdr_dmr::text::{Buf, TalkerAlias, dd_name, text_from_bytes};
use std::collections::VecDeque;

/// Voice sync pattern per template and its data pattern (-1: none).
const PAT_VOICE: [i32; 5] = [0, 2, 4, 5, 7];
const PAT_DATA: [i32; 5] = [1, 3, -1, 6, 8];
const SLOT: f64 = 1440.0;
const SUPER_STEP: f64 = 2880.0;
const MAX_SYNC_ERR: usize = 4;
const MASK_PI: u16 = 0x6969;
/// Carrier tracking: the share of a good burst's offset that the receiver moves, the largest step (Hz), and how long
/// after the last good burst the offset is held (samples).
const AFC_SHARE: f64 = 0.15;
const AFC_STEP: f64 = 60.0;
const AFC_HOLD: u64 = 2 * 48_000;
/// Bursts B..F of a voice superframe whose EMB does not decode before the superframe is given up: a fade of this many
/// bursts (60 ms each) does not end the reading of a call.
const MAX_VOICE_MISSES: u8 = 3;
/// The most wrong bits of an EMB (16 bits) that is read as the likeliest word with the colour code of the channel
/// (the hard decision decoder corrects two; one in twelve fields of noise passes with three).
const EMB_SOFT_MAX: i32 = 3;
/// How long after its last good burst the colour code of the channel counts as known (samples).
const KNOWN_FOR: u64 = 10 * 48_000;
/// The most bits that the soft decoder may change in an embedded LC (128 bits) that is taken at once.
const SOFT_LC_SURE: i32 = 6;
/// The most bits that the soft decoder may change in a block that has no check of its own.
const SOFT_UNCHECKED_MAX: i32 = 16;
/// The channel filter in front of the discriminator: 4.5 kHz each side passes the 4FSK signal (1944 Hz deviation,
/// 4800 Bd) with a carrier that is 1 kHz off; a wider filter lets in noise that costs more than 1 dB of sensitivity.
const CHAN_CUTOFF: f32 = 4500.0;
const CHAN_TRANSITION: f32 = 3000.0;
/// The limit of the discriminator output: above the outer symbols with a carrier offset, below the noise clicks.
const DISC_CLIP: f32 = 6000.0;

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
    frag_soft: [[f32; 32]; 4],
    frag_have: u8,
    /// Embedded LCs that the soft decoder read with many bits changed: taken when one comes again.
    lc_seen: VecDeque<[u8; 9]>,
    ta: TalkerAlias,
    msg: Option<Msg>,
    last_term: Option<(u64, u64)>,
    last_csbk: Option<([u8; 10], u64)>,
    /// The header of a multiple block control and the sample it came at (mbc.rs).
    mbc: Option<(rusty_air_sdr_dmr::lc::Csbk, u64)>,
    last_burst: String,
    /// Bursts that decoded on this slot, the sample of the last one, and what it was (telemetry::STATE_*).
    bursts: u64,
    seen: u64,
    state: u8,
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
    /// Bursts read without a bit error whose CRC is not the standard's (data.rs `bad_check`).
    bursts_marked: u64,
    fec_fixed: u64,
    rows: VecDeque<CallRow>,
    dirty: bool,
    next_table: u64,
    next_quality: u64,
    calls_ended: u64,
    out: Vec<Decode>,
    /// The voice decoder of each slot (codec plug-in `ambe2`).
    voice: [CallVoice; 2],
    /// The slot that is played (one at a time, the first heard) and the voice burst count of each slot.
    audio_slot: Option<usize>,
    voice_tick: u64,
    last_tick: [u64; 2],
    /// The live status (telemetry.rs): carrier offset and outer deviation from the sync fits, Hz; the DC gain of the
    /// symbol filter; bits checked and repaired by the BPTC; calls seen; talkgroups; the last tables sent.
    cfo_hz: Option<f32>,
    dev_hz: Option<f32>,
    sym_gain: f32,
    bits_checked: u64,
    bits_fixed: u64,
    calls_seen: u64,
    groups: Vec<telemetry::GroupRow>,
    groups_dirty: bool,
    sent: [Vec<Vec<String>>; 2],
    /// The levels are read turned over (a mirrored spectrum, polarity.rs); strong syncs since the last burst that
    /// passed a check; whether one did since the reading was last turned.
    inverted: bool,
    unchecked: u32,
    pol_sure: bool,
    /// The frequency of each channel of the network that it told (mbc.rs), Hz by logical channel number.
    channel_hz: std::collections::BTreeMap<u16, f64>,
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

mod sync;

mod calls;

mod vendor;

mod csbk;
mod data;
mod mbc;

mod msg;

pub(crate) mod telemetry;
mod quality;

mod polarity;

#[cfg(test)]
mod tests;

impl DmrReceiver {
    pub fn new() -> DmrReceiver {
        let mut pats = [[0i8; 24]; 5];
        for (p, &v) in PAT_VOICE.iter().enumerate() {
            sync_symbols(v, &mut pats[p]);
        }
        let list: Vec<Vec<i8>> = pats.iter().map(|p| p.to_vec()).collect();
        DmrReceiver {
            front: FmFront::with_channel(rrc_taps(SPS, 6, 0.2), CHAN_CUTOFF, CHAN_TRANSITION, DISC_CLIP),
            sym_gain: rrc_taps(SPS, 6, 0.2).iter().sum(),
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
            bursts_marked: 0,
            fec_fixed: 0,
            rows: VecDeque::new(),
            dirty: false,
            next_table: 0,
            next_quality: 0,
            calls_ended: 0,
            out: Vec::new(),
            voice: [
                CallVoice::new("ambe2", AUDIO_RATE),
                CallVoice::new("ambe2", AUDIO_RATE),
            ],
            audio_slot: None,
            voice_tick: 0,
            last_tick: [0; 2],
            cfo_hz: None,
            dev_hz: None,
            bits_checked: 0,
            bits_fixed: 0,
            calls_seen: 0,
            groups: Vec::new(),
            groups_dirty: false,
            sent: Default::default(),
            inverted: false,
            unchecked: 0,
            pol_sure: false,
            channel_hz: Default::default(),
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
        let sign = if self.inverted { -1.0 } else { 1.0 };
        for &y in &fbuf {
            self.ring.push(sign * y);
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
            self.telemetry_tables(&mut out.tables);
        }
        if self.ring.n >= self.next_quality {
            self.next_quality = self.ring.n + 24_000;
            out.tables.push(self.quality_table());
        }
        out.decodes.append(&mut self.out);
        for v in &mut self.voice {
            if let Some(a) = v.take_audio() {
                append_audio(&mut out.audio, a);
            }
        }
    }
}
