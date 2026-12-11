// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA network information receiver for one carrier (after core/src/tetra/tetra_rx.cpp, `decodeCarrier`): the input is
//! cut into fixed blocks of 48 slots (the same output whatever the caller's block size), each block is matched-filtered,
//! its frequency error measured from the fourth power of the one-symbol differential and removed, the slot grid found by
//! folding the training sequence scores over the slot length, every slot tracked and classified (synchronisation burst,
//! normal burst with one or two blocks), and its soft bits taken from the differential symbols. The BSCH gives SYNC (MCC,
//! MNC, colour code, frame numbers, hence the scrambling code), the BNCH SYSINFO, the AACH the slot usage, and each
//! signalling block is walked by `rusty_air_sdr_tetra` for SYSINFO, D-NWRK-BROADCAST and the counts of other and encrypted PDUs.

//!
//! A traffic slot of a clear call goes to `voice` (channel decoding in `traffic`, then the user's codec plug-in).

use super::aach::decode_aach_soft;
use super::coherent::Coherent;
use super::demod::{BLOCK, BlockOut, Burst, SlotBits, TAIL, demod_block};
use super::frag::FragReassembler;
use super::phy::{
    BSCH, ChanSpec, NB_BB1, NB_BB2, NB_BKN1, NB_BKN2, RATE, SB_BB, SB_BKN2, SB_SB, SCH_F, SCH_HD,
    SLOT_SAMPLES, SPS, decode_channel, rrc, scrambler_init,
};
use super::voice::{CallTracker, Slot, Voice, VoiceEvent};
use rusty_air_sdr_core::codec::append_audio;
use rusty_air_sdr_core::{Complex32, Decode, Error, Param, Result, RxOutput};
use rusty_air_sdr_tetra::abi::{Neighbour, Nwrk, Sync, Sysinfo};
use rusty_air_sdr_tetra::sysinfo::{Parsed, aach_dl_usage, parse_sync};
use std::collections::{HashMap, HashSet};

/// Seconds the lock is kept after the last signalling block with a good CRC (a cell sends them in every frame).
const LOCK_HOLD_S: f64 = 3.0;

/// Most rounds of the iterative decoder on a block that the plain decoders lost (each costs about as much as six
/// plain decodings; rounds beyond these win little).
const TURBO_ROUNDS: usize = 8;

/// Cell state kept across blocks.
#[derive(Default)]
pub(super) struct Cell {
    pub sync: Option<Sync>,
    pub si: Option<Sysinfo>,
    /// Absolute input sample of a slot start and its absolute slot number (0 .. 4319).
    pub sync_ref: Option<(i64, i64)>,
    pub nwrk: Option<Nwrk>,
    pub nbrs: Vec<Neighbour>,
    pub time_text: String,
    pub usage: [i32; 4],
    pub traffic_slots: [u64; 4],
    pub encrypted: u64,
    pub by_pd: [u64; 8],
    pub blocks_ok: u64,
    pub blocks_bad: u64,
}

pub struct TetraReceiver {
    pub(super) buf: Vec<Complex32>,
    pub(super) buf_start: u64,
    pub(super) h: Vec<f32>,
    pub(super) y: Vec<Complex32>,
    pub(super) x: Vec<Complex32>,
    pub(super) coh: Coherent,
    pub(super) cell: Cell,
    pub(super) seen: HashSet<String>,
    pub(super) level_db: f32,
    pub(super) snr_db: Option<f32>,
    pub(super) cfo_hz: f64,
    pub(super) locked: bool,
    /// Lock from the signalling blocks with a good CRC (seconds of input).
    pub(super) hold: rusty_air_sdr_core::lock::LockHold,
    pub(super) decodes: u64,
    pub(super) dirty: bool,
    pub(super) out: Vec<Decode>,
    pub(super) voice: Voice,
    pub(super) calls: CallTracker,
    /// The call identifier of the voice that is played, when the set-up PDU of its timeslot was heard.
    pub(super) voice_call: Option<i32>,
    /// MAC fragments of each downlink timeslot (index 1 to 4; 0 for slots whose number is not known).
    pub(super) frags: [FragReassembler; 5],
    /// Signalling PDUs of the block that is decoded now: encrypted, clear.
    pub(super) block_pdus: (u64, u64),
    /// The spectrum is read mirrored (I and Q swapped): `demod_block` finds and turns it.
    pub(super) mirrored: bool,
    /// The encryption state of the calls whose set-up was heard (`grant`).
    pub(super) call_enc: HashMap<i32, i32>,
}

impl Default for TetraReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl TetraReceiver {
    pub fn new() -> TetraReceiver {
        TetraReceiver {
            buf: Vec::new(),
            buf_start: 0,
            h: rrc(SPS, 8),
            y: Vec::new(),
            x: Vec::new(),
            coh: Coherent::default(),
            cell: Cell {
                usage: [-1; 4],
                ..Cell::default()
            },
            seen: HashSet::new(),
            level_db: -120.0,
            snr_db: None,
            cfo_hz: 0.0,
            locked: false,
            hold: rusty_air_sdr_core::lock::LockHold::new(LOCK_HOLD_S),
            decodes: 0,
            dirty: false,
            out: Vec::new(),
            voice: Voice::default(),
            calls: CallTracker::default(),
            voice_call: None,
            frags: Default::default(),
            block_pdus: (0, 0),
            mirrored: false,
            call_enc: HashMap::new(),
        }
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &v in iq {
            let ok = v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e6 && v.im.abs() < 1e6;
            self.buf.push(if ok { v } else { Complex32::new(0.0, 0.0) });
            if self.buf.len() >= BLOCK + TAIL {
                self.block();
                self.buf.drain(..BLOCK);
                self.buf_start += BLOCK as u64;
            }
        }
        if let Some(a) = self.voice.take_audio(iq.len() as f64 / RATE) {
            append_audio(&mut out.audio, a);
        }
        if self.dirty {
            self.dirty = false;
            out.tables.push(self.cell_table());
            if !self.cell.nbrs.is_empty() {
                out.tables.push(self.nbr_table());
            }
        }
        out.decodes.append(&mut self.out);
    }

    /// The end of the input: the sound and the call summary that are still held.
    pub fn flush(&mut self) -> RxOutput {
        let mut out = RxOutput::default();
        let (ev, audio) = self.voice.flush();
        if let Some(e) = ev {
            self.voice_event(e, f64::MAX);
        }
        out.audio = audio;
        out.decodes.append(&mut self.out);
        out
    }

    pub fn params(&self) -> Vec<Param> {
        vec![
            Param::int(
                "timeslot",
                "Voice timeslot (0: the first with clear voice)",
                self.voice.want_tn as i64,
                0,
                4,
            ),
            Param::bool(
                "play_unknown",
                "Play calls whose set-up was not heard (an encrypted call gives noise)",
                self.voice.play_unknown,
            ),
        ]
    }

    pub fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Unsupported(format!("bad value \"{value}\" for \"{key}\""));
        match key {
            "timeslot" => {
                let v: usize = value.trim().parse().map_err(|_| bad())?;
                if v > 4 {
                    return Err(bad());
                }
                self.voice.want_tn = v;
            }
            "play_unknown" => {
                self.voice.play_unknown = match value.trim() {
                    "true" | "1" | "on" | "yes" => true,
                    "false" | "0" | "off" | "no" => false,
                    _ => return Err(bad()),
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }

    pub(super) fn emit_once(&mut self, key: String, d: Decode) {
        if self.seen.len() > 4096 {
            self.seen.clear();
        }
        if self.seen.insert(key) {
            self.decodes += 1;
            self.out.push(d);
        }
    }

    /// `now`: seconds of input, to ask which call holds the timeslot.
    pub(super) fn voice_event(&mut self, e: VoiceEvent, now: f64) {
        // the fields are the ones the Calls tab reads (`slot` aside, as the other voice modes name them)
        let mut d = match e {
            VoiceEvent::Start { tn } => {
                self.voice_call = self.calls.slot_call(tn, now);
                Decode::new(super::ID, format!("TETRA clear voice on timeslot {tn}"))
                    .field("timeslot", tn)
            }
            VoiceEvent::End { tn, sec, frames } => Decode::new(
                super::ID,
                format!("TETRA end of voice on timeslot {tn}, {sec:.1} s, {frames} speech frames"),
            )
            .field("timeslot", tn)
            .field("duration_s", format!("{sec:.2}"))
            .field("voice_frames", frames),
        };
        if let Some(id) = self.voice_call {
            d = d.field("call_id", id);
        }
        if matches!(e, VoiceEvent::End { .. }) {
            self.voice_call = None;
        }
        let d = self.with_network(d);
        self.decodes += 1;
        self.dirty = true;
        self.out.push(d);
    }

    fn block(&mut self) {
        let p: f64 = self
            .buf
            .iter()
            .map(|v| f64::from(v.norm_sqr()))
            .sum::<f64>()
            / self.buf.len().max(1) as f64;
        self.level_db = (10.0 * p.max(1e-20).log10()) as f32;
        let (r, slots) = demod_block(
            &self.buf,
            &self.h,
            &mut self.x,
            &mut self.y,
            &mut self.coh,
            &mut self.mirrored,
        );
        self.decode_slots(&slots);
        // A slot rhythm and a SYNC decoded some time ago are not a lock: signalling blocks must still pass their CRC.
        self.hold.count(self.cell.blocks_ok, BLOCK as f64 / RATE);
        self.locked = r.tetra && self.cell.sync.is_some() && self.hold.locked();
        let BlockOut {
            tetra,
            cfo_hz,
            snr_db,
            ..
        } = r;
        if tetra {
            self.cfo_hz = cfo_hz;
            if snr_db.is_some() {
                self.snr_db = snr_db;
            }
        }
    }

    /// The timeslot (1 to 4), the frame (1 to 18) and the multiframe (0 to 59) of the slot that starts at sample
    /// `s` of the block; (0, 0, 0) before the first SYNC.
    fn slot_numbers(&self, s: i64) -> (usize, usize, i64) {
        match self.cell.sync_ref {
            Some((ref_s, ref_abs)) => {
                let k = ((self.buf_start as i64 + s - ref_s) as f64 / SLOT_SAMPLES as f64).round()
                    as i64;
                let a = (ref_abs + k).rem_euclid(4320);
                ((a % 4) as usize + 1, ((a / 4) % 18) as usize + 1, a / 72)
            }
            None => (0, 0, 0),
        }
    }

    /// The type 1 bits of the logical channel whose coded bits are the `pieces` (first bit, length) of a slot: from
    /// the coherent soft bits, else from the differential ones, else by iteration between the symbol detector and the
    /// channel decoder.
    fn channel(
        &mut self,
        sl: &SlotBits,
        pieces: &[(usize, usize)],
        c: ChanSpec,
        scr: u32,
    ) -> Option<Vec<u8>> {
        for soft in [&sl.llr, &sl.alt] {
            let mut l: Vec<f32> = Vec::with_capacity(c.k);
            for &(at, len) in pieces {
                l.extend_from_slice(&soft[at..at + len]);
            }
            if let Some(t1) = decode_channel(&l, c, scr) {
                return Some(t1);
            }
        }
        super::turbo::decode(&mut self.coh, &sl.syms, pieces, c, scr, TURBO_ROUNDS)
    }

    fn decode_slots(&mut self, infos: &[SlotBits]) {
        // pass 1: the synchronisation bursts
        let scr0 = scrambler_init(0, 0, 0);
        for sl in infos.iter().filter(|sl| sl.kind == Burst::Sync) {
            let Some(t1) = self.channel(sl, &[(SB_SB, 120)], BSCH, scr0) else {
                self.cell.blocks_bad += 1;
                continue;
            };
            let mut sy = Sync::default();
            if parse_sync(&t1, &mut sy) != Parsed::Ok {
                self.cell.blocks_bad += 1;
                continue;
            }
            self.cell.blocks_ok += 1;
            let abs =
                ((i64::from(sy.mn) - 1) * 18 + i64::from(sy.fn_) - 1) * 4 + i64::from(sy.tn) - 1;
            self.cell.sync_ref = Some((self.buf_start as i64 + sl.start, abs));
            self.on_sync(sy);
        }
        let Some(sy) = self.cell.sync else { return };
        let scr = scrambler_init(sy.mcc, sy.mnc, sy.colour_code);
        self.block_pdus = (0, 0);
        // pass 2: access assignment and signalling blocks. The traffic bursts wait until the signalling of the block
        // is known (the encryption check comes first).
        struct Frame<'a> {
            tn: usize,
            speech: i64,
            burst: Option<&'a [f32]>,
            /// The slot is in traffic use, but this burst holds signalling (a stolen burst).
            stolen: bool,
            /// Only the first half of the stolen burst holds signalling: the second half, which holds one speech frame.
            half: Option<&'a [f32]>,
            now: f64,
        }
        let mut frames: Vec<Frame> = Vec::new();
        for sl in infos {
            let llr = &sl.llr;
            let (tn, fn_, mf) = self.slot_numbers(sl.start);
            let now = (self.buf_start as i64 + sl.start) as f64 / RATE;
            let mut bb = [0f32; 30];
            if sl.kind == Burst::Sync {
                bb.copy_from_slice(&llr[SB_BB..SB_BB + 30]);
            } else {
                bb[..14].copy_from_slice(&llr[NB_BB1..NB_BB1 + 14]);
                bb[14..].copy_from_slice(&llr[NB_BB2..NB_BB2 + 16]);
            }
            let mut usage = decode_aach_soft(&bb, scr).map(|aa| aach_dl_usage(aa, fn_ == 18));
            if let (Some(u), true) = (usage, tn >= 1) {
                if u >= 0 && self.cell.usage[tn - 1] != u {
                    self.cell.usage[tn - 1] = u;
                    self.dirty = true;
                }
                if u >= 4 {
                    self.cell.traffic_slots[tn - 1] += 1;
                }
            }
            // a burst of the played timeslot whose access assignment was not read is taken as traffic (its CRC decides)
            if usage.is_none() && tn >= 1 && tn == self.voice.timeslot() && fn_ != 18 {
                usage = Some(4);
            }
            let traffic = sl.kind == Burst::Full && usage.is_some_and(|u| u >= 4);
            let stolen = !traffic && usage.is_some_and(|u| u >= 4);
            const BKN1: (usize, usize) = (NB_BKN1, 216);
            const BKN2: (usize, usize) = (NB_BKN2, 216);
            let blocks: &[(&[(usize, usize)], ChanSpec)] = match sl.kind {
                Burst::Sync => &[(&[(SB_BKN2, 216)], SCH_HD)],
                Burst::Half => &[(&[BKN1], SCH_HD), (&[BKN2], SCH_HD)],
                Burst::Full if !traffic => &[(&[BKN1, BKN2], SCH_F)],
                Burst::Full => &[],
            };
            // A stolen burst holds speech in its second half when the first half is good signalling that does not say
            // "the second half is stolen too" (EN 300 392-2 clause 21.4.3.1: MAC-RESOURCE, length indication 62 or 63)
            // and the second half is no signalling block.
            let mut half = None;
            for (i, &(pieces, c)) in blocks.iter().enumerate() {
                let r = self.channel(sl, pieces, c, scr);
                if i == 1 && half.is_some() {
                    if r.is_none() {
                        continue; // not signalling: the speech frame (its own check comes in `voice`)
                    }
                    half = None;
                }
                match r {
                    Some(t1) => {
                        self.cell.blocks_ok += 1;
                        if i == 0 && stolen && sl.kind == Burst::Half {
                            let len = t1[7..13].iter().fold(0u8, |a, &b| (a << 1) | b);
                            if !(t1[..2] == [0, 0] && len >= 62) {
                                half = Some(&llr[NB_BKN2..NB_BKN2 + 216]);
                            }
                        }
                        self.mac_block(&t1, tn, now);
                    }
                    None => self.cell.blocks_bad += 1,
                }
            }
            if tn >= 1 && (1..=17).contains(&fn_) {
                frames.push(Frame {
                    tn,
                    speech: mf * 17 + fn_ as i64 - 1,
                    burst: traffic.then(|| &llr[..]),
                    stolen,
                    half,
                    now,
                });
            }
        }
        // pass 3: the traffic bursts. Clear only when the call's set-up PDU said "no encryption"; encrypted PDUs in
        // the block veto that when they are more than the clear ones (a cell with clear and encrypted terminals).
        let (enc_pdus, clear_pdus) = self.block_pdus;
        let mut last = 0.0;
        for f in &frames {
            let mut ce = self.calls.slot_state(f.tn, f.now);
            if enc_pdus > 0 && !(ce.known && !ce.enc && enc_pdus <= clear_pdus) {
                ce.enc = true;
            }
            let burst = f.burst.map(|l| {
                let mut t = [0f32; 432];
                t[..216].copy_from_slice(&l[NB_BKN1..NB_BKN1 + 216]);
                t[216..].copy_from_slice(&l[NB_BKN2..NB_BKN2 + 216]);
                t
            });
            let slot = match (&burst, f.half) {
                (Some(b), _) => Slot::Traffic(&b[..]),
                (None, Some(h)) => Slot::Half(h),
                (None, None) if f.stolen => Slot::Stolen,
                (None, None) => Slot::Idle,
            };
            let ev = self.voice.frame(f.tn, f.speech, slot, ce, scr, f.now);
            if let Some(e) = ev {
                self.voice_event(e, f.now);
            }
            last = f.now;
        }
        if let Some(e) = self.voice.end_of_block(last) {
            self.voice_event(e, last);
        }
    }
}
