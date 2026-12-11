// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The P25 Phase 2 receiver (a port of `p25p2_rx.cpp`): root raised cosine matched filter at 48 kHz, a symbol-spaced differential
//! detector, the 40-bit sync word looked for at every sample phase and at nine carrier offset hypotheses, burst framing from the
//! sync and the I-ISCH, descrambling (with the WACN, system and NAC given as settings), the DUID, the voice bursts and the ESS,
//! and the MAC PDUs of the SACCH / FACCH. The AMBE+2 voice frames of a call that the ESS or the MAC says is clear go to the
//! user's `ambe2` codec plug-in (rusty_air_sdr_core::codec), one slot at a time; an encrypted call is reported with its algorithm and
//! key ID only and never decoded. Frames that come before the call's encryption is known are not played.

use super::ID;
use super::proto::*;
use crate::common::clean;
use rusty_air_sdr_core::codec::{CallVoice, append_audio};
use rusty_air_sdr_core::{Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use std::collections::{HashMap, HashSet};
use std::f32::consts::PI;

const RATE: f64 = 48_000.0;
const SPS: usize = 8;
const TAPS: usize = 65;
const RING: usize = 256;
const MASK40: u64 = (1 << 40) - 1;
const SYNC_MAX: u32 = 4;
const HYP: i32 = 4;
const HYP_HZ: f64 = 600.0;
const SYNC_MAX_HYP: u32 = 2;
const MAX_AFC_HZ: f64 = 7500.0;
const LOST_DIBITS: usize = 2 * SLOTS * BURST;
const CALL_TIMEOUT_S: f64 = 2.0;

fn wrap(mut a: f32) -> f32 {
    if !a.is_finite() {
        return 0.0;
    }
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

fn decide(a: f32) -> u8 {
    let s = if a >= PI / 2.0 {
        3
    } else if a >= 0.0 {
        1
    } else if a >= -PI / 2.0 {
        -1
    } else {
        -3
    };
    step_dibit(s)
}

#[derive(Clone, Default)]
struct Call {
    active: bool,
    late: bool,
    src: i64,
    dst: i64,
    group: bool,
    crypto_known: bool,
    alg: i32,
    key: i32,
    encrypted: bool,
    emergency: bool,
    voice: u32,
    start_s: f64,
}

#[derive(Default)]
struct EssAcc {
    b: [u8; 16],
    nb: usize,
}

#[derive(Clone, Copy, Default)]
struct Iden {
    valid: bool,
    base_hz: f64,
    spacing_hz: f64,
    tx_off_hz: f64,
}

pub struct P25p2Rx {
    // front end
    lo: Complex32,
    lo_step: Complex32,
    afc_hz: f64,
    h: [f32; TAPS],
    zr: [Complex32; RING],
    yr: [Complex32; RING],
    angr: [f32; RING],
    reg: [u64; SPS],
    reg_h: [[u64; SPS]; (2 * HYP + 1) as usize],
    n: i64,
    cfo_step: f64,
    win: bool,
    win_hyp: i32,
    win_start: i64,
    win_dist: [u32; SPS],
    locked: bool,
    next_dibit_n: i64,
    sync_end_pred: i64,
    pending_shift: i64,
    slot_known: bool,
    slot_idx: usize,
    slot_pos: usize,
    dib_since_sync: usize,
    buf: [u8; BURST],
    snr_avg: f64,
    pow_acc: f64,
    pow_n: u32,
    level_db: f32,
    // system
    wacn: u32,
    sys: u32,
    nac: u32,
    seq: Vec<u8>,
    // what was heard
    calls: [Call; 2],
    last_act: [f64; 2],
    ess: [EssAcc; 2],
    idens: [Iden; 16],
    site: Option<(u32, u32)>,
    rfss: Option<(u32, u32, u32)>,
    adjacent: Vec<(u32, u32, u32)>,
    grants: Vec<(u32, u32, u32, bool, f64)>,
    raw_seen: HashSet<String>,
    talkgroups: HashMap<u32, (u32, i64, bool)>,
    color: Option<u32>,
    bursts: u64,
    mac_ok: u64,
    mac_bad: u64,
    voice_frames: u64,
    decodes: u64,
    last_table_s: f64,
    out: Vec<Decode>,
    /// The voice decoder of each slot (codec plug-in `ambe2`) and the slot that is played.
    voice: [CallVoice; 2],
    audio_slot: Option<usize>,
}

/// The audio rate of the P25 Phase 2 voice (the codec's own rate).
pub const AUDIO_RATE: u32 = 8000;

impl Default for P25p2Rx {
    fn default() -> Self {
        Self::new()
    }
}

mod sync;

mod calls;

mod mac;

impl P25p2Rx {
    pub fn new() -> P25p2Rx {
        let mut h = [0f32; TAPS];
        let mut sum = 0.0;
        for (k, v) in h.iter_mut().enumerate() {
            let x = rrc_impulse((k as f64 - (TAPS / 2) as f64) / SPS as f64, ROLL_OFF);
            *v = x as f32;
            sum += x;
        }
        for v in h.iter_mut() {
            *v /= sum as f32;
        }
        let z = Complex32::new(0.0, 0.0);
        P25p2Rx {
            lo: Complex32::new(1.0, 0.0),
            lo_step: Complex32::new(1.0, 0.0),
            afc_hz: 0.0,
            h,
            zr: [z; RING],
            yr: [z; RING],
            angr: [0.0; RING],
            reg: [0; SPS],
            reg_h: [[0; SPS]; (2 * HYP + 1) as usize],
            n: 0,
            cfo_step: 0.0,
            win: false,
            win_hyp: 0,
            win_start: 0,
            win_dist: [99; SPS],
            locked: false,
            next_dibit_n: 0,
            sync_end_pred: 0,
            pending_shift: 0,
            slot_known: false,
            slot_idx: 0,
            slot_pos: 0,
            dib_since_sync: 0,
            buf: [0; BURST],
            snr_avg: 0.0,
            pow_acc: 0.0,
            pow_n: 0,
            level_db: -200.0,
            wacn: 0,
            sys: 0,
            nac: 0,
            seq: vec![0; SCRAMBLE_DIBITS],
            calls: [Call::default(), Call::default()],
            last_act: [-10.0; 2],
            ess: [EssAcc::default(), EssAcc::default()],
            idens: [Iden::default(); 16],
            site: None,
            rfss: None,
            adjacent: Vec::new(),
            grants: Vec::new(),
            raw_seen: HashSet::new(),
            talkgroups: HashMap::new(),
            color: None,
            bursts: 0,
            mac_ok: 0,
            mac_bad: 0,
            voice_frames: 0,
            decodes: 0,
            last_table_s: -1.0,
            out: Vec::new(),
            voice: [
                CallVoice::new("ambe2", AUDIO_RATE),
                CallVoice::new("ambe2", AUDIO_RATE),
            ],
            audio_slot: None,
        }
    }

    /// AMBE+2 frames given to the codec plug-in.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.voice.iter().map(CallVoice::frames).sum()
    }

    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }
    fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        self.out.push(d);
    }

    fn move_lo(&mut self, hz: f64) {
        if (self.afc_hz + hz).abs() > MAX_AFC_HZ {
            return;
        }
        self.afc_hz += hz;
        let w = (-2.0 * std::f64::consts::PI * self.afc_hz / RATE) as f32;
        self.lo_step = Complex32::new(w.cos(), w.sin());
    }
    fn recentre(&mut self) {
        let hz = self.cfo_step * SYMBOL_RATE / (2.0 * std::f64::consts::PI);
        if hz.abs() < 150.0 {
            return;
        }
        let before = self.afc_hz;
        self.move_lo(hz);
        if self.afc_hz != before {
            self.cfo_step = 0.0;
        }
    }

    fn process_burst(&mut self) {
        self.bursts += 1;
        let isch = isch_value(&self.buf);
        let mut ci = slot_channel(self.slot_idx);
        if (isch ^ SYNC_WORD).count_ones() > SYNC_MAX
            && let Some((v, _)) = isch_decode(isch)
        {
            let (ch, loc) = ((v >> 5) & 3, (v >> 3) & 3);
            if loc < 3 {
                self.slot_idx = 4 * loc + (ch & 1);
                self.slot_known = true;
            }
            ci = ch & 1;
        }
        if !self.slot_known {
            return;
        }
        let mut d = [0u8; BURST];
        let sq = &self.seq[self.slot_idx * BURST..];
        for i in 0..BURST {
            d[i] = self.buf[i] ^ sq[i];
        }
        match duid_get(&self.buf) {
            DUID_4V => {
                let e = &mut self.ess[ci];
                if e.nb >= 4 {
                    e.nb = 0;
                }
                let h = hexbits_get(&d[ESS_B_POS..], 4);
                e.b[4 * e.nb..4 * e.nb + 4].copy_from_slice(&h);
                e.nb += 1;
                for off in VOICE_OFF {
                    let v = voice_get(&d, off);
                    self.voice_frame(ci, &v);
                }
            }
            DUID_2V => {
                let mut a = hexbits_get(&d[ESS_A1_POS..], 16);
                a.extend(hexbits_get(&d[ESS_A2_POS..], 12));
                let full = self.ess[ci].nb == 4;
                self.ess[ci].nb = 0;
                if full && let Some(e) = ess_decode(&self.ess[ci].b, &a) {
                    self.last_act[ci] = self.now();
                    if !self.calls[ci].active {
                        self.start_call(ci, -1, -1, true, Some(e.alg), -1, true);
                    }
                    self.keyed(ci, e.alg, e.key);
                }
                for off in &VOICE_OFF[..2] {
                    let v = voice_get(&d, *off);
                    self.voice_frame(ci, &v);
                }
            }
            duid @ (DUID_SACCH | DUID_FACCH | DUID_SACCH_CLEAR | DUID_FACCH_CLEAR) => {
                let facch = duid == DUID_FACCH || duid == DUID_FACCH_CLEAR;
                let src = if duid == DUID_SACCH_CLEAR || duid == DUID_FACCH_CLEAR {
                    &self.buf
                } else {
                    &d
                };
                let pay = payload_get(src);
                match mac_decode_air(facch, &pay) {
                    Some((mac, _)) => {
                        self.mac_ok += 1;
                        self.mac_pdu(ci, &mac);
                    }
                    None => self.mac_bad += 1,
                }
            }
            _ => {}
        }
    }
}

impl Receiver for P25p2Rx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let x = clean(x);
            self.pow_acc += f64::from(x.norm_sqr());
            self.pow_n += 1;
            let v = x * self.lo;
            self.lo *= self.lo_step;
            self.sample(v);
            if self.n.rem_euclid(4800) == 0 {
                let r = self.lo.norm();
                self.lo = if r > 0.0 && r.is_finite() {
                    self.lo / r
                } else {
                    Complex32::new(1.0, 0.0)
                };
                let p = self.pow_acc / f64::from(self.pow_n.max(1));
                self.level_db = if p > 1e-20 {
                    (10.0 * p.log10()) as f32
                } else {
                    -200.0
                };
                self.pow_acc = 0.0;
                self.pow_n = 0;
                let now = self.now();
                for ci in 0..2 {
                    if self.calls[ci].active && now - self.last_act[ci] > CALL_TIMEOUT_S {
                        self.end_call(ci, "signal lost");
                    }
                }
            }
        }
        out.decodes.append(&mut self.out);
        for v in &mut self.voice {
            if let Some(a) = v.take_audio() {
                append_audio(&mut out.audio, a);
            }
        }
        if self.now() - self.last_table_s >= 1.0 && !self.talkgroups.is_empty() {
            self.last_table_s = self.now();
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        let mut text = if self.locked {
            format!(
                "locked, carrier offset {:+.0} Hz",
                self.afc_hz + self.cfo_step * SYMBOL_RATE / (2.0 * std::f64::consts::PI)
            )
        } else {
            "searching".to_string()
        };
        if let Some((w, s)) = self.site {
            text += &format!(", WACN {w:05X} system {s:03X}");
        }
        if let Some(c) = self.color {
            text += &format!(", NAC {c:03X}");
        }
        text += &format!(
            ", {} bursts, MAC {} ok / {} bad, {} voice frames",
            self.bursts, self.mac_ok, self.mac_bad, self.voice_frames
        );
        if let Some(m) = self.voice.iter().find_map(CallVoice::status) {
            text += &format!(", {m}");
        }
        RxStatus {
            locked: self.locked,
            level_db: self.level_db,
            snr_db: (self.snr_avg != 0.0).then_some(self.snr_avg as f32),
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        let (w, s, n) = (self.wacn, self.sys, self.nac);
        *self = P25p2Rx::new();
        self.wacn = w;
        self.sys = s;
        self.nac = n;
        self.seq = scramble_seq(w, s, n);
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::text(
                "wacn",
                "WACN (hex, for the descrambler)",
                &format!("{:05X}", self.wacn),
            ),
            Param::text("system", "System ID (hex)", &format!("{:03X}", self.sys)),
            Param::text(
                "nac",
                "NAC / colour code (hex)",
                &format!("{:03X}", self.nac),
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let (max, slot) = match key {
            "wacn" => (0xFFFFF, 0),
            "system" => (0xFFF, 1),
            "nac" => (0xFFF, 2),
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        };
        let v = u32::from_str_radix(value.trim().trim_start_matches("0x"), 16)
            .ok()
            .filter(|&v| v <= max)
            .ok_or_else(|| {
                Error::Format(format!("\"{value}\": a hexadecimal number up to {max:X}"))
            })?;
        match slot {
            0 => self.wacn = v,
            1 => self.sys = v,
            _ => self.nac = v,
        }
        self.seq = scramble_seq(self.wacn, self.sys, self.nac);
        Ok(())
    }
}
