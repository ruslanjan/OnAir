// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The P25 Phase 2 receiver (a port of `p25p2_rx.cpp`): root raised cosine matched filter at 48 kHz, a symbol-spaced differential
//! detector, the 40-bit sync word looked for at every sample phase and at nine carrier offset hypotheses, burst framing from the
//! sync and the I-ISCH, descrambling (with the WACN, system and NAC given as settings), the DUID, the voice bursts and the ESS,
//! and the MAC PDUs of the SACCH / FACCH. The AMBE+2 voice frames of a call that the ESS or the MAC says is clear go to the
//! user's `ambe2` codec plug-in (onair_core::codec), one slot at a time; an encrypted call is reported with its algorithm and
//! key ID only and never decoded. Frames that come before the call's encryption is known are not played.

use super::ID;
use super::proto::*;
use crate::common::clean;
use onair_core::codec::{CallVoice, append_audio};
use onair_core::{Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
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

    fn sample(&mut self, z: Complex32) {
        let n = self.n;
        let idx = |k: i64| (k.rem_euclid(RING as i64)) as usize;
        self.zr[idx(n)] = z;
        let mut y = Complex32::new(0.0, 0.0);
        for k in 0..TAPS {
            y += self.zr[idx(n - k as i64)] * self.h[k];
        }
        self.yr[idx(n)] = y;
        if n >= SPS as i64 {
            let d = y * self.yr[idx(n - SPS as i64)].conj();
            let ang = if d.re.is_finite() && d.im.is_finite() {
                d.im.atan2(d.re)
            } else {
                0.0
            };
            self.angr[idx(n)] = ang;
            let dib = decide(wrap(ang - self.cfo_step as f32));
            let ph = (n as usize) & 7;
            self.reg[ph] = ((self.reg[ph] << 2) | u64::from(dib)) & MASK40;
            let dist = (self.reg[ph] ^ SYNC_WORD).count_ones();
            if self.win {
                if self.win_hyp == 0 {
                    self.win_dist[(n - self.win_start) as usize] = dist;
                }
            } else if dist <= SYNC_MAX {
                self.open_win(0, n, dist);
            }
            if !self.locked {
                for hh in -HYP..=HYP {
                    if hh == 0 {
                        continue;
                    }
                    let off = self.cfo_step
                        + f64::from(hh) * 2.0 * std::f64::consts::PI * HYP_HZ / SYMBOL_RATE;
                    let dh_dib = decide(wrap(ang - off as f32));
                    let rg = &mut self.reg_h[(hh + HYP) as usize][ph];
                    *rg = ((*rg << 2) | u64::from(dh_dib)) & MASK40;
                    let dh = (*rg ^ SYNC_WORD).count_ones();
                    if self.win {
                        if self.win_hyp == hh {
                            self.win_dist[(n - self.win_start) as usize] = dh;
                        }
                    } else if dh <= SYNC_MAX_HYP {
                        self.open_win(hh, n, dh);
                    }
                }
            }
            if self.win && n >= self.win_start + SPS as i64 - 1 {
                self.commit_sync();
                self.win = false;
            }
            if self.locked && n == self.next_dibit_n {
                self.next_dibit_n += SPS as i64;
                self.take_dibit(dib);
            }
        }
        self.n += 1;
    }

    fn open_win(&mut self, hyp: i32, n: i64, dist: u32) {
        self.win = true;
        self.win_hyp = hyp;
        self.win_start = n;
        self.win_dist = [99; SPS];
        self.win_dist[0] = dist;
    }

    fn commit_sync(&mut self) {
        let mut best_n = -1i64;
        let (mut best_var, mut best_mean) = (1e9f64, 0f64);
        for j in 0..SPS {
            if self.win_dist[j] > SYNC_MAX {
                continue;
            }
            let m = self.win_start + j as i64;
            let (mut sx, mut sy) = (0f64, 0f64);
            let mut res = [0f32; ISCH];
            for (k, r) in res.iter_mut().enumerate() {
                let at = m - (SPS * (ISCH - 1 - k)) as i64;
                let d = ((SYNC_WORD >> (38 - 2 * k)) & 3) as u8;
                *r = wrap(
                    self.angr[at.rem_euclid(RING as i64) as usize]
                        - dibit_step(d) as f32 * PI / 4.0,
                );
                sx += f64::from(r.cos());
                sy += f64::from(r.sin());
            }
            let mean = sy.atan2(sx);
            let var = res
                .iter()
                .map(|&r| f64::from(wrap(r - mean as f32)).powi(2))
                .sum::<f64>()
                / ISCH as f64;
            if var < best_var {
                best_var = var;
                best_n = m;
                best_mean = mean;
            }
        }
        if best_n < 0 {
            return;
        }
        if !self.locked && self.win_hyp != 0 {
            let r = self.cfo_step
                + f64::from(self.win_hyp) * 2.0 * std::f64::consts::PI * HYP_HZ / SYMBOL_RATE;
            best_mean = r + f64::from(wrap((best_mean - r) as f32));
        }
        let snr = 10.0 * (1.0 / best_var.max(1e-4)).log10();
        self.snr_avg = if self.snr_avg == 0.0 {
            snr
        } else {
            self.snr_avg + 0.3 * (snr - self.snr_avg)
        };
        let kb = (BURST * SPS) as i64;
        if self.locked {
            let mut shift = (best_n - self.sync_end_pred).rem_euclid(kb);
            if shift > kb / 2 {
                shift -= kb;
            }
            if shift.abs() <= 3 {
                self.pending_shift += shift;
                self.sync_end_pred += shift;
                self.cfo_step += 0.5 * f64::from(wrap((best_mean - self.cfo_step) as f32));
                if self.cfo_step.abs() > 0.2 * std::f64::consts::PI {
                    self.recentre();
                }
                self.dib_since_sync = 0;
                return;
            }
            if self.win_dist[(best_n - self.win_start) as usize] != 0 {
                return;
            }
            self.slot_known = false;
        } else {
            self.cfo_step = best_mean;
            self.recentre();
        }
        self.locked = true;
        self.dib_since_sync = 0;
        self.slot_pos = ISCH;
        isch_sync(&mut self.buf);
        self.sync_end_pred = best_n;
        self.pending_shift = 0;
        self.next_dibit_n = best_n + SPS as i64;
    }

    fn take_dibit(&mut self, d: u8) {
        if self.slot_pos >= BURST {
            self.slot_pos = 0;
        }
        self.buf[self.slot_pos] = d;
        self.slot_pos += 1;
        self.dib_since_sync += 1;
        if self.slot_pos < BURST {
            return;
        }
        self.process_burst();
        self.slot_idx = (self.slot_idx + 1) % SLOTS;
        self.slot_pos = 0;
        self.next_dibit_n += self.pending_shift;
        self.pending_shift = 0;
        if self.dib_since_sync > LOST_DIBITS {
            self.locked = false;
            self.slot_pos = 0;
            self.slot_known = false;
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

    fn freq_of(&self, ch: u32) -> f64 {
        let i = self.idens[((ch >> 12) & 15) as usize];
        if i.valid {
            i.base_hz + f64::from(ch & 0xFFF) * i.spacing_hz
        } else {
            0.0
        }
    }

    fn touch_tg(&mut self, tg: i64, src: i64, enc: bool) {
        if tg <= 0 || self.talkgroups.len() >= 512 {
            return;
        }
        let t = self.talkgroups.entry(tg as u32).or_insert((0, -1, false));
        t.0 += 1;
        if src >= 0 {
            t.1 = src;
        }
        t.2 |= enc;
    }

    #[allow(clippy::too_many_arguments)]
    fn start_call(
        &mut self,
        ci: usize,
        src: i64,
        dst: i64,
        group: bool,
        alg: Option<i32>,
        svc: i32,
        late: bool,
    ) {
        if self.calls[ci].active {
            let c = &self.calls[ci];
            if (src < 0 || c.src == src) && (dst < 0 || c.dst == dst) {
                return;
            }
            if late {
                return;
            }
            self.end_call(ci, "replaced");
        }
        let mut c = Call {
            active: true,
            late,
            src,
            dst,
            group,
            crypto_known: alg.is_some(),
            alg: alg.unwrap_or(ALG_CLEAR),
            key: 0,
            start_s: self.now(),
            ..Call::default()
        };
        c.encrypted = c.crypto_known && c.alg != ALG_CLEAR && c.alg != 0;
        if svc >= 0 {
            c.emergency = svc & 0x80 != 0;
            if svc & 0x40 != 0 {
                c.encrypted = true;
                c.crypto_known = true;
            }
        }
        self.calls[ci] = c;
        self.last_act[ci] = self.now();
    }

    fn end_call(&mut self, ci: usize, why: &str) {
        if !self.calls[ci].active {
            return;
        }
        let c = std::mem::take(&mut self.calls[ci]);
        self.ess[ci].nb = 0;
        self.voice[ci].end_call();
        if self.audio_slot == Some(ci) {
            self.audio_slot = None;
        }
        let dur = (self.now() - c.start_s).max(0.0);
        if c.group {
            self.touch_tg(c.dst, c.src, c.encrypted);
        }
        let enc = if !c.crypto_known {
            "encryption unknown".to_string()
        } else if c.encrypted {
            format!(
                "encrypted (algorithm 0x{:02X}, key {}), not decoded",
                c.alg, c.key
            )
        } else {
            "clear".to_string()
        };
        let who = |v: i64| if v >= 0 { v.to_string() } else { "?".into() };
        let d = Decode::new(
            ID,
            format!(
                "P25 Phase 2 slot {}: {} {} -> {}{}{}, {}, {} voice frames, {:.1} s ({})",
                ci + 1,
                if c.late { "call (joined late)" } else { "call" },
                who(c.src),
                if c.group { "TG " } else { "" },
                who(c.dst),
                if c.emergency { ", EMERGENCY" } else { "" },
                enc,
                c.voice,
                dur,
                why
            ),
        )
        .field("type", "call")
        .field("slot", ci + 1)
        .field("src", c.src)
        .field("dst", c.dst)
        .field("group", c.group)
        .field("encrypted", c.encrypted)
        .field("crypto_known", c.crypto_known)
        .field("alg", format!("0x{:02X}", c.alg))
        .field("key", c.key)
        .field("emergency", c.emergency)
        .field("voice_frames", c.voice)
        .field("duration_s", format!("{dur:.2}"))
        .field("ended_by", why);
        self.emit(d);
    }

    fn keyed(&mut self, ci: usize, alg: i32, key: i32) {
        let c = &mut self.calls[ci];
        if !c.active {
            return;
        }
        c.alg = if alg != 0 { alg } else { ALG_CLEAR };
        c.key = key;
        c.crypto_known = true;
        c.encrypted = c.alg != ALG_CLEAR;
    }

    fn voice_frame(&mut self, ci: usize, v: &[u8; 72]) {
        self.last_act[ci] = self.now();
        if !self.calls[ci].active {
            self.start_call(ci, -1, -1, true, None, -1, true);
        }
        self.calls[ci].voice += 1;
        self.voice_frames += 1;
        let c = &self.calls[ci];
        if !c.crypto_known || c.encrypted {
            return;
        }
        if *self.audio_slot.get_or_insert(ci) != ci {
            return;
        }
        let fr = ambe_frame(v);
        self.voice[ci].frame(&onair_core::codec::pack_code_words(&fr));
    }

    fn user_msg(&mut self, ci: usize, svc: i32, dst: i64, src: i64, group: bool) {
        self.last_act[ci] = self.now();
        if !self.calls[ci].active {
            self.start_call(ci, src, dst, group, None, svc, true);
            return;
        }
        let c = &mut self.calls[ci];
        if c.src < 0 {
            c.src = src;
        }
        if c.dst < 0 || (!group && c.group) {
            c.dst = dst;
            c.group = group;
        }
        c.emergency |= svc & 0x80 != 0;
        if svc & 0x40 != 0 {
            c.encrypted = true;
            c.crypto_known = true;
        }
    }

    fn grant(&mut self, tg: u32, src: u32, ch: u32, group: bool, opts: u32) {
        let now = self.now();
        if let Some(g) = self
            .grants
            .iter_mut()
            .find(|g| g.0 == tg && g.1 == src && g.2 == ch && g.3 == group && now - g.4 < 4.0)
        {
            g.4 = now;
            return;
        }
        self.grants.retain(|g| now - g.4 <= 10.0);
        if self.grants.len() < 128 {
            self.grants.push((tg, src, ch, group, now));
        }
        if group {
            self.touch_tg(i64::from(tg), i64::from(src), opts & 0x40 != 0);
        }
        let f = self.freq_of(ch);
        let d = Decode::new(
            ID,
            format!(
                "P25 Phase 2 {} {} -> {}{} on channel {}-{}{}{}{}",
                if group {
                    "GRP_V_CH_GRANT"
                } else {
                    "UU_V_CH_GRANT"
                },
                src,
                if group { "TG " } else { "" },
                tg,
                (ch >> 12) & 15,
                ch & 0xFFF,
                if f > 0.0 {
                    format!(" ({:.5} MHz)", f / 1e6)
                } else {
                    String::new()
                },
                if opts & 0x80 != 0 { ", EMERGENCY" } else { "" },
                if opts & 0x40 != 0 { ", encrypted" } else { "" }
            ),
        )
        .field("type", "grant")
        .field("group", group)
        .field("tg", tg)
        .field("src", src)
        .field("channel", format!("{}-{}", (ch >> 12) & 15, ch & 0xFFF))
        .field("freq_hz", format!("{f:.0}"));
        self.emit(d);
    }

    fn control_msg(&mut self, op: u8, a: u64) {
        let f = |s: u32, w: u64| ((a >> s) & w) as u32;
        match op {
            MSG_GRP_V_GRANT => self.grant(
                f(24, 0xFFFF),
                f(0, 0xFFFFFF),
                f(40, 0xFFFF),
                true,
                f(56, 0xFF),
            ),
            MSG_UU_V_GRANT => self.grant(f(24, 0xFFFFFF), f(0, 0xFFFFFF), f(48, 0xFFFF), false, 0),
            MSG_GRP_V_GRANT_UPD => {
                let (g1, g2) = (f(32, 0xFFFF), f(0, 0xFFFF));
                self.touch_tg(i64::from(g1), -1, false);
                if g2 != g1 {
                    self.touch_tg(i64::from(g2), -1, false);
                }
            }
            MSG_IDEN_UP | MSG_IDEN_UP_VU => {
                let id = f(60, 15) as usize;
                let vu = op == MSG_IDEN_UP_VU;
                let spacing = f64::from(f(32, 0x3FF)) * 125.0;
                let tx = if vu {
                    let t = f(42, 0x3FFF);
                    (if (t >> 13) & 1 == 1 { 1.0 } else { -1.0 }) * f64::from(t & 0x1FFF) * spacing
                } else {
                    let t = f(42, 0x1FF);
                    (if (t >> 8) & 1 == 1 { 1.0 } else { -1.0 }) * f64::from(t & 0xFF) * 250_000.0
                };
                let r = Iden {
                    valid: true,
                    base_hz: (a & 0xFFFF_FFFF) as f64 * 5.0,
                    spacing_hz: spacing,
                    tx_off_hz: tx,
                };
                let o = self.idens[id];
                self.idens[id] = r;
                if !o.valid || o.base_hz != r.base_hz || o.spacing_hz != r.spacing_hz {
                    let d = Decode::new(
                        ID,
                        format!(
                            "P25 Phase 2 {} {id}: base {:.5} MHz, spacing {:.2} kHz, transmit offset {:+.3} MHz",
                            mac_msg_name(op),
                            r.base_hz / 1e6,
                            r.spacing_hz / 1e3,
                            r.tx_off_hz / 1e6
                        ),
                    )
                    .field("type", "iden_up")
                    .field("id", id)
                    .field("base_hz", format!("{:.0}", r.base_hz))
                    .field("spacing_hz", format!("{:.0}", r.spacing_hz));
                    self.emit(d);
                }
            }
            MSG_NET_STS => {
                let (wacn, sys, ch) = (f(36, 0xFFFFF), f(24, 0xFFF), f(8, 0xFFFF));
                if self.site != Some((wacn, sys)) {
                    self.site = Some((wacn, sys));
                    let d = Decode::new(
                        ID,
                        format!("P25 Phase 2 NET_STS_BCST WACN {wacn:05X} system {sys:03X}, control channel {}-{}", ch >> 12, ch & 0xFFF),
                    )
                    .field("type", "network")
                    .field("wacn", format!("{wacn:05X}"))
                    .field("system", format!("{sys:03X}"))
                    .field("freq_hz", format!("{:.0}", self.freq_of(ch)));
                    self.emit(d);
                }
            }
            MSG_RFSS_STS | MSG_ADJ_STS => {
                let (sys, rf, st, ch) = (f(40, 0xFFF), f(32, 0xFF), f(24, 0xFF), f(8, 0xFFFF));
                let adj = op == MSG_ADJ_STS;
                let k = (sys, rf, st);
                let news = if adj {
                    !self.adjacent.contains(&k) && self.adjacent.len() < 64 && {
                        self.adjacent.push(k);
                        true
                    }
                } else {
                    self.rfss != Some(k) && {
                        self.rfss = Some(k);
                        true
                    }
                };
                if news {
                    let d = Decode::new(
                        ID,
                        format!(
                            "P25 Phase 2 {} system {sys:03X}, RFSS {rf}, site {st} on channel {}-{}",
                            mac_msg_name(op),
                            ch >> 12,
                            ch & 0xFFF
                        ),
                    )
                    .field("type", if adj { "adjacent_site" } else { "site" })
                    .field("system", format!("{sys:03X}"))
                    .field("rfss", rf)
                    .field("site", st)
                    .field("freq_hz", format!("{:.0}", self.freq_of(ch)));
                    self.emit(d);
                }
            }
            _ => {}
        }
    }

    fn mac_pdu(&mut self, ci: usize, m: &[u8]) {
        let len = m.len();
        match header_op(m[0]) {
            MAC_PTT if len >= PTT_LEN => {
                let alg = i32::from(m[PTT_ALG_OFF]);
                let key = be16(&m[PTT_KEY_OFF..]) as i32;
                let src = i64::from(be24(&m[PTT_SRC_OFF..]));
                let grp = i64::from(be16(&m[PTT_GRP_OFF..]));
                let c = &mut self.calls[ci];
                if c.active && !c.late && c.src == src && c.dst == grp {
                    self.last_act[ci] = self.now();
                } else if c.active && c.late {
                    c.src = src;
                    c.dst = grp;
                    c.group = true;
                    c.late = false;
                    self.last_act[ci] = self.now();
                } else {
                    self.start_call(ci, src, grp, true, Some(alg), -1, false);
                }
                self.keyed(ci, alg, key);
            }
            MAC_END_PTT if len >= PTT_LEN => {
                self.color = Some(be16(&m[END_COLOR_OFF..]) & 0xFFF);
                self.end_call(ci, "MAC_END_PTT");
            }
            MAC_IDLE => self.end_call(ci, "MAC_IDLE"),
            MAC_SIGNAL | MAC_ACTIVE | MAC_HANGTIME => {
                let mut pos = 1;
                while pos < len {
                    let op = m[pos];
                    let ml = mac_msg_len_at(&m[pos..]);
                    if op == MSG_NULL || ml == 0 || pos + ml > len {
                        break;
                    }
                    let p = &m[pos..pos + ml];
                    match op {
                        0x08 | 0x11 | 0x12 => {
                            let t = mac_raw_text(op, &p[1..]);
                            if self.raw_seen.len() < 256 && self.raw_seen.insert(t.clone()) {
                                let d = Decode::new(ID, format!("P25 Phase 2 {t}"))
                                    .field("type", "mac_raw");
                                self.emit(d);
                            }
                        }
                        MSG_GRP_V_USER if ml >= 7 => self.user_msg(
                            ci,
                            i32::from(p[1]),
                            i64::from(be16(&p[2..])),
                            i64::from(be24(&p[4..])),
                            true,
                        ),
                        MSG_UU_V_USER if ml >= 8 => self.user_msg(
                            ci,
                            i32::from(p[1]),
                            i64::from(be24(&p[2..])),
                            i64::from(be24(&p[5..])),
                            false,
                        ),
                        MSG_GRP_V_GRANT_EXT if ml >= 11 => self.grant(
                            be16(&p[6..]),
                            be24(&p[8..]),
                            be16(&p[2..]),
                            true,
                            u32::from(p[1]),
                        ),
                        MSG_GRP_V_GRANT_UPD_EXT if ml >= 8 => {
                            self.touch_tg(i64::from(be16(&p[6..])), -1, false)
                        }
                        _ if ml >= 9 => self.control_msg(op, be64(&p[1..])),
                        _ => {}
                    }
                    pos += ml;
                }
            }
            _ => {}
        }
    }

    fn table(&self) -> TableOut {
        let mut rows: Vec<(u32, Vec<String>)> = self
            .talkgroups
            .iter()
            .map(|(g, t)| {
                let active = self
                    .calls
                    .iter()
                    .any(|c| c.active && c.group && c.dst == i64::from(*g));
                (
                    *g,
                    vec![
                        g.to_string(),
                        t.0.to_string(),
                        if t.1 >= 0 {
                            t.1.to_string()
                        } else {
                            String::new()
                        },
                        if t.2 {
                            "encrypted".into()
                        } else {
                            String::new()
                        },
                        if active {
                            "active".into()
                        } else {
                            String::new()
                        },
                    ],
                )
            })
            .collect();
        rows.sort_by_key(|r| r.0);
        TableOut {
            key: "talkgroups".into(),
            title: "P25 Phase 2 talkgroups".into(),
            columns: ["Talkgroup", "Seen", "Last unit", "Encryption", "State"]
                .map(String::from)
                .to_vec(),
            rows: rows.into_iter().map(|r| r.1).collect(),
        }
    }
}

impl Receiver for P25p2Rx {
    fn mode(&self) -> onair_core::ModeId {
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
