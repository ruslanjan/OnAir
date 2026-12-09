// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Calls, messages and the decoding of synchronisation and normal bursts.

use super::*;

impl DmoRx {
    pub(super) fn end_call(&mut self) {
        if let Some(i) = self.call.take()
            && let Some(c) = self.calls.get_mut(i)
        {
            c.active = false;
            let c = c.clone();
            let dur = (c.last - c.start).max(0.0);
            let d = Decode::new(
                ID,
                format!(
                    "TETRA DMO {} call {} -> {}, MNI {}, {}{}: {} traffic bursts, {:.1} s",
                    if c.group { "group" } else { "individual" },
                    c.src,
                    c.dest,
                    mni_text(c.mni),
                    comm_name(c.comm),
                    if c.e2e {
                        ", end-to-end encrypted"
                    } else if c.encrypted {
                        ", air interface encrypted"
                    } else {
                        ", clear"
                    },
                    c.traffic,
                    dur
                ),
            )
            .field("type", "call")
            .field("src", c.src)
            .field("dest", c.dest)
            .field("mni", mni_text(c.mni))
            .field("group", c.group)
            .field("encrypted", c.encrypted)
            .field("e2e", c.e2e)
            .field("comm", comm_name(c.comm))
            .field("circuit_mode", c.circuit)
            .field("priority", c.priority)
            .field("traffic_bursts", c.traffic)
            .field("duration_s", format!("{dur:.2}"));
            self.emit(d);
            self.calls_dirty = true;
        }
        self.dcc = None;
        self.setup_known = false;
        self.e2e = false;
    }

    pub(super) fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        if self.out.len() < 256 {
            self.out.push(d);
        }
    }

    pub(super) fn start_call(&mut self, m: &DmMessage) {
        let now = self.time();
        let enc = self.ai_state != 0 || (m.setup_known && m.e2e_encrypted);
        if let Some(i) = self.call
            && let Some(c) = self.calls.get_mut(i)
            && c.src == m.src
            && c.dest == m.dest
            && c.mni == m.mni
        {
            c.last = now;
            c.encrypted |= enc;
            if m.setup_known {
                c.e2e = m.e2e_encrypted;
                c.group = m.group_call;
            }
            return;
        }
        self.end_call();
        if self.calls.len() >= MAX_CALLS {
            self.calls.remove(0);
        }
        self.calls.push(Call {
            src: m.src,
            dest: m.dest,
            mni: m.mni,
            comm: self.comm_type,
            group: if m.setup_known { m.group_call } else { true },
            encrypted: enc,
            e2e: m.setup_known && m.e2e_encrypted,
            circuit: m.circuit_mode,
            priority: m.priority,
            start: now,
            last: now,
            traffic: 0,
            active: true,
        });
        self.call = Some(self.calls.len() - 1);
        self.calls_dirty = true;
    }

    pub(super) fn handle_message(&mut self, burst: &str, m: &DmMessage, frame: u32, slot: u32) {
        let t = m.message_type;
        let now = self.time();
        let key = (t, m.src, m.dest, m.mni);
        let fresh = self.recent.get(&key).is_none_or(|&l| now - l > REPEAT_SEC);
        self.recent.retain(|_, l| now - *l <= REPEAT_SEC);
        if self.recent.len() < 256 {
            self.recent.insert(key, now);
        }
        if fresh {
            let enc = self.ai_state != 0 || (m.setup_known && m.e2e_encrypted);
            let d = Decode::new(ID, format!("TETRA DMO {}", describe(m)))
                .field("type", dm_name(t))
                .field("burst", burst)
                .field("src", m.src)
                .field("dest", m.dest)
                .field("mni", mni_text(m.mni))
                .field("frame", frame)
                .field("slot", slot)
                .field("comm", comm_name(self.comm_type))
                .field("encrypted", enc)
                .field("cfo_hz", format!("{:.0}", self.cfo_hz));
            self.emit(d);
        }
        let setup = t == DM_SETUP || t == DM_SETUP_PRES;
        if setup || t == DM_CONNECT_ACK || t == DM_OCCUPIED {
            self.dcc = Some(dcc_init(m.mni, m.src));
            if setup {
                self.setup_known = true;
                self.e2e = m.e2e_encrypted;
            }
            self.start_call(m);
        } else if t == DM_RELEASE || t == DM_TX_CEASED {
            self.end_call();
        }
    }

    pub(super) fn decode_dsb(&mut self, last: u64, rot: f64) {
        let sb = self.llr_bits(last, rot, SB_AT as i64 / 2 + 1, 60);
        let bk = self.llr_bits(last, rot, BKN2_AT as i64 / 2 + 1, 108);
        let z = scrambler_init(0, 0, 0);
        let Some(s60) = decode_channel(&sb, BSCH, z) else {
            self.bad += 1;
            return;
        };
        let Some(ss) = parse_sync_s(&s60) else {
            self.bad += 1;
            return;
        };
        self.burst_power = self.body_power(last);
        self.dsb_n += 1;
        self.last_dsb = self.time();
        // the rotation per symbol is the frequency error
        self.cfo_hz = rot / (2.0 * PI) * (RATE / SPS as f64);
        self.comm_type = ss.comm_type;
        self.ai_state = ss.ai_enc_state;
        self.timed = true;
        self.misses = 0;
        self.next_train = last + SLOT_S;
        self.slot = ss.slot + 1;
        self.frame = ss.frame;
        if self.slot > 4 {
            self.slot = 1;
            self.frame = if ss.frame >= 18 { 1 } else { ss.frame + 1 };
        }
        match decode_channel(&bk, SCH_HD, z).and_then(|h| parse_sync_h(&h)) {
            Some(m) => {
                self.sch_ok += 1;
                self.handle_message("DSB", &m, ss.frame, ss.slot);
            }
            None => self.bad += 1,
        }
    }

    pub(super) fn dmac(&mut self, t: &[u8], frame: u32, slot: u32) {
        let Some(d) = parse_dmac_data(t, self.comm_type) else {
            return;
        };
        if d.null_pdu || d.msg.message_type == DM_SETUP || d.msg.message_type == DM_SETUP_PRES {
            return; // a set-up is read on a DSB, where its dependent elements are decoded
        }
        self.handle_message("DNB", &d.msg, frame, slot);
    }

    pub(super) fn traffic_burst(&mut self) {
        self.traffic += 1;
        if let Some(i) = self.call
            && let Some(c) = self.calls.get_mut(i)
        {
            c.traffic += 1;
            c.last = self.n as f64 / RATE;
        }
    }

    pub(super) fn decode_dnb(&mut self, last: u64, rot: f64, two: bool, frame: u32, slot: u32) {
        self.dnb_n += 1;
        let Some(dcc) = self.dcc else {
            self.bad += 1;
            return;
        };
        let b1 = self.llr_bits(last, rot, BKN1_AT as i64 / 2 + 1, 108);
        let b2 = self.llr_bits(last, rot, BKN2_AT as i64 / 2 + 1, 108);
        if !two {
            let f: Vec<f32> = b1.iter().chain(b2.iter()).copied().collect();
            if let Some(t) = decode_channel(&f, SCH_F, dcc) {
                self.sch_ok += 1;
                self.dmac(&t, frame, slot);
                return;
            }
            self.traffic_burst();
        } else {
            if let Some(t) = decode_channel(&b1, SCH_HD, dcc) {
                self.sch_ok += 1;
                self.dmac(&t, frame, slot);
            }
            if let Some(t) = decode_channel(&b2, SCH_HD, dcc) {
                self.sch_ok += 1;
                self.dmac(&t, frame, slot);
            } else {
                self.traffic_burst();
            }
        }
    }

    pub(super) fn slot_tick(&mut self) {
        let (mut best_m, mut best_rot, mut two, mut best) = (0.0, 0.0, false, 0u64);
        for di in -2i64..=2 {
            let t = self.next_train.wrapping_add_signed(di);
            let (a, pa) = self.corr_at(&self.cn, t);
            let (b, pb) = self.corr_at(&self.cp, t);
            if a > best_m {
                (best_m, best_rot, two, best) = (a, pa, false, t);
            }
            if b > best_m {
                (best_m, best_rot, two, best) = (b, pb, true, t);
            }
        }
        if best_m >= DNB_THRESH && self.body_power(best) > 0.3 * self.burst_power {
            self.misses = 0;
            let (f, s) = (self.frame, self.slot);
            self.decode_dnb(best, best_rot, two, f, s);
            self.next_train = best + SLOT_S;
        } else {
            self.next_train += SLOT_S;
            self.misses += 1;
            if self.misses > SYNC_HOLD / SLOT_S {
                self.timed = false;
                self.end_call();
            }
        }
        self.slot += 1;
        if self.slot > 4 {
            self.slot = 1;
            self.frame += 1;
            if self.frame > 18 {
                self.frame = 1;
            }
        }
    }
}
